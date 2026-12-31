#include "uart_wave_stream.h"
#include "main.h"
#include "spwm.h"
#include "app_switchangle.h"
#include "dtc.h"
#include "modifiy.h"
#include "usart2_io.h"
#include "wave_capture.h"

/* 二进制波形传输 v2 帧格式（数值小端）：
 * A5 5A | type | seq16 | count | dropped16 | payload | CRC16-CCITT
 * type 1 为 PWM 采样（每条 5 字节）；type 2 为 16 位 EVENT 字；
 * type 4 为电流流（每条 8 字节）；type 0x7F 为复位标记。
 * CRC 覆盖 type 至 payload 末尾，按小端附于帧尾。 */

/* 波形突发须为控制应答与遥测保留 TX 环余量，不得占满发送环。 */
#define WAVESTREAM_TX_RESERVE_BYTES 128U
/* 8 字节帧头加 CRC16 */
#define WAVESTREAM_TYPE_CURRENT     4U
#define WAVESTREAM_CURRENT_REC_SIZE 8U
/* EVENT 批量帧：10 字节头尾加每字 2 字节，32 字共 74 字节。
   DTC 相位服务在 20 kHz 控制拍入队，仅在边沿或每电周期标记时产生字。 */
#define WAVESTREAM_EVENT_BATCH      32U

static uint16_t UART_WaveStreamCRC16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8U;
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1U) ^ 0x1021U) :
                                     (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

void UART_WaveStream_Pump(bool parameter_transaction_active)
{
    static uint16_t sequence = 0U;
#define WAVESTREAM_FRAME_OVERHEAD   10U  /* 8 字节头加 CRC16 */
#define WAVESTREAM_MAX_FRAME_SIZE   170U /* 最大帧：8 字节头 + 32×8 电流字节 + CRC16 */
    uint8_t frame[WAVESTREAM_MAX_FRAME_SIZE];
    uint8_t type;
    uint8_t count = 0U;
    size_t payload_length = 0U;
    WaveCaptureMode_t mode;
    uint16_t dropped;
    uint16_t available;
    uint16_t free_bytes;
    size_t budget;
    size_t max_count;

    if (!WaveCapture_StreamActive()) return;
    /* 命令优先：延迟 FIFO 有待发应答时波形帧完全让出，保证 ACK 即时发出。
     * 波形数据优先级最低，停止期间捕获环继续缓冲，溢出则丢弃并计数，不影响命令。 */
    if (UART_ControlReplyPending()) return;
    if (parameter_transaction_active) return;

/* 自适应帧长：按实际空闲空间装入整数条完整记录，
   使 TX 环出现少量剩余时仍能排出采集环，避免波形冻结。 */
    free_bytes = USART2_GetTxFreeBytes();
    if (free_bytes <= (uint16_t)(WAVESTREAM_TX_RESERVE_BYTES +
                                WAVESTREAM_FRAME_OVERHEAD + 1U)) return;
/* 为命令应答保留预留空间，每帧发送后仍留有可用余量。 */
    budget = (size_t)(free_bytes - WAVESTREAM_FRAME_OVERHEAD -
                      WAVESTREAM_TX_RESERVE_BYTES);

    if (WaveCapture_StreamConsumeReset(&mode)) {
/* 复位标记帧：8 字节头 + 1 字节载荷 + 2 字节 CRC。 */
        type = 0x7FU;
        count = 1U;
        payload_length = 1U;
        frame[8] = (uint8_t)mode;
    } else {
        mode = WaveCapture_StreamMode();
        if (mode == WAVE_CAPTURE_PWM) {
            available = WaveCapture_StreamAvailable();
/* 摊薄 10 字节帧头开销；TX 环忙时允许短帧通过而不丢弃整批。 */
            if (available < 4U) return;
            type = 1U;
            max_count = budget / 5U;             /* 每条 PWM 记录 5 字节 */
            if (max_count > 32U) max_count = 32U;
            count = (available < max_count) ? (uint8_t)available : (uint8_t)max_count;
            if (count == 0U) return;
            for (uint8_t i = 0U; i < count; ++i) {
                WaveCapturePwmRecord_t record;
                if (!WaveCapture_StreamPopPwmRecord(&record)) return;
                frame[8U + payload_length++] = record.duty_u_x255;
                frame[8U + payload_length++] = record.duty_v_x255;
                frame[8U + payload_length++] = record.duty_w_x255;
                frame[8U + payload_length++] = (uint8_t)(record.period_us & 0xFFU);
                frame[8U + payload_length++] = (uint8_t)(record.period_us >> 8U);
            }
        } else if (mode == WAVE_CAPTURE_CURRENT) {
/* 二进制电流流：每条 8 字节（Iu/Iv/Iw 毫安加母线原始码），
   由 ADC JEOC 中断按同步采样率生产，经同一 DMA TX 环发送。 */
            available = WaveCapture_CurrentAvailable();
            if (available == 0U) return;
            type = WAVESTREAM_TYPE_CURRENT;
            max_count = budget / WAVESTREAM_CURRENT_REC_SIZE;
            if (max_count > 16U) max_count = 16U; /* 16 × 8 = 128 字节载荷 */
            count = (available < max_count) ? (uint8_t)available : (uint8_t)max_count;
            if (count == 0U) return;
            for (uint8_t i = 0U; i < count; ++i) {
                WaveCaptureCurrentRecord_t record;
                if (!WaveCapture_StreamPopCurrentRecord(&record)) return;
                frame[8U + payload_length++] = (uint8_t)record.iu_ma;
                frame[8U + payload_length++] = (uint8_t)((uint16_t)record.iu_ma >> 8U);
                frame[8U + payload_length++] = (uint8_t)record.iv_ma;
                frame[8U + payload_length++] = (uint8_t)((uint16_t)record.iv_ma >> 8U);
                frame[8U + payload_length++] = (uint8_t)record.iw_ma;
                frame[8U + payload_length++] = (uint8_t)((uint16_t)record.iw_ma >> 8U);
                frame[8U + payload_length++] = (uint8_t)record.vbus_dv;
                frame[8U + payload_length++] = (uint8_t)(record.vbus_dv >> 8U);
            }
        } else if (mode == WAVE_CAPTURE_SWITCHANGLE_PHASE) {
            available = WaveCapture_StreamAvailable();
            if (available == 0U) return;
            type = 2U;
/* WAVESTREAM_EVENT_BATCH 是帧上限；
   慢速事件源（如方波每电周期仅 6 个边沿）按实际字数发送。 */
            max_count = budget / 2U;             /* 每个 EVENT 字 2 字节 */
            if (max_count > WAVESTREAM_EVENT_BATCH) {
                max_count = WAVESTREAM_EVENT_BATCH;
            }
            if (max_count == 0U) return;
/* 确认帧可容纳后才读取采集环；环在该帧中途耗尽时提前停止而不返回，
   以免丢弃已弹出的字。 */
            count = (available < max_count) ? (uint8_t)available : (uint8_t)max_count;
            for (uint8_t i = 0U; i < count; ++i) {
                uint16_t word;
                if (!WaveCapture_StreamPopEventWord(&word)) {
                    count = i;
                    break;
                }
                frame[8U + payload_length++] = (uint8_t)(word & 0xFFU);
                frame[8U + payload_length++] = (uint8_t)(word >> 8U);
            }
            if (count == 0U) return;
        } else {
            return;
        }
    }

    frame[0] = 0xA5U;
    frame[1] = 0x5AU;
    frame[2] = type;
    frame[3] = (uint8_t)(sequence & 0xFFU);
    frame[4] = (uint8_t)(sequence >> 8U);
    frame[5] = count;
    dropped = (mode == WAVE_CAPTURE_CURRENT)
                  ? WaveCapture_CurrentDropped()
                  : WaveCapture_StreamDropped();
    frame[6] = (uint8_t)(dropped & 0xFFU);
    frame[7] = (uint8_t)(dropped >> 8U);
    {
        size_t crc_offset = 8U + payload_length;
        uint16_t crc = UART_WaveStreamCRC16(&frame[2], 6U + payload_length);
        frame[crc_offset] = (uint8_t)(crc & 0xFFU);
        frame[crc_offset + 1U] = (uint8_t)(crc >> 8U);
/* VESC 传输：A5 5A 记录原样封装在 COMM_CUSTOM_APP_DATA 帧内。 */
        if (VescComm_SendCustomData(frame, (uint16_t)(crc_offset + 2U))) {
            sequence++;
        }
    }
}

bool UART_WaveStream_StartCurrent(void)
{
    if (WaveCapture_StreamActive()) {
/* 仅另一路电流流可直接重启，PWM/相位流须先显式停止。 */
        return WaveCapture_StreamMode() == WAVE_CAPTURE_CURRENT;
    }
    return WaveCapture_StreamStart(WAVE_CAPTURE_CURRENT, 0U, 0U);
}

void UART_WaveStream_StopCurrent(void)
{
    if (WaveCapture_StreamActive() &&
        WaveCapture_StreamMode() == WAVE_CAPTURE_CURRENT) {
        WaveCapture_StreamStop();
    }
}

bool UART_WaveStream_IsCurrentActive(void)
{
    return WaveCapture_StreamActive() &&
           WaveCapture_StreamMode() == WAVE_CAPTURE_CURRENT;
}

void UART_WaveStream_UpdateMode(void)
{
    WaveCaptureMode_t mode = WAVE_CAPTURE_NONE;
    uint32_t phase_q32 = 0U;
    uint8_t state_mask = (uint8_t)((GPIOA->IDR >> 8U) & 0x07U);
    bool align_uv = true;
    bool timer_running = ((TIM1->CR1 & TIM_CR1_CEN) != 0U);

    if (!WaveCapture_StreamActive()) return;
/* 二进制电流流由上位机显式选择，不由运行中的调制引擎推导，
   激活时不接受引擎驱动的模式推断覆盖。 */
    if (WaveCapture_StreamMode() == WAVE_CAPTURE_CURRENT) return;
/* 开关角引擎由 TIM2 调度强制输出电平，引脚波形不依赖 TIM1 计数；
   停输出后 SPWM_Stop() 清 TIM1 CEN，SwitchAngle_StartAtPhase() 不重新置位，
   故该分支不以定时器运行为条件。 */
    if (DTC_IsRunning()) {
        /* DTC 使用原生 EVENT 字与 Q32 相角标记；PhaseService 由 TIM3_IRQHandler
         * 在每个 20 kHz 控制拍调用（波形采集只入队，发送留在前台）。
         * 开关状态取 DSC 决策的逻辑上桥状态，COM 锁存与死区会使 GPIOA->IDR
         * 读回滞后于控制拍，不得作为 DTC 的事件源。 */
        mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
        phase_q32 = DTC_GetPhaseQ32();
        state_mask = DTC_GetSwitchState();
        align_uv = false;
        WaveCapture_SetMarkerEnabled(true);
    } else if (SwitchAngle_IsRunning()) {
        mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
        phase_q32 = SwitchAngle_GetPhaseQ32();
        align_uv = false;
        WaveCapture_SetMarkerEnabled(true);
    } else if (timer_running && SPWM_IsRunning()) {
        WaveCapture_SetMarkerEnabled(true);
        const ModulationConfig_t *cfg = Modifiy_GetConfig();
        phase_q32 = SPWM_GetActiveDutyPhaseQ32();
        if (cfg != NULL && cfg->mode == MOD_SQUARE) {
            /* 方波：固件直接流送三相桥臂实际状态，与开关角/DTC 共用
               EVENT 采集链；120° 浮空拓扑的状态编码由 SPWM_CaptureEventState()
               给出，上位机统一从流解码 U-V 与磁链。相位与标记基准取 SPWM
               有效占空相位（与 CAPTURE,STREAM,START 的上报一致）。 */
            mode = WAVE_CAPTURE_SWITCHANGLE_PHASE;
            state_mask = SPWM_CaptureEventState();
            align_uv = false;
            WaveCapture_SetMarkerEnabled(true);
        } else {
            mode = WAVE_CAPTURE_PWM;
            align_uv = (cfg != NULL);
        }
    }
    WaveCapture_StreamSetMode(mode, phase_q32, state_mask, align_uv, DWT->CYCCNT);
}

