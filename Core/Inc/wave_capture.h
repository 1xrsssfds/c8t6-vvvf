#ifndef WAVE_CAPTURE_H
#define WAVE_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>

#include "swa_catalog.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 捕获缓冲区取能与策略表共同装入 20 KiB SRAM 的最大 2 的幂深度。
   PWM 记录 5 字节（U/V/W 占空比 + 周期），事件路径复用同一共享区。
   流协议上报自身容量与丢帧计数供上位机适配。 */
/* 115200 波特率链路吞吐约 11 KB/s，前台处理命令或参数事务时，捕获环缓冲 PWM/相位中断产生的突发数据。 */
#define WAVE_CAPTURE_STORAGE_BYTES 1536U
#define WAVE_CAPTURE_PWM_CAPACITY 256U
/* 电流流与 PWM/EVENT 模式互斥，复用同一块共享 SRAM：
   128 条 × 8 字节 = 1024 字节，不额外占用内存。 */
#define WAVE_CAPTURE_CURRENT_CAPACITY 128U

/* 上电供给阶段复用波形捕获存储区作为临时目录/表头工作区：
   捕获流在初始化完成前尚未启动，供给结束后该区域可被捕获数据覆盖。 */
typedef struct {
    SwaCatEntry_t entries[SWA_CAT_MAX];
    SwaCatHeader_t old_hdr;
    SwaTableHeader_t hdr;
    uint32_t addrs[SWA_CAT_MAX];
} WaveCaptureScratch_t;
WaveCaptureScratch_t *WaveCapture_ProvisionScratch(void);

typedef enum {
    WAVE_CAPTURE_NONE = 0,
    WAVE_CAPTURE_SWITCHANGLE_PHASE = 1,
    WAVE_CAPTURE_PWM = 2,
    WAVE_CAPTURE_CURRENT = 3,
} WaveCaptureMode_t;

/* 二进制电流流（类型 4）的高速率相电流记录，共 8 字节：
 * iu_ma/iv_ma/iw_ma：mA，由 ADC_CurrentMilliamp() 计算
 * vbus_dv：0.1 V，由 ADC_BusMillivolt() / 10 计算
 * 字段均为 MCU 侧换算好的工程值。 */
typedef struct __attribute__((packed)) {
    int16_t iu_ma;
    int16_t iv_ma;
    int16_t iw_ma;
    uint16_t vbus_dv;
} WaveCaptureCurrentRecord_t;

/* 3 字节占空比加 1 字周期紧凑为 5 字节，无对齐填充；
   三相占空比直接读自 TIM1 CCR1/CCR2/CCR3，仅作原始采集。 */
typedef struct __attribute__((packed)) {
    uint8_t duty_u_x255;
    uint8_t duty_v_x255;
    uint8_t duty_w_x255;
    uint16_t period_us;
} WaveCapturePwmRecord_t;

/* 连续波形流，复用同一块 SRAM 区域。 */
bool WaveCapture_StreamStart(WaveCaptureMode_t mode, uint32_t phase_q32,
                             uint8_t state_mask);
void WaveCapture_StreamStop(void);
void WaveCapture_StreamSetPhaseReverse(bool reverse);
bool WaveCapture_StreamActive(void);
WaveCaptureMode_t WaveCapture_StreamMode(void);
void WaveCapture_StreamSetMode(WaveCaptureMode_t mode, uint32_t phase_q32,
                               uint8_t state_mask, bool align_to_uv_duty_zero,
                               uint32_t cycles_now);
bool WaveCapture_StreamConsumeReset(WaveCaptureMode_t *mode);
uint16_t WaveCapture_StreamAvailable(void);
uint16_t WaveCapture_StreamDropped(void);
bool WaveCapture_StreamPopPwmRecord(WaveCapturePwmRecord_t *record);
bool WaveCapture_StreamPopEventWord(uint16_t *word);
/* 从 ADC 中断推入一个电流样本，队列满时返回 false 并递增丢帧计数。 */
bool WaveCapture_StreamPushCurrent(int16_t iu_ma, int16_t iv_ma,
                                   int16_t iw_ma, uint16_t vbus_dv);
bool WaveCapture_StreamPopCurrentRecord(WaveCaptureCurrentRecord_t *record);
uint16_t WaveCapture_CurrentAvailable(void);
uint16_t WaveCapture_CurrentDropped(void);
void WaveCapture_PwmService(uint32_t phase_q32, uint32_t cycles_now);
void WaveCapture_PhaseService(uint32_t phase_q32, uint8_t state_mask,
                              uint32_t cycles_now);
/* 使能或关闭 EVENT 流中的 MCU 电角度标记，DTC 与其他事件驱动模式共用。 */
void WaveCapture_SetMarkerEnabled(bool enabled);
uint32_t WaveCapture_TickCycles(void);
/* 由 TIM1 比较值确定三相门极电平。查表方波模式下若按 UPDATE 采样
   GPIO 输入寄存器，会把中心对齐载波误当作门极跳变，产生大量伪边沿并塞满 EVENT 环。 */
uint8_t WaveCapture_TimerGateState(void);

#ifdef __cplusplus
}
#endif
#endif
