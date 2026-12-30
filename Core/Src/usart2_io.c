/* STM32F103C8T6 USART2 底层收发，不依赖 HAL UART。
 * 仅负责字节传输，HELLO/PARAM/FREQ/STATE 等应用协议由主循环解析；
 * GPIO/RCC/NVIC 复用 HAL 辅助函数，USART 寄存器直接通过 CMSIS 访问。 */
#include "main.h"
#include "usart2_io.h"

#ifndef USART2_IO_BAUDRATE
#define USART2_IO_BAUDRATE          115200U /* 默认串口波特率，上位机可请求受支持的高波特率。 */
#endif
/* 接收环 512 字节。单行最长协议（完整 DTC 段：比例块 + HFI + DTCFG）
 * 约 250 字符；前台等待发送空间或重建开关角计划时若接收环填满，
 * 中断静默丢字节导致整行截断、应答 ERR 并需重传参数。 */
#define USART2_RX_BUFFER_SIZE       512U
#define USART2_RX_BUFFER_MASK       (USART2_RX_BUFFER_SIZE - 1U)
/* 发送环 512 字节。64 事件波形帧约 138 字节，加应答/遥测预留后，
   256 字节无法同时容纳在途帧、下一整帧与预留空间，导致帧被拆成 1~2 个事件、
   帧头占比过高，EVENT 排空速率不足而溢出捕获环。 */
#define USART2_TX_BUFFER_SIZE       512U
#define USART2_TX_BUFFER_MASK       (USART2_TX_BUFFER_SIZE - 1U)

/* 发送使用 DMA1 通道 7（USART2_TX），仅在块传输完成时中断。
 * STM32F1 的 USART2_TX 请求硬连线到 DMA1 通道 7，本固件独占该通道；
 * ADC 走注入组中断，TIM1/TIM2 为纯定时器外设，不占用其他 DMA 通道。
 * 保留开关以便将该通道让给其他外设时切回 TXE 中断发送。 */
#define USART2_TX_USE_DMA           1

/* 接收使用 DMA1 通道 6（USART2_RX）循环缓冲，置 0 切回 RXNE 中断接收。 */
#define USART2_RX_USE_DMA           1

#if ((USART2_RX_BUFFER_SIZE & (USART2_RX_BUFFER_SIZE - 1U)) != 0U)
#error "USART2_RX_BUFFER_SIZE must be a power of two"
#endif
#if ((USART2_TX_BUFFER_SIZE & (USART2_TX_BUFFER_SIZE - 1U)) != 0U)
#error "USART2_TX_BUFFER_SIZE must be a power of two"
#endif

/* 单调 16 位序号使有效容量恰为 512 字节，掩码后的值仅用于索引环形缓冲；
 * 无符号减法在 uint16 回绕时仍成立。单生产者单消费者：
 * RX 由中断或 DMA 生产、前台消费，TX 由前台生产、中断消费。
 * Cortex-M3 对齐 16 位访问具备原子性，DMB 保证先写入数据再发布新头指针。 */
static volatile uint8_t s_rx_buffer[USART2_RX_BUFFER_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;
#if USART2_RX_USE_DMA
/* DMA 循环接收的单调读写索引；写索引由 CNDTR 增量在前台推导，
   无需中断维护。s_rx_head/s_rx_tail 仅在回退的中断路径使用。 */
static volatile uint16_t s_rx_dma_read = 0U;
static uint16_t s_rx_dma_write = 0U;
static uint16_t s_rx_dma_last_pos = 0U;
static void USART2_RxDmaSync(void);

/* "BOOT,UPDATE" 中断级识别：移位窗口与扫描索引仅在 DMA 中断内使用，
   与前台消费索引独立，主循环停摆时仍可识别进入 bootloader 的命令。 */
#define USART2_BOOT_ENTRY_LEN 11U
static const char s_boot_entry_pattern[USART2_BOOT_ENTRY_LEN] = "BOOT,UPDATE";
static uint16_t s_boot_scan_pos = 0U;
static uint8_t s_boot_window[USART2_BOOT_ENTRY_LEN];
static uint8_t s_boot_window_len = 0U;
#endif

static volatile uint8_t s_tx_buffer[USART2_TX_BUFFER_SIZE];
static volatile uint16_t s_tx_head = 0U;
static volatile uint16_t s_tx_tail = 0U;

static uint32_t s_current_baud = USART2_IO_BAUDRATE;
static uint32_t s_pending_baud = 0U;
static uint32_t s_trial_fallback_baud = 0U;
static uint32_t s_trial_deadline_ms = 0U;

/* 标准波特率列表，兼顾 36 MHz APB1 USART 的分频误差与主流 USB 转串口芯片支持，
 * 上限为 921600（CP2102 的上限）。列表需与 PC/protocol_utils.py 的 BAUD_RATES 一致。 */
static const uint32_t s_supported_baud[] = {
    9600U, 19200U, 38400U, 57600U, 115200U, 230400U, 460800U, 921600U
};
#define USART2_SUPPORTED_BAUD_COUNT \
    (sizeof(s_supported_baud) / sizeof(s_supported_baud[0]))

/* 运行时切换后的试运行窗口，超时未收到 HELLO 则回退。 */
#define USART2_BAUD_TRIAL_MS 3000U

static void USART2_SetBaudrateRaw(uint32_t baud)
{
    uint32_t pclk1_hz = HAL_RCC_GetPCLK1Freq();
    uint32_t divisor;

    if ((pclk1_hz == 0U) || (baud == 0U)) {
        return;
    }
    divisor = (pclk1_hz + (baud / 2U)) / baud;
    if ((divisor == 0U) || (divisor > 0xFFFFU)) {
        return;
    }
    USART2->BRR = (uint16_t)divisor;
    s_current_baud = baud;
}

static void USART2_DiscardRx(void)
{
#if USART2_RX_USE_DMA
    /* 读索引推进到写索引即丢弃全部已缓冲字节（波特率切换后旧字节无效）。 */
    USART2_RxDmaSync();
    s_rx_dma_read = s_rx_dma_write;
#else
    s_rx_tail = s_rx_head;
#endif
}

#if USART2_TX_USE_DMA
/* 当前在途 DMA 块字节数，先关闭通道再推进尾指针，故始终对应刚完成的块。 */
static volatile uint16_t s_tx_dma_len = 0U;

static void USART2_TxDmaSetup(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* 重配置前先关闭通道，EN 以外的 CCR 位仅在通道关闭时可写。 */
    DMA1_Channel7->CCR = 0U;
    DMA1->IFCR = DMA_IFCR_CGIF7;
    DMA1_Channel7->CPAR = (uint32_t)(uintptr_t)&USART2->DR;
    DMA1_Channel7->CMAR = (uint32_t)(uintptr_t)&s_tx_buffer[0];
    DMA1_Channel7->CNDTR = 0U;
    /* 存储器到外设、8 位、存储器指针递增、高优先级。
 * 必须使能 TCIE，否则传输完成中断不触发、尾指针不推进，首块之后发送静默停止。 */
    DMA1_Channel7->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_PL | DMA_CCR_TCIE;
    s_tx_dma_len = 0U;

    /* 波形数据最低优先级 3：低于串口命令与编码器(2)、控制环(1)、PWM(0)；
     * 拥塞时数据可丢，TX 完成中断只推进 tail 并重启通道，延迟不影响命令。 */
    HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 3U, 0U);
    HAL_NVIC_ClearPendingIRQ(DMA1_Channel7_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);

    /* 将 USART 发送请求路由到 DMA 通道。 */
    SET_BIT(USART2->CR3, USART_CR3_DMAT);
}

/* 通道空闲时启动下一块，可由前台关中断上下文或传输完成中断调用；
 * 仅在通道关闭时重配置，跨环回绕的块拆分传输以免 MINC 越界。 */
static void USART2_TxKick(void)
{
    uint16_t tail;
    uint16_t head;
    uint16_t chunk;
    uint16_t room;

    if ((DMA1_Channel7->CCR & DMA_CCR_EN) != 0U) {
        return;                       /* 已有块在传输中 */
    }
    /* 硬件在块结束时先清除 EN，早于传输完成中断服务。
 * 在此窗口启动新块会重发尾指针尚未发布的块，并导致中断按错误长度推进尾指针；
 * 等待完成中断先用已排队字节重启通道。 */
    if ((DMA1->ISR & DMA_ISR_TCIF7) != 0U) {
        return;
    }
    tail = s_tx_tail;
    head = s_tx_head;
    if (tail == head) {
        return;
    }
    chunk = (uint16_t)(head - tail);
    room = (uint16_t)(USART2_TX_BUFFER_SIZE - (tail & USART2_TX_BUFFER_MASK));
    if (chunk > room) {
        chunk = room;                 /* 到环形缓冲末端停止，传输完成后续传 */
    }
    s_tx_dma_len = chunk;
    DMA1_Channel7->CMAR = (uint32_t)(uintptr_t)&s_tx_buffer[tail & USART2_TX_BUFFER_MASK];
    DMA1_Channel7->CNDTR = chunk;
    /* 使能前清除残留标志，避免中断误判上一块的完成事件。 */
    DMA1->IFCR = DMA_IFCR_CGIF7;
    DMA1_Channel7->CCR |= DMA_CCR_EN;
}

void USART2_TX_DMA_IRQHandler(void)
{
    if ((DMA1->ISR & DMA_ISR_TCIF7) == 0U) {
        /* 非本通道事件或共享向量误触发，清标志且不改动通道。 */
        DMA1->IFCR = DMA_IFCR_CGIF7;
        return;
    }
    DMA1->IFCR = DMA_IFCR_CGIF7;
    DMA1_Channel7->CCR &= ~DMA_CCR_EN;
    /* 发布已消费块长度，前台只读取该值且不能抢占中断，无需临界区。 */
    s_tx_tail = (uint16_t)(s_tx_tail + s_tx_dma_len);
    s_tx_dma_len = 0U;
    USART2_TxKick();
}
#endif /* DMA 发送开关 */

#if USART2_RX_USE_DMA
/* DMA1 通道 6 循环接收：USART2->DR 到 s_rx_buffer，内存地址递增、循环回卷。
   对 RXNE 的响应由 DMA 硬件完成，不占用中断。
   半传/全传中断用于在中断内扫描 "BOOT,UPDATE" 字符序列。 */
static void USART2_RxDmaSetup(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    DMA1_Channel6->CCR = 0U;
    DMA1->IFCR = DMA_IFCR_CGIF6;
    DMA1_Channel6->CPAR = (uint32_t)(uintptr_t)&USART2->DR;
    DMA1_Channel6->CMAR = (uint32_t)(uintptr_t)&s_rx_buffer[0];
    DMA1_Channel6->CNDTR = USART2_RX_BUFFER_SIZE;
    DMA1_Channel6->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PL_0 |
                         DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_EN;
    s_rx_dma_read = 0U;
    s_rx_dma_write = 0U;
    s_rx_dma_last_pos = 0U;
    s_boot_scan_pos = 0U;
    s_boot_window_len = 0U;
    /* 进入 bootloader 识别中断与串口命令同级（2）：低于 PWM(0)/控制环(1)，
     * 高于波形数据(3)；中断体仅扫描字节与写备份寄存器。 */
    HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 2U, 0U);
    HAL_NVIC_ClearPendingIRQ(DMA1_Channel6_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);
    SET_BIT(USART2->CR3, USART_CR3_DMAR);
}

/* CNDTR 递减计数并在回卷时重装缓冲全长；
   模长度正增量即两次同步之间新写入的字节数。 */
static void USART2_RxDmaSync(void)
{
    uint16_t cndtr = DMA1_Channel6->CNDTR;
    uint16_t pos;
    uint16_t step;

    if (cndtr > USART2_RX_BUFFER_SIZE) {
        return;
    }
    pos = (uint16_t)((USART2_RX_BUFFER_SIZE - cndtr) & USART2_RX_BUFFER_MASK);
    step = (uint16_t)((pos - s_rx_dma_last_pos) & USART2_RX_BUFFER_MASK);
    s_rx_dma_last_pos = pos;
    s_rx_dma_write = (uint16_t)(s_rx_dma_write + step);
}

/* DMA1 通道 6 半传/全传中断：逐字节扫描接收环新到数据，
   匹配 "BOOT,UPDATE" 后写备份寄存器升级请求并系统复位，
   bootloader 读取 DR1/DR5 后停留提供串口重写。
   扫描路径不依赖主循环，App 死循环时命令仍可生效。
   向量表弱符号入口定义在本文件，避免改动 CubeMX 生成的 stm32f1xx_it.c。 */
void DMA1_Channel6_IRQHandler(void)
{
    USART2_RX_DMA_IRQHandler();
}

/* DMA1 通道 6 半传/全传中断：逐字节扫描接收环新到数据，
   匹配 "BOOT,UPDATE" 后写备份寄存器升级请求并系统复位，
   bootloader 读取 DR1/DR5 后停留提供串口重写。
   扫描路径不依赖主循环，App 死循环时命令仍可生效。 */
void USART2_RX_DMA_IRQHandler(void)
{
    uint32_t isr = DMA1->ISR;
    uint16_t cndtr;
    uint16_t pos;
    uint16_t step;
    uint16_t i;

    if ((isr & (DMA_ISR_HTIF6 | DMA_ISR_TCIF6)) == 0U) {
        DMA1->IFCR = DMA_IFCR_CGIF6;
        return;
    }
    DMA1->IFCR = DMA_IFCR_CGIF6;

    cndtr = DMA1_Channel6->CNDTR;
    if (cndtr > USART2_RX_BUFFER_SIZE) {
        return;
    }
    pos = (uint16_t)((USART2_RX_BUFFER_SIZE - cndtr) & USART2_RX_BUFFER_MASK);
    step = (uint16_t)((pos - s_boot_scan_pos) & USART2_RX_BUFFER_MASK);
    for (i = 0U; i < step; ++i) {
        uint8_t byte = s_rx_buffer[s_boot_scan_pos];
        s_boot_scan_pos = (uint16_t)((s_boot_scan_pos + 1U) & USART2_RX_BUFFER_MASK);
        if (s_boot_window_len < USART2_BOOT_ENTRY_LEN) {
            s_boot_window[s_boot_window_len] = byte;
            ++s_boot_window_len;
        } else {
            uint8_t k;
            for (k = 0U; k < (uint8_t)(USART2_BOOT_ENTRY_LEN - 1U); ++k) {
                s_boot_window[k] = s_boot_window[k + 1U];
            }
            s_boot_window[USART2_BOOT_ENTRY_LEN - 1U] = byte;
        }
        if (s_boot_window_len == USART2_BOOT_ENTRY_LEN) {
            uint8_t k;
            for (k = 0U; k < USART2_BOOT_ENTRY_LEN; ++k) {
                if (s_boot_window[k] != (uint8_t)s_boot_entry_pattern[k]) {
                    break;
                }
            }
            if (k == USART2_BOOT_ENTRY_LEN) {
                RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
                PWR->CR |= PWR_CR_DBP;
                BKP->DR1 = 0x55AAUL;
                BKP->DR5 = 0x0001UL;
                BKP->DR2 = s_current_baud / 100UL;
                __DSB();
                NVIC_SystemReset();
            }
        }
    }
}
#endif /* RX DMA 开关 */

static void USART2_PortInitFixedBaud(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* 关中断避免外设重配置中间状态被中断观察到。 */
    HAL_NVIC_DisableIRQ(USART2_IRQn);
#if USART2_TX_USE_DMA
    /* 先开时钟：DMA1 门控期间不可访问寄存器；仅操作本模块占用的通道 7。 */
    __HAL_RCC_DMA1_CLK_ENABLE();
    HAL_NVIC_DisableIRQ(DMA1_Channel7_IRQn);
    DMA1_Channel7->CCR &= ~DMA_CCR_EN;
    DMA1->IFCR = DMA_IFCR_CGIF7;
#endif
#if USART2_RX_USE_DMA
    HAL_NVIC_DisableIRQ(DMA1_Channel6_IRQn);
#endif
    CLEAR_BIT(USART2->CR1, USART_CR1_UE);

    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_USART2_FORCE_RESET();
    __DSB();
    __HAL_RCC_USART2_RELEASE_RESET();
    __DSB();

    /* 默认引脚映射：PA2=USART2_TX，PA3=USART2_RX。 */
    CLEAR_BIT(AFIO->MAPR, AFIO_MAPR_USART2_REMAP);

    gpio.Pin = GPIO_PIN_2;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 未接 RX 时保持空闲高电平。 */
    gpio.Pin = GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    USART2->CR1 = 0U;
    USART2->CR2 = 0U;
    USART2->CR3 = 0U;

    USART2_SetBaudrateRaw(USART2_IO_BAUDRATE);

    /* STM32F1 先读 SR 再读 DR 可清除残留接收与错误标志。 */
    (void)USART2->SR;
    (void)USART2->DR;

    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_tx_head = 0U;
    s_tx_tail = 0U;

    /* 串口命令抢占 2：与编码器同级，低于 PWM(0)/控制环(1)，高于波形数据(3)；
     * 命令字节不被波形流丢弃，波形流拥塞时让位命令。 */
    HAL_NVIC_SetPriority(USART2_IRQn, 2U, 0U);
    HAL_NVIC_ClearPendingIRQ(USART2_IRQn);

    /* 配置 8-N-1、使能收发。RX 走 DMA 时不使能 RXNE 中断，
       字节搬交由 DMA1 通道 6 完成，避免中断与 DMA 争读 DR。 */
#if USART2_RX_USE_DMA
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
#else
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
#endif
#if USART2_TX_USE_DMA
    USART2_TxDmaSetup();
#endif
#if USART2_RX_USE_DMA
    USART2_RxDmaSetup();
#endif
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

void USART2_PortInit(void)
{
    USART2_PortInitFixedBaud();
}

uint32_t USART2_GetBaudrate(void)
{
    return s_current_baud;
}

bool USART2_IsBaudrateSupported(uint32_t baud)
{
    unsigned int i;

    for (i = 0U; i < USART2_SUPPORTED_BAUD_COUNT; ++i) {
        if (s_supported_baud[i] == baud) {
            return true;
        }
    }
    return false;
}

void USART2_RequestBaudrate(uint32_t baud)
{
    s_pending_baud = baud;
}

void USART2_ProcessPendingBaudrate(void)
{
    uint32_t target;

    if (s_pending_baud == 0U) {
        return;
    }
    /* 等待队列与移位寄存器中的字节全部发出。 */
    if (USART2_GetTxQueuedBytes() != 0U) {
        return;
    }
    if ((USART2->SR & USART_SR_TC) == 0U) {
        return;
    }

    target = s_pending_baud;
    s_pending_baud = 0U;

    s_trial_fallback_baud = s_current_baud;
    s_trial_deadline_ms = HAL_GetTick() + USART2_BAUD_TRIAL_MS;

    USART2_SetBaudrateRaw(target);
    USART2_DiscardRx();
}

void USART2_ConfirmBaudrate(void)
{
    s_trial_fallback_baud = 0U;
}

void USART2_PollBaudrateTrial(uint32_t now_ms)
{
    uint32_t fallback;

    if (s_trial_fallback_baud == 0U) {
        return;
    }
    if ((int32_t)(now_ms - s_trial_deadline_ms) < 0) {
        return;
    }

    fallback = s_trial_fallback_baud;
    s_trial_fallback_baud = 0U;
    USART2_SetBaudrateRaw(fallback);
    USART2_DiscardRx();
}

bool USART2_QueueWrite(const uint8_t *data, uint16_t length)
{
    uint16_t head;
    uint16_t tail;
    uint16_t used;
    uint16_t i;
    uint16_t new_head;
    uint32_t primask;

    if ((data == NULL) && (length != 0U)) {
        return false;
    }
    if (length == 0U) {
        return true;
    }
    if (length > USART2_TX_BUFFER_SIZE) {
        return false;
    }

    head = s_tx_head;
    tail = s_tx_tail;
    used = (uint16_t)(head - tail);
    if ((used > USART2_TX_BUFFER_SIZE) ||
        (length > (uint16_t)(USART2_TX_BUFFER_SIZE - used))) {
        return false;
    }

    /* 头指针尚未发布，中断/DMA 看不到这段待写区域，因此数据拷贝不需要
     * 关中断。只有“发布头指针 + 启动 DMA”必须原子，避免中途被完成中断
     * 推进尾指针而跳字节。整块关中断拷贝 200+ 字节在 921600 波特下会
     * 阻塞 RX 中断数十微秒，触发 ORE 静默丢字节，握手与参数应答随之失步。 */
    for (i = 0U; i < length; ++i) {
        s_tx_buffer[(uint16_t)(head + i) & USART2_TX_BUFFER_MASK] = data[i];
    }
    new_head = (uint16_t)(head + length);

    /* 整块复制完成后再发布头指针；仅此临界区需屏蔽 DMA 完成中断。 */
    primask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    s_tx_head = new_head;
#if USART2_TX_USE_DMA
    /* 启动或续接 DMA 块，关中断调用，防止头指针发布与启动之间完成中断推进尾指针
   而跳过刚入队的字节。 */
    USART2_TxKick();
#else
    if (s_tx_tail != s_tx_head) {
        SET_BIT(USART2->CR1, USART_CR1_TXEIE);
    }
#endif
    __set_PRIMASK(primask);
    return true;
}

bool USART2_TryRead(uint8_t *data)
{
#if USART2_RX_USE_DMA
    uint16_t wr;
    uint16_t rd;

    if (data == NULL) {
        return false;
    }
    USART2_RxDmaSync();
    wr = s_rx_dma_write;
    rd = s_rx_dma_read;
    if (rd == wr) {
        return false;
    }
    *data = s_rx_buffer[rd & USART2_RX_BUFFER_MASK];
    __DMB();
    s_rx_dma_read = (uint16_t)(rd + 1U);
    return true;
#else
    uint16_t tail;
    uint16_t head;

    if (data == NULL) {
        return false;
    }

    tail = s_rx_tail;
    head = s_rx_head;
    if (tail == head) {
        return false;
    }

    *data = s_rx_buffer[tail & USART2_RX_BUFFER_MASK];
    __DMB();
    s_rx_tail = (uint16_t)(tail + 1U);
    return true;
#endif
}

uint16_t USART2_GetRxQueuedBytes(void)
{
#if USART2_RX_USE_DMA
    uint16_t wr;
    uint16_t rd;
    uint16_t queued;

    USART2_RxDmaSync();
    wr = s_rx_dma_write;
    rd = s_rx_dma_read;
    queued = (uint16_t)(wr - rd);
    return (queued <= USART2_RX_BUFFER_SIZE) ? queued : USART2_RX_BUFFER_SIZE;
#else
    const uint16_t head = s_rx_head;
    const uint16_t tail = s_rx_tail;
    const uint16_t queued = (uint16_t)(head - tail);
    return (queued <= USART2_RX_BUFFER_SIZE) ? queued : USART2_RX_BUFFER_SIZE;
#endif
}

uint16_t USART2_GetTxQueuedBytes(void)
{
    const uint16_t head = s_tx_head;
    const uint16_t tail = s_tx_tail;
    const uint16_t queued = (uint16_t)(head - tail);
    return (queued <= USART2_TX_BUFFER_SIZE) ? queued : USART2_TX_BUFFER_SIZE;
}

uint16_t USART2_GetTxFreeBytes(void)
{
    return (uint16_t)(USART2_TX_BUFFER_SIZE - USART2_GetTxQueuedBytes());
}

void USART2_IO_IRQHandler(void)
{
    const uint32_t sr = USART2->SR;
    const uint32_t cr1 = USART2->CR1;
    const uint32_t error_mask = USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;
    const bool rx_irq_enabled = ((cr1 & USART_CR1_RXNEIE) != 0U);
    const bool rx_pending = rx_irq_enabled && ((sr & (USART_SR_RXNE | error_mask)) != 0U);
#if USART2_TX_USE_DMA
    /* 发送由 DMA1 通道 7 负责，本向量仅处理接收。 */
    const bool tx_pending = false;
#else
    const bool tx_pending = (((cr1 & USART_CR1_TXEIE) != 0U) &&
                             ((sr & USART_SR_TXE) != 0U));
#endif

    if (!rx_pending && !tx_pending) {
        return;
    }

    if (rx_pending) {
        /* 读取 SR 快照后再读 DR 清除 F1 的 RXNE/ORE/FE/NE/PE 标志。 */
        const uint8_t byte = (uint8_t)(USART2->DR & 0x00FFU);
        if ((sr & USART_SR_RXNE) != 0U) {
            const uint16_t head = s_rx_head;
            const uint16_t tail = s_rx_tail;
            const uint16_t used = (uint16_t)(head - tail);

            if (used < USART2_RX_BUFFER_SIZE) {
                s_rx_buffer[head & USART2_RX_BUFFER_MASK] = byte;
                __DMB();
                s_rx_head = (uint16_t)(head + 1U);
            }
        }
    }

    if (tx_pending) {
        const uint16_t tail = s_tx_tail;
        const uint16_t head = s_tx_head;
        if (tail != head) {
            USART2->DR = s_tx_buffer[tail & USART2_TX_BUFFER_MASK];
            __DMB();
            s_tx_tail = (uint16_t)(tail + 1U);
        } else {
            CLEAR_BIT(USART2->CR1, USART_CR1_TXEIE);
        }
    }
}
