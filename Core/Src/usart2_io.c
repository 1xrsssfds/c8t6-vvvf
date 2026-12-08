/*
 * @file usart2_io.c
 * @brief USART2 low-level I/O for STM32F103C8T6, without HAL UART dependency.
 *
 * The module only transports bytes. It does NOT implement HELLO, PARAM, FREQ,
 * STATE or any other application protocol; the main-loop parser must do
 * that. Existing HAL GPIO/RCC/NVIC helpers and CMSIS USART registers are used.
 */
#include "main.h"
#include "usart2_io.h"

#ifndef USART2_IO_BAUDRATE
#define USART2_IO_BAUDRATE          115200U /* Default UART rate; host may request a supported higher rate. */
#endif
/*
 * RX ring is 512 bytes, not 256. A worst-case parameter row (full DTC
 * segment: ratio block + HFI + DTCFG) measures ~250 characters
 * plus CRLF, which leaves only a handful of spare slots in a 256-byte ring.
 * Whenever the foreground loop was held up - a reply waiting for TX room, a
 * switch-angle plan rebuild - the ring filled, the ISR silently dropped bytes
 * and the row arrived truncated. The parser then answered ERR and the whole
 * upload had to be restarted, which is exactly the "parameters sometimes do
 * not get through until you reconnect" symptom. The extra 256 B of SRAM buys
 * two full worst-case rows of headroom.
 */
#define USART2_RX_BUFFER_SIZE       512U
#define USART2_RX_BUFFER_MASK       (USART2_RX_BUFFER_SIZE - 1U)
/* Doubled from 256 to 512 bytes. A 64-event waveform frame is 138 bytes; with
   the 80-byte ACK/telemetry reserve plus the frame overhead, the old 256-byte
   ring could never hold "a frame in flight + the next full frame + reserve"
   at once, so the pump kept cutting frames down to 1-2 events and the 10-byte
   header ate 83% of the link, capping the EVENT drain at ~830 words/s and
   overflowing the capture ring at high fundamental frequencies (square 6-step
   = ~3000 edges/s). 512 bytes lets a full batch coexist with the reserve. */
#define USART2_TX_BUFFER_SIZE       512U
#define USART2_TX_BUFFER_MASK       (USART2_TX_BUFFER_SIZE - 1U)

/*
 * TX transport: DMA1 channel 7 (USART2_TX), interrupt only at end of block.
 *
 * Channel ownership: on STM32F1 the USART2_TX request is hard-wired to
 * DMA1 channel 7, so this cannot take a channel another peripheral needs.
 * This firmware claims no other DMA channel at all (the ADC runs on its
 * injected-group interrupt, TIM1/TIM2 are pure timer peripherals), therefore
 * channel 7 is free. Do NOT add a second user of DMA1_Channel7.
 *
 * The switch below only exists so the transport can be flipped back to the
 * plain TXE-interrupt path if a future board reserves channel 7.
 */
#define USART2_TX_USE_DMA           1

#if ((USART2_RX_BUFFER_SIZE & (USART2_RX_BUFFER_SIZE - 1U)) != 0U)
#error "USART2_RX_BUFFER_SIZE must be a power of two"
#endif
#if ((USART2_TX_BUFFER_SIZE & (USART2_TX_BUFFER_SIZE - 1U)) != 0U)
#error "USART2_TX_BUFFER_SIZE must be a power of two"
#endif

/*
 * Monotonic uint16_t sequence counters (not just masked indices) make the
 * effective capacity exactly 256 bytes. The masked counter is used only to
 * index the ring. Unsigned subtraction remains valid across uint16_t wrap.
 * Single-producer/single-consumer: RX producer=ISR, RX consumer=foreground;
 * TX producer=foreground, TX consumer=ISR. Aligned 16-bit accesses are atomic
 * on Cortex-M3. DMB publishes copied bytes before publishing the new TX head.
 */
static volatile uint8_t s_rx_buffer[USART2_RX_BUFFER_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;

static volatile uint8_t s_tx_buffer[USART2_TX_BUFFER_SIZE];
static volatile uint16_t s_tx_head = 0U;
static volatile uint16_t s_tx_tail = 0U;

static uint32_t s_current_baud = USART2_IO_BAUDRATE;
static uint32_t s_pending_baud = 0U;
static uint32_t s_trial_fallback_baud = 0U;
static uint32_t s_trial_deadline_ms = 0U;

/*
 * Standard UART rate ladder, limited to values the 36 MHz APB1 USART can
 * generate with a sane error margin AND every mainstream USB-UART bridge
 * accepts. 921600 is the ladder ceiling: classic CP2102 tops out there.
 * 1 Mbps / 2 Mbps divide exactly here but are not standard rates (CP2102
 * cannot do 1 Mbps; 2 Mbps leaves only a 5 us RXNE interrupt period).
 * Keep this list identical to BAUD_RATES in PC/protocol_utils.py.
 */
static const uint32_t s_supported_baud[] = {
    9600U, 19200U, 38400U, 57600U, 115200U, 230400U, 460800U, 921600U
};
#define USART2_SUPPORTED_BAUD_COUNT \
    (sizeof(s_supported_baud) / sizeof(s_supported_baud[0]))

/* Trial window after a runtime switch: revert if the host never says HELLO. */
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
    s_rx_tail = s_rx_head;
}

#if USART2_TX_USE_DMA
/* Bytes handed to the DMA channel for the block currently in flight. The
   channel is disabled before the tail is advanced, so this value always
   describes the block that just completed. */
static volatile uint16_t s_tx_dma_len = 0U;

static void USART2_TxDmaSetup(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* Disable before reprogramming: CCR bits other than EN are writable only
       while the channel is off. */
    DMA1_Channel7->CCR = 0U;
    DMA1->IFCR = DMA_IFCR_CGIF7;
    DMA1_Channel7->CPAR = (uint32_t)(uintptr_t)&USART2->DR;
    DMA1_Channel7->CMAR = (uint32_t)(uintptr_t)&s_tx_buffer[0];
    DMA1_Channel7->CNDTR = 0U;
    /* Memory -> peripheral, 8-bit, memory pointer increments, high priority.
       TCIE is mandatory: without it the transfer-complete handler never runs,
       the ring tail never advances, and TX dies silently after the first
       block (the host then sees a device that answers nothing at all). */
    DMA1_Channel7->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_PL | DMA_CCR_TCIE;
    s_tx_dma_len = 0U;

    /* Same preemption level as the USART itself: the transfer-complete handler
       only advances the tail and restarts the channel, so it must not be able
       to delay the PWM ISRs any more than the RX handler already may. */
    HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 1U, 1U);
    HAL_NVIC_ClearPendingIRQ(DMA1_Channel7_IRQn);
    HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);

    /* Route USART TX requests to the DMA channel instead of TXE. */
    SET_BIT(USART2->CR3, USART_CR3_DMAT);
}

/* Start the next block if the channel is idle. Called from the producer
   (foreground, interrupts masked) and from the transfer-complete handler, so
   it must be safe in both contexts: the channel is only reprogrammed while it
   is disabled, and a block that spans the ring wrap is split so MINC never
   leaves the buffer. */
static void USART2_TxKick(void)
{
    uint16_t tail;
    uint16_t head;
    uint16_t chunk;
    uint16_t room;

    if ((DMA1_Channel7->CCR & DMA_CCR_EN) != 0U) {
        return;                       /* a block is already in flight */
    }
    /* Hardware clears EN when the block finishes, some cycles before the
       transfer-complete interrupt is serviced. Starting a new block in that
       window would re-send the block whose tail has not been published yet
       (the handler would then advance the tail by the wrong length). Let the
       handler run first; it restarts the channel with the bytes queued here. */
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
        chunk = room;                 /* stop at the wrap, resume on TC */
    }
    s_tx_dma_len = chunk;
    DMA1_Channel7->CMAR = (uint32_t)(uintptr_t)&s_tx_buffer[tail & USART2_TX_BUFFER_MASK];
    DMA1_Channel7->CNDTR = chunk;
    /* Clear any stale flags before enabling, so the handler cannot see a
       completion that belongs to a previous block. */
    DMA1->IFCR = DMA_IFCR_CGIF7;
    DMA1_Channel7->CCR |= DMA_CCR_EN;
}

void USART2_TX_DMA_IRQHandler(void)
{
    if ((DMA1->ISR & DMA_ISR_TCIF7) == 0U) {
        /* Not ours (or a spurious shared vector): drop the flags and leave the
           channel alone. */
        DMA1->IFCR = DMA_IFCR_CGIF7;
        return;
    }
    DMA1->IFCR = DMA_IFCR_CGIF7;
    DMA1_Channel7->CCR &= ~DMA_CCR_EN;
    /* Publish the consumed block. The foreground producer only reads this
       value, and the ISR cannot be preempted by it, so no critical section is
       needed here. */
    s_tx_tail = (uint16_t)(s_tx_tail + s_tx_dma_len);
    s_tx_dma_len = 0U;
    USART2_TxKick();
}
#endif /* USART2_TX_USE_DMA */

static void USART2_PortInitFixedBaud(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* Do not let an IRQ observe partially reconfigured peripheral state. */
    HAL_NVIC_DisableIRQ(USART2_IRQn);
#if USART2_TX_USE_DMA
    /* Clock first: DMA1 registers must not be touched while it is gated.
       Only channel 7 is touched, and only after this module claimed it. */
    __HAL_RCC_DMA1_CLK_ENABLE();
    HAL_NVIC_DisableIRQ(DMA1_Channel7_IRQn);
    DMA1_Channel7->CCR &= ~DMA_CCR_EN;
    DMA1->IFCR = DMA_IFCR_CGIF7;
#endif
    CLEAR_BIT(USART2->CR1, USART_CR1_UE);

    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_USART2_FORCE_RESET();
    __DSB();
    __HAL_RCC_USART2_RELEASE_RESET();
    __DSB();

    /* Default mapping: PA2=USART2_TX, PA3=USART2_RX. */
    CLEAR_BIT(AFIO->MAPR, AFIO_MAPR_USART2_REMAP);

    gpio.Pin = GPIO_PIN_2;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* Keep an otherwise disconnected RX input at idle-high. */
    gpio.Pin = GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    USART2->CR1 = 0U;
    USART2->CR2 = 0U;
    USART2->CR3 = 0U;

    USART2_SetBaudrateRaw(USART2_IO_BAUDRATE);

    /* On STM32F1, SR read followed by DR read clears stale RX/error flags. */
    (void)USART2->SR;
    (void)USART2->DR;

    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_tx_head = 0U;
    s_tx_tail = 0U;

    /* Higher than background work, but below TIM1/TIM2 priority 0 so PWM timing wins. */
    HAL_NVIC_SetPriority(USART2_IRQn, 1U, 0U);
    HAL_NVIC_ClearPendingIRQ(USART2_IRQn);

    /* Configure 8-N-1, transmitter, receiver and RX-not-empty interrupt. */
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
#if USART2_TX_USE_DMA
    USART2_TxDmaSetup();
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
    /* Wait until every queued byte left the ring and the shift register. */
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

    for (i = 0U; i < length; ++i) {
        s_tx_buffer[(uint16_t)(head + i) & USART2_TX_BUFFER_MASK] = data[i];
    }
    new_head = (uint16_t)(head + length);

    /* Publish only after the entire block has been copied. */
    primask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    s_tx_head = new_head;
#if USART2_TX_USE_DMA
    /* Start (or extend) the DMA block. Called with interrupts masked so the
       completion handler cannot advance the tail between the head publish and
       the kick, which would make the channel skip the bytes just queued. */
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
}

uint16_t USART2_GetRxQueuedBytes(void)
{
    const uint16_t head = s_rx_head;
    const uint16_t tail = s_rx_tail;
    const uint16_t queued = (uint16_t)(head - tail);
    return (queued <= USART2_RX_BUFFER_SIZE) ? queued : USART2_RX_BUFFER_SIZE;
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
    /* TX is owned by DMA1 channel 7; this vector only serves RX. */
    const bool tx_pending = false;
#else
    const bool tx_pending = (((cr1 & USART_CR1_TXEIE) != 0U) &&
                             ((sr & USART_SR_TXE) != 0U));
#endif

    if (!rx_pending && !tx_pending) {
        return;
    }

    if (rx_pending) {
        /* Reading DR after the SR snapshot clears F1 RXNE/ORE/FE/NE/PE flags. */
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
