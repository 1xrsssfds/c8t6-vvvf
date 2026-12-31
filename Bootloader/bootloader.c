/* STM32F1 串口 IAP bootloader：Flash 容量与擦除粒度由 boot_hw.h 提供。
 *
 * 分区（低→高，边界自适应，见 boot_meta.h）：
 *   bootloader 区 | 固件 | 调制策略 | 开关角表 | 系统页（cfg/cat/meta/session）
 * 固件头固定 0x08002000；固件末端由 meta 记录推导，策略与表区随之伸缩。
 *
 * 不变量：表在 [program_end, table_limit) 内分配；cfg 页只读；
 * 目录项须指向表头与 CRC 有效且互不重叠的表。
 * 协议：VESC 短帧 0x02 len payload crc16 0x03，payload[0]=0x51。
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "boot_hw.h"
#include "bootloader.h"
#include "boot_meta.h"
#include "flash_program.h"
#include "swa_catalog.h"

/* 以 -nostartfiles 链接时没有 crti.o/crtn.o，而启动代码调用
 * __libc_init_array 会引用 _init/_fini。提供空实现，避免把分支指向地址 0。 */
void _init(void) {}
void _fini(void) {}

/* 精简内存函数，替代 newlib 同名实现以节省 8 KiB 分区空间。 */
#define BOOT_OPT_NO_DIST __attribute__((optimize("-fno-tree-loop-distribute-patterns")))

BOOT_OPT_NO_DIST void *memcpy(void *dst, const void *src, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n-- != 0U) *d++ = *s++;
    return dst;
}

BOOT_OPT_NO_DIST void *memset(void *dst, int value, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    while (n-- != 0U) *d++ = (uint8_t)value;
    return dst;
}

BOOT_OPT_NO_DIST int memcmp(const void *a, const void *b, size_t n)
{
    const uint8_t *pa = (const uint8_t *)a;
    const uint8_t *pb = (const uint8_t *)b;
    while (n-- != 0U) {
        if (*pa != *pb) return (int)*pa - (int)*pb;
        pa++;
        pb++;
    }
    return 0;
}

BOOT_OPT_NO_DIST int strncmp(const char *a, const char *b, size_t n)
{
    while (n-- != 0U) {
        if (*a != *b) return (int)(uint8_t)*a - (int)(uint8_t)*b;
        if (*a == '\0') return 0;
        a++;
        b++;
    }
    return 0;
}

#define BOOT_SIZE               0x00002000UL
const uint32_t g_app_flash_base = FLASH_BASE + BOOT_SIZE;
#define BKP_UPDATE_FLAG         0x55AAUL
#define USART2_BAUDRATE         115200UL
#define USART2_BAUD_MIN         9600UL
#define USART2_BAUD_MAX         921600UL
#define VESC_START              0x02U
#define VESC_END                0x03U
#define VESC_PAYLOAD_MAX        250U
#define VESC_COMM_TERMINAL_CMD  20U
#define VESC_COMM_PRINT         21U
#define SESSION_PAGE_MAX        128U
#define SWA_ERASE_TOKEN         0x53415745UL

/* 健康标记与失败计数存于 BKP 备份寄存器，不占 Flash。 */
#define BOOT_APP_HEALTHY        0x5A5AUL  /* App 启动成功 */
#define BOOT_APP_PENDING        0xA5A5UL  /* 跳转 App 前，待 App 确认 */
#define BOOT_FAIL_LIMIT         3U            /* App 曾健康时允许的连续重试次数上限 */
#define BOOT_HANDSHAKE_WINDOW_MS 400U         /* 复位后串口监听窗口，捕获上位机进入请求 */
#define BOOT_PAGE_REWRITE_MAX   3U            /* 同一页连续重写上限，防止写爆 Flash */

/* IWDG 与 FPEC 参数见 boot_hw.h。 */

typedef struct {
    uint32_t magic;      /* @0 */
    uint32_t size;       /* @4 */
    uint32_t crc32;      /* @8 */
    uint32_t target;     /* @12 */
    uint32_t seq;        /* @16 */
    uint32_t base;       /* @20 */
    uint32_t version;    /* @24 */
    uint16_t crc16;      /* @28：仅覆盖头部 */
    uint16_t reserved;   /* @30 */
    uint16_t done[SESSION_PAGE_MAX];  /* @32：FFFF=未提交，FFFE=已提交 */
} BootSession_t;

typedef struct {
    SwaCatHeader_t header;
    SwaCatEntry_t entries[SWA_CAT_MAX];
} SwaCatalog_t;

#define USART2_RX_BUFFER_SIZE   512U
#define USART2_RX_BUFFER_MASK   (USART2_RX_BUFFER_SIZE - 1U)
#define USART2_TX_BUFFER_SIZE   512U
#define USART2_TX_BUFFER_MASK   (USART2_TX_BUFFER_SIZE - 1U)

static volatile uint8_t  s_rx_buffer[USART2_RX_BUFFER_SIZE];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static volatile uint8_t  s_tx_buffer[USART2_TX_BUFFER_SIZE];
static volatile uint16_t s_tx_head;
static volatile uint16_t s_tx_tail;

static uint32_t s_core_hz = 8000000UL;
static uint32_t s_page_size;
static uint32_t s_flash_size;
static uint32_t s_flash_end;
static uint32_t s_app_base;
static uint32_t s_app_limit;    /* 数据区容量 = data_end - app_base */
static uint32_t s_data_end;     /* 数据区上界，系统页之下 */
static uint32_t s_table_limit;  /* 开关角表分配上界，随策略区伸缩 */
static uint32_t s_cat_page;
static uint32_t s_meta_page;
static uint32_t s_session_page;

static BootSession_t s_session;
static uint32_t s_active_slot = 0xFFFFFFFFUL; /* 0xFFFFFFFF = 虚拟会话，不占 Flash 槽 */
static uint32_t s_session_seq;                /* 单调递增，跨会话不清零，用于双槽轮换 */
static bool s_session_valid;
static uint8_t s_page_buf[BOOT_HW_PAGE_SIZE];
static uint32_t s_page_base = 0xFFFFFFFFUL;
static uint32_t s_page_filled;
static uint32_t s_target_base;
static uint32_t s_target_size;
static uint32_t s_write_cursor;
static uint32_t s_fallback_end;   /* 元数据缺失时扫描得到的应用末端 */
static bool s_updating;

static SwaCatalog_t s_cat;
static uint32_t s_cat_slot = 0xFFFFFFFFUL;
static uint16_t s_cat_seq;
static bool s_stay_requested;
static uint32_t s_rewrite_base = 0xFFFFFFFFUL;
static uint8_t s_rewrite_count;

static void USART2_PutByte(uint8_t byte)
{
    uint16_t head = s_tx_head;
    uint16_t tail = s_tx_tail;
    if ((uint16_t)(head - tail) < USART2_TX_BUFFER_SIZE) {
        s_tx_buffer[head & USART2_TX_BUFFER_MASK] = byte;
        __DMB();
        s_tx_head = (uint16_t)(head + 1U);
    }
}

static void USART2_FlushTx(void)
{
    while (s_tx_tail != s_tx_head) {
        uint16_t tail = s_tx_tail;
        while ((USART2->SR & USART_SR_TXE) == 0U) {
        }
        USART2->DR = s_tx_buffer[tail & USART2_TX_BUFFER_MASK];
        __DMB();
        s_tx_tail = (uint16_t)(tail + 1U);
    }
    while ((USART2->SR & USART_SR_TC) == 0U) {
    }
}

static bool USART2_GetByte(uint8_t *byte)
{
    uint16_t tail = s_rx_tail;
    uint16_t head = s_rx_head;
    if (tail == head) return false;
    *byte = s_rx_buffer[tail & USART2_RX_BUFFER_MASK];
    __DMB();
    s_rx_tail = (uint16_t)(tail + 1U);
    return true;
}

void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE)) != 0U) {
        uint8_t byte = (uint8_t)(USART2->DR & 0xFFU);
        if ((sr & USART_SR_RXNE) != 0U) {
            uint16_t head = s_rx_head;
            uint16_t tail = s_rx_tail;
            if ((uint16_t)(head - tail) < USART2_RX_BUFFER_SIZE) {
                s_rx_buffer[head & USART2_RX_BUFFER_MASK] = byte;
                __DMB();
                s_rx_head = (uint16_t)(head + 1U);
            }
        }
    }
}

static void Boot_ClockInit(void)
{
    uint32_t timeout = 2000000UL;

    /* 被跳转的固件可能打开 HSE 旁路或错误时钟配置，先恢复外部晶振直通模式。 */
    RCC->CR &= ~RCC_CR_HSEBYP;
    RCC->CR |= RCC_CR_HSEON;
    while (((RCC->CR & RCC_CR_HSERDY) == 0U) && (--timeout != 0U)) {
    }
    if ((RCC->CR & RCC_CR_HSERDY) == 0U) {
        s_core_hz = 8000000UL;
        return;
    }
    BootHw_FlashLatencyInit();
    RCC->CFGR &= ~(RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2 | RCC_CFGR_PLLMULL);
    RCC->CFGR |= RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL9;
    RCC->CR |= RCC_CR_PLLON;
    timeout = 2000000UL;
    while (((RCC->CR & RCC_CR_PLLRDY) == 0U) && (--timeout != 0U)) {
    }
    if ((RCC->CR & RCC_CR_PLLRDY) == 0U) {
        s_core_hz = 8000000UL;
        return;
    }
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    timeout = 2000000UL;
    while (((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) && (--timeout != 0U)) {
    }
    s_core_hz = ((RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL) ?
                72000000UL : 8000000UL;
}

/* BKP->DR2 记录波特率除以 100 的值，缺省 115200。 */
static uint32_t Boot_SelectBaudrate(uint32_t backup)
{
    uint32_t baud = backup * 100UL;
    if (baud >= USART2_BAUD_MIN && baud <= USART2_BAUD_MAX) {
        return baud;
    }
    return USART2_BAUDRATE;
}

static void Boot_Usart2Init(uint32_t baud)
{
    uint32_t pclk1 = (s_core_hz >= 72000000UL) ? (s_core_hz / 2UL) : s_core_hz;
    uint32_t brr = (pclk1 + (baud / 2UL)) / baud;

    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    AFIO->MAPR &= ~AFIO_MAPR_USART2_REMAP;
    GPIOA->CRL &= ~((0xFU << 8U) | (0xFU << 12U));
    GPIOA->CRL |= (0xBU << 8U) | (0x4U << 12U);
    USART2->CR1 = 0U;
    USART2->BRR = (uint16_t)brr;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART2_IRQn, 1U);
    NVIC_EnableIRQ(USART2_IRQn);
}

/* IWDG 由 LSI 驱动，启动后不可关闭；App 须在主循环喂狗。 */
static void Boot_IwdgInit(void)
{
    BootHw_IwdgInit();
}

static void Boot_IwdgRefresh(void)
{
    BootHw_IwdgRefresh();
}

static uint16_t Boot_Crc16(const uint8_t *data, uint16_t len)
{
    return SwaCatalog_Crc16Update(0U, data, len);
}

static uint32_t Boot_ImageCrc32(uint32_t addr, uint32_t size)
{
    uint32_t crc = 0xFFFFFFFFUL;
    const uint8_t *p = (const uint8_t *)addr;
    for (uint32_t i = 0U; i < size; ++i) {
        crc = SwaCatalog_Crc32Update(crc, p[i]);
    }
    return crc ^ 0xFFFFFFFFUL;
}

/* HAL Flash 驱动超时计数使用毫秒节拍。 */
static volatile uint32_t s_tick_ms;

uint32_t HAL_GetTick(void)
{
    return s_tick_ms;
}

void SysTick_Handler(void)
{
    s_tick_ms++;
}

static void Boot_SystickInit(void)
{
    SysTick->LOAD = (s_core_hz / 1000U) - 1U;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

/* Flash 擦写委托给统一烧录模块。 */
static bool Boot_FlashErasePage(uint32_t addr)
{
    return FlashProgram_ErasePage(addr);
}

static bool Boot_FlashWriteHalfword(uint32_t addr, uint16_t halfword)
{
    return FlashProgram_WriteHalfword(addr, halfword);
}

static bool Boot_FlashWriteBytes(uint32_t addr, const uint8_t *data, uint32_t len)
{
    return FlashProgram_WriteBytes(addr, data, len);
}

static void Boot_LayoutInit(void)
{
    s_page_size = BootMeta_PageSize();
    s_flash_end = BootMeta_FlashEnd();
    s_flash_size = s_flash_end - BOOT_HW_FLASH_BASE;
    s_app_base = BootMeta_AppBase();
    s_data_end = BootMeta_DataEnd();
    s_cat_page = BootMeta_CatPage();
    s_meta_page = BootMeta_MetaPage();
    s_session_page = BootMeta_SessionPage();
    /* 固件、策略与开关角表共享数据区，边界由 meta 记录与目录推导 */
    s_app_limit = s_data_end - s_app_base;
    s_table_limit = BootMeta_TableLimit();
    s_fallback_end = s_app_base;
}

static uint32_t Boot_AlignUp(uint32_t value, uint32_t align)
{
    return (value + align - 1U) & ~(align - 1U);
}

static bool Boot_MetaValid(const BootMeta_t *meta)
{
    return BootMeta_FirmwareValid(meta);
}

static uint32_t Boot_ProgramEnd(void)
{
    BootMeta_t meta;
    BootMeta_Read(&meta);
    if (!BootMeta_PageCrcOk(&meta) || meta.fw_size == 0U ||
        meta.fw_size > s_app_limit) {
        return s_fallback_end;
    }
    return Boot_AlignUp(s_app_base + meta.fw_size, s_page_size);
}

/* 新旧区间按字节是否相交：表与策略允许共享擦除页，只禁止区间重叠。 */
static bool Boot_RangesOverlap(uint32_t a, uint32_t asz, uint32_t b, uint32_t bsz)
{
    return a < b + bsz && b < a + asz;
}

static bool Boot_CatalogPagesBusy(uint32_t addr, uint32_t size, uint16_t skip_idx,
                                  const char *same_name)
{
    for (uint16_t i = 0U; i < s_cat.header.count; ++i) {
        const SwaCatEntry_t *e = &s_cat.entries[i];
        if (i == skip_idx || e->size == 0U) continue;
        /* 同名表允许覆写旧区间，其他表区间一律避让；同页不同区间允许共享。 */
        if (same_name != NULL && strncmp(e->name, same_name, SWA_NAME_LEN) == 0) continue;
        if (Boot_RangesOverlap(addr, size, e->addr, e->size)) return true;
    }
    return false;
}

static bool Boot_AppVectorPlausible(void)
{
    uint32_t msp = *(const volatile uint32_t *)s_app_base;
    uint32_t reset = *(const volatile uint32_t *)(s_app_base + 4U);
    uint32_t entry = reset & ~1UL;

    if ((msp & 0x2FFE0000UL) != 0x20000000UL) return false;
    if ((reset & 1UL) == 0UL) return false;        /* 必须是 Thumb 入口 */
    return entry >= s_app_base && entry < s_data_end;
}

/* 切换 MSP 并立即跳转。 */
__attribute__((naked, noreturn)) static void Boot_LaunchApp(uint32_t msp, uint32_t reset)
{
    __asm volatile("msr msp, r0\n"
                   "cpsie i\n"
                   "bx r1\n");
}

static void Boot_JumpToApp(void)
{
    uint32_t msp = *(volatile uint32_t *)s_app_base;
    uint32_t reset = *(volatile uint32_t *)(s_app_base + 4U);

    if (!Boot_AppVectorPlausible()) return;
    /* 跳转前喂狗，把完整超时窗口交给 App；健康标记置为“待验证”，
     * App 初始化完成后回写 HEALTHY 并清零失败计数，形成双向喂狗握手。
     * 坏固件（关中断死循环/软件复位循环/跑飞）不喂狗或不断复位时，
     * 看门狗或复位分支接管并累计失败，最终停在 bootloader。 */
    Boot_IwdgRefresh();
    BOOT_HW_HEALTH_WRITE(BOOT_APP_PENDING);
    __disable_irq();
    USART2->CR1 = 0U;
    NVIC_DisableIRQ(USART2_IRQn);
    NVIC_ClearPendingIRQ(USART2_IRQn);
    SCB->VTOR = s_app_base;
    __DSB();
    __ISB();
    Boot_LaunchApp(msp, reset);
}

static uint16_t Boot_SessionCrc(const BootSession_t *s)
{
    /* CRC 覆盖固定头部，逐页提交标记除外。 */
    return Boot_Crc16((const uint8_t *)&s->size, 24U);
}

static bool Boot_SessionSlotValid(uint32_t slot, BootSession_t *out)
{
    const uint8_t *p = (const uint8_t *)slot;
    memcpy(out, p, sizeof(*out));
    if (out->magic != SESSION_MAGIC) return false;
    if (out->size == 0U || out->size > s_app_limit) return false;
    return out->crc16 == Boot_SessionCrc(out);
}

static uint32_t Boot_SessionResumeOffset(const BootSession_t *s);

static bool Boot_SessionLoad(void)
{
    if (Boot_SessionSlotValid(s_session_page, &s_session) &&
        Boot_SessionResumeOffset(&s_session) < s_session.size) {
        if (s_session.seq > s_session_seq) s_session_seq = s_session.seq;
        s_active_slot = s_session_page;
        s_session_valid = true;
        return true;
    }
    s_active_slot = 0xFFFFFFFFUL;
    s_session_valid = false;
    return false;
}

/* 单槽会话页：整页重写，magic 最后落盘。CRC 由本函数回填到调用者结构体，
 * 直接按结构体内存写出（跳过 magic 4 字节），避免在栈上复制 376 字节会话。 */
static bool Boot_SessionSave(BootSession_t *s)
{
    s->reserved = 0U;
    s->crc16 = Boot_SessionCrc(s);
    return Boot_FlashErasePage(s_session_page) &&
           Boot_FlashWriteBytes(s_session_page + 4U,
                                (const uint8_t *)s + 4U, sizeof(*s) - 4U) &&
           Boot_FlashWriteBytes(s_session_page, (const uint8_t *)&s->magic, 4U);
}

static void Boot_SessionClear(void)
{
    /* 已完成会话由逐页提交标记判定，无需清除 magic。 */
    s_session_valid = false;
    s_updating = false;
    s_active_slot = 0xFFFFFFFFUL;
}

/* 每页占一个独立半字：擦除态 FFFF，提交后写 FFFE，一个半字只编程一次。 */
static bool Boot_SessionMarkBlock(uint16_t block_idx)
{
    uint16_t mark = 0xFFFEU;
    uint32_t addr;

    if (block_idx >= SESSION_PAGE_MAX) return false;
    if (s_session.done[block_idx] == mark) return true;   /* 已提交 */
    addr = s_active_slot + offsetof(BootSession_t, done) +
           (uint32_t)block_idx * sizeof(uint16_t);
    if (!Boot_FlashWriteHalfword(addr, mark)) return false;
    s_session.done[block_idx] = mark;
    return true;
}

/* 写入范围覆盖的页数：起始地址允许落在页内任意半字对齐位置。 */
static uint32_t Boot_SessionBlocks(const BootSession_t *s)
{
    uint32_t in_first = s->base & (s_page_size - 1U);
    uint32_t blocks = (in_first + s->size + s_page_size - 1U) / s_page_size;
    return (blocks > SESSION_PAGE_MAX) ? SESSION_PAGE_MAX : blocks;
}

/* 首个未提交页对应的镜像内偏移；返回 size 表示会话已完成。 */
static uint32_t Boot_SessionResumeOffset(const BootSession_t *s)
{
    uint32_t in_first = s->base & (s_page_size - 1U);
    uint32_t blocks = Boot_SessionBlocks(s);
    for (uint32_t b = 0U; b < blocks; ++b) {
        if (s->done[b] != 0xFFFEU) {
            uint32_t off = (b * s_page_size > in_first) ?
                           (b * s_page_size - in_first) : 0U;
            return (off < s->size) ? off : s->size;
        }
    }
    return s->size;
}

/* 按页内容差异提交：整页缓冲保留同页其它表/策略数据，仅覆盖本表写入范围；
 * 目标字节与已编程字节一致时跳过擦写；有差异时由擦除函数按需擦除
 * （已擦页免擦），再整页写入并标记提交。 */
static bool Boot_CommitPage(void)
{
    uint32_t addr;
    uint32_t first;

    if (s_page_base == 0xFFFFFFFFUL) return true;
    addr = s_page_base;

    if (memcmp((const void *)addr, s_page_buf, s_page_size) != 0) {
        if (!Boot_FlashErasePage(addr) ||
            !Boot_FlashWriteBytes(addr, s_page_buf, s_page_size)) {
            return false;
        }
    }
    first = s_target_base & ~(s_page_size - 1U);
    if (s_page_base < first ||
        !Boot_SessionMarkBlock((uint16_t)((s_page_base - first) / s_page_size))) {
        return false;
    }
    s_page_base = 0xFFFFFFFFUL;
    s_page_filled = 0U;
    return true;
}

static void Boot_CatLoad(void)
{
    SwaCatHeader_t hdr;

    if (SwaCatalog_CatValid(s_cat_page, &hdr)) {
        s_cat.header = hdr;
        memcpy(s_cat.entries,
               (const void *)(s_cat_page + sizeof(SwaCatHeader_t)),
               (size_t)hdr.count * sizeof(SwaCatEntry_t));
        s_cat_slot = s_cat_page;
    } else {
        memset(&s_cat, 0U, sizeof(s_cat));
        s_cat.header.version = SWA_CAT_VERSION;
        s_cat_slot = 0xFFFFFFFFUL;
    }
    s_cat_seq = s_cat.header.seq;
}

/* 元数据缺失时扫描应用占用末端：表区从 s_table_limit 向上分配，
   已登记表的最低地址收窄扫描上界，避免把表数据误判为固件。 */
static void Boot_FallbackEndInit(void)
{
    uint32_t top = s_data_end;
    uint32_t a;

    for (uint16_t i = 0U; i < s_cat.header.count; ++i) {
        const SwaCatEntry_t *e = &s_cat.entries[i];
        if (e->size != 0U && e->addr >= s_table_limit && e->addr < top &&
            e->size <= s_data_end - e->addr) {
            top = e->addr;
        }
    }
    a = top;
    while (a > s_app_base && *(const volatile uint8_t *)(a - 1U) == 0xFFU) {
        a--;
    }
    a = Boot_AlignUp(a, s_page_size);
    s_fallback_end = (a > s_data_end) ? s_data_end : a;
}

/* 目录页内容与内存目录一致时无需重写。 */
static bool Boot_CatSaveNeeded(void)
{
    const SwaCatalog_t *disk = (const SwaCatalog_t *)s_cat_page;
    if (disk->header.magic != SWA_CAT_MAGIC ||
        disk->header.version != s_cat.header.version ||
        disk->header.count != s_cat.header.count ||
        disk->header.program_size != s_cat.header.program_size) {
        return true;
    }
    return memcmp(disk->entries, s_cat.entries,
                  (size_t)s_cat.header.count * sizeof(SwaCatEntry_t)) != 0;
}

/* 单槽目录页：magic 须最后从擦除态编程，禁止先写 0 再写非零值。 */
static bool Boot_CatSave(void)
{
    uint32_t len = sizeof(SwaCatHeader_t) +
                   (uint32_t)s_cat.header.count * sizeof(SwaCatEntry_t);
    uint32_t magic = SWA_CAT_MAGIC;

    if (len > s_page_size) return false;
    if (!Boot_CatSaveNeeded()) return true;

    s_cat.header.seq = ++s_cat_seq;
    s_cat.header.crc16 = SwaCatalog_CatCrc(&s_cat.header, s_cat.entries);
    if (!Boot_FlashErasePage(s_cat_page) ||
        !Boot_FlashWriteBytes(s_cat_page + 4U, (const uint8_t *)&s_cat + 4U,
                              len - 4U) ||
        !Boot_FlashWriteBytes(s_cat_page, (const uint8_t *)&magic, 4U)) {
        return false;
    }
    s_cat.header.magic = magic;
    s_cat_slot = s_cat_page;
    return true;
}

static bool Boot_TableHeaderValid(uint32_t addr, uint32_t size,
                                  SwaTableHeader_t *out)
{
    return SwaCatalog_TableHeaderValid(addr, size, s_data_end - addr, out);
}

/* 固件增长上界：已登记表所在页的起始地址，无表时为数据区末端。 */
static uint32_t Boot_FwProtectEnd(void)
{
    uint32_t end = s_data_end;
    for (uint16_t i = 0U; i < s_cat.header.count; ++i) {
        const SwaCatEntry_t *e = &s_cat.entries[i];
        if (e->size > 0U && e->addr >= s_app_base) {
            uint32_t page = e->addr & ~(s_page_size - 1U);
            if (page < end) end = page;
        }
    }
    return end;
}

static void Boot_SendFrame(const uint8_t *payload, uint16_t len)
{
    uint16_t crc = Boot_Crc16(payload, len);
    /* VESC 短帧：0x02 长度 payload CRC16 高 低 0x03；长度字段为解析必需。 */
    USART2_PutByte(VESC_START);
    USART2_PutByte((uint8_t)(len & 0xFFU));
    for (uint16_t i = 0U; i < len; ++i) USART2_PutByte(payload[i]);
    USART2_PutByte((uint8_t)(crc >> 8U));
    USART2_PutByte((uint8_t)(crc & 0xFFU));
    USART2_PutByte(VESC_END);
    USART2_FlushTx();
}

static void Boot_SendReply(uint8_t subcmd, uint8_t status, uint8_t info,
                           uint32_t extra, const uint8_t *tail, uint8_t tail_len)
{
    uint8_t payload[224];
    uint8_t len = 4U;

    payload[0] = FW_UPDATE_ID;
    payload[1] = FW_UPDATE_ACK;
    payload[2] = status;
    payload[3] = info;
    if (extra != 0U || (((0x0CACUL >> subcmd) & 1U) != 0U)) {
        payload[len++] = (uint8_t)(extra & 0xFFU);
        payload[len++] = (uint8_t)((extra >> 8U) & 0xFFU);
        payload[len++] = (uint8_t)((extra >> 16U) & 0xFFU);
        payload[len++] = (uint8_t)((extra >> 24U) & 0xFFU);
    }
    for (uint8_t i = 0U; i < tail_len && len < sizeof(payload); ++i) {
        payload[len++] = tail[i];
    }
    Boot_SendFrame(payload, len);
}

/* 终端命令应答帧：首字节为 VESC PRINT，后接 ASCII 文本。 */
static const char s_hello_frame[] = "\x15" "HELLO,VESC_VVVF,BOOTLOADER\n";
static const char s_boot_frame[] = "\x15" "BOOT,BOOTLOADER\n";

/* 应答 HELLO / BOOT,UPDATE 终端命令，bootloader 运行期间提供串口连接能力；
 * 0x51 固件更新命令可直接写入镜像。
 * 启动窗口内收到 BOOT,UPDATE 时置位停留请求，保证上位机可主动进入升级模式。
 */
static void Boot_HandleTerminal(const uint8_t *cmd, uint16_t len)
{
    if (len == 5U && memcmp(cmd, "HELLO", 5U) == 0) {
        Boot_SendFrame((const uint8_t *)s_hello_frame, sizeof(s_hello_frame) - 1U);
    } else if (len == 11U && memcmp(cmd, "BOOT,UPDATE", 11U) == 0) {
        s_stay_requested = true;
        Boot_SendFrame((const uint8_t *)s_boot_frame, sizeof(s_boot_frame) - 1U);
    }
}

static uint32_t Boot_GetU32LE(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) | ((uint32_t)p[3] << 24U);
}

static uint16_t Boot_GetU16LE(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static void Boot_PutU32LE(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

/* 启动或续传写会话：返回 0=新会话，1=续传，2=会话页写入失败。 */
static uint8_t Boot_SessionStart(uint32_t target, uint32_t base, uint32_t size,
                                 uint32_t crc32, uint32_t version, uint32_t *cursor)
{
    uint8_t kind = 0U;

    if (s_session_valid && s_session.target == target && s_session.base == base &&
        s_session.size == size && s_session.crc32 == crc32) {
        *cursor = Boot_SessionResumeOffset(&s_session);
        kind = 1U;
    } else {
        /* 直接初始化静态会话，不占用栈上的 376 字节副本。 */
        s_session_valid = false;
        for (uint16_t bi = 0U; bi < SESSION_PAGE_MAX; ++bi) {
            s_session.done[bi] = 0xFFFFU;   /* 全部未提交（擦除态） */
        }
        s_session.magic = SESSION_MAGIC;
        s_session.size = size;
        s_session.crc32 = crc32;
        s_session.target = target;
        s_session.version = version;
        s_session.base = base;
        s_session.seq = ++s_session_seq;
        if (s_session_seq == 0U) s_session_seq = 1U;
        if (!Boot_SessionSave(&s_session)) return 2U;
        s_active_slot = s_session_page;
        s_session_valid = true;
        *cursor = 0U;
    }
    s_updating = true;
    s_target_base = base;
    s_target_size = size;
    s_page_base = 0xFFFFFFFFUL;
    s_page_filled = 0U;
    s_write_cursor = *cursor;
    return kind;
}

/* 已提交页在镜像内的起始偏移：首页从 0 开始，其余页从页边界减目标基址。 */
static uint32_t Boot_PageImageOffset(uint32_t page_base)
{
    uint32_t first = s_target_base & ~(s_page_size - 1U);
    return (page_base <= first) ? 0U : (page_base - s_target_base);
}

/* 通用数据写入：固件/策略与开关角表共用按绝对页边界提交的逻辑。
 * offset < 写入游标 表示回写已提交页（上位机逐页回读校验后的重写），
 * 重写完成后游标保持不变，同一页连续重写次数受 BOOT_PAGE_REWRITE_MAX 限制。
 */
static void Boot_HandleData(const uint8_t *payload, uint16_t len, uint8_t sub)
{
    uint32_t offset, abs, page_base, in_page, n, saved;
    uint8_t e_invalid = (sub == CMD_SWA_DATA) ? 18U : 4U;
    uint8_t e_cursor = (sub == CMD_SWA_DATA) ? 19U : 5U;
    uint8_t e_commit = (sub == CMD_SWA_DATA) ? 20U : 6U;

    if (!s_updating || !s_session_valid || len < 7U ||
        (sub == CMD_SWA_DATA ?
         (s_session.target != SWA_TARGET_TABLE) :
         (s_session.target != SWA_TARGET_APP &&
          s_session.target != SWA_TARGET_STRATEGY))) {
        Boot_SendReply(sub, 1U, e_invalid, 0U, NULL, 0U);
        return;
    }
    offset = Boot_GetU32LE(payload + 2U);
    n = (uint32_t)(len - 6U);
    /* 写入上界按目标区绝对地址判定，策略区基址高于 app_base。 */
    if (offset > s_write_cursor || offset + n > s_session.size ||
        s_target_base + offset + n > s_data_end) {
        Boot_SendReply(sub, 1U, e_cursor, s_write_cursor, NULL, 0U);
        return;
    }
    abs = s_target_base + offset;
    page_base = abs & ~(s_page_size - 1U);
    in_page = abs - page_base;
    if (n > s_page_size - in_page) n = s_page_size - in_page;
    saved = s_write_cursor;
    if (offset < s_write_cursor) {
        if (offset == Boot_PageImageOffset(page_base)) {
            if (page_base != s_rewrite_base) {
                s_rewrite_base = page_base;
                s_rewrite_count = 0U;
            }
            if (s_rewrite_count >= BOOT_PAGE_REWRITE_MAX ||
                (s_page_base != 0xFFFFFFFFUL && s_page_base != page_base)) {
                Boot_SendReply(sub, 1U, 40U, saved, NULL, 0U);
                return;
            }
            s_page_base = page_base;
            s_page_filled = 0U;
            memcpy(s_page_buf, (const void *)page_base, s_page_size);
        } else if (s_page_base != page_base) {
            Boot_SendReply(sub, 1U, e_cursor, saved, NULL, 0U);
            return;
        }
    } else if (page_base != s_page_base) {
        if (s_page_base != 0xFFFFFFFFUL && !Boot_CommitPage()) {
            s_write_cursor = Boot_PageImageOffset(s_page_base);
            Boot_SendReply(sub, 1U, e_commit, s_write_cursor, NULL, 0U);
            return;
        }
        s_page_base = page_base;
        s_page_filled = 0U;
        memcpy(s_page_buf, (const void *)page_base, s_page_size);
    }
    memcpy(s_page_buf + in_page, payload + 6U, n);
    s_page_filled = in_page + n;
    if (offset >= saved) s_write_cursor = offset + n;
    if (s_page_filled == s_page_size || offset + n == s_session.size) {
        if (!Boot_CommitPage()) {
            if (offset >= saved) s_write_cursor = Boot_PageImageOffset(s_page_base);
            Boot_SendReply(sub, 1U, e_commit, s_write_cursor, NULL, 0U);
            return;
        }
        if (offset < saved) s_rewrite_count++;
    }
    Boot_SendReply(sub, 0U, 0U, s_write_cursor, NULL, 0U);
}

static void Boot_HandleCommand(const uint8_t *payload, uint16_t len)
{
    uint8_t sub;
    if (len < 2U || payload[0] != FW_UPDATE_ID) return;
    sub = payload[1];

    switch (sub) {
    case CMD_START: {
        uint32_t size, crc32, version, target_base, target, cursor;
        uint8_t kind;
        if (len < 14U) {
            Boot_SendReply(sub, 1U, 1U, 0U, NULL, 0U);
            return;
        }
        size = Boot_GetU32LE(payload + 2U);
        crc32 = Boot_GetU32LE(payload + 6U);
        version = Boot_GetU32LE(payload + 10U);
        /* 可选目标地址：缺省写固件区；携带且指向数据区时为策略镜像搬移。 */
        target = SWA_TARGET_APP;
        target_base = s_app_base;
        if (len >= 18U) {
            target_base = Boot_GetU32LE(payload + 14U);
            if (target_base != s_app_base) target = SWA_TARGET_STRATEGY;
        }
        if (target == SWA_TARGET_APP) {
            /* 新固件不得越过数据区，且页范围不得覆盖已登记开关角表。 */
            if (size == 0U || size > s_app_limit ||
                size > Boot_FwProtectEnd() - s_app_base) {
                Boot_SendReply(sub, 1U, 2U, 0U, NULL, 0U);
                return;
            }
        } else {
            /* 策略目标允许任意 4 字节对齐地址，但覆盖页不得含固件或已登记表。 */
            if (size == 0U || size > s_app_limit ||
                (target_base & 3U) != 0U ||
                target_base < Boot_ProgramEnd() ||
                target_base > s_data_end ||
                size > s_data_end - target_base ||
                Boot_CatalogPagesBusy(target_base, size, 0xFFFFU, NULL)) {
                Boot_SendReply(sub, 1U, 2U, 0U, NULL, 0U);
                return;
            }
        }
        kind = Boot_SessionStart(target, target_base, size, crc32, version, &cursor);
        if (kind == 2U) {
            Boot_SendReply(sub, 1U, 3U, 0U, NULL, 0U);
            return;
        }
        Boot_SendReply(sub, 0U, (kind == 1U) ? 1U : 0U, cursor, NULL, 0U);
        return;
    }
    case CMD_DATA:
        Boot_HandleData(payload, len, sub);
        return;
    case CMD_PROGRESS: {
        uint8_t tail[8];
        if (!s_session_valid || s_session.target != SWA_TARGET_APP) {
            Boot_SendReply(sub, 0U, 0U, 0U, NULL, 0U);
            return;
        }
        Boot_PutU32LE(tail, s_session.size);
        Boot_PutU32LE(tail + 4U, s_session.crc32);
        Boot_SendReply(sub, 0U, 1U, Boot_SessionResumeOffset(&s_session), tail, 8U);
        return;
    }
    case CMD_FINISH: {
        uint32_t actual;
        if (!s_updating || !s_session_valid ||
            (s_session.target != SWA_TARGET_APP &&
             s_session.target != SWA_TARGET_STRATEGY)) {
            Boot_SendReply(sub, 1U, 8U, 0U, NULL, 0U);
            return;
        }
        if (Boot_SessionResumeOffset(&s_session) < s_session.size) {
            Boot_SendReply(sub, 1U, 9U, Boot_SessionResumeOffset(&s_session), NULL, 0U);
            return;
        }
        actual = Boot_ImageCrc32(s_target_base, s_session.size);
        if (actual != s_session.crc32) {
            Boot_SendReply(sub, 1U, 10U, actual, NULL, 0U);
            return;
        }
        if (s_session.target == SWA_TARGET_APP) {
            if (!BootMeta_WriteFirmware(s_session.size, actual, s_session.version)) {
                Boot_SendReply(sub, 1U, 37U, 0U, NULL, 0U);
                return;
            }
        } else {
            /* 策略镜像搬移完成：meta 策略记录指向新地址。 */
            if (!BootMeta_WriteStrategy(s_target_base, s_session.size, actual)) {
                Boot_SendReply(sub, 1U, 37U, 0U, NULL, 0U);
                return;
            }
        }
        /* 固件末端变化后表区上界随之更新 */
        s_table_limit = BootMeta_TableLimit();
        Boot_SessionClear();
        s_updating = false;
        Boot_SendReply(sub, 0U, 0U, actual, NULL, 0U);
        return;
    }
    case CMD_JUMP: {
        BootMeta_t meta;
        BootMeta_Read(&meta);
        if (!Boot_MetaValid(&meta) &&
            ((s_session_valid &&
              Boot_SessionResumeOffset(&s_session) < s_session.size) ||
             !Boot_AppVectorPlausible())) {
            Boot_SendReply(sub, 1U, 11U, 0U, NULL, 0U);
            return;
        }
        BOOT_HW_FAIL_WRITE(0U);
        Boot_SendReply(sub, 0U, 0U, 0U, NULL, 0U);
        Boot_JumpToApp();
        return;
    }
    case CMD_STATUS: {
        BootMeta_t meta;
        BootMeta_Read(&meta);
        Boot_SendReply(sub, 0U, Boot_MetaValid(&meta) ? 1U : 0U,
                       s_app_limit, NULL, 0U);
        return;
    }
    case CMD_ABORT:
        s_updating = false;
        s_page_base = 0xFFFFFFFFUL;
        s_page_filled = 0U;
        s_rewrite_base = 0xFFFFFFFFUL;
        s_rewrite_count = 0U;
        /* 放弃会话须擦除会话页，避免残留未完成标记使后续每次复位都停在 bootloader。 */
        if (s_session_valid && !Boot_FlashErasePage(s_session_page)) {
            Boot_SendReply(sub, 1U, 39U, 0U, NULL, 0U);
            return;
        }
        s_session_valid = false;
        s_active_slot = 0xFFFFFFFFUL;
        Boot_SendReply(sub, 0U, 0U, 0U, NULL, 0U);
        return;
    case CMD_SWA_INFO: {
        uint8_t tail[44];
        uint32_t strategy_addr = 0U, strategy_size = 0U;
        BootMeta_t meta;
        BootMeta_Read(&meta);
        if (BootMeta_PageCrcOk(&meta) && meta.strategy_addr != 0U &&
            meta.strategy_addr >= Boot_ProgramEnd() &&
            meta.strategy_addr <= s_data_end &&
            meta.strategy_size != 0U &&
            meta.strategy_size <= s_data_end - meta.strategy_addr) {
            strategy_addr = meta.strategy_addr;
            strategy_size = meta.strategy_size;
        }
        Boot_PutU32LE(tail, s_flash_size);
        Boot_PutU32LE(tail + 4U, s_page_size);
        Boot_PutU32LE(tail + 8U, s_app_base);
        Boot_PutU32LE(tail + 12U, s_app_limit);
        Boot_PutU32LE(tail + 16U, meta.fw_size);
        Boot_PutU32LE(tail + 20U, Boot_ProgramEnd());
        Boot_PutU32LE(tail + 24U, s_table_limit);
        tail[28] = (uint8_t)(s_cat.header.count & 0xFFU);
        tail[29] = (uint8_t)((s_cat.header.count >> 8U) & 0xFFU);
        tail[30] = (s_cat_slot != 0xFFFFFFFFUL) ? 1U : 0U;
        tail[31] = (uint8_t)SWA_CAT_MAX;
        Boot_PutU32LE(tail + 32U, s_table_limit);
        Boot_PutU32LE(tail + 36U, strategy_addr);
        Boot_PutU32LE(tail + 40U, strategy_size);
        Boot_SendReply(sub, 0U, 1U, 0U, tail, sizeof(tail));
        return;
    }
    case CMD_SWA_READ: {
        uint32_t addr;
        uint16_t n;
        uint8_t buf[216];
        if (len < 6U) {
            Boot_SendReply(sub, 1U, 13U, 0U, NULL, 0U);
            return;
        }
        addr = Boot_GetU32LE(payload + 2U);
        n = Boot_GetU16LE(payload + 6U);
        if (n > sizeof(buf) || addr < s_app_base || addr > s_cat_page ||
            n > s_cat_page - addr) {
            Boot_SendReply(sub, 1U, 14U, 0U, NULL, 0U);
            return;
        }
        memcpy(buf, (const uint8_t *)addr, n);
        Boot_SendReply(sub, 0U, 0U, 0U, buf, (uint8_t)n);
        return;
    }
    case CMD_SWA_START: {
        uint32_t addr, size, crc32, table_low, cursor;
        uint16_t skip_idx = 0xFFFFU;
        char want_name[SWA_NAME_LEN];
        bool have_name;
        uint8_t kind;
        if (len < 14U) {
            Boot_SendReply(sub, 1U, 15U, 0U, NULL, 0U);
            return;
        }
        addr = Boot_GetU32LE(payload + 2U);
        size = Boot_GetU32LE(payload + 6U);
        crc32 = Boot_GetU32LE(payload + 10U);
        table_low = BootMeta_TableLimit();
        s_table_limit = table_low;
        /* 表须完整落在 [table_low, s_data_end) 内，起始地址按 4 字节对齐。 */
        if (size == 0U || size > (s_data_end - table_low) ||
            (addr & 3U) != 0U ||
            addr < table_low || addr > s_data_end ||
            size > s_data_end - addr) {
            Boot_SendReply(sub, 1U, 16U, 0U, NULL, 0U);
            return;
        }
        have_name = (len >= 30U);
        if (have_name) {
            memcpy(want_name, payload + 14U, SWA_NAME_LEN);
            want_name[SWA_NAME_LEN - 1U] = '\0';
        } else {
            memset(want_name, 0, sizeof(want_name));
            for (uint16_t i = 0U; i < s_cat.header.count; ++i) {
                const SwaCatEntry_t *e = &s_cat.entries[i];
                if (e->addr == addr && e->size == size && e->crc32 == crc32) {
                    skip_idx = i;
                    break;
                }
            }
        }
        /* 写入覆盖的页不得含其它已登记开关角表；同名表允许覆写旧区间。 */
        if (Boot_CatalogPagesBusy(addr, size, skip_idx,
                                  have_name ? want_name : NULL)) {
            Boot_SendReply(sub, 1U, 17U, 0U, NULL, 0U);
            return;
        }
        kind = Boot_SessionStart(SWA_TARGET_TABLE, addr, size, crc32, 0U, &cursor);
        if (kind == 2U) {
            Boot_SendReply(sub, 1U, 32U, 0U, NULL, 0U);
            return;
        }
        Boot_SendReply(sub, 0U, (kind == 1U) ? 1U : 0U, cursor, NULL, 0U);
        return;
    }
    case CMD_SWA_DATA:
        Boot_HandleData(payload, len, sub);
        return;
    case CMD_SWA_FINISH: {
        uint32_t actual;
        SwaTableHeader_t hdr;
        if (!s_updating || !s_session_valid ||
            s_session.target != SWA_TARGET_TABLE) {
            Boot_SendReply(sub, 1U, 22U, 0U, NULL, 0U);
            return;
        }
        if (Boot_SessionResumeOffset(&s_session) < s_session.size) {
            Boot_SendReply(sub, 1U, 23U, Boot_SessionResumeOffset(&s_session), NULL, 0U);
            return;
        }
        if (!Boot_TableHeaderValid(s_session.base, s_session.size, &hdr)) {
            Boot_SendReply(sub, 1U, 24U, 0U, NULL, 0U);
            return;
        }
        actual = SwaCatalog_TableCrc32(s_session.base, SWA_TBL_HEADER_SIZE + hdr.data_size);
        if (actual != s_session.crc32) {
            Boot_SendReply(sub, 1U, 24U, actual, NULL, 0U);
            return;
        }
        Boot_SessionClear();
        s_updating = false;
        Boot_SendReply(sub, 0U, 0U, actual, NULL, 0U);
        return;
    }
    case CMD_SWA_CAT_SET: {
        uint16_t idx, a_num, seg_num;
        uint32_t addr, size, crc32, low;
        SwaCatEntry_t entry;
        SwaTableHeader_t hdr;
        if (len < (uint16_t)(20U + SWA_NAME_LEN)) {
            Boot_SendReply(sub, 1U, 25U, 0U, NULL, 0U);
            return;
        }
        idx = Boot_GetU16LE(payload + 2U);
        addr = Boot_GetU32LE(payload + 4U);
        size = Boot_GetU32LE(payload + 8U);
        crc32 = Boot_GetU32LE(payload + 12U);
        a_num = Boot_GetU16LE(payload + 16U);
        seg_num = Boot_GetU16LE(payload + 18U);
        memset(&entry, 0U, sizeof(entry));
        entry.addr = addr;
        entry.size = size;
        entry.crc32 = crc32;
        entry.a_num = a_num;
        entry.seg_num = seg_num;
        memcpy(entry.name, payload + 20U, SWA_NAME_LEN);

        if (idx == 0xFFFFU) {
            s_cat.header.count = 0U;
        } else {
            uint32_t i;
            if (idx > s_cat.header.count) {
                Boot_SendReply(sub, 1U, 27U, 0U, NULL, 0U);
                return;
            }
            if (idx == s_cat.header.count && idx >= SWA_CAT_MAX) {
                Boot_SendReply(sub, 1U, 26U, 0U, NULL, 0U);
                return;
            }
            low = BootMeta_TableLimit();
            s_table_limit = low;
            /* 目录项只能指向表区起点以上、数据区以内的有效表，起始按 4 字节对齐。 */
            if (size == 0U || (addr & 3U) != 0U ||
                addr < low || addr > s_data_end || size > s_data_end - addr ||
                entry.name[0] == '\0' || entry.name[SWA_NAME_LEN - 1U] != '\0') {
                Boot_SendReply(sub, 1U, 33U, 0U, NULL, 0U);
                return;
            }
            if (!Boot_TableHeaderValid(addr, size, &hdr) ||
                hdr.crc32 != crc32 || hdr.a_num != a_num ||
                hdr.seg_num != seg_num ||
                strncmp(hdr.name, entry.name, SWA_NAME_LEN) != 0) {
                Boot_SendReply(sub, 1U, 34U, 0U, NULL, 0U);
                return;
            }
            for (i = 0U; i < s_cat.header.count; ++i) {
                const SwaCatEntry_t *e = &s_cat.entries[i];
                if (i == idx) continue;
                if (strncmp(e->name, entry.name, SWA_NAME_LEN) == 0) {
                    Boot_SendReply(sub, 1U, 35U, 0U, NULL, 0U);
                    return;
                }
                if (e->size != 0U &&
                    (e->addr >= s_data_end || e->size > s_data_end - e->addr ||
                     Boot_RangesOverlap(addr, size, e->addr, e->size))) {
                    Boot_SendReply(sub, 1U, 36U, 0U, NULL, 0U);
                    return;
                }
            }
            if (idx == s_cat.header.count) s_cat.header.count++;
            s_cat.entries[idx] = entry;
        }
        s_cat.header.program_size = Boot_ProgramEnd() - s_app_base;
        if (!Boot_CatSave()) {
            Boot_SendReply(sub, 1U, 38U, 0U, NULL, 0U);
            return;
        }
        Boot_SendReply(sub, 0U, 0U, 0U, NULL, 0U);
        return;
    }
    case CMD_SWA_CAT_GET: {
        uint8_t tail[44];
        uint16_t idx;
        memset(tail, 0U, sizeof(tail));
        uint16_t count = s_cat.header.count;
        uint16_t a_num = 0U, seg_num = 0U;
        uint32_t addr = 0U, size = 0U, crc32 = 0U;
        uint8_t name[SWA_NAME_LEN];
        if (len < 4U) {
            Boot_SendReply(sub, 1U, 28U, 0U, NULL, 0U);
            return;
        }
        idx = Boot_GetU16LE(payload + 2U);
        memset(name, 0U, sizeof(name));
        if (idx < count) {
            const SwaCatEntry_t *e = &s_cat.entries[idx];
            addr = e->addr;
            size = e->size;
            crc32 = e->crc32;
            a_num = e->a_num;
            seg_num = e->seg_num;
            memcpy(name, e->name, sizeof(name));
        }
        tail[0] = (uint8_t)(count & 0xFFU);
        tail[1] = (uint8_t)((count >> 8U) & 0xFFU);
        tail[2] = (uint8_t)(a_num & 0xFFU);
        tail[3] = (uint8_t)((a_num >> 8U) & 0xFFU);
        tail[4] = (uint8_t)(seg_num & 0xFFU);
        tail[5] = (uint8_t)((seg_num >> 8U) & 0xFFU);
        Boot_PutU32LE(tail + 6U, s_cat.header.program_size);
        Boot_PutU32LE(tail + 10U, addr);
        Boot_PutU32LE(tail + 14U, size);
        Boot_PutU32LE(tail + 18U, crc32);
        memcpy(tail + 22U, name, SWA_NAME_LEN);
        Boot_SendReply(sub, 0U, 0U, 0U, tail, sizeof(tail));
        return;
    }
    case CMD_SWA_ERASE_ALL: {
        uint32_t addr;
        BootMeta_t meta;
        if (len < 6U || Boot_GetU32LE(payload + 2U) != SWA_ERASE_TOKEN) {
            Boot_SendReply(sub, 1U, 29U, 0U, NULL, 0U);
            return;
        }
        /* 固件记录无效时数据区边界不可信，拒绝执行。 */
        BootMeta_Read(&meta);
        if (!BootMeta_FirmwareValid(&meta)) {
            Boot_SendReply(sub, 1U, 29U, 0U, NULL, 0U);
            return;
        }
        /* 擦除固件末端至数据区末端的策略与表区，再擦目录页；逐页喂狗避免超时。 */
        for (addr = Boot_ProgramEnd(); addr < s_data_end; addr += s_page_size) {
            Boot_IwdgRefresh();
            if (!Boot_FlashErasePage(addr)) {
                Boot_SendReply(sub, 1U, 30U, addr, NULL, 0U);
                return;
            }
        }
        if (!Boot_FlashErasePage(s_cat_page)) {
            Boot_SendReply(sub, 1U, 30U, s_cat_page, NULL, 0U);
            return;
        }
        /* meta 中策略记录一并清除，固件记录保留。 */
        if (!BootMeta_WriteStrategy(0U, 0U, 0U)) {
            Boot_SendReply(sub, 1U, 30U, s_meta_page, NULL, 0U);
            return;
        }
        s_table_limit = BootMeta_TableLimit();
        memset(&s_cat, 0U, sizeof(s_cat));
        s_cat.header.version = SWA_CAT_VERSION;
        s_cat_slot = 0xFFFFFFFFUL;
        s_cat_seq = 0U;
        Boot_SendReply(sub, 0U, 0U, 0U, NULL, 0U);
        return;
    }
    default:
        Boot_SendReply(sub, 1U, 31U, 0U, NULL, 0U);
        return;
    }
}

static void Boot_FrameParser(uint8_t byte)
{
    static uint8_t  payload[256];
    static uint16_t len;
    static uint16_t got;
    static uint8_t  state;

    if (state == 0U) {
        if (byte == VESC_START) state = 1U;
        return;
    }
    if (state == 1U) {
        len = byte;
        if (len == 0U || len > VESC_PAYLOAD_MAX) {
            state = 0U;
            return;
        }
        got = 0U;
        state = 2U;
        return;
    }
    payload[got++] = byte;
    if (got < (uint16_t)(len + 3U)) return;
    state = 0U;
    if (payload[len + 2U] != VESC_END) return;
    {
        uint16_t crc_rx = ((uint16_t)payload[len] << 8U) | payload[len + 1U];
        if (crc_rx != Boot_Crc16(payload, len)) return;
    }
    if (payload[0] == VESC_COMM_TERMINAL_CMD) {
        Boot_HandleTerminal(payload + 1U, (uint16_t)(len - 1U));
    } else {
        Boot_HandleCommand(payload, len);
    }
}

/* 复位后短暂监听串口：仅识别 BOOT,UPDATE 原始字节请求并停留升级；
 * HELLO 等其它数据不拦截，避免正常连接或上电复位被误留在 bootloader。
 */
static void Boot_HandshakeWindow(void)
{
    static const char pattern[11] = "BOOT,UPDATE";
    uint32_t start = HAL_GetTick();
    uint8_t matched = 0U;
    uint8_t byte;

    while (!s_stay_requested &&
           (uint32_t)(HAL_GetTick() - start) < BOOT_HANDSHAKE_WINDOW_MS) {
        Boot_IwdgRefresh();
        if (!USART2_GetByte(&byte)) continue;
        if (byte == (uint8_t)pattern[matched]) {
            if (++matched == 11U) {
                s_stay_requested = true;
                Boot_SendFrame((const uint8_t *)s_boot_frame, sizeof(s_boot_frame) - 1U);
            }
        } else {
            matched = (byte == (uint8_t)pattern[0]) ? 1U : 0U;
        }
    }
}

int main(void)
{
    BootMeta_t meta;
    uint32_t update_request;
    uint32_t boot_baud;
    uint32_t reset_flags;
    uint32_t fail_count;
    bool session_pending;
    uint8_t byte;

    SystemInit();
    /* 尽早重配并重装独立看门狗：被跳转的固件可能改动过超时设置，
       先恢复 bootloader 的 8 s 窗口，后续初始化与停留循环都须喂狗。 */
    Boot_IwdgInit();
    Boot_LayoutInit();
    Boot_CatLoad();
    Boot_FallbackEndInit();
    Boot_ClockInit();
    Boot_SystickInit();

    BOOT_HW_BKP_ENABLE();
    boot_baud = Boot_SelectBaudrate(BOOT_HW_BAUD_BACKUP_READ());
    update_request = BOOT_HW_UPDATE_REQ_READ();
    BOOT_HW_UPDATE_REQ_CLEAR();

    /* 复位原因只读取一次，随后清标志，避免污染 App 的复位源判断。 */
    reset_flags = BootHw_ResetFlagsReadAndClear();

    Boot_Usart2Init(USART2_BAUDRATE);
    __enable_irq();

    BootMeta_Read(&meta);
    s_session_valid = Boot_SessionLoad();
    session_pending = s_session_valid &&
                      s_session.target == SWA_TARGET_APP &&
                      (s_session.size != meta.fw_size ||
                       s_session.crc32 != meta.fw_crc32) &&
                      (Boot_SessionResumeOffset(&s_session) < s_session.size);

    /* 启动握手窗口固定 115200：上位机持续发送 BOOT,UPDATE 即可在任何复位后
       捕获并停留升级；窗口内未请求时恢复备份波特率，按原判定启动 App。 */
    Boot_HandshakeWindow();
    if (s_stay_requested) {
        boot_baud = USART2_BAUDRATE;
    } else if (boot_baud != USART2_BAUDRATE) {
        Boot_Usart2Init(boot_baud);
    }

    /* 启动判定（双向喂狗握手）：
     *   - 显式升级请求或未完成会话：驻留 bootloader；
     *   - 上电/引脚复位，或非看门狗复位且调试器在线（烧录/在线调试）：正常启动，
     *     清零失败计数后跳转 App；
     *   - 其余复位（IWDG 复位、软件复位循环等）：App 上一次未能持续运行，
     *     累计失败次数；App 报告过 HEALTHY 时允许连续 BOOT_FAIL_LIMIT 次重试，
     *     从未报告 HEALTHY（DR3 非 HEALTHY）时只尝试一次，尽快驻留；
     *   - 失败达阈值或向量表非法：驻留 bootloader，串口升级可用并持续喂狗。 */
    fail_count = BOOT_HW_FAIL_READ();
    bool boot_update_req = BOOT_HW_BOOT_UPDATE_REQ_READ() != 0U;
    BOOT_HW_BOOT_UPDATE_REQ_CLEAR();
    bool iwdg_reset = BOOT_HW_RESET_WAS_IWDG(reset_flags) &&
                      !BOOT_HW_RESET_WAS_HARDWARE(reset_flags);
    bool hardware_reset = BOOT_HW_RESET_WAS_HARDWARE(reset_flags) &&
                          !BOOT_HW_RESET_WAS_IWDG(reset_flags);
    bool app_was_healthy = (BOOT_HW_HEALTH_READ() == BOOT_APP_HEALTHY);
    bool debugger_attached = !iwdg_reset && BOOT_HW_DEBUGGER_ATTACHED();

    /* 备份寄存器中的升级请求只有在固件记录有效时才代表真实升级会话；
       全片擦除或重新烧录后记录无效时，残留请求不得拦截已烧录的 App。 */
    bool upgrade_requested = (update_request == BKP_UPDATE_FLAG) || boot_update_req;
    if (upgrade_requested && !BootMeta_FirmwareValid(&meta) &&
        Boot_AppVectorPlausible()) {
        upgrade_requested = false;
    }

    if (upgrade_requested || session_pending || s_stay_requested) {
        /* 显式升级、未完成固件会话或上位机进入请求：停在 bootloader，等待串口命令。 */
    } else if (hardware_reset || debugger_attached) {
        BOOT_HW_FAIL_WRITE(0U);
        Boot_JumpToApp();
    } else if (Boot_AppVectorPlausible()) {
        /* 看门狗/软件复位：App 上次未持续运行，累计失败次数。 */
        uint32_t fail_limit = app_was_healthy ? BOOT_FAIL_LIMIT : 1U;
        fail_count = (fail_count < 0xFFFFU) ? (fail_count + 1U) : fail_count;
        BOOT_HW_FAIL_WRITE(fail_count);
        if (fail_count < fail_limit) {
            Boot_JumpToApp();
        }
    }

    for (;;) {
        Boot_IwdgRefresh();   /* 烧录与等待期间同样须喂狗 */
        if (USART2_GetByte(&byte)) {
            Boot_FrameParser(byte);
        }
    }
}
