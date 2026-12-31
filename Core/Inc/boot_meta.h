/* boot_meta：bootloader 与 App 共享的 meta 页格式与 Flash 分区计算。
 *
 * 布局（低→高）：bootloader 8K | 固件 | 调制策略 | 开关角表 | 系统页。
 * 系统页 4 页从 Flash 末端向下：session(-1K)、meta(-2K)、cat(-3K)、cfg(-4K)。
 * 全 Flash 仅 bootloader 基址与固件头 0x08002000 为硬地址，
 * 其余边界由 meta 记录与目录扫描推导。
 */
#ifndef BOOT_META_H
#define BOOT_META_H

#include <stdint.h>
#include <stdbool.h>

#define BOOT_META_MAGIC          0x4D455442UL  /* 'B','T','E','M' */
#define BOOT_META_VERSION        2U
#define BOOT_META_SIZE           36U           /* 字段总字节数 */
#define BOOT_FW_HEADER_ADDR      0x08002000UL  /* 固件头，链接脚本与 VTOR 依赖 */
#define BOOT_SYSTEM_PAGES        4U            /* cfg/cat/meta/session 各一页 */
/* 策略区按页擦除直达表区，预留一页覆盖默认策略镜像（896 B）。 */
#define BOOT_STRATEGY_RESERVE_BYTES 1024U
/* meta reserved 标志：二值表示固件是否刚更新（串口更新或 SWD 烧录后修复）。
   1 = 待整理（App 首次启动执行一次性布局整理），0 = 正常；不使用递增计数。 */
#define BOOT_META_FLAG_FW_UPDATED 1UL

/* 板载 Flash 地址区间：容量 = 终止地址 - 起始地址。 */
#define BOOT_FLASH_START_ADDR    0x08000000UL
#define BOOT_FLASH_END_ADDR      0x08020000UL

/* meta 页格式：crc32 覆盖前 32 字节（本字段按零参与）。 */
typedef struct {
    uint32_t magic;
    uint32_t fw_size;
    uint32_t fw_crc32;
    uint32_t strategy_addr;
    uint32_t strategy_size;
    uint32_t strategy_crc32;
    uint32_t version;
    uint32_t reserved;
    uint32_t crc32;
} BootMeta_t;

_Static_assert(sizeof(BootMeta_t) == BOOT_META_SIZE, "BootMeta_t size drift");

/* ---- 分区地址（全部由容量寄存器与 meta 记录推导） ---- */
uint32_t BootMeta_FlashEnd(void);        /* 容量寄存器推得的 Flash 末端 */
uint32_t BootMeta_PageSize(void);
uint32_t BootMeta_AppBase(void);         /* 固件头 0x08002000 */
uint32_t BootMeta_DataEnd(void);         /* 数据区上界 = 末端 - 4 页 */
uint32_t BootMeta_CfgPage(void);         /* 元件参数页 = 末端 - 4 页 */
uint32_t BootMeta_CatPage(void);         /* 目录页 */
uint32_t BootMeta_MetaPage(void);        /* 元数据页 */
uint32_t BootMeta_SessionPage(void);     /* 续传会话页 */

/* ---- meta 页访问 ---- */
void BootMeta_Read(BootMeta_t *meta);
bool BootMeta_PageCrcOk(const BootMeta_t *meta);
/* 固件记录有效：页 CRC、尺寸在数据区内且固件镜像 CRC 匹配。 */
bool BootMeta_FirmwareValid(const BootMeta_t *meta);
/* 擦页重写 meta；写入顺序：数据字段先、crc32 最后。 */
bool BootMeta_Write(const BootMeta_t *meta);
/* 在现有 meta 上更新固件记录，策略记录原样保留；写入即置「固件刚更新」标志。 */
bool BootMeta_WriteFirmware(uint32_t fw_size, uint32_t fw_crc32, uint32_t version);
/* 更新策略记录（addr/size/crc32，size=0 表示清除）；其余字段保留。 */
bool BootMeta_WriteStrategy(uint32_t addr, uint32_t size, uint32_t crc32);
/* reserved 是否带「固件刚更新」标志（仅页 CRC 有效时成立）。 */
bool BootMeta_FwUpdatedPending(void);
/* 清除「固件刚更新」标志并回写 meta；标志未置位时不写 Flash。 */
bool BootMeta_ClearFwUpdated(void);

/* ---- 运行时分区推导 ---- */
/* meta 记录的固件镜像字节数；页无效或无固件时为 0。 */
uint32_t BootMeta_FirmwareSize(void);
/* 固件末端 = 固件头 + align_up(fw_size)；meta 无效时返回 app_base。 */
uint32_t BootMeta_ProgramEnd(void);
/* 策略记录有效时的实际地址与字节数；无效返回 0。地址不要求页对齐。 */
uint32_t BootMeta_StrategyAddr(void);
uint32_t BootMeta_StrategySize(void);
/* 策略区页末端（向上取整到页，保证表不会与策略共享擦除页）；
   策略记录无效时返回为编译期默认策略镜像预留的起点。 */
uint32_t BootMeta_StrategyStart(void);
/* 开关角表分配下界 = 策略区页末端（策略记录无效时为预留起点）。
   目录占用由上位机与 App 侧各自按页校验。 */
uint32_t BootMeta_TableLimit(void);
/* 策略区可用空间 = data_end - strategy_start。 */
uint32_t BootMeta_StrategyRoom(void);

#endif /* BOOT_META_H */