#ifndef BOOTLOADER_H
#define BOOTLOADER_H

#include <stdint.h>

#define SESSION_MAGIC           0x5345534EUL
#define SWA_CAT_MAGIC           0x53415743UL
#define SWA_TBL_MAGIC           0x53415754UL
#define SWA_CAT_VERSION         1U
#define SWA_TBL_VERSION         1U
#define SWA_NAME_LEN            16U
#define SWA_CAT_MAX             31U
#define SWA_TBL_HEADER_SIZE     92U

#define FW_UPDATE_ID            0x51U
#define FW_UPDATE_ACK           0x81U

#define CMD_START               0x01U
#define CMD_DATA                0x02U
#define CMD_FINISH              0x03U
#define CMD_JUMP                0x04U
#define CMD_STATUS              0x05U
#define CMD_ABORT               0x06U
#define CMD_PROGRESS            0x07U
#define CMD_SWA_INFO            0x08U
#define CMD_SWA_READ            0x09U
#define CMD_SWA_START           0x0AU
#define CMD_SWA_DATA            0x0BU
#define CMD_SWA_FINISH          0x0CU
#define CMD_SWA_CAT_SET         0x0DU
#define CMD_SWA_CAT_GET         0x0EU
#define CMD_SWA_ERASE_ALL       0x0FU

#define SWA_TARGET_APP          0U
#define SWA_TARGET_TABLE        1U
#define SWA_TARGET_STRATEGY     2U

typedef struct {
    uint32_t addr;
    uint32_t size;
    uint32_t crc32;
    uint16_t a_num;
    uint16_t seg_num;
    char name[SWA_NAME_LEN];
} SwaCatEntry_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t seq;
    uint16_t count;
    uint16_t crc16;
    uint32_t program_size;
} SwaCatHeader_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t a_num;
    uint16_t seg_num;
    uint16_t q_shift;
    uint16_t region_num;
    uint16_t name_len;
    uint16_t coeff_bits;
    uint16_t reserved;
    uint32_t m_min_q;
    uint32_t m_max_q;
    uint32_t crc32;
    uint32_t data_size;
    /* off_*：payload 相对偏移（相对表头之后的数据区起点）。 */
    uint32_t off_b;
    uint32_t off_c;
    uint32_t off_lv;
    uint32_t off_seg_lut;
    uint32_t off_lut_off;
    uint32_t off_lut_n;
    uint32_t off_lut_m;
    uint32_t off_lut_a;
    uint32_t n_lut;
    uint32_t total_lut_pts;
    char name[SWA_NAME_LEN];
} SwaTableHeader_t;

#endif
