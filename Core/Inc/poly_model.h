#ifndef POLY_MODEL_H
#define POLY_MODEL_H
#include <stdint.h>

/* 调制比 Q16 无符号定点，1 LSB = 1/65536 */
#define POLY_M_Q       16U
#define POLY_M_ONE     (1UL << POLY_M_Q)
typedef uint32_t poly_m_t;

/* 多项式系数 int32 定点 */
typedef int32_t poly_coeff_t;
#define POLY_COEFF_BITS    32
#define POLY_COEFF_MAX_ABS 55733

/* 角度 Q14 定点，(1 << q_shift) 对应 90 度 */
typedef struct {
    uint16_t a_num;
    uint16_t seg_num;
    uint16_t q_shift;
    const uint16_t *b;
    const poly_coeff_t *c;
    const int8_t *lv;
    /* 0xFF 表示多项式段，其余为 LUT 段序号 */
    const uint8_t *seg_lut;
    const uint16_t *lut_off;
    const uint16_t *lut_n;
    const uint16_t *lut_m;
    const int16_t *lut_a;
} PolyModel_t;

/* Q16 坐标区间，端点由 poly_model_m_min_q / poly_model_m_max_q 映射 */
typedef struct {
    uint16_t start;
    uint16_t end;
    const PolyModel_t *model;
} ModelRegion_t;

/* 系数位宽与字节数一致 */
typedef char poly_coeff_size_check[
    (sizeof(poly_coeff_t) == (POLY_COEFF_BITS / 8)) ? 1 : -1];

extern const poly_m_t poly_model_m_min_q;
extern const poly_m_t poly_model_m_max_q;

#define SWA_CAT_MAGIC           0x53415743UL
#define SWA_TBL_MAGIC           0x53415754UL
#define SWA_CAT_VERSION         1U
#define SWA_TBL_VERSION         1U
#define SWA_NAME_LEN            16U
#define SWA_CAT_MAX             31U
#define SWA_TBL_HEADER_SIZE     92U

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
