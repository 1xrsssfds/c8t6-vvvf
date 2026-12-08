#ifndef POLY_MODEL_H
#define POLY_MODEL_H
#include <stdint.h>

/* ===== 全文件统一定点表达，无任何浮点字段/常量 =====
 * 调制比: Q16 无符号整数, 1 LSB = 1/65536; m_q = round(m * POLY_M_ONE)。
 * 查表坐标: q16 = (m_q - poly_model_m_min_q) * 65533
 *                 / (poly_model_m_max_q - poly_model_m_min_q)。
 * 角度: Q14 定点, (1 << q_shift) 对应 90 度。
 */
#define POLY_M_Q       16U
#define POLY_M_ONE     (1UL << POLY_M_Q)
typedef uint32_t poly_m_t;

/* 系数存储位宽由生成时的实际系数上界自适应选定；.c 中数组一律写成 poly_coeff_t。 */
typedef int16_t poly_coeff_t;
#define POLY_COEFF_BITS    16
#define POLY_COEFF_MAX_ABS 16384

typedef struct {
    uint16_t a_num;
    uint16_t seg_num;
    uint16_t q_shift;
    const uint16_t *b;
    const poly_coeff_t *c;
    const int8_t *lv;
    /* 段类型表(uint8): seg_lut[s]==0xFF 表示该段用多项式 c[]；
     * 否则该段用 LUT 直存，值为其在 lut_off/lut_n 中的段序号(0..254)。
     * 生成端对每段按误差+体积自动择优，不依赖文件名或固定规则。 */
    const uint8_t *seg_lut;
    const uint16_t *lut_off;       /* 每个 LUT 段在池中的起始点下标 */
    const uint16_t *lut_n;         /* 每个 LUT 段的点数 */
    const uint16_t *lut_m;         /* LUT 池：所有点的 Q16 调制比(0..65533) */
    const int16_t *lut_a;          /* LUT 池：所有点的 Q14 角度 [point][a_num] */
} PolyModel_t;

typedef struct {
    /* Q16 coordinates mapped using poly_model_m_min_q / poly_model_m_max_q. */
    uint16_t start;
    uint16_t end;
    const PolyModel_t *model;
} ModelRegion_t;

/* 编译期位宽一致性断言：应用代码若按别的位宽访问系数会触发编译错误。 */
typedef char poly_coeff_size_check[
    (sizeof(poly_coeff_t) == (POLY_COEFF_BITS / 8)) ? 1 : -1];

extern const ModelRegion_t model_regions[];
extern const uint16_t model_region_num;

/* Global modulation-ratio range used to map m_q -> q16 (both pure integers). */
extern const poly_m_t poly_model_m_min_q;
extern const poly_m_t poly_model_m_max_q;

/* ===== switchangle 策略常量: 每个CSV自动生成 ===== */
enum {
    L2Chm3Alt1 = 0,
    L2Chm5Alt1 = 1,
    L2Chm7Alt1 = 2,
    L2Chm9Alt1 = 3,
    SWITCHANGLE_STRAT_NUM
};

/* 本头文件仅描述查表模型数据；应用侧策略常量由应用头文件定义，
 * 不由生成器写入，以保证模型文件可独立复制替换。 */

typedef struct {
    const ModelRegion_t *regions;
    uint16_t num;
    /* Valid modulation-ratio range from this bank's source CSV, in poly_m_t. */
    poly_m_t m_min_q;
    poly_m_t m_max_q;
    /* 策略名字符串(如 "L2Chm3Alt1")，供上位机读取；追加在末尾以保持原有字段偏移。 */
    const char *name;
} SwitchAngleBank_t;

extern const SwitchAngleBank_t switchangle_banks[SWITCHANGLE_STRAT_NUM];
/* enum id -> 名字: switchangle_bank_names[id]，与 switchangle_banks[id].name 一致 */
extern const char *const switchangle_bank_names[SWITCHANGLE_STRAT_NUM];

#endif
