#ifndef POLY_MODEL_H
#define POLY_MODEL_H
#include <stdint.h>

typedef struct {
    /* Valid modulation-ratio range from the source CSV. */
    float m_min;
    float m_max;
    uint16_t a_num;
    uint16_t seg_num;
    uint16_t q_shift;
    const uint16_t *b;
    const int32_t *c;
    const int8_t *lv;
} PolyModel_t;

typedef struct {
    /* Q16 coordinates mapped using poly_model_m_min / poly_model_m_max. */
    uint16_t start;
    uint16_t end;
    const PolyModel_t *model;
} ModelRegion_t;

extern const ModelRegion_t model_regions[];
extern const uint16_t model_region_num;

/* Shared range used to map modulation ratio to the Q16 region coordinates.
 * q16 = (m - poly_model_m_min) / (poly_model_m_max - poly_model_m_min) * 65535.
 */
extern const float poly_model_m_min;
extern const float poly_model_m_max;

/* ===== switchangle 策略常量: 每个CSV自动生成, main.c 直接 N=L2Chm11Alt1 ===== */
enum {
    L2Chm3Alt1 = 0,
    L2Chm5Alt1 = 1,
    L2Chm7Alt1 = 2,
    L2Chm9Alt1 = 3,
    SWITCHANGLE_STRAT_NUM
};

typedef struct {
    const ModelRegion_t *regions;
    uint16_t num;
    /* Valid modulation-ratio range from this bank's source CSV. */
    float m_min;
    float m_max;
} SwitchAngleBank_t;

extern const SwitchAngleBank_t switchangle_banks[SWITCHANGLE_STRAT_NUM];

#endif
