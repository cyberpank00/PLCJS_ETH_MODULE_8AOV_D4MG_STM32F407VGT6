/**
  ******************************************************************************
  * @file    aov_math.h
  * @brief   8AOV conversion maths and per-channel diagnostics (TZ sections
  *          5, 6, 10). Pure C, no HAL: built into the firmware and into the
  *          host tests (tests/).
  ******************************************************************************
  */
#ifndef APPLICATION_AOV_MATH_H
#define APPLICATION_AOV_MATH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AOM_CHANNELS        8u

/* S7-compatible setpoint format (TZ 5.1). */
#define AOM_S7_10V          27648
#define AOM_S7_MAX          32511          /* 11.759 V, top of the over-range   */
#define AOM_MV_MAX          11759          /* the same limit in mV               */

/* Calibration result codes (service register 207, TZ 9.4 / 10). */
#define AOM_CAL_OK          0u
#define AOM_CAL_ERR_STATE   1u   /* not in service mode / bad command order       */
#define AOM_CAL_ERR_POINTS  2u   /* point 1 or 2 missing, or identical            */
#define AOM_CAL_ERR_K_DAC   3u   /* k_dac outside ±2 % of nominal                  */
#define AOM_CAL_ERR_B_DAC   4u   /* |b_dac| > 50 mV                                */
#define AOM_CAL_ERR_K_ADC   5u   /* k_adc outside ±5 % of nominal                  */
#define AOM_CAL_ERR_B_ADC   6u   /* |b_adc| > 200 mV                               */
#define AOM_CAL_ERR_FLASH   7u   /* Flash write failed                             */
#define AOM_CAL_ERR_ARG     8u   /* bad channel / command / value                  */
#define AOM_CAL_BUSY        0xFFFFu

/* Per-channel linear coefficients, V per LSB and V. */
typedef struct {
    float k_dac[AOM_CHANNELS];
    float b_dac[AOM_CHANNELS];
    float k_adc[AOM_CHANNELS];
    float b_adc[AOM_CHANNELS];
} aom_cal_t;

float aom_k_dac_nominal(void);   /* 2.5 · 4.74 / 65536 ≈ 180.8 µV/LSB   */
float aom_k_adc_nominal(void);   /* 5.06 · 133/33 / 1024 ≈ 19.92 mV/LSB */
void  aom_cal_defaults(aom_cal_t* c);

/* ---- setpoint formats ---------------------------------------------------- */
/** Clamp a raw register value to 0..AOM_S7_MAX; *clamped set if it moved. */
int16_t aom_s7_clamp(int32_t v, bool* clamped);
float   aom_s7_to_v(int16_t s7);
int16_t aom_mv_to_s7(int32_t mv, bool* clamped);   /* clamps to 0..11759 mV */
int16_t aom_s7_to_mv(int16_t s7);

/* ---- DAC code / readback -------------------------------------------------- */
/** code = round((U − b) / k), clamped to 0..65535. *clamped is set when the
 *  requested voltage is outside what the channel can produce (raw code above
 *  65535, or below 0 for U > 0; U = 0 at code 0 is the expected zero offset,
 *  TZ 5.2). Returns 0 for a non-positive / non-finite k. */
uint16_t aom_code(float u, float k, float b, bool* clamped);
float    aom_rb_volts(float adc, float k, float b);
/** Expected raw ADC code for an output voltage (for the dead-ADC rule). */
float    aom_rb_expected(float u, float k, float b);

/* ---- two-point calibration (TZ 10) --------------------------------------- */
typedef struct {
    bool     set;
    uint16_t code;    /* raw DAC code                    */
    float    u;       /* measured terminal voltage, V    */
    float    adc;     /* averaged raw ADC code (0..1023) */
} aom_point_t;

/** Compute and validate one channel. Returns AOM_CAL_OK and fills k/b, or an
 *  AOM_CAL_ERR_* code and leaves the outputs untouched. */
uint16_t aom_cal_compute(const aom_point_t* p1, const aom_point_t* p2,
                         float* k_dac, float* b_dac, float* k_adc, float* b_adc);

/* ---- channel diagnostics + overload reaction (TZ 6.2, 6.3) ---------------- */
#define AOM_ST_NORMAL   0u
#define AOM_ST_TRIPPED  1u   /* overload action 1: held at 0 V              */
#define AOM_ST_PROBE    2u   /* overload action 1: setpoint re-applied      */

typedef struct {
    uint16_t thr_mv;        /* threshold, mV                                */
    uint16_t debounce_ms;   /* set / clear filter                           */
    uint16_t blank_ms;      /* after a DAC code change                      */
    uint16_t retry_s;       /* overload retry period                        */
    uint8_t  action;        /* 0 = hold (flag only), 1 = 0 V + retry        */
} aom_diag_cfg_t;

typedef struct {
    uint8_t  state;
    bool     ovl;           /* OVERLOAD flag                                */
    bool     ext;           /* EXT_VOLTAGE flag                             */
    bool     ovl_run, ext_run;     /* condition currently true              */
    uint32_t ovl_t, ext_t;         /* start of the current true/false run   */
    uint32_t blank_until;
    uint32_t next_probe;
} aom_diag_t;

void aom_diag_reset(aom_diag_t* d, uint32_t now);
/** Start blanking (call whenever the applied DAC code changes). */
void aom_diag_blank(aom_diag_t* d, uint32_t now, uint16_t blank_ms);
bool aom_diag_blanked(const aom_diag_t* d, uint32_t now);
/** Effective threshold: max(thr, 500 mV) when the module is not calibrated. */
float aom_diag_threshold_v(uint16_t thr_mv, bool calibrated);

/** One diagnostic step.
 *  @param active   channel enabled, diagnostics enabled, module healthy,
 *                  not in service mode. Inactive resets the state and flags.
 *  @param u_target voltage the channel should output (setpoint/substitute).
 *  @param u_rb     measured terminal voltage.
 *  @param may_probe false while another channel is probing: overload retries
 *                  of different channels must not overlap (TZ 6.3); a due
 *                  probe then waits.
 *  @return true = output u_target, false = hold the channel at 0 V
 *          (overload action 1, tripped). The caller blanks on every change of
 *          the applied code, including the ones this function causes. */
bool aom_diag_step(aom_diag_t* d, const aom_diag_cfg_t* c, bool active, uint32_t now,
                   float u_target, float u_rb, float thr_v, bool may_probe);

/* ---- module-level rules (TZ 9.3, 7.3) -------------------------------------- */
/** True if every raw code is at a rail (0 or 1023). */
bool aom_adc_all_rail(const uint16_t raw[AOM_CHANNELS]);
/** Dead-ADC suspicion: all codes at a rail while at least one channel is
 *  expected well inside the scale. The caller requires it for > 1 s. */
bool aom_adc_suspect(const uint16_t raw[AOM_CHANNELS], const float expected[AOM_CHANNELS]);

/** Saturating 16-bit counter increment. */
static inline uint16_t aom_sat_inc(uint16_t v) { return (v == 0xFFFFu) ? v : (uint16_t)(v + 1u); }

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_AOV_MATH_H */
