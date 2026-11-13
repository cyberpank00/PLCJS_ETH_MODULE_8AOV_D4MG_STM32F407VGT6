/**
  ******************************************************************************
  * @file    aov_math.c
  * @brief   8AOV conversion maths and diagnostics (see aov_math.h).
  ******************************************************************************
  */
#include "aov_math.h"

#include <math.h>

#include "board_pins.h"

#define FINITE(x) (__builtin_isfinite(x))

/* Monotonic-time helpers, wrap-safe for the 32-bit millisecond counter. */
static bool reached(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }
static uint32_t since(uint32_t now, uint32_t t) { return now - t; }

float aom_k_dac_nominal(void) { return BOARD_DAC_VREF_V * BOARD_OUT_GAIN / 65536.0f; }
float aom_k_adc_nominal(void) { return BOARD_ADC_VREF_V * BOARD_RB_RATIO / 1024.0f; }

void aom_cal_defaults(aom_cal_t* c)
{
    for (uint8_t ch = 0u; ch < AOM_CHANNELS; ch++) {
        c->k_dac[ch] = aom_k_dac_nominal();
        c->b_dac[ch] = 0.0f;
        c->k_adc[ch] = aom_k_adc_nominal();
        c->b_adc[ch] = 0.0f;
    }
}

/* ---- setpoint formats ---------------------------------------------------- */
int16_t aom_s7_clamp(int32_t v, bool* clamped)
{
    if (v < 0)          { *clamped = true; return 0; }
    if (v > AOM_S7_MAX) { *clamped = true; return AOM_S7_MAX; }
    *clamped = false;
    return (int16_t)v;
}

float aom_s7_to_v(int16_t s7)
{
    return (float)s7 * 10.0f / (float)AOM_S7_10V;
}

int16_t aom_mv_to_s7(int32_t mv, bool* clamped)
{
    *clamped = false;
    if (mv < 0)          { mv = 0; *clamped = true; }
    if (mv > AOM_MV_MAX) { mv = AOM_MV_MAX; *clamped = true; }
    int32_t s7 = (int32_t)((mv * (int64_t)AOM_S7_10V + 5000) / 10000);
    if (s7 > AOM_S7_MAX) { s7 = AOM_S7_MAX; }
    return (int16_t)s7;
}

int16_t aom_s7_to_mv(int16_t s7)
{
    return (int16_t)(((int32_t)s7 * 10000 + AOM_S7_10V / 2) / AOM_S7_10V);
}

/* ---- DAC code / readback -------------------------------------------------- */
uint16_t aom_code(float u, float k, float b, bool* clamped)
{
    *clamped = false;
    if (!(k > 0.0f) || !FINITE(k) || !FINITE(b) || !FINITE(u)) { return 0u; }
    const float raw = (u - b) / k;
    if (raw < 0.0f) {
        if (u > 0.0f && raw < -0.5f) { *clamped = true; }
        return 0u;
    }
    if (raw > 65535.0f) {
        if (raw > 65535.5f) { *clamped = true; }
        return 65535u;
    }
    return (uint16_t)(raw + 0.5f);
}

float aom_rb_volts(float adc, float k, float b) { return adc * k + b; }

float aom_rb_expected(float u, float k, float b)
{
    return (k > 0.0f) ? (u - b) / k : 0.0f;
}

/* ---- calibration --------------------------------------------------------- */
uint16_t aom_cal_compute(const aom_point_t* p1, const aom_point_t* p2,
                         float* k_dac, float* b_dac, float* k_adc, float* b_adc)
{
    if (!p1->set || !p2->set || p1->code == p2->code || !(fabsf(p2->adc - p1->adc) > 0.5f)) {
        return AOM_CAL_ERR_POINTS;
    }
    const float kd = (p2->u - p1->u) / ((float)p2->code - (float)p1->code);
    const float bd = p1->u - kd * (float)p1->code;
    const float ka = (p2->u - p1->u) / (p2->adc - p1->adc);
    const float ba = p1->u - ka * p1->adc;

    const float kdn = aom_k_dac_nominal(), kan = aom_k_adc_nominal();
    if (!FINITE(kd) || fabsf(kd - kdn) > 0.02f * kdn) { return AOM_CAL_ERR_K_DAC; }
    if (!FINITE(bd) || fabsf(bd) > 0.050f)            { return AOM_CAL_ERR_B_DAC; }
    if (!FINITE(ka) || fabsf(ka - kan) > 0.05f * kan) { return AOM_CAL_ERR_K_ADC; }
    if (!FINITE(ba) || fabsf(ba) > 0.200f)            { return AOM_CAL_ERR_B_ADC; }

    *k_dac = kd; *b_dac = bd; *k_adc = ka; *b_adc = ba;
    return AOM_CAL_OK;
}

/* ---- diagnostics ------------------------------------------------------------ */
void aom_diag_reset(aom_diag_t* d, uint32_t now)
{
    d->state = AOM_ST_NORMAL;
    d->ovl = d->ext = false;
    d->ovl_run = d->ext_run = false;
    d->ovl_t = d->ext_t = now;
    d->blank_until = now;
    d->next_probe = now;
}

void aom_diag_blank(aom_diag_t* d, uint32_t now, uint16_t blank_ms)
{
    const uint32_t until = now + blank_ms;
    if (!aom_diag_blanked(d, now) || (int32_t)(until - d->blank_until) > 0) { d->blank_until = until; }
}

bool aom_diag_blanked(const aom_diag_t* d, uint32_t now)
{
    return !reached(now, d->blank_until);
}

float aom_diag_threshold_v(uint16_t thr_mv, bool calibrated)
{
    const uint16_t t = (!calibrated && thr_mv < 500u) ? 500u : thr_mv;
    return (float)t / 1000.0f;
}

/* Debounced flag: set after the condition held for deb ms, cleared after it
 * was false for deb ms. *run tracks the current state of the condition and
 * *t when it last changed. */
static void debounce(bool cond, bool* flag, bool* run, uint32_t* t, uint32_t now, uint16_t deb)
{
    if (cond != *run) { *run = cond; *t = now; }
    if (since(now, *t) >= deb) { *flag = cond; }
}

bool aom_diag_step(aom_diag_t* d, const aom_diag_cfg_t* c, bool active, uint32_t now,
                   float u_target, float u_rb, float thr_v, bool may_probe)
{
    if (!active) {
        aom_diag_reset(d, now);
        return true;
    }

    /* Tripped: hold 0 V until the next probe. */
    if (d->state == AOM_ST_TRIPPED) {
        if (c->action == 0u) {
            d->state = AOM_ST_NORMAL;
        } else if (may_probe && reached(now, d->next_probe)) {
            d->state = AOM_ST_PROBE;
            d->ovl_run = false;
            d->ovl_t = now;
            aom_diag_blank(d, now, c->blank_ms);
            return true;
        } else {
            /* External voltage is still observable on a 0 V output. */
            if (!aom_diag_blanked(d, now)) {
                debounce(u_rb > thr_v, &d->ext, &d->ext_run, &d->ext_t, now, c->debounce_ms);
            }
            return false;
        }
    }

    if (aom_diag_blanked(d, now)) {
        /* No evaluation; restart both runs at the end of the blanking. */
        d->ovl_run = d->ovl;
        d->ext_run = d->ext;
        d->ovl_t = d->ext_t = now;
        return true;
    }

    const bool ovl_cond = (u_target > thr_v) && (u_rb < u_target - thr_v);
    const bool ext_cond = (u_rb > u_target + thr_v);
    debounce(ext_cond, &d->ext, &d->ext_run, &d->ext_t, now, c->debounce_ms);

    if (d->state == AOM_ST_PROBE) {
        if (ovl_cond != d->ovl_run) { d->ovl_run = ovl_cond; d->ovl_t = now; }
        if (since(now, d->ovl_t) >= c->debounce_ms) {
            if (ovl_cond) {                       /* still overloaded: back to 0 V */
                d->state = AOM_ST_TRIPPED;
                d->ovl = true;
                d->next_probe = now + (uint32_t)c->retry_s * 1000u;
                return false;
            }
            d->state = AOM_ST_NORMAL;             /* recovered */
            d->ovl = false;
        }
        return true;
    }

    debounce(ovl_cond, &d->ovl, &d->ovl_run, &d->ovl_t, now, c->debounce_ms);
    if (d->ovl && c->action == 1u) {
        d->state = AOM_ST_TRIPPED;
        d->next_probe = now + (uint32_t)c->retry_s * 1000u;
        return false;
    }
    return true;
}

/* ---- module-level rules ------------------------------------------------------ */
bool aom_adc_all_rail(const uint16_t raw[AOM_CHANNELS])
{
    for (uint8_t ch = 0u; ch < AOM_CHANNELS; ch++) {
        if (raw[ch] != 0u && raw[ch] != 1023u) { return false; }
    }
    return true;
}

bool aom_adc_suspect(const uint16_t raw[AOM_CHANNELS], const float expected[AOM_CHANNELS])
{
    if (!aom_adc_all_rail(raw)) { return false; }
    for (uint8_t ch = 0u; ch < AOM_CHANNELS; ch++) {
        if (expected[ch] > 8.0f && expected[ch] < 1015.0f) { return true; }
    }
    return false;
}
