/**
  ******************************************************************************
  * @file    aov_module.c
  * @brief   8AOV output logic (see aov_module.h).
  ******************************************************************************
  */
#include "aov_module.h"

#include <math.h>
#include <string.h>

#include "aov_math.h"
#include "board_pins.h"
#include "dac80508.h"
#include "main.h"
#include "mcp3008.h"
#include "settings.h"
#include "stm32f4xx_hal.h"

uint32_t modbus_app_last_request_tick(void);

#define CHECK_PERIOD_MS     100u    /* DAC supervision / re-init attempts (TZ 4.2) */
#define REINIT_TRIES        3u
#define RAIL_OFF_MS         500u    /* one-shot DC/DC restart (TZ 7.3)            */
#define RAIL_SETTLE_MS      10u
#define ADC_DEAD_MS         1000u
#define ADC_SAMPLES         4u

/* ---- state shared with the Modbus task ------------------------------------ */
static volatile int16_t  s_setpoint[AOV_CHANNELS];     /* master S7 value        */
static volatile uint8_t  s_sp_clamped;                 /* bit = last write clamped */
static volatile uint8_t  s_subst;                      /* bit = substitute active  */
static volatile bool     s_params_dirty;
static osThreadId_t      s_task;

/* ---- AO task state ---------------------------------------------------------- */
static uint16_t   s_code[AOV_CHANNELS];       /* applied DAC code (channel order)    */
static int16_t    s_actual[AOV_CHANNELS];     /* applied S7 value                    */
static uint8_t    s_code_clamped;
static uint16_t   s_raw[AOV_CHANNELS];        /* averaged ADC code (rounded)         */
static float      s_raw_f[AOV_CHANNELS];
static aom_diag_t s_diag[AOV_CHANNELS];

static bool       s_dac_ok;
static bool       s_dac_fail;
static bool       s_ana_fail;
static bool       s_dac_comm_fail;
static bool       s_ref_alarm;
static bool       s_adc_fail;
static bool       s_comm_timeout;
static uint8_t    s_reinit_fails;
static uint8_t    s_mismatch;
static bool       s_rail_cycled;
static uint32_t   s_rail_off_at;
static uint8_t    s_rail_phase;       /* 0 none, 1 off, 2 settling */
static uint32_t   s_last_check;
static uint32_t   s_adc_suspect_since;
static bool       s_adc_suspect;
static uint16_t   s_dac_err;
static uint16_t   s_adc_err;

/* ---- calibration / service ----------------------------------------------------- */
static calib_rec_t s_work;            /* coefficients in use (stored or edited) */
static volatile bool     s_svc;
static volatile uint32_t s_svc_touch;
static volatile uint8_t  s_svc_ch;
static volatile uint16_t s_svc_code;
static volatile uint16_t s_svc_sum64;
static volatile uint32_t s_svc_uv;
static volatile uint16_t s_svc_cmd;           /* pending command, 0 = none        */
static volatile uint16_t s_svc_result;
static volatile bool     s_cal_save_pending;
static aom_point_t       s_pt[AOV_CHANNELS][2];

/* ---- helpers ---------------------------------------------------------------------- */
static uint32_t now_ms(void) { return HAL_GetTick(); }

static void wake(void)
{
    if (s_task != NULL) { (void)osThreadFlagsSet(s_task, AOV_TASK_FLAG_WAKE); }
}

static void rail_set(bool on)
{
    HAL_GPIO_WritePin(PVD_CTRL_GPIO_Port, PVD_CTRL_Pin, on ? PVD_CTRL_ON_LEVEL : PVD_CTRL_OFF_LEVEL);
}

static aom_diag_cfg_t diag_cfg(void)
{
    const aov_params_t* p = &settings_get()->par;
    const aom_diag_cfg_t c = { p->thr_mv, p->debounce_ms, p->blank_ms, p->retry_s, (uint8_t)p->ovl_action };
    return c;
}

static void write_code(uint8_t ch, uint16_t code)
{
    dac80508_set_code(BOARD_DAC_MAP[ch], code);
    s_code[ch] = code;
}

static void sample_adc(void)
{
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        const uint16_t sum = mcp3008_read_sum(BOARD_ADC_MAP[ch], ADC_SAMPLES);
        s_raw_f[ch] = (float)sum / (float)ADC_SAMPLES;
        s_raw[ch] = (uint16_t)((sum + ADC_SAMPLES / 2u) / ADC_SAMPLES);
    }
}

static float rb_volts(uint8_t ch)
{
    return aom_rb_volts(s_raw_f[ch], s_work.cal.k_adc[ch], s_work.cal.b_adc[ch]);
}

/* Target S7 value of a channel and whether it is a substitute. */
static int16_t target_s7(uint8_t ch, bool* subst)
{
    const aov_params_t* p = &settings_get()->par;
    *subst = false;
    if ((p->ch_mask & (1u << ch)) == 0u) { return 0; }
    if ((s_subst & (1u << ch)) != 0u)    { *subst = true; return p->subst[ch]; }
    return s_setpoint[ch];
}

/* Full DAC bring-up; on success every channel gets its current target. */
static bool dac_bringup(uint32_t now)
{
    if (!dac80508_init()) { return false; }
    s_dac_ok = true;
    s_mismatch = 0u;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        s_code[ch] = 0u;                              /* soft reset -> zero code */
        aom_diag_reset(&s_diag[ch], now);
        aom_diag_blank(&s_diag[ch], now, settings_get()->par.blank_ms);
    }
    return true;
}

/* Classify a DAC that does not answer (TZ 7.3 without PG_ANA). */
static void classify_dac_down(void)
{
    sample_adc();
    s_ana_fail = aom_adc_all_rail(s_raw);
    s_dac_comm_fail = !s_ana_fail;
}

/* ---- start-up ------------------------------------------------------------------------ */
void aov_early_init(void)
{
    settings_init();
    calib_init();
    s_work = *calib_stored();

    const aov_params_t* p = &settings_get()->par;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) { s_setpoint[ch] = 0; }
    s_subst = (p->start_mode == 1u) ? 0xFFu : 0x00u;

    rail_set(true);
    dac80508_bus_init();
    HAL_Delay(RAIL_SETTLE_MS);          /* POR margin of a freshly powered DAC */
    const uint32_t now = now_ms();
    if (!dac_bringup(now)) {
        classify_dac_down();
        s_dac_ok = false;
    } else {
        aov_tick();                     /* write the start values right away */
    }
    s_last_check = now;
}

void aov_set_task(osThreadId_t task) { s_task = task; }

/* ---- DAC supervision (TZ 4.2) -------------------------------------------------------- */
static void dac_check(uint32_t now)
{
    bool bad = dac80508_read_reg(DAC80508_REG_GAIN) != DAC80508_GAIN_VALUE ||
               dac80508_read_reg(DAC80508_REG_CONFIG) != DAC80508_CONFIG_VALUE ||
               dac80508_read_reg(DAC80508_REG_SYNC) != DAC80508_SYNC_VALUE;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS && !bad; ch++) {
        bad = dac80508_read_reg((uint8_t)(DAC80508_REG_DAC0 + BOARD_DAC_MAP[ch])) != s_code[ch];
    }
    s_ref_alarm = (dac80508_read_reg(DAC80508_REG_STATUS) & DAC80508_STATUS_REF_ALM) != 0u;

    if (!bad) { s_mismatch = 0u; return; }
    s_dac_err = aom_sat_inc(s_dac_err);
    if (++s_mismatch >= REINIT_TRIES) {
        s_dac_ok = false;                 /* full re-initialisation below */
        s_reinit_fails = 0u;
        return;
    }
    /* Rewrite the configuration and every channel. */
    dac80508_write_reg(DAC80508_REG_CONFIG, DAC80508_CONFIG_VALUE);
    dac80508_write_reg(DAC80508_REG_GAIN,   DAC80508_GAIN_VALUE);
    dac80508_write_reg(DAC80508_REG_SYNC,   DAC80508_SYNC_VALUE);
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) { write_code(ch, s_code[ch]); }
    (void)now;
}

static void dac_recover(uint32_t now)
{
    if (s_rail_phase == 1u) {                         /* DC/DC held off */
        if ((now - s_rail_off_at) < RAIL_OFF_MS) { return; }
        rail_set(true);
        s_rail_phase = 2u;
        s_rail_off_at = now;
        return;
    }
    if (s_rail_phase == 2u) {
        if ((now - s_rail_off_at) < RAIL_SETTLE_MS) { return; }
        s_rail_phase = 0u;
    }
    if (dac_bringup(now)) {
        s_dac_fail = s_ana_fail = s_dac_comm_fail = false;
        s_reinit_fails = 0u;
        return;
    }
    classify_dac_down();
    if (s_reinit_fails < 0xFFu) { s_reinit_fails++; }
    if (s_reinit_fails >= REINIT_TRIES) {
        s_dac_fail = true;
        if (!s_rail_cycled) {                         /* once per boot */
            s_rail_cycled = true;
            rail_set(false);
            s_rail_phase = 1u;
            s_rail_off_at = now;
        }
    }
}

/* ---- service commands (run in the AO task) ------------------------------------------- */
static void service_command(uint16_t cmd)
{
    const uint8_t ch = s_svc_ch;
    if (!s_svc) { s_svc_result = AOM_CAL_ERR_STATE; return; }
    switch (cmd) {
    case 1u:
    case 2u: {
        aom_point_t* p = &s_pt[ch][cmd - 1u];
        p->code = s_svc_code;
        p->u    = (float)(int32_t)s_svc_uv / 1.0e6f;
        p->adc  = (float)mcp3008_read_sum(BOARD_ADC_MAP[ch], 64u) / 64.0f;
        p->set  = true;
        s_svc_result = AOM_CAL_OK;
        break;
    }
    case 3u: {
        float kd, bd, ka, ba;
        const uint16_t r = aom_cal_compute(&s_pt[ch][0], &s_pt[ch][1], &kd, &bd, &ka, &ba);
        if (r == AOM_CAL_OK) {
            s_work.cal.k_dac[ch] = kd; s_work.cal.b_dac[ch] = bd;
            s_work.cal.k_adc[ch] = ka; s_work.cal.b_adc[ch] = ba;
        }
        s_svc_result = r;
        break;
    }
    case 4u:
        s_svc_result = AOM_CAL_BUSY;
        s_cal_save_pending = true;
        break;
    case 5u:
        s_work.cal = calib_stored()->cal;
        s_work.serial = calib_stored()->serial;
        s_work.date = calib_stored()->date;
        memset(s_pt, 0, sizeof(s_pt));
        s_svc_result = AOM_CAL_OK;
        break;
    default:
        s_svc_result = AOM_CAL_ERR_ARG;
        break;
    }
}

/* ---- the task body ------------------------------------------------------------------- */
void aov_tick(void)
{
    const uint32_t now = now_ms();
    const aov_params_t* p = &settings_get()->par;

    if (s_svc && (now - s_svc_touch) > AOV_SVC_TIMEOUT_MS) { s_svc = false; }
    const uint16_t cmd = s_svc_cmd;
    if (cmd != 0u) { s_svc_cmd = 0u; }

    /* DAC down: retry every 100 ms (TZ 4.2 / 7.3). */
    if (!s_dac_ok) {
        if ((now - s_last_check) >= CHECK_PERIOD_MS || s_rail_phase != 0u) {
            s_last_check = now;
            dac_recover(now);
        }
        if (!s_dac_ok) {
            if (cmd != 0u) { s_svc_result = AOM_CAL_ERR_STATE; }
            return;
        }
    }

    /* Comms loss (TZ 7.2): any request restarts the timer. */
    if (p->timeout_ms != 0u && !s_svc) {
        const bool lost = (now - modbus_app_last_request_tick()) > p->timeout_ms;
        if (lost && !s_comm_timeout && p->loss_mode == 1u) { s_subst = 0xFFu; }
        s_comm_timeout = lost;
    } else {
        s_comm_timeout = false;
    }

    /* Setpoints -> codes, with diagnostics deciding overload trips. */
    const aom_diag_cfg_t dc = diag_cfg();
    const bool calibrated = (calib_state() == CALIB_OK);
    const float thr = aom_diag_threshold_v(p->thr_mv, calibrated);
    const bool module_ok = s_dac_ok && !s_adc_fail;
    uint8_t clamped = 0u;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        uint16_t code;
        if (s_svc) {
            code = (ch == s_svc_ch) ? s_svc_code : s_code[ch];
            s_actual[ch] = 0;
            aom_diag_reset(&s_diag[ch], now);
        } else {
            bool subst;
            const int16_t s7 = target_s7(ch, &subst);
            const float u = aom_s7_to_v(s7);
            bool cl;
            code = aom_code(u, s_work.cal.k_dac[ch], s_work.cal.b_dac[ch], &cl);
            if (cl) { clamped |= (uint8_t)(1u << ch); }
            const bool enabled = (p->ch_mask & (1u << ch)) != 0u;
            const bool active = enabled && (p->diag_mask & (1u << ch)) != 0u && module_ok;
            if (!aom_diag_step(&s_diag[ch], &dc, active, now, u, rb_volts(ch), thr)) { code = 0u; }
            s_actual[ch] = (code == 0u && s7 != 0) ? 0 : s7;
        }
        if (code != s_code[ch]) {
            write_code(ch, code);
            aom_diag_blank(&s_diag[ch], now, p->blank_ms);
        }
    }
    s_code_clamped = clamped;

    /* Readback (TZ 6.1): 8 channels × 4 samples per tick. */
    sample_adc();

    if (cmd != 0u) { service_command(cmd); }
    if (s_svc) { s_svc_sum64 = mcp3008_read_sum(BOARD_ADC_MAP[s_svc_ch], 64u); }

    /* Dead-ADC rule (TZ 9.3). */
    float expected[AOV_CHANNELS];
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        const float u = (float)s_code[ch] * s_work.cal.k_dac[ch] + s_work.cal.b_dac[ch];
        expected[ch] = aom_rb_expected(u, s_work.cal.k_adc[ch], s_work.cal.b_adc[ch]);
    }
    const bool suspect = aom_adc_suspect(s_raw, expected);
    if (suspect && !s_adc_suspect) { s_adc_suspect_since = now; }
    s_adc_suspect = suspect;
    s_adc_fail = suspect && (now - s_adc_suspect_since) > ADC_DEAD_MS;

    /* DAC supervision every 100 ms. */
    if ((now - s_last_check) >= CHECK_PERIOD_MS) {
        s_last_check = now;
        if (suspect) { s_adc_err = aom_sat_inc(s_adc_err); }
        dac_check(now);
    }
    if (s_params_dirty) { s_params_dirty = false; }
}

/* ---- LEDs --------------------------------------------------------------------------- */
static GPIO_TypeDef* const kLedPort[AOV_CHANNELS] = {
    AO0_STAT_GPIO_Port, AO1_STAT_GPIO_Port, AO2_STAT_GPIO_Port, AO3_STAT_GPIO_Port,
    AO4_STAT_GPIO_Port, AO5_STAT_GPIO_Port, AO6_STAT_GPIO_Port, AO7_STAT_GPIO_Port,
};
static const uint16_t kLedPin[AOV_CHANNELS] = {
    AO0_STAT_Pin, AO1_STAT_Pin, AO2_STAT_Pin, AO3_STAT_Pin,
    AO4_STAT_Pin, AO5_STAT_Pin, AO6_STAT_Pin, AO7_STAT_Pin,
};

void aov_led_tick(uint16_t period_ms)
{
    static uint16_t t;
    t = (uint16_t)((t + period_ms) % 1000u);
    const bool slow = t < 500u, fast = (t % 250u) < 125u;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        const uint16_t st = aov_ch_status(ch);
        bool on;
        if ((st & AOV_CH_DISABLED) != 0u)                                              { on = false; }
        else if ((st & (AOV_CH_NOT_VALID | AOV_CH_OVERLOAD | AOV_CH_EXT_VOLTAGE)) != 0u) { on = fast; }
        else if ((st & AOV_CH_SUBSTITUTE) != 0u || s_svc)                               { on = slow; }
        else                                                                            { on = true; }
        HAL_GPIO_WritePin(kLedPort[ch], kLedPin[ch], on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

/* ---- Modbus side ------------------------------------------------------------------- */
void aov_set_setpoint_s7(uint8_t ch, int32_t s7)
{
    if (ch >= AOV_CHANNELS) { return; }
    bool cl;
    s_setpoint[ch] = aom_s7_clamp(s7, &cl);
    s_sp_clamped = cl ? (uint8_t)(s_sp_clamped | (1u << ch)) : (uint8_t)(s_sp_clamped & ~(1u << ch));
    s_subst &= (uint8_t)~(1u << ch);
    wake();
}

void aov_set_setpoint_mv(uint8_t ch, int32_t mv)
{
    if (ch >= AOV_CHANNELS) { return; }
    bool cl;
    const int16_t s7 = aom_mv_to_s7(mv, &cl);
    s_setpoint[ch] = s7;
    s_sp_clamped = cl ? (uint8_t)(s_sp_clamped | (1u << ch)) : (uint8_t)(s_sp_clamped & ~(1u << ch));
    s_subst &= (uint8_t)~(1u << ch);
    wake();
}

int16_t aov_get_setpoint_s7(uint8_t ch) { return (ch < AOV_CHANNELS) ? s_setpoint[ch] : 0; }

void aov_params_changed(void)
{
    s_params_dirty = true;
    wake();
}

int16_t aov_readback_mv(uint8_t ch)
{
    if (ch >= AOV_CHANNELS) { return 0; }
    const float mv = rb_volts(ch) * 1000.0f;
    if (!(mv > -32767.0f)) { return -32767; }
    if (mv > 32767.0f) { return 32767; }
    return (int16_t)lrintf(mv);
}

int16_t aov_actual_s7(uint8_t ch) { return (ch < AOV_CHANNELS) ? s_actual[ch] : 0; }

uint16_t aov_ch_status(uint8_t ch)
{
    if (ch >= AOV_CHANNELS) { return 0u; }
    const uint8_t bit = (uint8_t)(1u << ch);
    const aov_params_t* p = &settings_get()->par;
    uint16_t st = 0u;
    if (s_diag[ch].ovl) { st |= AOV_CH_OVERLOAD; }
    if (s_diag[ch].ext) { st |= AOV_CH_EXT_VOLTAGE; }
    if (((s_sp_clamped | s_code_clamped) & bit) != 0u) { st |= AOV_CH_CLAMPED; }
    if ((s_subst & bit) != 0u && (p->ch_mask & bit) != 0u) { st |= AOV_CH_SUBSTITUTE; }
    if ((p->ch_mask & bit) == 0u) { st |= AOV_CH_DISABLED; }
    if (!s_dac_ok || s_ana_fail || s_dac_fail) { st |= AOV_CH_NOT_VALID; }
    if (aom_diag_blanked(&s_diag[ch], now_ms())) { st |= AOV_CH_BLANKED; }
    return st;
}

uint16_t aov_mod_status(void)
{
    uint16_t st = 0u;
    if (s_ana_fail)      { st |= AOV_MOD_ANA_POWER_FAIL; }
    if (s_dac_comm_fail) { st |= AOV_MOD_DAC_COMM_FAIL; }
    if (s_dac_fail)      { st |= AOV_MOD_DAC_FAIL; }
    if (s_ref_alarm)     { st |= AOV_MOD_DAC_REF_ALARM; }
    if (s_adc_fail)      { st |= AOV_MOD_ADC_COMM_FAIL; }
    if (calib_state() != CALIB_OK)       { st |= AOV_MOD_NOT_CALIBRATED; }
    if (calib_state() == CALIB_CRC_ERROR) { st |= AOV_MOD_CAL_CRC_ERROR; }
    if (s_comm_timeout)  { st |= AOV_MOD_COMM_TIMEOUT; }
    if (settings_param_error()) { st |= AOV_MOD_PARAM_CRC_ERROR; }
    if (s_svc)           { st |= AOV_MOD_SERVICE; }

    bool any = (st & (uint16_t)~(AOV_MOD_NOT_CALIBRATED | AOV_MOD_SERVICE)) != 0u;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        if ((aov_ch_status(ch) & (AOV_CH_OVERLOAD | AOV_CH_EXT_VOLTAGE)) != 0u) { any = true; }
    }
    if (any) { st |= AOV_MOD_ANY_ERROR; }
    return st;
}

uint16_t aov_dac_errors(void) { return s_dac_err; }
uint16_t aov_adc_errors(void) { return s_adc_err; }
uint16_t aov_dac_code(uint8_t ch) { return (ch < AOV_CHANNELS) ? s_code[ch] : 0u; }
uint16_t aov_adc_raw(uint8_t ch) { return (ch < AOV_CHANNELS) ? s_raw[ch] : 0u; }
uint32_t aov_cal_date(void) { return calib_stored()->date; }
uint32_t aov_cal_serial(void) { return calib_stored()->serial; }

/* ---- service registers ---------------------------------------------------------------- */
uint16_t aov_service_read(uint16_t addr)
{
    s_svc_touch = now_ms();
    switch (addr) {
    case AOV_SVC_KEY:       return s_svc ? AOV_SVC_KEY_MAGIC : 0u;
    case AOV_SVC_CHANNEL:   return s_svc_ch;
    case AOV_SVC_DAC_CODE:  return s_svc_code;
    case AOV_SVC_ADC_SUM64: return s_svc_sum64;
    case AOV_SVC_U_UV_HI:   return (uint16_t)(s_svc_uv >> 16);
    case AOV_SVC_U_UV_LO:   return (uint16_t)(s_svc_uv & 0xFFFFu);
    case AOV_SVC_COMMAND:   return 0u;
    case AOV_SVC_RESULT:    return s_svc_result;
    case AOV_SVC_SERIAL_HI: return (uint16_t)(s_work.serial >> 16);
    case AOV_SVC_SERIAL_LO: return (uint16_t)(s_work.serial & 0xFFFFu);
    case AOV_SVC_DATE_HI:   return (uint16_t)(s_work.date >> 16);
    case AOV_SVC_DATE_LO:   return (uint16_t)(s_work.date & 0xFFFFu);
    default:                return 0u;
    }
}

bool aov_service_write(uint16_t addr, uint16_t v)
{
    s_svc_touch = now_ms();
    switch (addr) {
    case AOV_SVC_KEY:
        if (v == AOV_SVC_KEY_MAGIC && !s_svc) {
            s_svc_code = s_code[s_svc_ch];
            s_svc = true;
        } else if (v != AOV_SVC_KEY_MAGIC) {
            s_svc = false;
        }
        break;
    case AOV_SVC_CHANNEL:
        if (v >= AOV_CHANNELS) { return false; }
        s_svc_ch = (uint8_t)v;
        s_svc_code = s_code[v];
        break;
    case AOV_SVC_DAC_CODE:
        if (!s_svc) { return false; }
        s_svc_code = v;
        break;
    case AOV_SVC_U_UV_HI: s_svc_uv = (s_svc_uv & 0x0000FFFFu) | ((uint32_t)v << 16); break;
    case AOV_SVC_U_UV_LO: s_svc_uv = (s_svc_uv & 0xFFFF0000u) | v; break;
    case AOV_SVC_COMMAND:
        if (v < 1u || v > 5u) { return false; }
        if (s_cal_save_pending) { s_svc_result = AOM_CAL_BUSY; return true; }
        s_svc_result = AOM_CAL_BUSY;
        s_svc_cmd = v;
        break;
    case AOV_SVC_SERIAL_HI: if (!s_svc) { return false; } s_work.serial = (s_work.serial & 0xFFFFu) | ((uint32_t)v << 16); break;
    case AOV_SVC_SERIAL_LO: if (!s_svc) { return false; } s_work.serial = (s_work.serial & 0xFFFF0000u) | v; break;
    case AOV_SVC_DATE_HI:   if (!s_svc) { return false; } s_work.date = (s_work.date & 0xFFFFu) | ((uint32_t)v << 16); break;
    case AOV_SVC_DATE_LO:   if (!s_svc) { return false; } s_work.date = (s_work.date & 0xFFFF0000u) | v; break;
    default:
        return false;   /* 203, 207: read-only */
    }
    wake();
    return true;
}

bool aov_take_pending_cal_save(calib_rec_t* out)
{
    if (!s_cal_save_pending) { return false; }
    *out = s_work;
    return true;
}

void aov_cal_save_done(bool ok)
{
    s_cal_save_pending = false;
    s_svc_result = ok ? AOM_CAL_OK : AOM_CAL_ERR_FLASH;
}
