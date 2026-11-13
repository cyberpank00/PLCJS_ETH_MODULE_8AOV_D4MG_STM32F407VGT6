/**
  ******************************************************************************
  * @file    aov_module.c
  * @brief   8AOV output logic (see aov_module.h), TZ revision 2.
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

#define ID_PERIOD_MS        20u     /* DEVICE_ID poll while up (TZ 4.2)            */
#define ID_BAD_LIMIT        2u      /* 2 bad reads in a row -> ANA_POWER_FAIL       */
#define CHECK_PERIOD_MS     100u    /* register check / ID poll while down          */
#define ID_GOOD_LIMIT       2u      /* 2 good reads in a row -> re-initialise       */
#define MISMATCH_LIMIT      3u
#define DOWN_RESTART_MS     1000u   /* DAC silent this long -> restart the DC/DC     */
#define RESTART_SPACING_MS  5000u   /* at most one restart per 5 s                  */
#define RESTART_FAIL_LIMIT  3u      /* restarts without an answer -> DAC_FAIL       */
#define RAIL_OFF_MS         500u
#define RAIL_SETTLE_MS      50u     /* DC/DC + LDO start-up (TZ 4.1 step 1)         */
#define ADC_DEAD_MS         1000u
#define ADC_SAMPLES         4u

/* ---- state shared with the Modbus task ------------------------------------ */
static volatile int16_t  s_setpoint[AOV_CHANNELS];     /* master S7 value          */
static volatile uint8_t  s_sp_clamped;                 /* bit = last write clamped */
static volatile uint8_t  s_subst;                      /* bit = substitute active  */
static volatile bool     s_restart_req;                /* service command 6        */
static osThreadId_t      s_task;

/* ---- AO task state ---------------------------------------------------------- */
static uint16_t   s_code[AOV_CHANNELS];       /* applied DAC code (channel order)    */
static int16_t    s_actual[AOV_CHANNELS];     /* applied S7 value                    */
static uint8_t    s_code_clamped;
static uint16_t   s_raw[AOV_CHANNELS];        /* averaged ADC code (rounded)         */
static float      s_raw_f[AOV_CHANNELS];
static aom_diag_t s_diag[AOV_CHANNELS];

static bool       s_dac_ok;           /* DAC answers and is configured             */
static bool       s_ana_fail;         /* DAC silent: no analog power (TZ 7.3)      */
static bool       s_dac_comm_fail;    /* an initialisation attempt failed          */
static bool       s_dac_fail;         /* re-init / DC/DC restarts did not help     */
static bool       s_ref_alarm;
static bool       s_adc_fail;
static bool       s_comm_timeout;
static uint8_t    s_id_bad, s_id_good, s_mismatch, s_restart_fails;
static uint32_t   s_last_id, s_last_check, s_down_since, s_last_restart;
static bool       s_restarted_once;
static uint8_t    s_rail_phase;       /* 0 none, 1 off, 2 settling                 */
static uint32_t   s_rail_t;
static uint32_t   s_adc_suspect_since;
static bool       s_adc_suspect;
static uint16_t   s_dac_err, s_adc_err, s_restarts;

/* ---- calibration / service ----------------------------------------------------- */
static calib_rec_t s_work;            /* coefficients in use (stored or edited) */
static volatile bool     s_svc;
static volatile uint32_t s_svc_touch;
static volatile uint8_t  s_svc_ch;
static volatile uint16_t s_svc_code;
static volatile uint32_t s_svc_sum64;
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
static int16_t target_s7(uint8_t ch)
{
    const aov_params_t* p = &settings_get()->par;
    if ((p->ch_mask & (1u << ch)) == 0u) { return 0; }
    if ((s_subst & (1u << ch)) != 0u)    { return p->subst[ch]; }
    return s_setpoint[ch];
}

/* Full DAC initialisation (TZ 4.1); on success every channel starts from
 * zero code and the next tick writes the current targets with blanking. */
static bool dac_bringup(uint32_t now)
{
    if (!dac80508_init()) {
        s_dac_comm_fail = true;
        return false;
    }
    s_dac_ok = true;
    s_ana_fail = s_dac_comm_fail = s_dac_fail = false;
    s_id_bad = s_id_good = s_mismatch = s_restart_fails = 0u;
    s_last_id = s_last_check = now;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        s_code[ch] = 0u;                              /* soft reset -> zero code */
        aom_diag_reset(&s_diag[ch], now);
        aom_diag_blank(&s_diag[ch], now, settings_get()->par.blank_ms);
    }
    return true;
}

static void go_down(uint32_t now)
{
    s_dac_ok = false;
    s_ana_fail = true;
    s_down_since = now;
    s_id_good = 0u;
    s_last_check = now;
}

static void start_restart(uint32_t now)
{
    rail_set(false);
    s_rail_phase = 1u;
    s_rail_t = now;
    s_last_restart = now;
    s_restarted_once = true;
    s_restarts = aom_sat_inc(s_restarts);
    if (s_dac_ok) { go_down(now); }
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
    /* >= 50 ms after the DC/DC came up (TZ 4.1): it starts with the board on a
     * cold boot and stays on across an MCU reset, so wait until 50 ms after
     * reset — still well inside the 200 ms start-up budget (TZ 7.1). */
    while (now_ms() < RAIL_SETTLE_MS) { }
    const uint32_t now = now_ms();
    if (dac_bringup(now)) {
        aov_tick();                     /* write the start values right away */
    } else {
        go_down(now);
    }
}

void aov_set_task(osThreadId_t task) { s_task = task; }

/* ---- DAC supervision while up (TZ 4.2, 7.3) ------------------------------------------ */
static void dac_supervise(uint32_t now)
{
    /* DEVICE_ID every 20 ms: the analog-power indicator. */
    if ((now - s_last_id) >= ID_PERIOD_MS) {
        s_last_id = now;
        if (dac80508_id_ok()) {
            s_id_bad = 0u;
        } else if (++s_id_bad >= ID_BAD_LIMIT) {
            s_dac_err = aom_sat_inc(s_dac_err);
            go_down(now);
            return;
        }
    }
    if ((now - s_last_check) < CHECK_PERIOD_MS) { return; }
    s_last_check = now;

    bool bad = dac80508_read_reg(DAC80508_REG_GAIN) != DAC80508_GAIN_VALUE ||
               dac80508_read_reg(DAC80508_REG_CONFIG) != DAC80508_CONFIG_VALUE ||
               dac80508_read_reg(DAC80508_REG_SYNC) != DAC80508_SYNC_VALUE;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS && !bad; ch++) {
        bad = dac80508_read_reg((uint8_t)(DAC80508_REG_DAC0 + BOARD_DAC_MAP[ch])) != s_code[ch];
    }
    s_ref_alarm = (dac80508_read_reg(DAC80508_REG_STATUS) & DAC80508_STATUS_REF_ALM) != 0u;

    if (!bad) { s_mismatch = 0u; return; }
    s_dac_err = aom_sat_inc(s_dac_err);
    if (++s_mismatch >= MISMATCH_LIMIT) {
        if (!dac_bringup(now)) {          /* re-initialisation failed */
            s_dac_fail = true;
            go_down(now);
        }
        return;
    }
    dac80508_write_reg(DAC80508_REG_CONFIG, DAC80508_CONFIG_VALUE);
    dac80508_write_reg(DAC80508_REG_GAIN,   DAC80508_GAIN_VALUE);
    dac80508_write_reg(DAC80508_REG_SYNC,   DAC80508_SYNC_VALUE);
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) { write_code(ch, s_code[ch]); }
}

/* ---- recovery while the DAC is silent (TZ 7.3) --------------------------------------- */
static void dac_recover(uint32_t now)
{
    if (s_rail_phase == 1u) {                         /* DC/DC held off */
        if ((now - s_rail_t) < RAIL_OFF_MS) { return; }
        rail_set(true);
        s_rail_phase = 2u;
        s_rail_t = now;
        return;
    }
    if (s_rail_phase == 2u) {                         /* DC/DC + LDO start-up */
        if ((now - s_rail_t) < RAIL_SETTLE_MS) { return; }
        s_rail_phase = 0u;
        s_down_since = now;                           /* restart the 1 s window */
        s_last_check = now - CHECK_PERIOD_MS;         /* poll at once */
    }
    if ((now - s_last_check) < CHECK_PERIOD_MS) { return; }
    s_last_check = now;

    if (dac80508_id_ok()) {
        if (++s_id_good >= ID_GOOD_LIMIT && dac_bringup(now)) { return; }
    } else {
        s_id_good = 0u;
    }

    /* Silent for > 1 s: restart the DC/DC, at most once per 5 s. */
    if ((now - s_down_since) > DOWN_RESTART_MS &&
        (!s_restarted_once || (now - s_last_restart) >= RESTART_SPACING_MS)) {
        if (s_restart_fails < 0xFFu) { s_restart_fails++; }
        if (s_restart_fails > RESTART_FAIL_LIMIT) { s_dac_fail = true; }
        start_restart(now);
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
        if (!s_dac_ok) { s_svc_result = AOM_CAL_ERR_STATE; break; }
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
    uint16_t cmd = s_svc_cmd;
    if (cmd != 0u) { s_svc_cmd = 0u; }

    /* Service command 6: DC/DC restart (also how TZ 12 #10 simulates a loss). */
    if (cmd == 6u) {
        cmd = 0u;
        if (s_rail_phase == 0u) { start_restart(now); }
        s_svc_result = AOM_CAL_OK;
    }
    if (s_restart_req) {
        s_restart_req = false;
        if (s_rail_phase == 0u) { start_restart(now); }
    }

    /* Comms loss (TZ 7.2): any request restarts the timer. */
    if (p->timeout_ms != 0u && !s_svc) {
        const bool lost = (now - modbus_app_last_request_tick()) > p->timeout_ms;
        if (lost && !s_comm_timeout && p->loss_mode == 1u) { s_subst = 0xFFu; }
        s_comm_timeout = lost;
    } else {
        s_comm_timeout = false;
    }

    /* DAC silent: no ADC polling, no diagnostics, only the recovery path. */
    if (!s_dac_ok) {
        dac_recover(now);
        if (!s_dac_ok) {
            if (cmd != 0u) { s_svc_result = AOM_CAL_ERR_STATE; }
            return;
        }
    }

    /* Setpoints -> codes, with diagnostics deciding overload trips. Only one
     * channel may probe after an overload at a time (TZ 6.3). */
    const aom_diag_cfg_t dc = diag_cfg();
    const bool calibrated = (calib_state() == CALIB_OK);
    const float thr = aom_diag_threshold_v(p->thr_mv, calibrated);
    const bool module_ok = !s_adc_fail;
    bool probing = false;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        if (s_diag[ch].state == AOM_ST_PROBE) { probing = true; }
    }
    uint8_t clamped = 0u;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        uint16_t code;
        if (s_svc) {
            code = (ch == s_svc_ch) ? s_svc_code : s_code[ch];
            s_actual[ch] = 0;
            aom_diag_reset(&s_diag[ch], now);
        } else {
            const int16_t s7 = target_s7(ch);
            const float u = aom_s7_to_v(s7);
            bool cl;
            code = aom_code(u, s_work.cal.k_dac[ch], s_work.cal.b_dac[ch], &cl);
            if (cl) { clamped |= (uint8_t)(1u << ch); }
            const bool enabled = (p->ch_mask & (1u << ch)) != 0u;
            const bool active = enabled && (p->diag_mask & (1u << ch)) != 0u && module_ok;
            const uint8_t before = s_diag[ch].state;
            if (!aom_diag_step(&s_diag[ch], &dc, active, now, u, rb_volts(ch), thr, !probing)) { code = 0u; }
            if (before != AOM_ST_PROBE && s_diag[ch].state == AOM_ST_PROBE) { probing = true; }
            s_actual[ch] = (code == 0u) ? 0 : s7;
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

    /* Dead-ADC rule (TZ 9.3): the DAC answers, every ADC code sits at a rail. */
    float expected[AOV_CHANNELS];
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        const float u = (float)s_code[ch] * s_work.cal.k_dac[ch] + s_work.cal.b_dac[ch];
        expected[ch] = aom_rb_expected(u, s_work.cal.k_adc[ch], s_work.cal.b_adc[ch]);
    }
    const bool suspect = aom_adc_suspect(s_raw, expected);
    if (suspect && !s_adc_suspect) { s_adc_suspect_since = now; }
    if (suspect && (now - s_last_check) >= CHECK_PERIOD_MS) { s_adc_err = aom_sat_inc(s_adc_err); }
    s_adc_suspect = suspect;
    s_adc_fail = suspect && (now - s_adc_suspect_since) > ADC_DEAD_MS;

    dac_supervise(now);
}

/* ---- LEDs (TZ 7.5) ------------------------------------------------------------------ */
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
    t = (uint16_t)((t + period_ms) % 2000u);
    const bool blink2hz  = (t % 500u) < 250u;       /* fault, and power fail (all in phase) */
    const bool blink05hz = t < 1000u;               /* substitute value / service           */
    const bool power_bad = s_ana_fail || s_dac_fail;
    for (uint8_t ch = 0u; ch < AOV_CHANNELS; ch++) {
        const uint16_t st = aov_ch_status(ch);
        bool on;
        if (power_bad)                                                   { on = blink2hz; }
        else if ((st & AOV_CH_DISABLED) != 0u)                           { on = false; }
        else if ((st & (AOV_CH_OVERLOAD | AOV_CH_EXT_VOLTAGE)) != 0u)    { on = blink2hz; }
        else if ((st & AOV_CH_SUBSTITUTE) != 0u || s_svc)                { on = blink05hz; }
        else                                                             { on = true; }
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
    s_setpoint[ch] = aom_mv_to_s7(mv, &cl);
    s_sp_clamped = cl ? (uint8_t)(s_sp_clamped | (1u << ch)) : (uint8_t)(s_sp_clamped & ~(1u << ch));
    s_subst &= (uint8_t)~(1u << ch);
    wake();
}

int16_t aov_get_setpoint_s7(uint8_t ch) { return (ch < AOV_CHANNELS) ? s_setpoint[ch] : 0; }

void aov_params_changed(void) { wake(); }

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
    if (calib_state() != CALIB_OK)        { st |= AOV_MOD_NOT_CALIBRATED; }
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
uint16_t aov_restarts(void)   { return s_restarts; }
uint16_t aov_dac_code(uint8_t ch) { return (ch < AOV_CHANNELS) ? s_code[ch] : 0u; }
uint16_t aov_adc_raw(uint8_t ch) { return (ch < AOV_CHANNELS) ? s_raw[ch] : 0u; }
uint32_t aov_cal_date(void) { return calib_stored()->date; }
uint32_t aov_cal_serial(void) { return calib_stored()->serial; }

/* ---- service registers ---------------------------------------------------------------- */
uint16_t aov_service_read(uint16_t addr)
{
    s_svc_touch = now_ms();
    switch (addr) {
    case AOV_SVC_KEY:        return s_svc ? AOV_SVC_KEY_MAGIC : 0u;
    case AOV_SVC_CHANNEL:    return s_svc_ch;
    case AOV_SVC_DAC_CODE:   return s_svc_code;
    case AOV_SVC_ADC_SUM_HI: return (uint16_t)(s_svc_sum64 >> 16);
    case AOV_SVC_ADC_SUM_LO: return (uint16_t)(s_svc_sum64 & 0xFFFFu);
    case AOV_SVC_U_UV_HI:    return (uint16_t)(s_svc_uv >> 16);
    case AOV_SVC_U_UV_LO:    return (uint16_t)(s_svc_uv & 0xFFFFu);
    case AOV_SVC_COMMAND:    return 0u;
    case AOV_SVC_RESULT:     return s_svc_result;
    case AOV_SVC_SERIAL_HI:  return (uint16_t)(s_work.serial >> 16);
    case AOV_SVC_SERIAL_LO:  return (uint16_t)(s_work.serial & 0xFFFFu);
    case AOV_SVC_DATE_HI:    return (uint16_t)(s_work.date >> 16);
    case AOV_SVC_DATE_LO:    return (uint16_t)(s_work.date & 0xFFFFu);
    default:                 return 0u;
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
        if (v < 1u || v > 6u) { return false; }
        if (s_cal_save_pending) { s_svc_result = AOM_CAL_BUSY; return true; }
        s_svc_result = AOM_CAL_BUSY;
        s_svc_cmd = v;
        break;
    case AOV_SVC_SERIAL_HI: if (!s_svc) { return false; } s_work.serial = (s_work.serial & 0xFFFFu) | ((uint32_t)v << 16); break;
    case AOV_SVC_SERIAL_LO: if (!s_svc) { return false; } s_work.serial = (s_work.serial & 0xFFFF0000u) | v; break;
    case AOV_SVC_DATE_HI:   if (!s_svc) { return false; } s_work.date = (s_work.date & 0xFFFFu) | ((uint32_t)v << 16); break;
    case AOV_SVC_DATE_LO:   if (!s_svc) { return false; } s_work.date = (s_work.date & 0xFFFF0000u) | v; break;
    default:
        return false;   /* ADC sum, result: read-only */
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
