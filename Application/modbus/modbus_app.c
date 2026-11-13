/**
  ******************************************************************************
  * @file    modbus_app.c
  * @brief   Modbus register-map adapter for the 8AOV module (see modbus_app.h).
  ******************************************************************************
  */

#include "modbus_app.h"

#include "stm32f4xx_hal.h"

#include "aov_module.h"
#include "fw_header.h"
#include "led_module.h"
#include "settings.h"
#include "temp_module.h"

#define FW_VER_MAJOR    ((FW_VERSION_VALUE >> 8u) & 0xFFu)
#define FW_VER_MINOR    (FW_VERSION_VALUE & 0xFFu)

static volatile uint8_t  s_pending_save;
static volatile uint8_t  s_pending_reboot;
static volatile uint8_t  s_pending_factory_reset;
static volatile uint8_t  s_pending_bootloader;
static volatile uint8_t  s_pending_switch_reset;
static volatile uint32_t s_last_request_tick;

void modbus_app_init(void)
{
    s_pending_save = s_pending_reboot = s_pending_factory_reset = 0u;
    s_pending_bootloader = s_pending_switch_reset = 0u;
    s_last_request_tick = HAL_GetTick();   /* comms-loss timing starts at boot */
}

void modbus_app_notify_request(void)        { s_last_request_tick = HAL_GetTick(); }
uint32_t modbus_app_last_request_tick(void) { return s_last_request_tick; }

#define TAKE(flag) do { const uint8_t v = (flag); (flag) = 0u; return v; } while (0)
uint8_t modbus_app_take_pending_save(void)          { TAKE(s_pending_save); }
uint8_t modbus_app_take_pending_reboot(void)        { TAKE(s_pending_reboot); }
uint8_t modbus_app_take_pending_factory_reset(void) { TAKE(s_pending_factory_reset); }
uint8_t modbus_app_take_pending_bootloader(void)    { TAKE(s_pending_bootloader); }
uint8_t modbus_app_take_pending_switch_reset(void)  { TAKE(s_pending_switch_reset); }

/* ---------------------------------------------------------------------------
 * Reads
 * ------------------------------------------------------------------------- */
static bool in(uint16_t a, uint16_t base, uint16_t n) { return a >= base && a < (uint16_t)(base + n); }

static uint16_t read_input(uint16_t a)
{
    if (in(a, MB_IR_READBACK_MV, 8u)) { return (uint16_t)aov_readback_mv((uint8_t)(a - MB_IR_READBACK_MV)); }
    if (in(a, MB_IR_ACTUAL_S7, 8u))   { return (uint16_t)aov_actual_s7((uint8_t)(a - MB_IR_ACTUAL_S7)); }
    if (in(a, MB_IR_CH_STATUS, 8u))   { return aov_ch_status((uint8_t)(a - MB_IR_CH_STATUS)); }
    if (in(a, MB_IR_DAC_CODE, 8u))    { return aov_dac_code((uint8_t)(a - MB_IR_DAC_CODE)); }
    if (in(a, MB_IR_ADC_RAW, 8u))     { return aov_adc_raw((uint8_t)(a - MB_IR_ADC_RAW)); }

    switch (a) {
    case MB_IR_MOD_STATUS:   return aov_mod_status();
    case MB_IR_DAC_ERRORS:   return aov_dac_errors();
    case MB_IR_ADC_ERRORS:   return aov_adc_errors();
    case MB_IR_CAL_DATE_HI:  return (uint16_t)(aov_cal_date() >> 16);
    case MB_IR_CAL_DATE_LO:  return (uint16_t)(aov_cal_date() & 0xFFFFu);
    case MB_IR_SERIAL_HI:    return (uint16_t)(aov_cal_serial() >> 16);
    case MB_IR_SERIAL_LO:    return (uint16_t)(aov_cal_serial() & 0xFFFFu);
    case MB_IR_RESTARTS:     return aov_restarts();
    case MB_IR_FW_VER_MAJOR: return FW_VER_MAJOR;
    case MB_IR_FW_VER_MINOR: return FW_VER_MINOR;
    case MB_IR_UPTIME_LO:    return (uint16_t)((HAL_GetTick() / 1000u) & 0xFFFFu);
    case MB_IR_UPTIME_HI:    return (uint16_t)(((HAL_GetTick() / 1000u) >> 16u) & 0xFFFFu);
    case MB_IR_MODULE_ID:    return MODULE_ID_08AOV;
    case MB_IR_TEMPERATURE:  return (uint16_t)temp_module_read_decicelsius();
    case MB_IR_SAVE_COUNT:   return settings_save_count();
    case MB_IR_SAVE_RESULT:  return settings_save_result();
    default:                 return 0u;
    }
}

static bool input_address_valid(uint16_t a)
{
    if (in(a, MB_IR_READBACK_MV, MB_IR_AO_END - MB_IR_READBACK_MV)) { return true; }
    return (a >= MB_IR_FW_VER_MAJOR && a <= MB_IR_UPTIME_HI) ||
           a == MB_IR_MODULE_ID || a == MB_IR_TEMPERATURE ||
           a == MB_IR_SAVE_COUNT || a == MB_IR_SAVE_RESULT;
}

static uint16_t read_holding(uint16_t a)
{
    settings_t* s = settings_get();

    if (in(a, MB_HR_SETPOINT_S7, 8u)) { return (uint16_t)aov_get_setpoint_s7((uint8_t)(a - MB_HR_SETPOINT_S7)); }
    if (in(a, MB_HR_SETPOINT_MV, 8u)) {
        return (uint16_t)aom_s7_to_mv(aov_get_setpoint_s7((uint8_t)(a - MB_HR_SETPOINT_MV)));
    }
    if (in(a, MB_HR_SUBST_S7, 8u))    { return (uint16_t)s->par.subst[a - MB_HR_SUBST_S7]; }
    if (in(a, MB_HR_PAR_BASE, MB_HR_PAR_COUNT)) { return (&s->par.ch_mask)[a - MB_HR_PAR_BASE]; }
    if (in(a, AOV_SVC_BASE, AOV_SVC_END - AOV_SVC_BASE)) { return aov_service_read(a); }

    switch (a) {
    case MB_HR_LED_MODE:          return s->led_mode;
    case MB_HR_SLAVE_ID:          return s->modbus_slave_id;
    case MB_HR_TCP_PORT:          return s->modbus_tcp_port;
    case MB_HR_USE_DHCP:          return s->use_dhcp;
    case MB_HR_TEMPERATURE:       return (uint16_t)temp_module_read_decicelsius();
    default:                      break;
    }
    if (in(a, MB_HR_IP_BASE, 4u))      { return s->ip[a - MB_HR_IP_BASE]; }
    if (in(a, MB_HR_NETMASK_BASE, 4u)) { return s->netmask[a - MB_HR_NETMASK_BASE]; }
    if (in(a, MB_HR_GATEWAY_BASE, 4u)) { return s->gateway[a - MB_HR_GATEWAY_BASE]; }
    return 0u;   /* triggers read 0 */
}

static bool holding_address_valid(uint16_t a)
{
    return a < MB_HR_OUT_END ||
           (a >= MB_HR_LED_MODE && a <= MB_HR_TRIG_FACTORY_RESET) ||
           a == MB_HR_TEMPERATURE ||
           in(a, MB_HR_PAR_BASE, MB_HR_PAR_COUNT + 1u) ||
           in(a, AOV_SVC_BASE, AOV_SVC_END - AOV_SVC_BASE);
}

/* ---------------------------------------------------------------------------
 * Writes
 * ------------------------------------------------------------------------- */
static nmbs_error apply_holding_write(uint16_t a, uint16_t v)
{
    settings_t* s = settings_get();

    if (in(a, MB_HR_SETPOINT_S7, 8u)) { aov_set_setpoint_s7((uint8_t)(a - MB_HR_SETPOINT_S7), (int16_t)v); return NMBS_ERROR_NONE; }
    if (in(a, MB_HR_SETPOINT_MV, 8u)) { aov_set_setpoint_mv((uint8_t)(a - MB_HR_SETPOINT_MV), (int16_t)v); return NMBS_ERROR_NONE; }
    if (in(a, MB_HR_SUBST_S7, 8u)) {
        if ((int16_t)v < 0 || (int16_t)v > AOM_S7_MAX) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        s->par.subst[a - MB_HR_SUBST_S7] = (int16_t)v;
        aov_params_changed();
        return NMBS_ERROR_NONE;
    }
    if (in(a, MB_HR_PAR_BASE, MB_HR_PAR_COUNT)) {
        if (!settings_param_valid((uint16_t)(a - MB_HR_PAR_BASE), v)) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        (&s->par.ch_mask)[a - MB_HR_PAR_BASE] = v;
        aov_params_changed();
        return NMBS_ERROR_NONE;
    }
    if (a == MB_HR_PAR_DEFAULTS) {
        if (v == MODBUS_TRIG_PARAM_DEFAULTS) { settings_params_defaults(&s->par); aov_params_changed(); }
        else if (v != 0u) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        return NMBS_ERROR_NONE;
    }
    if (in(a, AOV_SVC_BASE, AOV_SVC_END - AOV_SVC_BASE)) {
        return aov_service_write(a, v) ? NMBS_ERROR_NONE : NMBS_EXCEPTION_ILLEGAL_DATA_VALUE;
    }
    if (in(a, MB_HR_IP_BASE, 4u) || in(a, MB_HR_NETMASK_BASE, 4u) || in(a, MB_HR_GATEWAY_BASE, 4u)) {
        if (v > 255u) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        uint8_t* p = in(a, MB_HR_IP_BASE, 4u) ? &s->ip[a - MB_HR_IP_BASE]
                   : in(a, MB_HR_NETMASK_BASE, 4u) ? &s->netmask[a - MB_HR_NETMASK_BASE]
                   : &s->gateway[a - MB_HR_GATEWAY_BASE];
        *p = (uint8_t)v;
        return NMBS_ERROR_NONE;
    }

    switch (a) {
    case MB_HR_LED_MODE:
        if (v > (uint16_t)LED_MODE_STATE_MACHINE) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        s->led_mode = v;
        led_module_set_mode((uint8_t)v);
        break;
    case MB_HR_SLAVE_ID:
        if (v < 1u || v > 247u) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        s->modbus_slave_id = (uint8_t)v;
        break;
    case MB_HR_TCP_PORT:
        if (v == 0u) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        s->modbus_tcp_port = v;
        break;
    case MB_HR_USE_DHCP:
        if (v > NET_MODE_LINKLOCAL) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        s->use_dhcp = (uint8_t)v;
        break;
    case MB_HR_TRIG_SAVE:
        if (v == MODBUS_TRIG_SAVE) { s_pending_save = 1u; }
        else if (v != 0u) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        break;
    case MB_HR_TRIG_REBOOT:
        if (v == MODBUS_TRIG_REBOOT) { s_pending_reboot = 1u; }
        else if (v == MODBUS_TRIG_BOOTLOADER) { s_pending_bootloader = 1u; }
        else if (v == MODBUS_TRIG_SWITCH_RESET) { s_pending_switch_reset = 1u; }
        else if (v != 0u) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        break;
    case MB_HR_TRIG_FACTORY_RESET:
        if (v == MODBUS_TRIG_FACTORY_RESET) { s_pending_factory_reset = 1u; }
        else if (v != 0u) { return NMBS_EXCEPTION_ILLEGAL_DATA_VALUE; }
        break;
    default:
        return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS;   /* temperature is read-only */
    }
    return NMBS_ERROR_NONE;
}

/* ---------------------------------------------------------------------------
 * nanoMODBUS callbacks
 * ------------------------------------------------------------------------- */
static nmbs_error cb_read_input_registers(uint16_t address, uint16_t quantity, uint16_t* out)
{
    for (uint16_t i = 0; i < quantity; i++) {
        const uint16_t a = (uint16_t)(address + i);
        if (!input_address_valid(a)) { return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS; }
        out[i] = read_input(a);
    }
    return NMBS_ERROR_NONE;
}

static nmbs_error cb_read_holding_registers(uint16_t address, uint16_t quantity, uint16_t* out)
{
    for (uint16_t i = 0; i < quantity; i++) {
        const uint16_t a = (uint16_t)(address + i);
        if (!holding_address_valid(a)) { return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS; }
        out[i] = read_holding(a);
    }
    return NMBS_ERROR_NONE;
}

static nmbs_error cb_write_single_register(uint16_t address, uint16_t value)
{
    if (!holding_address_valid(address)) { return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS; }
    return apply_holding_write(address, value);
}

static nmbs_error cb_write_multiple_registers(uint16_t address, uint16_t quantity, const uint16_t* regs)
{
    for (uint16_t i = 0; i < quantity; i++) {
        if (!holding_address_valid((uint16_t)(address + i))) { return NMBS_EXCEPTION_ILLEGAL_DATA_ADDRESS; }
    }
    for (uint16_t i = 0; i < quantity; i++) {
        const nmbs_error e = apply_holding_write((uint16_t)(address + i), regs[i]);
        if (e != NMBS_ERROR_NONE) { return e; }
    }
    return NMBS_ERROR_NONE;
}

static const nmbs_callbacks s_callbacks = {
    .read_coils                = NULL,
    .read_discrete_inputs      = NULL,
    .read_holding_registers    = cb_read_holding_registers,
    .read_input_registers      = cb_read_input_registers,
    .write_single_coil         = NULL,
    .write_single_register     = cb_write_single_register,
    .write_multiple_coils      = NULL,
    .write_multiple_registers  = cb_write_multiple_registers,
};

const nmbs_callbacks* modbus_app_get_callbacks(void) { return &s_callbacks; }
