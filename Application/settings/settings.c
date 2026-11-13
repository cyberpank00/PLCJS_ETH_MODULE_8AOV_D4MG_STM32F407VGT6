/**
  ******************************************************************************
  * @file    settings.c
  * @brief   8AOV settings (see settings.h), stored through nvstore.
  ******************************************************************************
  */

#include "settings.h"

#include <string.h>

#include "nvstore_flash.h"

_Static_assert(sizeof(settings_t) % 4u == 0u, "settings_t must be word sized");
_Static_assert(sizeof(settings_t) <= 512u, "settings_t too large for nvstore");

static settings_t s_settings;
static bool s_loaded;
static bool s_param_error;
static uint16_t s_save_count;
static uint16_t s_save_result;

void settings_params_defaults(aov_params_t* p)
{
    memset(p, 0, sizeof(*p));
    p->ch_mask     = PAR_CH_MASK_DEF;
    p->diag_mask   = PAR_DIAG_MASK_DEF;
    p->thr_mv      = PAR_THR_MV_DEF;
    p->debounce_ms = PAR_DEBOUNCE_DEF;
    p->blank_ms    = PAR_BLANK_DEF;
    p->ovl_action  = PAR_OVL_ACTION_DEF;
    p->retry_s     = PAR_RETRY_S_DEF;
    p->timeout_ms  = PAR_TIMEOUT_DEF;
    p->loss_mode   = PAR_LOSS_MODE_DEF;
    p->start_mode  = PAR_START_MODE_DEF;
    p->range       = PAR_RANGE_DEF;
}

void settings_reset_to_defaults(void)
{
    memset(&s_settings, 0, sizeof(s_settings));
    s_settings.led_mode        = SETTINGS_DEF_LED_MODE;
    s_settings.modbus_tcp_port = SETTINGS_DEF_TCP_PORT;
    s_settings.modbus_slave_id = SETTINGS_DEF_SLAVE_ID;
    s_settings.use_dhcp        = SETTINGS_DEF_USE_DHCP;
    s_settings.ip[0] = SETTINGS_DEF_IP0;      s_settings.ip[1] = SETTINGS_DEF_IP1;
    s_settings.ip[2] = SETTINGS_DEF_IP2;      s_settings.ip[3] = SETTINGS_DEF_IP3;
    s_settings.netmask[0] = SETTINGS_DEF_MASK0; s_settings.netmask[1] = SETTINGS_DEF_MASK1;
    s_settings.netmask[2] = SETTINGS_DEF_MASK2; s_settings.netmask[3] = SETTINGS_DEF_MASK3;
    s_settings.gateway[0] = SETTINGS_DEF_GW0; s_settings.gateway[1] = SETTINGS_DEF_GW1;
    s_settings.gateway[2] = SETTINGS_DEF_GW2; s_settings.gateway[3] = SETTINGS_DEF_GW3;
    settings_params_defaults(&s_settings.par);
}

bool settings_param_valid(uint16_t index, uint16_t v)
{
    switch (index) {
    case 0u:  /* ch_mask */
    case 1u:  return v <= 0x00FFu;
    case 2u:  return v >= PAR_THR_MV_MIN && v <= PAR_THR_MV_MAX;
    case 3u:  return v >= PAR_DEBOUNCE_MIN && v <= PAR_DEBOUNCE_MAX;
    case 4u:  return v <= PAR_BLANK_MAX;
    case 5u:  return v <= 1u;
    case 6u:  return v >= PAR_RETRY_S_MIN && v <= PAR_RETRY_S_MAX;
    case 7u:  return v == 0u || (v >= PAR_TIMEOUT_MIN && v <= PAR_TIMEOUT_MAX);
    case 8u:
    case 9u:  return v <= 1u;
    case 10u: return v == 0u;
    default:  return false;
    }
}

static bool params_valid(const aov_params_t* p)
{
    const uint16_t* f = &p->ch_mask;
    for (uint16_t i = 0u; i <= 10u; i++) {
        if (!settings_param_valid(i, f[i])) { return false; }
    }
    for (uint8_t ch = 0u; ch < SETTINGS_AO_CHANNELS; ch++) {
        if (p->subst[ch] < 0 || p->subst[ch] > 32511) { return false; }
    }
    return true;
}

bool settings_init(void)
{
    if (s_loaded) { return !s_param_error; }
    s_loaded = true;

    const nvs_status_t st = nvs_flash_read(SETTINGS_NVS_TYPE, &s_settings, sizeof(s_settings));
    if (st == NVS_FOUND && params_valid(&s_settings.par) && s_settings.use_dhcp <= NET_MODE_LINKLOCAL) {
        s_param_error = false;
        return true;
    }
    s_param_error = (st != NVS_EMPTY);
    settings_reset_to_defaults();
    return false;
}

bool settings_param_error(void) { return s_param_error; }
settings_t* settings_get(void) { return &s_settings; }

/* Save bookkeeping since boot, reported over Modbus (IR129/IR130): a tool reads
 * the counter, triggers a save and sees it advance only when the Flash write and
 * its read-back succeeded. result: 0 = no save yet, 1 = last save OK, 2 = failed. */
bool settings_save(void)
{
    const bool ok = nvs_flash_write(SETTINGS_NVS_TYPE, &s_settings, sizeof(s_settings));
    s_save_result = ok ? 1u : 2u;
    if (ok) { s_save_count++; s_param_error = false; }
    return ok;
}

uint16_t settings_save_count(void)  { return s_save_count; }
uint16_t settings_save_result(void) { return s_save_result; }
