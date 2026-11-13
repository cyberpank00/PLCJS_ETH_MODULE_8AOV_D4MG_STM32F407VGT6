/**
  ******************************************************************************
  * @file    calib.c
  * @brief   8AOV calibration record (see calib.h).
  ******************************************************************************
  */
#include "calib.h"

#include <string.h>

#include "nvstore_flash.h"

_Static_assert(sizeof(calib_rec_t) % 4u == 0u, "calib_rec_t must be word sized");
_Static_assert(sizeof(calib_rec_t) <= 512u, "calib_rec_t too large for nvstore");

static calib_rec_t   s_rec;
static calib_state_t s_state;
static bool          s_loaded;

static bool rec_sane(const calib_rec_t* r)
{
    for (uint8_t ch = 0u; ch < AOM_CHANNELS; ch++) {
        if (!(r->cal.k_dac[ch] > 0.0f) || !(r->cal.k_adc[ch] > 0.0f) ||
            !__builtin_isfinite(r->cal.b_dac[ch]) || !__builtin_isfinite(r->cal.b_adc[ch])) {
            return false;
        }
    }
    return true;
}

void calib_init(void)
{
    if (s_loaded) { return; }
    s_loaded = true;
    const nvs_status_t st = nvs_flash_read(CALIB_NVS_TYPE, &s_rec, sizeof(s_rec));
    if (st == NVS_FOUND && rec_sane(&s_rec)) {
        s_state = CALIB_OK;
        return;
    }
    s_state = (st == NVS_EMPTY) ? CALIB_NONE : CALIB_CRC_ERROR;
    memset(&s_rec, 0, sizeof(s_rec));
    aom_cal_defaults(&s_rec.cal);
}

calib_state_t calib_state(void) { return s_state; }
const calib_rec_t* calib_stored(void) { return &s_rec; }

bool calib_save(const calib_rec_t* rec)
{
    if (!rec_sane(rec) || !nvs_flash_write(CALIB_NVS_TYPE, rec, sizeof(*rec))) { return false; }
    s_rec = *rec;
    s_state = CALIB_OK;
    return true;
}
