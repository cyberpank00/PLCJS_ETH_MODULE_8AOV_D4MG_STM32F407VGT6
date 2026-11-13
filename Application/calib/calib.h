/**
  ******************************************************************************
  * @file    calib.h
  * @brief   8AOV calibration record (TZ 8.1): serial number, date, k/b of the
  *          DAC and readback paths per channel, reserve for a future ±10 V
  *          range. Stored as its own nvstore record (A/B in sectors 10/11),
  *          rewritable; the journal keeps the previous copy until the new one
  *          is committed.
  ******************************************************************************
  */
#ifndef APPLICATION_CALIB_H
#define APPLICATION_CALIB_H

#include <stdbool.h>
#include <stdint.h>

#include "aov_math.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CALIB_NVS_TYPE      0x4301u   /* 'C' + format version 1 */

typedef struct {
    uint32_t  serial;
    uint32_t  date;              /* Unix time of the calibration            */
    aom_cal_t cal;               /* 0..10 V range                           */
    float     reserve[32];       /* second k/b set for a future ±10 V range */
} calib_rec_t;

typedef enum {
    CALIB_NONE = 0,     /* no record: nominal coefficients, NOT_CALIBRATED */
    CALIB_OK,
    CALIB_CRC_ERROR,    /* damaged record(s): nominal, NOT_CALIBRATED + CAL_CRC_ERROR */
} calib_state_t;

/** Load the newest valid record (idempotent). */
void calib_init(void);
calib_state_t calib_state(void);
/** Record in force (stored, or nominal defaults). */
const calib_rec_t* calib_stored(void);
/** Persist @p rec; on success it becomes the stored record. Blocking. */
bool calib_save(const calib_rec_t* rec);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_CALIB_H */
