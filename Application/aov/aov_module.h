/**
  ******************************************************************************
  * @file    aov_module.h
  * @brief   8AOV output logic (TZ sections 4..7, 9.4): setpoints -> DAC codes,
  *          readback, per-channel diagnostics and overload reaction, DAC
  *          supervision, analog-power detection, comms loss, start-up
  *          behaviour, service / calibration mode.
  *
  *  Contexts:
  *   - aov_early_init() runs in main() before the scheduler, so the start
  *     values reach the DAC within ~20 ms of reset (TZ 7.1: <= 200 ms).
  *   - aov_tick() runs in the AO task (every AOV_TICK_MS and immediately on a
  *     Modbus write); it is the only code touching the SPI bus.
  *   - The aov_set_* / aov_get_* / service functions are called from the
  *     Modbus task; they only store values and wake the AO task.
  *
  *  No PG_ANA signal on this board (TZ rev. 2, 7.3): the analog supply is
  *  judged over SPI. DEVICE_ID is read every 20 ms; two bad reads in a row
  *  (MISO reads 0 with the isolated side unpowered) = ANA_POWER_FAIL, ADC
  *  polling and diagnostics stop. While down DEVICE_ID is read every 100 ms;
  *  two good reads -> full initialisation with the current targets. Silent for
  *  > 1 s -> DC/DC restart through PVD_CTRL (500 ms off, 50 ms settle), at
  *  most once per 5 s, counted; DAC_FAIL after 3 restarts without an answer.
  ******************************************************************************
  */
#ifndef APPLICATION_AOV_MODULE_H
#define APPLICATION_AOV_MODULE_H

#include <stdbool.h>
#include <stdint.h>

#include "calib.h"
#include "cmsis_os.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AOV_CHANNELS            8u
#define AOV_TICK_MS             5u
#define AOV_TASK_FLAG_WAKE      0x01u

/* Channel status bits (IR316..323, TZ 9.3). */
#define AOV_CH_OVERLOAD         0x0001u
#define AOV_CH_EXT_VOLTAGE      0x0002u
#define AOV_CH_CLAMPED          0x0004u
#define AOV_CH_SUBSTITUTE       0x0008u
#define AOV_CH_DISABLED         0x0010u
#define AOV_CH_NOT_VALID        0x0020u
#define AOV_CH_BLANKED          0x0040u

/* Module status bits (IR324, TZ 9.3). */
#define AOV_MOD_ANA_POWER_FAIL  0x0001u
#define AOV_MOD_DAC_COMM_FAIL   0x0002u
#define AOV_MOD_DAC_FAIL        0x0004u
#define AOV_MOD_DAC_REF_ALARM   0x0008u
#define AOV_MOD_ADC_COMM_FAIL   0x0010u
#define AOV_MOD_NOT_CALIBRATED  0x0020u
#define AOV_MOD_CAL_CRC_ERROR   0x0040u
#define AOV_MOD_COMM_TIMEOUT    0x0080u
#define AOV_MOD_PARAM_CRC_ERROR 0x0100u
#define AOV_MOD_SERVICE         0x0200u   /* service mode active (extension) */
#define AOV_MOD_ANY_ERROR       0x8000u

/* Service registers (holding, TZ 9.4). */
#define AOV_SVC_BASE            200u
#define AOV_SVC_KEY             200u
#define AOV_SVC_CHANNEL         201u
#define AOV_SVC_DAC_CODE        202u
#define AOV_SVC_ADC_SUM_HI      203u   /* sum of 64 samples, u32 (TZ rev. 2) */
#define AOV_SVC_ADC_SUM_LO      204u
#define AOV_SVC_U_UV_HI         205u
#define AOV_SVC_U_UV_LO         206u
#define AOV_SVC_COMMAND         207u   /* 1..5 calibration, 6 DC/DC restart  */
#define AOV_SVC_RESULT          208u
#define AOV_SVC_SERIAL_HI       209u
#define AOV_SVC_SERIAL_LO       210u
#define AOV_SVC_DATE_HI         211u   /* extension: calibration date        */
#define AOV_SVC_DATE_LO         212u
#define AOV_SVC_END             213u
#define AOV_SVC_KEY_MAGIC       0xCA1Bu
#define AOV_SVC_TIMEOUT_MS      600000u   /* 10 min without service access */

/* ---- start-up / task ------------------------------------------------------ */
void aov_early_init(void);
void aov_set_task(osThreadId_t task);
void aov_tick(void);
void aov_led_tick(uint16_t period_ms);

/* ---- Modbus side ----------------------------------------------------------- */
/** Master setpoint write (S7). Out-of-range values are clamped and flagged
 *  (TZ 5.1); clears the substitute state of that channel. */
void    aov_set_setpoint_s7(uint8_t ch, int32_t s7);
void    aov_set_setpoint_mv(uint8_t ch, int32_t mv);
int16_t aov_get_setpoint_s7(uint8_t ch);
/** Re-evaluate after a parameter write (masks, thresholds, ...). */
void    aov_params_changed(void);

int16_t  aov_readback_mv(uint8_t ch);
int16_t  aov_actual_s7(uint8_t ch);
uint16_t aov_ch_status(uint8_t ch);
uint16_t aov_mod_status(void);
uint16_t aov_dac_errors(void);
uint16_t aov_adc_errors(void);
uint16_t aov_restarts(void);       /* DC/DC restarts, saturating */
uint16_t aov_dac_code(uint8_t ch);
uint16_t aov_adc_raw(uint8_t ch);
uint32_t aov_cal_date(void);
uint32_t aov_cal_serial(void);

/* ---- service / calibration (holding 200..211) ------------------------------- */
uint16_t aov_service_read(uint16_t addr);
/** Returns false for an illegal value (Modbus exception 03). */
bool     aov_service_write(uint16_t addr, uint16_t value);
/** Housekeeping: a calibration save requested by command 4. */
bool     aov_take_pending_cal_save(calib_rec_t* out);
void     aov_cal_save_done(bool ok);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_AOV_MODULE_H */
