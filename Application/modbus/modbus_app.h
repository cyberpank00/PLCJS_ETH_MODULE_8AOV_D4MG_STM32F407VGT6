/**
  ******************************************************************************
  * @file    modbus_app.h
  * @brief   Modbus register map of the 8AOV module (8 × 0–10 V outputs).
  *          TZ section 9, moved onto the family's address layout (the TZ
  *          allows it): the TZ's HR100..119 / IR0..28 collide with the
  *          family-wide network and identity registers.
  *
  *  ---- Holding Registers (FC03/06/16) — outputs ----------------------------
  *      0..7    setpoint, S7 int16: 0..27648 = 0..10 V, up to 32511 = 11.759 V.
  *              < 0 / > 32511 are clamped and flagged (SETPOINT_CLAMPED).
  *      8..15   the same setpoint in mV (0..11759); writes clamp/flag alike.
  *              Both views write one value — last write wins.
  *      16..23  substitute value, S7 (0..32511, exception 03 otherwise)
  *
  *  ---- Holding — module parameters (TZ 9.2), exception 03 if out of range --
  *      140 channel enable mask (0x00FF)      141 diagnostics mask (0x00FF)
  *      142 diag threshold mV (300; >= 500 applied while uncalibrated; 50..5000)
  *      143 diag debounce ms (50; 5..5000)     144 blanking after a change ms (20; 0..2000)
  *      145 overload action: 0 hold (flag only — with many shorts the DC/DC may
  *          trip and drop ALL channels), 1 0 V + retry (default)
  *      146 retry period s (5; 1..600)         147 comms timeout ms (1000; 0 off, 100..60000)
  *      148 comms-loss mode: 0 hold, 1 substitute (default)
  *      149 start behaviour: 0 all 0 V (default), 1 substitute values
  *      150 range (reserved): 0 = 0..10 V
  *      151 0x5A5A = module parameters to defaults (network kept, not saved)
  *    Parameters apply at once; Flash only on SAVE (HR117 = 0xA5A5).
  *
  *  ---- Holding — service / calibration (TZ 9.4) ------------------------------
  *      200 key: 0xCA1B enters service mode (read back 0xCA1B), anything else
  *          leaves it; auto-exit after 10 min without service access
  *      201 channel 0..7 (terminals)  202 raw DAC code of that channel (service only)
  *      203..204 raw ADC sum of 64 samples, u32 (RO)
  *      205..206 measured terminal voltage, µV int32 (high word first)
  *      207 command: 1 point 1, 2 point 2, 3 compute channel, 4 save to Flash,
  *          5 discard unsaved, 6 DC/DC restart (500 ms off)
  *      208 result (RO): 0 OK, 1 state, 2 points, 3 k_dac, 4 b_dac, 5 k_adc,
  *          6 b_adc, 7 Flash, 8 argument, 0xFFFF busy
  *      209..210 serial number (u32)   211..212 calibration date, Unix time (u32)
  *    In service mode setpoints are not applied, diagnostics and the comms
  *    timeout are off.
  *
  *  ---- Input Registers (FC04) ------------------------------------------------
  *      300..307 readback, mV int16          308..315 applied value, S7
  *      316..323 channel status: bit0 OVERLOAD, 1 EXT_VOLTAGE, 2 SETPOINT_CLAMPED,
  *               3 SUBSTITUTE_ACTIVE, 4 DISABLED, 5 NOT_VALID, 6 DIAG_BLANKED
  *      324 module status: bit0 ANA_POWER_FAIL (DAC silent), 1 DAC_COMM_FAIL
  *          (an init attempt failed), 2 DAC_FAIL (restarts did not help),
  *          3 DAC_REF_ALARM, 4 ADC_COMM_FAIL, 5 NOT_CALIBRATED, 6 CAL_CRC_ERROR,
  *          7 COMM_TIMEOUT, 8 PARAM_CRC_ERROR, 9 service mode, 15 any error
  *      325 DAC SPI error counter        326 ADC error counter (saturating)
  *      327..328 calibration date (u32)  329..336 DAC code ×8  337..344 raw ADC ×8
  *      345..346 serial number (u32)   347 DC/DC restarts (saturating)
  *    Global: 120 fw major, 121 fw minor, 122/123 uptime s (lo/hi),
  *      125 module id (0x08A8), 126 on-chip temperature (signed 0.1 °C),
  *      129 settings saves since boot, 130 last save result (0 none, 1 ok, 2 failed)
  *
  *  ---- Holding — global (family) ----------------------------------------------
  *      101 LED mode   102 slave id   103 TCP port   104..115 IP/mask/gateway
  *      116 net mode (0 static/1 DHCP/2 LL)   117 SAVE (0xA5A5)
  *      118 REBOOT (0xB00B) / BOOT (0xB007) / KSZ8863 reset (0x8863)
  *      119 FACTORY RESET (0xDEAD: network + parameters; calibration kept)
  *      130 on-chip temperature (RO)
  ******************************************************************************
  */
#ifndef APPLICATION_MODBUS_APP_H
#define APPLICATION_MODBUS_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "nanomodbus.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MODBUS_TRIG_SAVE            0xA5A5u
#define MODBUS_TRIG_REBOOT          0xB00Bu
#define MODBUS_TRIG_FACTORY_RESET   0xDEADu
#define MODBUS_TRIG_BOOTLOADER      0xB007u
#define MODBUS_TRIG_SWITCH_RESET    0x8863u
#define MODBUS_TRIG_PARAM_DEFAULTS  0x5A5Au

/* No-init RAM cell shared with the bootloader. */
#define BOOT_REQUEST_FLAG_ADDR      0x2001FFF0u
#define BOOT_REQUEST_MAGIC          0xB007CAFEu

#define MB_AO_CHANNELS              8u

/* Holding: outputs. */
#define MB_HR_SETPOINT_S7           0u
#define MB_HR_SETPOINT_MV           8u
#define MB_HR_SUBST_S7              16u
#define MB_HR_OUT_END               24u

/* Holding: global. */
#define MB_HR_LED_MODE              101u
#define MB_HR_SLAVE_ID              102u
#define MB_HR_TCP_PORT              103u
#define MB_HR_IP_BASE               104u
#define MB_HR_NETMASK_BASE          108u
#define MB_HR_GATEWAY_BASE          112u
#define MB_HR_USE_DHCP              116u
#define MB_HR_TRIG_SAVE             117u
#define MB_HR_TRIG_REBOOT           118u
#define MB_HR_TRIG_FACTORY_RESET    119u
#define MB_HR_TEMPERATURE           130u

/* Holding: module parameters. */
#define MB_HR_PAR_BASE              140u   /* 140..150 */
#define MB_HR_PAR_COUNT             11u
#define MB_HR_PAR_DEFAULTS          151u

/* Input registers. */
#define MB_IR_FW_VER_MAJOR          120u
#define MB_IR_FW_VER_MINOR          121u
#define MB_IR_UPTIME_LO             122u
#define MB_IR_UPTIME_HI             123u
#define MB_IR_MODULE_ID             125u
#define MB_IR_TEMPERATURE           126u
#define MB_IR_SAVE_COUNT            129u
#define MB_IR_SAVE_RESULT           130u

#define MB_IR_READBACK_MV           300u
#define MB_IR_ACTUAL_S7             308u
#define MB_IR_CH_STATUS             316u
#define MB_IR_MOD_STATUS            324u
#define MB_IR_DAC_ERRORS            325u
#define MB_IR_ADC_ERRORS            326u
#define MB_IR_CAL_DATE_HI           327u
#define MB_IR_CAL_DATE_LO           328u
#define MB_IR_DAC_CODE              329u
#define MB_IR_ADC_RAW               337u
#define MB_IR_SERIAL_HI             345u
#define MB_IR_SERIAL_LO             346u
#define MB_IR_RESTARTS              347u
#define MB_IR_AO_END                348u

/* Module ID (input register 125). */
#define MODULE_ID_08AOV             0x08A8u

void modbus_app_init(void);
void modbus_app_notify_request(void);
const nmbs_callbacks* modbus_app_get_callbacks(void);

uint8_t  modbus_app_take_pending_save(void);
uint8_t  modbus_app_take_pending_reboot(void);
uint8_t  modbus_app_take_pending_factory_reset(void);
uint8_t  modbus_app_take_pending_bootloader(void);
uint8_t  modbus_app_take_pending_switch_reset(void);
uint32_t modbus_app_last_request_tick(void);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_MODBUS_APP_H */
