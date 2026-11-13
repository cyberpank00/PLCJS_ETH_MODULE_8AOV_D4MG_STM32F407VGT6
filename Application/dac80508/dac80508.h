/**
  ******************************************************************************
  * @file    dac80508.h
  * @brief   Driver for the TI DAC80508Z (8-channel, 16-bit, internal 2.5 V
  *          reference) on the isolated side of the 8AOV board.
  *
  *  Checked against SLASEL1 (TZ section 4):
  *   - SPI mode 1, 24-bit frames, MSB first, CS low for the whole frame:
  *       [23] R/W (1 = read)  [22:20] 0  [19:16] register  [15:0] data.
  *     A read returns the register in the frame that FOLLOWS the read command.
  *   - DEVICE_ID (0x01): D15 0, D14:12 resolution (000 = 16 bit), D11:8 = 1000
  *     (8 channels), D7 reset mode (0 = Z, reset to zero), D6:2 = 00101,
  *     D1:0 version (varies) -> (id & 0xFFFC) == 0x0814 for a DAC80508Z.
  *   - CONFIG (0x03) = 0x0000: internal reference on (REF-PWDWN 0), SDO
  *     enabled (DSDO 0: driven while CS is low, tri-stated while CS is high),
  *     CRC off, all channels powered.
  *   - GAIN (0x04) = 0x0000: REF-DIV off (/1), BUFF-GAIN ×1 -> 0..2.5 V.
  *   - SYNC (0x02) = 0x0000: asynchronous update on every DACn write.
  *   - STATUS (0x07) bit 0 REF-ALM: reference headroom alarm.
  *   - TRIGGER (0x05) SOFT-RESET = 0b1010.
  *  CRC on the SPI frame is available but not used (the periodic register
  *  readback covers corruption, see aov_module.c).
  ******************************************************************************
  */
#ifndef APPLICATION_DAC80508_H
#define APPLICATION_DAC80508_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DAC80508_CHANNEL_COUNT      8u
#define DAC80508_CODE_MAX           65535u

/* Register addresses. */
#define DAC80508_REG_NOP            0x00u
#define DAC80508_REG_DEVICE_ID      0x01u
#define DAC80508_REG_SYNC           0x02u
#define DAC80508_REG_CONFIG         0x03u
#define DAC80508_REG_GAIN           0x04u
#define DAC80508_REG_TRIGGER        0x05u
#define DAC80508_REG_BRDCAST        0x06u
#define DAC80508_REG_STATUS         0x07u
#define DAC80508_REG_DAC0           0x08u   /* DACn = 0x08 + n */

#define DAC80508_DEVICE_ID_MASK     0xFFFCu
#define DAC80508_DEVICE_ID_Z        0x0814u
#define DAC80508_CONFIG_VALUE       0x0000u
#define DAC80508_GAIN_VALUE         0x0000u
#define DAC80508_SYNC_VALUE         0x0000u
#define DAC80508_STATUS_REF_ALM     0x0001u
#define DAC80508_TRIGGER_SOFT_RESET 0x000Au

/** Bring the SPI bus up (idempotent). */
void dac80508_bus_init(void);

/** Soft reset, DEVICE_ID check, CONFIG/GAIN/SYNC with read-back. All outputs
 *  are at zero code afterwards (Z variant). Returns false if the device does
 *  not answer correctly. Blocks ~1 ms. */
bool dac80508_init(void);

/** Write one DAC channel (0..7, device numbering); takes effect at once. */
void dac80508_set_code(uint8_t dac_ch, uint16_t code);

uint16_t dac80508_read_reg(uint8_t reg);
void     dac80508_write_reg(uint8_t reg, uint16_t data);

/** True if DEVICE_ID identifies a DAC80508Z. */
bool dac80508_id_ok(void);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_DAC80508_H */
