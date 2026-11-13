/**
  ******************************************************************************
  * @file    board_pins.h
  * @brief   8AOV board wiring tables and analog nominals. Verified against
  *          DOC/SCH_8AOV.pdf (13.11.2026). MCU pins (SPI1 PA5/PA6/PB5,
  *          DAC_CS PA12, MCP_CS PD8, PVD_CTRL PB7, AO0..7_STAT) are the same
  *          as on 8AOC and live in Core/Inc/main.h.
  *
  *  Output path per channel: DAC80508 OUTn (0..2.5 V, internal reference,
  *  gain ×1) -> OPA4192 non-inverting ×4.74 (37k4 / 10k; the schematic of
  *  13.11.2026 draws the two resistors swapped) -> BCX56/BCX53 booster with
  *  ~15 mA current limit -> 47 Ω + 50 mA fuse -> terminal AVk+. Feedback and
  *  readback are taken at the terminal.
  *  Readback: terminal -> 100k / 33k divider -> MCP3008 CHk (10 bit, VREF =
  *  5V_ISO, 5.06 V nominal). Channel table = TZ rev. 2, section 2.1.
  *
  *  Pure constants only (no HAL), so the host tests can include it.
  ******************************************************************************
  */
#ifndef APPLICATION_BOARD_PINS_H
#define APPLICATION_BOARD_PINS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_CHANNELS          8u

/* DAC80508 output that drives terminal AVk+ (net labels AO1, AO2, AO3, AO0,
 * AO4..AO7 on the channel blocks; DAC OUT0..7 -> AO7..AO0). Confirmed as
 * intended by the board designer. */
static const uint8_t BOARD_DAC_MAP[BOARD_CHANNELS] = { 6u, 5u, 4u, 7u, 3u, 2u, 1u, 0u };

/* MCP3008 input that reads terminal AVk+ (AOk_RB -> CHk, straight). */
static const uint8_t BOARD_ADC_MAP[BOARD_CHANNELS] = { 0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u };

/* Nominal analog chain (TZ section 2 / 5.3). */
#define BOARD_DAC_VREF_V        2.5f
#define BOARD_OUT_GAIN          4.74f      /* 1 + 37.4k / 10k               */
#define BOARD_RB_RATIO          (133.0f / 33.0f)   /* (100k + 33k) / 33k    */
#define BOARD_ADC_VREF_V        5.06f     /* 5V_ISO LDO (TZ rev. 2)        */

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_BOARD_PINS_H */
