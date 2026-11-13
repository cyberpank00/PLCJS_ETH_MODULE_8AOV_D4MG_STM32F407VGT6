/**
  ******************************************************************************
  * @file    mcp3008.h
  * @brief   MCP3008 readback ADC (8 channels, 10 bit, VREF = 5V_ISO) on the
  *          shared SPI1 bus, CS = MCP_CS (PD8).
  *
  *  Microchip DS21295: SPI mode 0,0 (or 1,1), max 3.6 MHz at VDD = 5 V,
  *  minimum ~10 kHz (sample capacitor droop). The bus runs at PCLK2/32 ≈
  *  2.6 MHz. One conversion = 3 bytes, MSB first:
  *      TX: 0x01 (start) | 0x80 | ch << 4 (single-ended) | 0x00
  *      RX: xx           | ...... ? ? b9 b8        | b7..b0
  *  DOUT is tri-stated while CS is high (shares MISO with the DAC80508 SDO).
  *  The device has no register to verify, see aov_math for the dead-ADC rule.
  ******************************************************************************
  */
#ifndef APPLICATION_MCP3008_H
#define APPLICATION_MCP3008_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MCP3008_CHANNELS    8u
#define MCP3008_CODE_MAX    1023u

/** Single-ended conversion of channel @p ch (0..7), 0..1023. */
uint16_t mcp3008_read(uint8_t ch);

/** Sum of @p n conversions of channel @p ch (n <= 64 keeps it in uint16). */
uint16_t mcp3008_read_sum(uint8_t ch, uint8_t n);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_MCP3008_H */
