/**
  ******************************************************************************
  * @file    mcp3008.c
  * @brief   MCP3008 driver (see mcp3008.h).
  ******************************************************************************
  */
#include "mcp3008.h"

#include "main.h"
#include "spi_bus.h"
#include "stm32f4xx_hal.h"

static inline void short_delay(uint32_t loops)
{
    for (volatile uint32_t i = 0; i < loops; i++) { __NOP(); }
}

uint16_t mcp3008_read(uint8_t ch)
{
    spi_bus_set_mode(SPI_BUS_MODE0);
    HAL_GPIO_WritePin(MCP_CS_GPIO_Port, MCP_CS_Pin, GPIO_PIN_RESET);
    short_delay(8u);                                     /* t_SUCS 100 ns + isolator */
    (void)spi_bus_transfer(0x01u);                       /* start bit                 */
    const uint8_t hi = spi_bus_transfer((uint8_t)(0x80u | ((ch & 7u) << 4)));
    const uint8_t lo = spi_bus_transfer(0x00u);
    short_delay(8u);
    HAL_GPIO_WritePin(MCP_CS_GPIO_Port, MCP_CS_Pin, GPIO_PIN_SET);
    short_delay(8u);                                     /* t_CSH 270 ns              */
    return (uint16_t)(((uint16_t)(hi & 0x03u) << 8) | lo);
}

uint16_t mcp3008_read_sum(uint8_t ch, uint8_t n)
{
    uint16_t sum = 0u;
    for (uint8_t i = 0u; i < n; i++) { sum = (uint16_t)(sum + mcp3008_read(ch)); }
    return sum;
}
