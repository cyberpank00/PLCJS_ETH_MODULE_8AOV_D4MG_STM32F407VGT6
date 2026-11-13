/**
  ******************************************************************************
  * @file    nvstore_flash.h
  * @brief   nvstore bound to the internal Flash: sector 10 (0x080C0000) = A,
  *          sector 11 (0x080E0000) = B. Neither is touched by the bootloader,
  *          OTA or scripts/service_flash.ps1.
  *
  *  Writes block the caller (a sector erase is ~1-2 s, only when a journal is
  *  full). Call from the housekeeping loop or before the scheduler, never from
  *  the tcpip thread.
  ******************************************************************************
  */
#ifndef APPLICATION_NVSTORE_FLASH_H
#define APPLICATION_NVSTORE_FLASH_H

#include <stdbool.h>
#include <stdint.h>

#include "nvstore.h"

#ifdef __cplusplus
extern "C" {
#endif

nvs_status_t nvs_flash_read(uint16_t type, void* out, uint16_t len);
bool nvs_flash_write(uint16_t type, const void* data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_NVSTORE_FLASH_H */
