/**
  ******************************************************************************
  * @file    nvstore_flash.c
  * @brief   nvstore on Flash sectors 10/11 (see nvstore_flash.h).
  ******************************************************************************
  */
#include "nvstore_flash.h"

#include "iwdg.h"
#include "stm32f4xx_hal.h"

#define SEC_A_ADDR   0x080C0000u
#define SEC_B_ADDR   0x080E0000u
#define SEC_SIZE     0x20000u

typedef struct {
    uint32_t sector;
    uint32_t addr;
} flash_sec_t;

static const flash_sec_t s_a = { FLASH_SECTOR_10, SEC_A_ADDR };
static const flash_sec_t s_b = { FLASH_SECTOR_11, SEC_B_ADDR };

static bool f_erase(void* ctx)
{
    const flash_sec_t* f = ctx;
    FLASH_EraseInitTypeDef e = {
        .TypeErase    = FLASH_TYPEERASE_SECTORS,
        .Banks        = FLASH_BANK_1,
        .Sector       = f->sector,
        .NbSectors    = 1u,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3,
    };
    uint32_t err = 0u;
    HAL_IWDG_Refresh(&hiwdg);
    const bool ok = HAL_FLASHEx_Erase(&e, &err) == HAL_OK;
    HAL_IWDG_Refresh(&hiwdg);
    return ok;
}

static bool f_program(void* ctx, uint32_t offset, uint32_t word)
{
    const flash_sec_t* f = ctx;
    return HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, f->addr + offset, word) == HAL_OK;
}

static nvs_t s_nvs = { {
    { (const uint8_t*)SEC_A_ADDR, SEC_SIZE, f_erase, f_program, (void*)&s_a },
    { (const uint8_t*)SEC_B_ADDR, SEC_SIZE, f_erase, f_program, (void*)&s_b },
} };

nvs_status_t nvs_flash_read(uint16_t type, void* out, uint16_t len)
{
    return nvs_read(&s_nvs, type, out, len);
}

bool nvs_flash_write(uint16_t type, const void* data, uint16_t len)
{
    if (HAL_FLASH_Unlock() != HAL_OK) { return false; }
    /* Leftover error flags (e.g. a reset during an erase) make HAL fail. */
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    const bool ok = nvs_write(&s_nvs, type, data, len, NULL);
    HAL_FLASH_Lock();
    /* Drop stale ART data-cache lines of the rewritten sectors. */
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_RESET();
    __HAL_FLASH_DATA_CACHE_ENABLE();
    return ok;
}
