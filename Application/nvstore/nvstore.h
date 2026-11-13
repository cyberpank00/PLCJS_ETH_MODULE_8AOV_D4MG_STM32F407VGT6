/**
  ******************************************************************************
  * @file    nvstore.h
  * @brief   Power-fail-safe record store in two Flash sectors (TZ section 8).
  *
  *  The application owns two 128 KiB sectors (10 @ 0x080C0000 and
  *  11 @ 0x080E0000); the bootloader and OTA never touch them. Each sector is
  *  an append-only journal of records:
  *
  *      word 0      magic 'NVR1'  (programmed LAST: a record is committed only
  *                                 once its magic is there)
  *      word 1      type (bits 15..0) | payload length in bytes (bits 31..16)
  *      word 2      write counter (global, monotonic)
  *      payload     length/4 words
  *      last word   CRC32 over words 1 .. end of payload
  *
  *  Every record is written to sector A, then to sector B (A/B copies). A
  *  record is never overwritten; reading picks the valid record of the type
  *  with the highest counter across both sectors. A sector is erased only when
  *  it is full (or holds a torn record), and then rewritten with the newest
  *  record of every type — the other sector still holds a complete copy during
  *  that erase. So an interrupted write or erase never destroys the last
  *  committed copy.
  *
  *  Pure C over a small Flash interface, so the host tests run it on RAM.
  ******************************************************************************
  */
#ifndef APPLICATION_NVSTORE_H
#define APPLICATION_NVSTORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NVS_MAGIC           0x3152564Eu   /* "NVR1" */
#define NVS_MAX_PAYLOAD     512u
#define NVS_MAX_TYPES       4u

typedef struct {
    const uint8_t* mem;                 /* memory-mapped read view          */
    uint32_t size;                      /* sector size in bytes             */
    bool (*erase)(void* ctx);
    bool (*program)(void* ctx, uint32_t offset, uint32_t word);
    void* ctx;
} nvs_sector_t;

typedef struct {
    nvs_sector_t sec[2];                /* A, B                             */
} nvs_t;

typedef enum {
    NVS_EMPTY = 0,      /* no record of this type, nothing damaged            */
    NVS_FOUND,          /* valid record copied out                            */
    NVS_CORRUPT,        /* no valid record, but a damaged one / garbage seen  */
} nvs_status_t;

/** Copy the newest valid record of @p type with exactly @p len bytes. */
nvs_status_t nvs_read(const nvs_t* n, uint16_t type, void* out, uint16_t len);

/** Append a record to both sectors (compacting a sector that has no room).
 *  @p len must be a multiple of 4 and <= NVS_MAX_PAYLOAD. Returns true if at
 *  least one copy is committed and verified; *copies (optional) = 0..2. */
bool nvs_write(nvs_t* n, uint16_t type, const void* data, uint16_t len, uint8_t* copies);

uint32_t nvs_crc32(const uint8_t* data, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_NVSTORE_H */
