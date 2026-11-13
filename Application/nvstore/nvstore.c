/**
  ******************************************************************************
  * @file    nvstore.c
  * @brief   Power-fail-safe A/B record journal (see nvstore.h).
  ******************************************************************************
  */
#include "nvstore.h"

#include <string.h>

#define HDR_WORDS   3u
#define BLANK       0xFFFFFFFFu

uint32_t nvs_crc32(const uint8_t* data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint32_t k = 0; k < 8; k++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (-(int32_t)(crc & 1u)));
        }
    }
    return ~crc;
}

static uint32_t rd(const nvs_sector_t* s, uint32_t off)
{
    uint32_t w;
    memcpy(&w, s->mem + off, 4u);
    return w;
}

static uint32_t rec_size(uint16_t len) { return (HDR_WORDS + 1u) * 4u + len; }

typedef struct {
    uint16_t type;
    bool     found;
    uint32_t off;
    uint32_t counter;
    bool     corrupt;
} best_t;

typedef struct {
    uint32_t free_off;     /* where the next record goes; size = full        */
    bool     unclean;      /* garbage / torn header: compact before writing  */
    uint32_t max_counter;
} scan_t;

/* Walk one sector. For @p want (optional) track the newest valid record. */
static void scan(const nvs_sector_t* s, best_t* want, uint8_t n_want, scan_t* out)
{
    out->free_off = s->size;
    out->unclean = false;
    out->max_counter = 0u;

    uint32_t off = 0u;
    while (off + rec_size(0u) <= s->size) {
        const uint32_t w0 = rd(s, off), w1 = rd(s, off + 4u);
        const uint16_t len = (uint16_t)(w1 >> 16);
        const bool len_ok = (len % 4u) == 0u && len <= NVS_MAX_PAYLOAD && off + rec_size(len) <= s->size;

        if (w0 == NVS_MAGIC) {
            if (!len_ok) { out->unclean = true; return; }
            const uint16_t type = (uint16_t)(w1 & 0xFFFFu);
            const uint32_t counter = rd(s, off + 8u);
            const uint32_t crc = rd(s, off + rec_size(len) - 4u);
            const bool ok = nvs_crc32(s->mem + off + 4u, 8u + len) == crc;
            if (ok && counter > out->max_counter) { out->max_counter = counter; }
            for (uint8_t i = 0u; i < n_want; i++) {
                if (want[i].type != type) { continue; }
                if (!ok) { want[i].corrupt = true; continue; }
                if (!want[i].found || counter > want[i].counter) {
                    want[i].found = true;
                    want[i].off = off;
                    want[i].counter = counter;
                }
            }
            off += rec_size(len);
        } else if (w0 == BLANK) {
            if (w1 == BLANK && rd(s, off + 8u) == BLANK) { out->free_off = off; return; }
            /* Torn record (magic never programmed): skip it if its length is sane. */
            if (!len_ok || w1 == BLANK) { out->unclean = true; return; }
            off += rec_size(len);
        } else {
            out->unclean = true;
            return;
        }
    }
}

nvs_status_t nvs_read(const nvs_t* n, uint16_t type, void* out, uint16_t len)
{
    best_t b[2];
    bool corrupt = false;
    int pick = -1;
    for (uint8_t i = 0u; i < 2u; i++) {
        scan_t sc;
        b[i] = (best_t){ .type = type };
        scan(&n->sec[i], &b[i], 1u, &sc);
        /* A record of the wrong length counts as damage. */
        if (b[i].found && (uint16_t)(rd(&n->sec[i], b[i].off + 4u) >> 16) != len) {
            b[i].found = false;
            b[i].corrupt = true;
        }
        corrupt = corrupt || b[i].corrupt || sc.unclean;
        if (b[i].found && (pick < 0 || b[i].counter > b[pick].counter)) { pick = (int)i; }
    }
    if (pick < 0) { return corrupt ? NVS_CORRUPT : NVS_EMPTY; }
    memcpy(out, n->sec[pick].mem + b[pick].off + HDR_WORDS * 4u, len);
    return NVS_FOUND;
}

/* Program one record at @p off: everything but the magic, then the magic. */
static bool put(nvs_sector_t* s, uint32_t off, uint16_t type, uint32_t counter,
                const uint8_t* data, uint16_t len)
{
    uint8_t buf[8u + NVS_MAX_PAYLOAD];
    const uint32_t w1 = ((uint32_t)len << 16) | type;
    memcpy(&buf[0], &w1, 4u);
    memcpy(&buf[4], &counter, 4u);
    memcpy(&buf[8], data, len);
    const uint32_t crc = nvs_crc32(buf, 8u + len);

    const uint32_t words = 2u + len / 4u;
    for (uint32_t i = 0u; i < words; i++) {
        uint32_t w;
        memcpy(&w, &buf[i * 4u], 4u);
        if (!s->program(s->ctx, off + 4u + i * 4u, w)) { return false; }
    }
    if (!s->program(s->ctx, off + 4u + words * 4u, crc)) { return false; }
    if (!s->program(s->ctx, off, NVS_MAGIC)) { return false; }

    return rd(s, off) == NVS_MAGIC && memcmp(s->mem + off + 4u, buf, 8u + len) == 0 &&
           rd(s, off + rec_size(len) - 4u) == crc;
}

typedef struct {
    uint16_t type;
    uint16_t len;
    uint32_t counter;
    uint8_t  data[NVS_MAX_PAYLOAD];
} keep_t;

static keep_t s_keep[NVS_MAX_TYPES];

/* Erase @p s and rewrite it with the newest valid record of every other type
 * (taken from either sector, RAM-buffered before the erase), then append the
 * new record. */
static bool compact(nvs_t* n, uint8_t idx, uint16_t type, uint32_t counter,
                    const uint8_t* data, uint16_t len)
{
    /* Collect the types present in both sectors. */
    uint16_t types[NVS_MAX_TYPES];
    uint8_t nt = 0u;
    for (uint8_t i = 0u; i < 2u; i++) {
        const nvs_sector_t* s = &n->sec[i];
        uint32_t off = 0u;
        while (off + rec_size(0u) <= s->size && rd(s, off) == NVS_MAGIC) {
            const uint32_t w1 = rd(s, off + 4u);
            const uint16_t t = (uint16_t)(w1 & 0xFFFFu), l = (uint16_t)(w1 >> 16);
            if ((l % 4u) != 0u || l > NVS_MAX_PAYLOAD || off + rec_size(l) > s->size) { break; }
            bool known = (t == type);
            for (uint8_t k = 0u; k < nt; k++) { known = known || types[k] == t; }
            if (!known && nt < NVS_MAX_TYPES) { types[nt++] = t; }
            off += rec_size(l);
        }
    }

    uint8_t nk = 0u;
    for (uint8_t k = 0u; k < nt; k++) {
        best_t b[2];
        int pick = -1;
        for (uint8_t i = 0u; i < 2u; i++) {
            scan_t sc;
            b[i] = (best_t){ .type = types[k] };
            scan(&n->sec[i], &b[i], 1u, &sc);
            if (b[i].found && (pick < 0 || b[i].counter > b[pick].counter)) { pick = (int)i; }
        }
        if (pick < 0) { continue; }
        const nvs_sector_t* s = &n->sec[pick];
        s_keep[nk].type = types[k];
        s_keep[nk].len = (uint16_t)(rd(s, b[pick].off + 4u) >> 16);
        s_keep[nk].counter = b[pick].counter;
        memcpy(s_keep[nk].data, s->mem + b[pick].off + HDR_WORDS * 4u, s_keep[nk].len);
        nk++;
    }

    nvs_sector_t* s = &n->sec[idx];
    if (!s->erase(s->ctx)) { return false; }
    uint32_t off = 0u;
    for (uint8_t k = 0u; k < nk; k++) {
        if (!put(s, off, s_keep[k].type, s_keep[k].counter, s_keep[k].data, s_keep[k].len)) { return false; }
        off += rec_size(s_keep[k].len);
    }
    return put(s, off, type, counter, data, len);
}

bool nvs_write(nvs_t* n, uint16_t type, const void* data, uint16_t len, uint8_t* copies)
{
    if (copies != NULL) { *copies = 0u; }
    if ((len % 4u) != 0u || len > NVS_MAX_PAYLOAD) { return false; }

    scan_t sc[2];
    uint32_t counter = 0u;
    for (uint8_t i = 0u; i < 2u; i++) {
        scan(&n->sec[i], NULL, 0u, &sc[i]);
        if (sc[i].max_counter > counter) { counter = sc[i].max_counter; }
    }
    counter++;

    uint8_t ok = 0u;
    for (uint8_t i = 0u; i < 2u; i++) {
        nvs_sector_t* s = &n->sec[i];
        scan(s, NULL, 0u, &sc[i]);
        const bool room = !sc[i].unclean && sc[i].free_off + rec_size(len) <= s->size;
        const bool done = room ? put(s, sc[i].free_off, type, counter, (const uint8_t*)data, len)
                               : compact(n, i, type, counter, (const uint8_t*)data, len);
        if (done) { ok++; }
    }
    if (copies != NULL) { *copies = ok; }
    return ok != 0u;
}
