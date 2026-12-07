/* flash_rec.h for the host tests: each record id kept in RAM. load finds
 * nothing until a save; save returns 0. */
#include "flash_rec.h"

#include <string.h>

#define N_RECS 3

typedef struct {
    bool     valid;
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint32_t seq;
    uint8_t  data[FLASH_REC_MAX_PAYLOAD];
} rec_store_t;

static rec_store_t s_store[N_RECS];

void flash_rec_init(flash_rec_t *r, flash_rec_id_t id, uint32_t magic, uint16_t version,
                    uint16_t size)
{
    memset(r, 0, sizeof *r);
    r->id = id;
    r->magic = magic;
    r->version = version;
    r->size = size <= FLASH_REC_MAX_PAYLOAD ? size : (uint16_t)FLASH_REC_MAX_PAYLOAD;
}

bool flash_rec_load_as(flash_rec_t *r, uint16_t version, uint16_t size, void *payload)
{
    if ((unsigned)r->id >= N_RECS) {
        return false;
    }
    const rec_store_t *e = &s_store[r->id];
    if (!e->valid || e->magic != r->magic || e->version != version || e->size != size) {
        return false;
    }
    memcpy(payload, e->data, size);
    r->seq = e->seq;
    return true;
}

bool flash_rec_load(flash_rec_t *r, void *payload)
{
    return flash_rec_load_as(r, r->version, r->size, payload);
}

int flash_rec_save(flash_rec_t *r, const void *payload)
{
    if ((unsigned)r->id >= N_RECS) {
        return -1;
    }
    rec_store_t *e = &s_store[r->id];
    e->valid = true;
    e->magic = r->magic;
    e->version = r->version;
    e->size = r->size;
    e->seq = r->seq + 1u;
    memcpy(e->data, payload, r->size);
    r->seq = e->seq;
    return 0;
}

int flash_rec_erase(flash_rec_t *r)
{
    if ((unsigned)r->id < N_RECS) {
        s_store[r->id].valid = false;
    }
    r->seq = 0;
    return 0;
}
