/*!
    \file    param.c
    \brief   dual-slot param record: load arbitration + save to inactive slot
*/

#include "param.h"
#include <stddef.h>

_Static_assert(sizeof(param_record_t) == PARAM_RECORD_SIZE, "param_record_t must be 64 bytes");
_Static_assert(offsetof(param_record_t, crc) == PARAM_CRC_DATA_SIZE, "crc must start at offset 60");

static uint32_t s_active_slot;   /* 0 or 1 after successful load/save */
static int      s_have_active;

/* IEEE 802.3 CRC-32, poly 0xEDB88320 */
static uint32_t param_crc32(const void *data, uint32_t len)
{
    static const uint32_t table[16] = {
        0x00000000U, 0x1DB71064U, 0x3B6E20C8U, 0x26D930ACU,
        0x76DC4190U, 0x6B6B51F4U, 0x4DB26158U, 0x5005713CU,
        0xEDB88320U, 0xF00F9344U, 0xD6D6A3E8U, 0xCB61B38CU,
        0x9B64C2B0U, 0x86D3D2D4U, 0xA00AE278U, 0xBDBDF21CU
    };
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFU;
    uint32_t i;

    for (i = 0U; i < len; i++) {
        crc ^= p[i];
        crc = table[crc & 0x0FU] ^ (crc >> 4);
        crc = table[crc & 0x0FU] ^ (crc >> 4);
    }
    return crc ^ 0xFFFFFFFFU;
}

static int param_seq_after(uint32_t a, uint32_t b)
{
    /* true if a is newer than b, with wrap-safe compare */
    return ((int32_t)(a - b) > 0);
}

static int param_slot_valid(const param_record_t *rec)
{
    uint32_t expect;

    if (rec->magic != PARAM_MAGIC) {
        return 0;
    }
    expect = param_crc32(rec, PARAM_CRC_DATA_SIZE);
    return (expect == rec->crc) ? 1 : 0;
}

static void param_read_slot(uint32_t addr, param_record_t *rec)
{
    flash_read(addr, (uint8_t *)rec, sizeof(*rec));
}

uint32_t param_slot_addr(uint32_t slot)
{
    return (slot == 0U) ? PARAM_SLOT0_ADDR : PARAM_SLOT1_ADDR;
}

uint32_t param_active_slot(void)
{
    return s_active_slot;
}

void param_set_default(param_record_t *out)
{
    if (out == NULL) {
        return;
    }
    *out = (param_record_t){0};
    out->magic = PARAM_MAGIC;
    out->active_bank = PARAM_BANK_A;
    out->pending_bank = PARAM_PENDING_NONE;
    out->state = STATE_IDLE;
    out->seq = 0U;
    /* crc filled by param_save */
}

int32_t param_load(param_record_t *out)
{
    param_record_t s0;
    param_record_t s1;
    int v0;
    int v1;

    if (out == NULL) {
        return PARAM_ERR_ARG;
    }

    param_read_slot(PARAM_SLOT0_ADDR, &s0);
    param_read_slot(PARAM_SLOT1_ADDR, &s1);
    v0 = param_slot_valid(&s0);
    v1 = param_slot_valid(&s1);

    if (!v0 && !v1) {
        s_have_active = 0;
        return PARAM_ERR_NONE;
    }

    if (v0 && !v1) {
        *out = s0;
        s_active_slot = 0U;
    } else if (!v0 && v1) {
        *out = s1;
        s_active_slot = 1U;
    } else if (param_seq_after(s1.seq, s0.seq)) {
        *out = s1;
        s_active_slot = 1U;
    } else {
        /* s0 newer, or equal seq -> prefer Slot0 */
        *out = s0;
        s_active_slot = 0U;
    }

    s_have_active = 1;
    return PARAM_OK;
}

int32_t param_save(const param_record_t *in)
{
    param_record_t cur;
    param_record_t wr;
    uint32_t target_slot;
    uint32_t target_addr;
    int32_t err;

    if (in == NULL) {
        return PARAM_ERR_ARG;
    }

    wr = *in;
    wr.magic = PARAM_MAGIC;

    if (param_load(&cur) == PARAM_OK) {
        target_slot = (s_active_slot == 0U) ? 1U : 0U;
        wr.seq = cur.seq + 1U;
    } else {
        /* first write: use Slot0, keep caller's seq (usually 0 from default) */
        target_slot = 0U;
    }

    wr.crc = param_crc32(&wr, PARAM_CRC_DATA_SIZE);
    target_addr = param_slot_addr(target_slot);

    err = flash_erase_sector(target_addr);
    if (err != FLASH_OK) {
        return PARAM_ERR_FLASH;
    }

    err = flash_write(target_addr, (const uint8_t *)&wr, sizeof(wr));
    if (err != FLASH_OK) {
        return PARAM_ERR_FLASH;
    }

    s_active_slot = target_slot;
    s_have_active = 1;
    (void)s_have_active;
    return PARAM_OK;
}

/*
 * Post a manual A/B toggle request. The switch itself is performed by
 * boot_main() on the next arbitration, so all active_bank changes stay
 * in one place and always go through param_save().
 */
int32_t param_request_bank_switch(void)
{
    param_record_t rec;
    int32_t err;

    err = param_load(&rec);
    if (err != PARAM_OK) {
        return err;
    }

    rec.switch_bank_req = PARAM_BANK_SWITCH_REQ;
    return param_save(&rec);
}
