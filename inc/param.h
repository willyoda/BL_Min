/*!
    \file    param.h
    \brief   dual-slot bootloader parameter record (64B)
*/

#ifndef PARAM_H
#define PARAM_H

#include <stdint.h>
#include "flash_ops.h"

#define PARAM_MAGIC          0xA55A5AA5U
#define PARAM_SLOT0_ADDR     PART_PARAM_BASE              /* 0x08210000 */
#define PARAM_SLOT1_ADDR     (PART_PARAM_BASE + 0x1000U)  /* 0x08211000 */

#define PARAM_BANK_A         0U
#define PARAM_BANK_B         1U
#define PARAM_PENDING_NONE   0xFFFFFFFFU

/* upgrade / boot state (param_record_t.state) */
#define STATE_IDLE           0U
#define STATE_DOWNLOADING    1U
#define STATE_VERIFYING      2U
#define STATE_PENDING_BOOT   3U
#define STATE_CONFIRMING     4U
#define STATE_ROLLBACK       5U

#define PARAM_RECORD_SIZE    64U
#define PARAM_CRC_DATA_SIZE  60U   /* bytes covered by crc (excludes crc itself) */

/* Manual bank switch request, set by BL when PA0 is held at reset.
 * Uses a magic value so erased/garbage flash cannot trigger a switch. */
#define PARAM_BANK_SWITCH_REQ  0x5AA5C33CU

typedef enum {
    PARAM_OK = 0,
    PARAM_ERR_NONE,       /* no valid slot */
    PARAM_ERR_ARG,
    PARAM_ERR_FLASH
} param_err_t;

/*
 * Layout = 64B. CRC covers the first 60 bytes.
 * seq and switch_bank_req are carved from the reserved area
 * (not fw_ver / boot_try_count).
 */
typedef struct {
    uint32_t magic;
    uint32_t active_bank;     /* 0=A, 1=B */
    uint32_t pending_bank;    /* 0xFFFFFFFF = none */
    uint32_t state;
    uint32_t fw_a_crc;
    uint32_t fw_b_crc;
    uint32_t fw_ver;
    uint32_t boot_try_count;
    uint32_t rollback_flag;
    uint32_t seq;             /* increments on every param_save */
    uint32_t switch_bank_req; /* PARAM_BANK_SWITCH_REQ = manual A/B toggle */
    uint8_t  reserved[16];
    uint32_t crc;             /* CRC32 of first 60 bytes */
} param_record_t;

void    param_set_default(param_record_t *out);
int32_t param_load(param_record_t *out);            /* PARAM_OK or error */
int32_t param_save(const param_record_t *in);       /* writes the inactive slot */
int32_t param_request_bank_switch(void);            /* set manual A/B toggle request */

/* debug helpers updated by load/save */
uint32_t param_active_slot(void);                   /* 0 or 1; only valid after successful load/save */
uint32_t param_slot_addr(uint32_t slot);            /* slot 0/1 -> flash address */

#endif /* PARAM_H */
