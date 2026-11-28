/*!
    \file    flash_ops.h
    \brief   internal Flash erase / program / read helpers for bootloader
*/

#ifndef FLASH_OPS_H
#define FLASH_OPS_H

#include <stdint.h>

#define FLASH_SECTOR_SIZE   0x1000U                /* 4KB uniform sector */
#define FLASH_TOTAL_SIZE    (3840U * 1024U)

/* partition map (frozen design) */
#define PART_BL_BASE        0x08000000U            /* 64KB  Bootloader */
#define PART_BL_SIZE        (64U * 1024U)
#define PART_APPA_BASE      0x08010000U            /* 1MB   APP A */
#define PART_APPB_BASE      0x08110000U            /* 1MB   APP B */
#define PART_PARAM_BASE     0x08210000U            /* 8KB   param (Slot0/Slot1) */

typedef enum {
    FLASH_OK = 0,
    FLASH_ERR_ADDR,        /* out of range / unaligned / erase BL self */
    FLASH_ERR_TIMEOUT,     /* FMC busy wait timeout or FMC error */
    FLASH_ERR_VERIFY       /* post-write readback mismatch */
} flash_err_t;

int32_t flash_erase_sector(uint32_t addr);
int32_t flash_write(uint32_t addr, const uint8_t *buf, uint32_t len);
void    flash_read(uint32_t addr, uint8_t *buf, uint32_t len);

#endif /* FLASH_OPS_H */
