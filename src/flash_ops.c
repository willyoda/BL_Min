/*!
    \file    flash_ops.c
    \brief   internal Flash erase / program / read helpers for bootloader
*/

#include "gd32h73x_75x.h"
#include "flash_ops.h"
#include <string.h>

static void flash_clear_status_flags(void)
{
    fmc_flag_clear(FMC_FLAG_END);
    fmc_flag_clear(FMC_FLAG_WPERR);
    fmc_flag_clear(FMC_FLAG_PGSERR);
    fmc_flag_clear(FMC_FLAG_RPERR);
    fmc_flag_clear(FMC_FLAG_RSERR);
    /*
     * LAYOUT CONTROL: three extra fmc_flag_clear calls to keep the exact code
     * size / function addresses identical to the ECC variant, but clearing a
     * flag that is already cleared above (END). Isolates layout vs function.
     */
    fmc_flag_clear(FMC_FLAG_END);
    fmc_flag_clear(FMC_FLAG_END);
    fmc_flag_clear(FMC_FLAG_END);
}

static void flash_invalidate_dcache(uint32_t addr, uint32_t len)
{
    if (len == 0U) {
        return;
    }
    SCB_InvalidateDCache_by_Addr((volatile void *)addr, (int32_t)len);
}

static int32_t flash_map_fmc_state(fmc_state_enum st)
{
    return (st == FMC_READY) ? FLASH_OK : FLASH_ERR_TIMEOUT;
}

int32_t flash_erase_sector(uint32_t addr)
{
    fmc_state_enum st;

    /* never erase the running bootloader image */
    if (addr < (PART_BL_BASE + PART_BL_SIZE)) {
        return FLASH_ERR_ADDR;
    }
    if ((addr % 4U) != 0U) {
        return FLASH_ERR_ADDR;
    }

    __DSB();
    __ISB();
    __disable_irq();
    fmc_unlock();
    flash_clear_status_flags();

    st = fmc_sector_erase(addr);

    flash_clear_status_flags();
    fmc_lock();
    __enable_irq();

    if (st != FMC_READY) {
        return flash_map_fmc_state(st);
    }

    /* Flash content changed under D-Cache: drop stale lines before any readback */
    flash_invalidate_dcache(addr & ~(FLASH_SECTOR_SIZE - 1U), FLASH_SECTOR_SIZE);
    return FLASH_OK;
}

int32_t flash_write(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    fmc_state_enum st;
    uint32_t i;

    if ((buf == NULL) || ((addr % 4U) != 0U) || ((len % 4U) != 0U)) {
        return FLASH_ERR_ADDR;
    }
    if (addr < (PART_BL_BASE + PART_BL_SIZE)) {
        return FLASH_ERR_ADDR;
    }

    __DSB();
    __ISB();
    __disable_irq();
    fmc_unlock();
    flash_clear_status_flags();

    for (i = 0U; i < len; i += 4U) {
        uint32_t word;

        memcpy(&word, buf + i, 4U);
        st = fmc_word_program(addr + i, word);
        if (st != FMC_READY) {
            flash_clear_status_flags();
            fmc_lock();
            __enable_irq();
            return flash_map_fmc_state(st);
        }
    }

    flash_clear_status_flags();
    fmc_lock();
    __enable_irq();

    flash_invalidate_dcache(addr, len);

    /* integrity always comes from readback, not from trusting FMC status alone */
    for (i = 0U; i < len; i += 4U) {
        uint32_t expect;

        memcpy(&expect, buf + i, 4U);
        if (*(volatile uint32_t *)(addr + i) != expect) {
            return FLASH_ERR_VERIFY;
        }
    }

    return FLASH_OK;
}

void flash_read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if ((buf == NULL) || (len == 0U)) {
        return;
    }

    flash_invalidate_dcache(addr, len);
    memcpy(buf, (const void *)addr, len);
}
