/*!
    \file    flash_ops.c
    \brief   Bootloader 内部 Flash 擦除 / 编程 / 读取辅助函数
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
     * 补齐 ECC / 选项字节的粘滞错误标志：
     * fmc_state_get() 会把这三个中的任意一个判为非 READY，
     * flash_map_fmc_state() 再映射成 FLASH_ERR_TIMEOUT；
     * 标志不会自动清除，一旦置位，后续每次擦写都会失败，必须每次操作前清干净。
     */
    fmc_flag_clear(FMC_FLAG_ECCCOR);
    fmc_flag_clear(FMC_FLAG_ECCDET);
    fmc_flag_clear(FMC_FLAG_OBMERR);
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

    /* 绝不擦除正在运行的 Bootloader 镜像 */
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

    /* Flash 内容在 D-Cache 开启时被改写：回读之前先丢弃失效的缓存行 */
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

    /* 完整性一律以回读为准，不能只相信 FMC 返回的状态 */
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
