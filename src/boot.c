/*!
    \file    boot.c
    \brief   parameterized App jump and IDLE-only boot arbitration
*/

#include "boot.h"
#include "gd32h73x_75x.h"
#include "systick.h"

static int bank_sp_ok(uint32_t sp)
{
    int in_dtcm;
    int in_axi;

    if ((sp & 0x3U) != 0U) {
        return 0;
    }

    in_dtcm = (sp >= 0x20000000U && sp <= 0x20080000U);
    in_axi  = (sp >= 0x24000000U && sp <= 0x24100000U);
    return (in_dtcm || in_axi) ? 1 : 0;
}

uint32_t boot_bank_base(uint32_t bank)
{
    return (bank == PARAM_BANK_B) ? PART_APPB_BASE : PART_APPA_BASE;
}

int32_t jump_to_bank(uint32_t base)
{
    uint32_t sp;
    uint32_t reset;

    sp    = *(volatile uint32_t *)base;
    reset = *(volatile uint32_t *)(base + 4U);

    if (!bank_sp_ok(sp)) {
        return -1;
    }

    __disable_irq();
    SysTick->CTRL = 0U;
    SCB_CleanInvalidateDCache();
    SCB_InvalidateICache();
    SCB->VTOR = base;
    __DSB();
    __ISB();

    __asm volatile(
        "msr msp, %0  \n"
        "cpsie i      \n"
        "bx   %1      \n"
        :
        : "r"(sp), "r"(reset)
        : "memory"
    );

    return -1; /* not reached */
}

static void recovery_hang(void)
{
    /* LED1(PC6)+LED4(PC9) blink: no valid param / refuse jump */
    while (1) {
        gpio_bit_set(GPIOC, GPIO_PIN_6 | GPIO_PIN_9);   /* LED1 | LED4 */
        delay_1ms(200U);
        gpio_bit_reset(GPIOC, GPIO_PIN_6 | GPIO_PIN_9); /* LED1 | LED4 */
        delay_1ms(200U);
    }
}

int32_t boot_main(void)
{
    param_record_t rec;
    uint32_t base;

    if (param_load(&rec) != PARAM_OK) {
        recovery_hang();
    }
    SCB_CleanDCache_by_Addr((void *)&rec, (int32_t)sizeof(rec));
 
    /* step 3: treat every valid record as IDLE — jump active_bank only */
    (void)rec.state;
    if ((rec.active_bank != PARAM_BANK_A) && (rec.active_bank != PARAM_BANK_B)) {
        recovery_hang();
    }

    base = boot_bank_base(rec.active_bank);
    if (jump_to_bank(base) != 0) {
        recovery_hang();
    }

    return -1;
}
