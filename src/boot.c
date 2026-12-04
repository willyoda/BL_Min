/*!
    \file    boot.c
    \brief   App jump + boot arbitration (IDLE / pending try / rollback)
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
    /* LED1+LED4: no valid param / refuse jump */
    while (1) {
        gpio_bit_set(GPIOC, GPIO_PIN_6 | GPIO_PIN_9);
        delay_1ms(200U);
        gpio_bit_reset(GPIOC, GPIO_PIN_6 | GPIO_PIN_9);
        delay_1ms(200U);
    }
}

static void download_hang(void)
{
    /* LED2+LED3: DOWNLOADING — stay in BL (lesson 04 later) */
    while (1) {
        gpio_bit_set(GPIOC, GPIO_PIN_7 | GPIO_PIN_8);
        delay_1ms(400U);
        gpio_bit_reset(GPIOC, GPIO_PIN_7 | GPIO_PIN_8);
        delay_1ms(400U);
    }
}

static int bank_is_ab(uint32_t bank)
{
    return ((bank == PARAM_BANK_A) || (bank == PARAM_BANK_B)) ? 1 : 0;
}

/* step 6 will replace this stub with a real image CRC check */
static int bank_crc_ok(uint32_t base, uint32_t expect)
{
    (void)base;
    (void)expect;
    return 1;
}

static void jump_or_recover(uint32_t bank)
{
    if (!bank_is_ab(bank)) {
        recovery_hang();
    }
    if (jump_to_bank(boot_bank_base(bank)) != 0) {
        recovery_hang();
    }
}

/*
 * Clear pending trial; do NOT change active_bank.
 * Saves then jumps active. Does not return on success.
 */
static void do_rollback(param_record_t *rec)
{
    rec->pending_bank   = PARAM_PENDING_NONE;
    rec->state          = STATE_IDLE;
    rec->boot_try_count = 0U;
    /* active_bank unchanged — pending never became official */

    if (param_save(rec) != PARAM_OK) {
        recovery_hang();
    }
    jump_or_recover(rec->active_bank);
}

int32_t boot_main(void)
{
    param_record_t rec;
    uint32_t expect_crc;

    if (param_load(&rec) != PARAM_OK) {
        recovery_hang();
    }
    SCB_CleanDCache_by_Addr((void *)&rec, (int32_t)sizeof(rec));

    if (!bank_is_ab(rec.active_bank)) {
        recovery_hang();
    }

    /* manual A/B toggle: PA0 held at reset posted this request */
    if (rec.switch_bank_req == PARAM_BANK_SWITCH_REQ) {
        rec.switch_bank_req = 0U;
        rec.rollback_flag   = 0U;
        rec.active_bank     = (rec.active_bank == PARAM_BANK_A) ? PARAM_BANK_B : PARAM_BANK_A;
        rec.pending_bank    = PARAM_PENDING_NONE;
        rec.state           = STATE_IDLE;
        rec.boot_try_count  = 0U;
        if (param_save(&rec) != PARAM_OK) {
            recovery_hang();
        }
    }

    /* step 4: manual rollback request */
    if (rec.rollback_flag != 0U) {
        rec.rollback_flag = 0U;
        do_rollback(&rec);
    }

    switch (rec.state) {
    case STATE_PENDING_BOOT:
    case STATE_CONFIRMING:
        if (!bank_is_ab(rec.pending_bank)) {
            do_rollback(&rec);
        }

        expect_crc = (rec.pending_bank == PARAM_BANK_B) ? rec.fw_b_crc : rec.fw_a_crc;
        if (!bank_crc_ok(boot_bank_base(rec.pending_bank), expect_crc)) {
            do_rollback(&rec); /* defense 1 — stub always OK until step 6 */
        }

        if (rec.boot_try_count >= BOOT_MAX_TRY) {
            do_rollback(&rec); /* defense 2 */
        }

        /* book the attempt before jump */
        rec.boot_try_count++;
        if (param_save(&rec) != PARAM_OK) {
            recovery_hang();
        }
        jump_or_recover(rec.pending_bank);
        break;

    case STATE_DOWNLOADING:
        download_hang();
        break;

    case STATE_IDLE:
    case STATE_VERIFYING:
    case STATE_ROLLBACK:
    default:
        jump_or_recover(rec.active_bank);
        break;
    }

    return -1;
}
