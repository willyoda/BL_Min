/*!
    \file    boot.c
    \brief   App 跳转 + 启动仲裁（IDLE / 试启动 pending / 回滚）
*/

#include "boot.h"
#include "gd32h73x_75x.h"
#include "systick.h"
#include "download.h"
#include "crc32.h"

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
        bl_trace("JUMP FAIL\r\n");
        return -1;
    }
    bl_trace("JUMP OK\r\n");

    /* Ensure Thumb bit — some images store reset without it */
    if ((reset & 1U) == 0U) {
        reset |= 1U;
    }

    {
        /* flush last UART byte before we tear down the core */
        while (usart_flag_get(USART0, USART_FLAG_TC) == RESET) {
        }
    }

    /*
     * 交接：作废 BL 残留的 I-Cache，避免跳转后 App 取到过时的
     * BL 指令（这正是跳转后卡死的根本原因）。
     * 只清 I-Cache —— 这里绝不能调用 CleanInvalidateDCache（已知会卡死）。
     * SysTick 在此清掉；D-Cache 留给 App 的 SystemInit 处理。
     */
    __disable_irq();
    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL  = 0U;
    SCB->VTOR = base;
    SCB_InvalidateICache();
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


static int bank_is_ab(uint32_t bank)
{
    return ((bank == PARAM_BANK_A) || (bank == PARAM_BANK_B)) ? 1 : 0;
}

/* P2 / step 15: recompute whole-bank CRC and compare with fw_x_crc */
static int bank_crc_ok(uint32_t base, uint32_t expect)
{
    return (crc32_flash(base, CRC32_IMAGE_SIZE) == expect) ? 1 : 0;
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
 * 清除待验证的试启动记录；不改动 active_bank。
 * 先落盘参数，再跳转到活动区；成功则不返回。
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

    /* Soft-reset after download: promote DOWNLOADING -> PENDING while FMC is cold */
    (void)dl_commit_consume();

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
            bl_trace("APP ADDR FAIL\r\n");
            do_rollback(&rec);
        }
        bl_trace("APP ADDR OK\r\n");

        if (rec.boot_try_count >= BOOT_MAX_TRY) {
            bl_trace("TRY FAIL MAX\r\n");
            do_rollback(&rec); /* defense 2 */
        }

        /*
         * 这里不做试启动计数的落盘：param_save 在这条路径上曾卡住
         * （与下载后同样的 FMC 粘滞标志问题）。计数只在本次启动的 RAM 里保留；
         * P5 阶段可以用更安全的提交方式再补上落盘。继续往下做 CRC 校验。
         */
        rec.boot_try_count++;
        {
            char buf[16];
            uint32_t n = rec.boot_try_count;

            /* TRY OK n/m — both single-digit for BOOT_MAX_TRY=3 */
            buf[0]  = 'T';
            buf[1]  = 'R';
            buf[2]  = 'Y';
            buf[3]  = ' ';
            buf[4]  = 'O';
            buf[5]  = 'K';
            buf[6]  = ' ';
            buf[7]  = (char)('0' + (n % 10U));
            buf[8]  = '/';
            buf[9]  = (char)('0' + (BOOT_MAX_TRY % 10U));
            buf[10] = '\r';
            buf[11] = '\n';
            buf[12] = '\0';
            bl_trace(buf);
        }

        expect_crc = (rec.pending_bank == PARAM_BANK_B) ? rec.fw_b_crc : rec.fw_a_crc;
        if (!bank_crc_ok(boot_bank_base(rec.pending_bank), expect_crc)) {
            bl_trace("CRC FAIL\r\n");
            do_rollback(&rec); /* defense 1 — CRC mismatch */
        }
        bl_trace("CRC OK\r\n");

        jump_or_recover(rec.pending_bank);
        break;

    case STATE_DOWNLOADING:
        /* resume the interrupted download: BL must not jump into a half-written image */
        download_mode(rec.pending_bank);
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
