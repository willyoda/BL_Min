/*!
    \file    main.c
    \brief   BL_min: App jump / flash_ops experiment / param dual-slot experiment

    \version 2026-07-31, V2.3.0, demo for GD32H73x_75x
*/

/*
    Copyright (c) 2026 GigaDevice Semiconductor Inc.

    Redistribution and use in source and binary forms, with or without modification, 
are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice, this 
       list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice, 
       this list of conditions and the following disclaimer in the documentation 
       and/or other materials provided with the distribution.
    3. Neither the name of the copyright holder nor the names of its contributors 
       may be used to endorse or promote products derived from this software without 
       specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" 
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED 
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. 
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, 
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT 
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR 
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, 
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) 
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY 
OF SUCH DAMAGE.
*/

#include "gd32h73x_75x.h"
#include "systick.h"
#include "flash_ops.h"
#include "param.h"
#include "boot.h"
#include "download.h"

/*
 * 0 = jump APP A (lesson 01)
 * 1 = flash erase/write experiment (lesson 02 stage 1)
 * 2 = param dual-slot experiment (lesson 02 stage 2)
 * 3 = boot_main IDLE arbitration (lesson 03 steps 1-3)
 */
#ifndef BL_EXPERIMENT_MODE
#define BL_EXPERIMENT_MODE 3
#endif

static void cache_enable(void)
{
    SCB_EnableICache();
    SCB_EnableDCache();
}

/* Board LEDs on GPIOC (same as myled_fast_64K):
 *   LED1 = GPIO_PIN_6 = PC6
 *   LED2 = GPIO_PIN_7 = PC7
 *   LED3 = GPIO_PIN_8 = PC8
 *   LED4 = GPIO_PIN_9 = PC9
 */
#define LED_ALL   (GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9)
#define LED1      GPIO_PIN_6   /* PC6 */
#define LED2      GPIO_PIN_7   /* PC7 */
#define LED3      GPIO_PIN_8   /* PC8 */
#define LED4      GPIO_PIN_9   /* PC9 */

static void delay_ms(uint32_t ms)
{
    delay_1ms(ms);
}

static void led_all_off(void)
{
    gpio_bit_reset(GPIOC, LED_ALL);
}

static void led_on_mask(uint32_t pins)
{
    gpio_bit_set(GPIOC, pins);
}

static void led_off_mask(uint32_t pins)
{
    gpio_bit_reset(GPIOC, pins);
}

/* status LED (LED1 / PC6): keep old single-LED helpers for blink patterns */
static void led_on(void)
{
    led_on_mask(LED1);
}

static void led_off(void)
{
    led_off_mask(LED1);
}

static void led_blink(uint32_t times, uint32_t on_ms, uint32_t off_ms)
{
    uint32_t i;

    for (i = 0U; i < times; i++) {
        led_on();
        delay_ms(on_ms);
        led_off();
        delay_ms(off_ms);
    }
}

static void led_blink_mask(uint32_t pins, uint32_t times, uint32_t on_ms, uint32_t off_ms)
{
    uint32_t i;

    for (i = 0U; i < times; i++) {
        led_on_mask(pins);
        delay_ms(on_ms);
        led_off_mask(pins);
        delay_ms(off_ms);
    }
}

/* User key on GD32H757V-START: PA0, external pull-up, pressed = RESET/low.
 * Read only at boot so the App owns no flash-write responsibility. */
#define KEY_GPIO_PORT  GPIOA
#define KEY_GPIO_PIN   GPIO_PIN_0

static void key_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    gpio_mode_set(KEY_GPIO_PORT, GPIO_MODE_INPUT, GPIO_PUPD_NONE, KEY_GPIO_PIN);
}

static int key_held_ms(uint32_t ms)
{
    if (gpio_input_bit_get(KEY_GPIO_PORT, KEY_GPIO_PIN) != RESET) {
        return 0;
    }
    delay_ms(ms);
    return (gpio_input_bit_get(KEY_GPIO_PORT, KEY_GPIO_PIN) == RESET) ? 1 : 0;
}

#if (BL_EXPERIMENT_MODE == 1)

volatile uint32_t g_flash_exp_stage;
volatile int32_t  g_flash_exp_err;
uint8_t ffchk[16];

static void flash_exp_publish(void)
{
    SCB_CleanDCache_by_Addr((void *)&g_flash_exp_stage, (int32_t)sizeof(g_flash_exp_stage));
    SCB_CleanDCache_by_Addr((void *)&g_flash_exp_err, (int32_t)sizeof(g_flash_exp_err));
    SCB_CleanDCache_by_Addr((void *)ffchk, (int32_t)sizeof(ffchk));
}

static void flash_exp_fail(int32_t err)
{
    uint32_t groups = 3U;

    g_flash_exp_err = err;
    flash_exp_publish();
    if (err == FLASH_ERR_ADDR) {
        groups = 1U;
    } else if (err == FLASH_ERR_TIMEOUT) {
        groups = 2U;
    } else if (err == FLASH_ERR_VERIFY) {
        groups = 3U;
    }

    while (1) {
        led_blink(groups, 80U, 80U);
        delay_ms(600U);
    }
}

static void flash_ops_experiment(void)
{
    static const uint32_t pattern1[4] = {
        0x11223344U, 0x55667788U, 0x99AABBCCU, 0xDDEEFF00U
    };
    static const uint32_t pattern2[4] = {
        0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U
    };
    uint32_t old[4];
    uint32_t got[4];
    int32_t  err;
    uint32_t i;

    g_flash_exp_stage = 0U;
    g_flash_exp_err = FLASH_OK;
    flash_exp_publish();

    err = flash_erase_sector(PART_PARAM_BASE);
    if (err != FLASH_OK) {
        flash_exp_fail(err);
    }

    flash_read(PART_PARAM_BASE, ffchk, sizeof(ffchk));
    for (i = 0U; i < sizeof(ffchk); i++) {
        if (ffchk[i] != 0xFFU) {
            flash_exp_fail(FLASH_ERR_VERIFY);
        }
    }
    g_flash_exp_stage = 1U;
    flash_exp_publish();

    err = flash_write(PART_PARAM_BASE, (const uint8_t *)pattern1, sizeof(pattern1));
    if (err != FLASH_OK) {
        flash_exp_fail(err);
    }
    flash_read(PART_PARAM_BASE, (uint8_t *)old, sizeof(old));
    g_flash_exp_stage = 2U;
    flash_exp_publish();

    err = flash_write(PART_PARAM_BASE, (const uint8_t *)pattern2, sizeof(pattern2));
    if (err != FLASH_OK) {
        flash_exp_fail(err);
    }
    flash_read(PART_PARAM_BASE, (uint8_t *)got, sizeof(got));
    for (i = 0U; i < 4U; i++) {
        if (got[i] != (old[i] & pattern2[i])) {
            flash_exp_fail(FLASH_ERR_VERIFY);
        }
    }
    g_flash_exp_stage = 3U;
    flash_exp_publish();

    led_blink(2U, 500U, 500U);
    led_on();
    while (1) {
    }
}

#elif (BL_EXPERIMENT_MODE == 2)

/* 1=first save, 2=reload ok, 3=10x alternate ok */
volatile uint32_t g_param_exp_stage;
volatile int32_t  g_param_exp_err;
volatile uint32_t g_param_active_slot;
volatile uint32_t g_param_seq;
param_record_t    g_param_rec;

/* stage on LED2..LED4; LED1 remains blink/status */
static void led_show_stage(uint32_t stage)
{
    led_off_mask(LED2 | LED3 | LED4);
    if (stage >= 1U) {
        led_on_mask(LED2);
    }
    if (stage >= 2U) {
        led_on_mask(LED3);
    }
    if (stage >= 3U) {
        led_on_mask(LED4);
    }
}

/* active param slot: Slot0 -> LED2, Slot1 -> LED3 */
static void led_show_slot(uint32_t slot)
{
    led_off_mask(LED2 | LED3);
    if (slot == 0U) {
        led_on_mask(LED2);
    } else {
        led_on_mask(LED3);
    }
}

static void param_exp_publish(void)
{
    SCB_CleanDCache_by_Addr((void *)&g_param_exp_stage, (int32_t)sizeof(g_param_exp_stage));
    SCB_CleanDCache_by_Addr((void *)&g_param_exp_err, (int32_t)sizeof(g_param_exp_err));
    SCB_CleanDCache_by_Addr((void *)&g_param_active_slot, (int32_t)sizeof(g_param_active_slot));
    SCB_CleanDCache_by_Addr((void *)&g_param_seq, (int32_t)sizeof(g_param_seq));
    SCB_CleanDCache_by_Addr((void *)&g_param_rec, (int32_t)sizeof(g_param_rec));
}

static void param_exp_fail(int32_t err)
{
    g_param_exp_err = err;
    param_exp_publish();
    while (1) {
        led_blink(4U, 80U, 80U);
        delay_ms(600U);
    }
}

static void param_dual_experiment(void)
{
    param_record_t rec;
    param_record_t check;
    int32_t err;
    uint32_t i;
    uint32_t expect_seq;
    uint32_t slot;
    uint32_t prev_slot;

    g_param_exp_stage = 0U;
    g_param_exp_err = PARAM_OK;
    param_exp_publish();

    /* wipe both slots so first boot path is deterministic */
    err = flash_erase_sector(PARAM_SLOT0_ADDR);
    if (err != FLASH_OK) {
        param_exp_fail(err);
    }
    err = flash_erase_sector(PARAM_SLOT1_ADDR);
    if (err != FLASH_OK) {
        param_exp_fail(err);
    }

    err = param_load(&rec);
    if (err != PARAM_ERR_NONE) {
        param_exp_fail(err);
    }

    param_set_default(&rec);
    rec.fw_ver = 0x00010000U;
    rec.active_bank = PARAM_BANK_B; /* board test: after save, mode3 should jump App B */
    /* stack is D-cacheable; DAP/GDB bypasses CPU cache — flush before watch */
    SCB_CleanDCache_by_Addr((void *)&rec, (int32_t)sizeof(rec));
    err = param_save(&rec);
    if (err != PARAM_OK) {
        param_exp_fail(err);
    }
    g_param_active_slot = param_active_slot();
    g_param_rec = rec;
    g_param_seq = 0U; /* first save kept seq from default */
    /* after save, active record on flash has seq 0; reload to sync watch copy */
    err = param_load(&g_param_rec);
    if (err != PARAM_OK) {
        param_exp_fail(err);
    }
    SCB_CleanDCache_by_Addr((void *)&g_param_rec, (int32_t)sizeof(g_param_rec));
    g_param_seq = g_param_rec.seq;
    g_param_active_slot = param_active_slot();
    g_param_exp_stage = 1U; /* Memory @Slot0 should show magic A55A5AA5 */
    param_exp_publish();
    led_show_slot(g_param_active_slot);
    delay_ms(200U);

    err = param_load(&check);
    if (err != PARAM_OK) {
        param_exp_fail(err);
    }
    if ((check.magic != PARAM_MAGIC) ||
        (check.active_bank != PARAM_BANK_B) || /* must match the save above */
        (check.fw_ver != 0x00010000U) ||
        (check.seq != 0U)) {
        param_exp_fail(PARAM_ERR_FLASH);
    }
    g_param_rec = check;
    g_param_seq = check.seq;
    g_param_active_slot = param_active_slot();
    g_param_exp_stage = 2U;
    param_exp_publish();

    /* 10 alternating saves: slot toggles, seq 1..10 */
    prev_slot = param_active_slot();
    expect_seq = check.seq;
    for (i = 0U; i < 10U; i++) {
        check.boot_try_count = i + 1U;
        err = param_save(&check);
        if (err != PARAM_OK) {
            param_exp_fail(err);
        }
        expect_seq++;
        slot = param_active_slot();
        if (slot == prev_slot) {
            param_exp_fail(PARAM_ERR_FLASH);
        }
        err = param_load(&check);
        if (err != PARAM_OK) {
            param_exp_fail(err);
        }
        if (check.seq != expect_seq) {
            param_exp_fail(PARAM_ERR_FLASH);
        }
        prev_slot = slot;
        g_param_rec = check;
        g_param_seq = check.seq;
        g_param_active_slot = slot;
        param_exp_publish();
        led_show_slot(slot); /* LED2=Slot0, LED3=Slot1 while alternating */
        delay_ms(1000U);
    }

    g_param_exp_stage = 3U;
    param_exp_publish();

    led_blink(2U, 500U, 500U);
    led_on();
    while (1) {
    }
}

#endif

int main(void)
{
    cache_enable();
    systick_config();

    rcu_periph_clock_enable(RCU_GPIOC);
    gpio_mode_set(GPIOC, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, LED_ALL);
    gpio_output_options_set(GPIOC, GPIO_OTYPE_PP, GPIO_OSPEED_60MHZ, LED_ALL);
    led_all_off();

#if (BL_EXPERIMENT_MODE == 3)
    /* PA0 at reset:
     *   short hold (~100 ms) -> toggle A/B, then jump
     *   long hold  (>2 s)    -> upgrade: print ACTIVE, pick A/B (default=opposite)
     * Plain reset does nothing.
     * Soft-reset after download often still has PA0 held — do not steal
     * PENDING/DOWNLOADING arbitration back into the upgrade UI. */
    {
        param_record_t peek;
        int key_ok = 1;

        if (param_load(&peek) == PARAM_OK) {
            if ((peek.state == STATE_PENDING_BOOT) ||
                (peek.state == STATE_CONFIRMING) ||
                (peek.state == STATE_DOWNLOADING)) {
                key_ok = 0;
            }
        }

        key_init();
        if (key_ok && key_held_ms(100U)) {
            if (key_held_ms(2000U)) {
                uint32_t target;

                led_blink_mask(LED4, 3U, 100U, 100U); /* upgrade mode marker */
                target = download_select_target_bank();
                download_mode(target);
            } else {
                led_blink_mask(LED2 | LED3, 2U, 100U, 100U); /* switch request accepted */
                if (param_request_bank_switch() != PARAM_OK) {
                    led_blink_mask(LED4, 5U, 80U, 80U);      /* no valid param slot */
                    while (1) {
                    }
                }
            }
        }
    }
#endif

    led_blink(3U, 50U, 50U); /* boot marker: LED1/PC6 */

#if (BL_EXPERIMENT_MODE == 1)
    flash_ops_experiment();
#elif (BL_EXPERIMENT_MODE == 2)
    param_dual_experiment();
#elif (BL_EXPERIMENT_MODE == 3)
    led_blink(2U, 200U, 200U); /* about to arbitrate: LED1/PC6 */
    boot_main();
#else
    led_blink(2U, 500U, 500U);
    if (jump_to_bank(PART_APPA_BASE) != 0) {
        while (1) {
            led_blink(5U, 80U, 80U);
            delay_ms(600U);
        }
    }
#endif
}
