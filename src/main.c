/*!
    \file    main.c
    \brief   running LED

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

/* 1 = param-sector erase/write experiment; 0 = normal App jump */
#ifndef FLASH_OPS_EXPERIMENT
#define FLASH_OPS_EXPERIMENT 1
#endif

/*!
    \brief      enable the CPU Chache
    \param[in]  none
    \param[out] none
    \retval     none
*/
static void cache_enable(void)
{
    /* Enable I-Cache */
    SCB_EnableICache();

    /* Enable D-Cache */
    SCB_EnableDCache();
}

static void delay_ms(uint32_t ms)
{
    delay_1ms(ms);
}

/* GPIO_PIN_6 (PC6) is the bootloader status LED, active high */
static void led_on(void)
{
    gpio_bit_set(GPIOC, GPIO_PIN_6);
}

static void led_off(void)
{
    gpio_bit_reset(GPIOC, GPIO_PIN_6);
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

#if (FLASH_OPS_EXPERIMENT == 0)
#define APP_BASE      0x08010000U          /* APP A 区基址（分区表） */

/* 检查 App 向量表是否合法：初始 SP 必须落在 RAM 区间内 */
static int app_is_valid(void)
{
   uint32_t sp = *(volatile uint32_t *)APP_BASE;

	if ((sp & 0x3U) != 0U) return 0;              /* 4 字节对齐 */

	/* GD32H757 合法栈区：DTCM 0x2000xxxx  或  AXI SRAM 0x2400xxxx */
	int in_dtcm = (sp >= 0x20000000U && sp <= 0x20080000U);
	int in_axi  = (sp >= 0x24000000U && sp <= 0x24100000U);

	return (in_dtcm || in_axi) ? 1 : 0;

}

static void app_jump(void)
{
    uint32_t sp    = *(volatile uint32_t *)APP_BASE;        /* 第 0 项：初始 SP */
    uint32_t reset = *(volatile uint32_t *)(APP_BASE + 4U); /* 第 1 项：Reset_Handler */

    __disable_irq();                 /* 1. 关总中断（跳转期间不许来中断） */
    SysTick->CTRL = 0U;              /* 2. 停掉 Bootloader 自己用的 SysTick */
    SCB_CleanInvalidateDCache();     /* 3a. 清数据缓存：写回脏数据到内存 */
    SCB_InvalidateICache();          /* 3b. 失效指令缓存：强制重新取指（M7 必做） */
    SCB->VTOR = APP_BASE;            /* 4. 中断向量表重定位到 App 区 */
    __DSB(); __ISB();                /* 5. 等上述改动真正生效 */

    /* 6~8. 最后三步用内联汇编完成：sp / reset 走寄存器，不留在 C 栈帧里。
     *      若用 __set_MSP(sp) + reset() 的纯 C 写法，切换栈后
     *      编译器会从"新栈"取局部变量 reset，读到未初始化的 App 栈内容 → 跳飞。 */
    __asm volatile(
        "msr msp, %0  \n"     /* 装 App 栈指针（= 硬件复位第 1 步） */
        "cpsie i      \n"     /* 开总中断 */
        "bx   %1      \n"     /* 跳 App Reset_Handler */
        :
        : "r"(sp), "r"(reset)
        : "memory"
    );
}
#else
/* Debugger watch helper: 1=erased, 2=written, 3=and-demo done.
 * AXISRAM is D-Cacheable; DAP/GDB reads bypass CPU cache, so flush after write. */
volatile uint32_t g_flash_exp_stage;
volatile int32_t  g_flash_exp_err;
uint8_t  ffchk[16];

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
    g_flash_exp_stage = 1U; /* Memory @0x08210000 should be all 0xFF */
    flash_exp_publish();

    err = flash_write(PART_PARAM_BASE, (const uint8_t *)pattern1, sizeof(pattern1));
    if (err != FLASH_OK) {
        flash_exp_fail(err);
    }
    flash_read(PART_PARAM_BASE, (uint8_t *)old, sizeof(old));
    g_flash_exp_stage = 2U; /* Memory should show 11 22 33 44 ... */
    flash_exp_publish();

    /* no erase: program 0 → readback ≈ old & new (here all zeros) */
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

    /* success: slow blink twice, then stay on */
    led_blink(2U, 500U, 500U);
    led_on();
    while (1) {
    }
}
#endif

/*!
    \brief      main function
    \param[in]  none
    \param[out] none
    \retval     none
*/
int main(void)
{
    /* enable the CPU Cache */
    cache_enable();
    /* configure systick */
    systick_config();

    /* enable the LED GPIO clock */
    rcu_periph_clock_enable(RCU_GPIOC);
    /* configure LED GPIO pin: PC6 */
    gpio_mode_set(GPIOC, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_6);
    gpio_output_options_set(GPIOC, GPIO_OTYPE_PP, GPIO_OSPEED_60MHZ, GPIO_PIN_6);

    /* reset LED GPIO pin */
    gpio_bit_reset(GPIOC, GPIO_PIN_6);

    led_blink(3U, 50,50U);  /* boot marker */

#if (FLASH_OPS_EXPERIMENT != 0)
    flash_ops_experiment();
#else
    if (!app_is_valid()) {
        led_blink(5U, 80U, 80U); /* fast 5 = vector check failed */
        while (1);
    }

    led_blink(2U, 500U, 500U);   /* slow 2 = about to jump */
    app_jump();
#endif
}
