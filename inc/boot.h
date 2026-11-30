/*!
    \file    boot.h
    \brief   bootloader arbitration (lesson 03): jump + boot_main
*/

#ifndef BOOT_H
#define BOOT_H

#include <stdint.h>
#include "param.h"

#define BOOT_MAX_TRY  3U

int32_t jump_to_bank(uint32_t base); /* 0 = jumped (does not return); <0 = bad vector */
int32_t boot_main(void);             /* load + arbitrate + jump / hang */

uint32_t boot_bank_base(uint32_t bank); /* PARAM_BANK_A/B -> flash base */

#endif /* BOOT_H */
