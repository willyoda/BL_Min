/*!
    \file    download.h
    \brief   lesson 04: UART Intel-HEX image receiver -> pending bank writer
*/

#ifndef DOWNLOAD_H
#define DOWNLOAD_H

#include <stdint.h>

/* serial line: 115200-8-N-1, GD32H757V-START CH340:
 *   USART0_TX = PB14 (AF4), USART0_RX = PB15 (AF4)
 * (H759I-EVAL style PA9/PA10 AF7 is NOT the on-board USB-UART on START) */
#define DOWNLOAD_BAUDRATE  115200U

/* RX line buffer: an ihex data line is <= 2+2+4+2+2*16+2 = 51 chars */
#define HEX_LINE_MAX       96U

/*
 * Blocking: receive a whole Intel HEX text over USART0, validate every
 * line, erase the pending bank, write it, compute its CRC32, then reset.
 * target_bank must be PARAM_BANK_A or PARAM_BANK_B.
 * Does not return on success (NVIC reset); hangs with LED pattern on error.
 */
int32_t download_mode(uint32_t target_bank);

/*
 * Enter upgrade UI: print ACTIVE, default = opposite bank.
 * Operator may send 'A'/'B' within a few seconds; timeout keeps DEFAULT.
 * Returns PARAM_BANK_A or PARAM_BANK_B.
 */
uint32_t download_select_target_bank(void);

/* called from USART0_IRQHandler; only moves bytes, never touches Flash */
void download_uart_rx_isr(void);

/* USART0 init: 115200-8-N-1, RXNE interrupt enabled */
void download_uart_init(void);

/* Poll-mode USART0 + puts — boot_main breadcrumbs (no RX IRQ) */
void bl_trace(const char *s);

/*
 * After a full-bank program, FMC param_save often hangs. Stash bank+CRC in
 * DTCM .noinit, soft-reset, then commit PENDING on the next cold boot_main.
 * Returns 1 if a stash was consumed and param was updated to PENDING_BOOT.
 */
int dl_commit_consume(void);

#endif /* DOWNLOAD_H */
