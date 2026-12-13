/*!
    \file    download.c
    \brief   lesson 04: UART Intel-HEX receiver -> pending bank writer

    Design note (deviates from the course's "parse while writing" skeleton):
    the H7 has a single flash bank, so erasing 1 MB (256 sectors) stalls
    instruction fetch and interrupts for seconds.  Receiving while erasing
    would overrun the RX line buffer.  We therefore:
      1) receive the whole HEX text into SRAM first (EOF terminated),
      2) then erase + validate + write the pending bank.
    The line buffer is only 96 bytes; the whole HEX IMAGE is kept in
    HEX_TEXT_MAX.  For the current 55 KB slow-blink image the HEX text is
    about 10 KB, well inside 64 KB.
*/

#include "gd32h73x_75x.h"
#include "download.h"
#include "flash_ops.h"
#include "param.h"
#include "boot.h"
#include "systick.h"
#include "crc32.h"

#define DL_LED1   GPIO_PIN_6
#define DL_LED2   GPIO_PIN_7
#define DL_LED3   GPIO_PIN_8
#define DL_LED4   GPIO_PIN_9
#define DL_LEDS   (DL_LED1 | DL_LED2 | DL_LED3 | DL_LED4)

#define HEX_TEXT_MAX  65536U
#define HEX_DATA_MAX  16U
#define RX_TIMEOUT_MS 30000U

static volatile uint8_t  s_rx[HEX_TEXT_MAX];
static volatile uint32_t s_rx_len;
static volatile uint32_t s_line_start;
static volatile uint8_t  s_rx_eof;
static volatile uint8_t  s_rx_overflow;

static uint32_t s_target_base;
static uint32_t s_written_lines;
static uint32_t s_bad_lines;

static void led_mask(uint32_t pins, int on)
{
    if (on) {
        gpio_bit_set(GPIOC, pins);
    } else {
        gpio_bit_reset(GPIOC, pins);
    }
}

static void uart_putc(char c)
{
    while (usart_flag_get(USART0, USART_FLAG_TBE) == RESET) {
    }
    usart_data_transmit(USART0, (uint16_t)c);
}

static void uart_puts(const char *s)
{
    while (*s != '\0') {
        uart_putc(*s++);
    }
    delay_1ms(0U); /* EXP-A: 0ms — isolate whether BL's 10ms pacing affects App boot */
}

#define SELECT_TIMEOUT_MS  10000U

static void uart_puts_bank(uint32_t bank)
{
    if (bank == PARAM_BANK_A) {
        uart_puts("A");
    } else if (bank == PARAM_BANK_B) {
        uart_puts("B");
    } else {
        uart_puts("?");
    }
}

/* TX+RX, no IRQ — used while picking A/B so keys do not enter the HEX buffer */
static void download_uart_init_poll(void)
{
    /* GD32H757V-START on-board CH340: USART0_TX=PB14, USART0_RX=PB15 (AF4). */
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_USART0);

    gpio_af_set(GPIOB, GPIO_AF_4, GPIO_PIN_14 | GPIO_PIN_15);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_60MHZ, GPIO_PIN_14);

    nvic_irq_disable(USART0_IRQn);
    usart_deinit(USART0);
    usart_baudrate_set(USART0, DOWNLOAD_BAUDRATE);
    usart_word_length_set(USART0, USART_WL_8BIT);
    usart_stop_bit_set(USART0, USART_STB_1BIT);
    usart_parity_config(USART0, USART_PM_NONE);
    usart_hardware_flow_rts_config(USART0, USART_RTS_DISABLE);
    usart_hardware_flow_cts_config(USART0, USART_CTS_DISABLE);
    usart_transmit_config(USART0, USART_TRANSMIT_ENABLE);
    usart_receive_config(USART0, USART_RECEIVE_ENABLE);
    usart_interrupt_disable(USART0, USART_INT_RBNE);
    usart_enable(USART0);
}

void download_uart_init(void)
{
    download_uart_init_poll();
    usart_interrupt_enable(USART0, USART_INT_RBNE);
    nvic_irq_enable(USART0_IRQn, 0U, 0U);
}

void bl_trace(const char *s)
{
    static uint8_t inited;

    if (inited == 0U) {
        download_uart_init_poll();
        inited = 1U;
    }
    uart_puts(s);
}

static void uart_flush_tx(void)
{
    while (usart_flag_get(USART0, USART_FLAG_TC) == RESET) {
    }
}

#define DL_COMMIT_MAGIC  0xD10C0A11U

typedef struct {
    uint32_t magic;
    uint32_t bank;
    uint32_t crc;
} dl_commit_t;

/* DTCM .noinit: survives soft reset, not wiped with .bss, not D-cached */
static volatile dl_commit_t s_dl_commit __attribute__((section(".noinit")));

static void dl_commit_stash(uint32_t bank, uint32_t crc)
{
    s_dl_commit.bank = bank;
    s_dl_commit.crc = crc;
    s_dl_commit.magic = DL_COMMIT_MAGIC;
    __DSB();
    __ISB();
}

int dl_commit_consume(void)
{
    param_record_t rec;
    uint32_t bank;
    uint32_t crc;

    if (s_dl_commit.magic != DL_COMMIT_MAGIC) {
        return 0;
    }

    bank = s_dl_commit.bank;
    crc = s_dl_commit.crc;
    s_dl_commit.magic = 0U;
    __DSB();

    if ((bank != PARAM_BANK_A) && (bank != PARAM_BANK_B)) {
        return 0;
    }

    if (param_load(&rec) != PARAM_OK) {
        return 0;
    }
    if (bank == PARAM_BANK_B) {
        rec.fw_b_crc = crc;
    } else {
        rec.fw_a_crc = crc;
    }
    rec.state = STATE_PENDING_BOOT;
    rec.pending_bank = bank;
    rec.boot_try_count = 0U;
    if (param_save(&rec) != PARAM_OK) {
        bl_trace("COMMIT FAIL\r\n");
        return 0;
    }
    bl_trace("COMMIT OK\r\n");
    return 1;
}

uint32_t download_select_target_bank(void)
{
    param_record_t rec;
    uint32_t active = PARAM_BANK_A;
    uint32_t target;
    uint32_t t;

    if (param_load(&rec) == PARAM_OK) {
        if ((rec.active_bank == PARAM_BANK_A) || (rec.active_bank == PARAM_BANK_B)) {
            active = rec.active_bank;
        }
    }
    /* Default: upgrade the inactive bank so the running image stays safe */
    target = (active == PARAM_BANK_A) ? PARAM_BANK_B : PARAM_BANK_A;

    download_uart_init_poll();

    uart_puts("UPGRADE\r\nACTIVE=");
    uart_puts_bank(active);
    uart_puts(" DEFAULT=");
    uart_puts_bank(target);
    uart_puts("\r\nSend A or B to choose target (");
    /* timeout seconds as digit string — keep simple: fixed 10s text */
    uart_puts("10s");
    uart_puts(" -> DEFAULT)\r\n");

    for (t = 0U; t < SELECT_TIMEOUT_MS; t++) {
        if (usart_flag_get(USART0, USART_FLAG_RBNE) != RESET) {
            uint8_t c = (uint8_t)usart_data_receive(USART0);

            if ((c == (uint8_t)'A') || (c == (uint8_t)'a')) {
                target = PARAM_BANK_A;
                break;
            }
            if ((c == (uint8_t)'B') || (c == (uint8_t)'b')) {
                target = PARAM_BANK_B;
                break;
            }
        }
        delay_1ms(1U);
    }

    uart_puts("TARGET=");
    uart_puts_bank(target);
    uart_puts("\r\n");
    return target;
}

/* ISR: only move bytes into SRAM, never erase or program flash here. */
void download_uart_rx_isr(void)
{
    uint8_t c;

    if (usart_interrupt_flag_get(USART0, USART_INT_FLAG_RBNE) != SET) {
        return;
    }
    c = (uint8_t)usart_data_receive(USART0);
    usart_interrupt_flag_clear(USART0, USART_INT_FLAG_RBNE);

    if (s_rx_eof != 0U) {
        return; /* trailing bytes after EOF: ignore */
    }
    if (c == '\r') {
        return;
    }
    if (s_rx_len >= (HEX_TEXT_MAX - 1U)) {
        s_rx_overflow = 1U;
        return;
    }

    if (c == '\n') {
        uint32_t n = s_rx_len - s_line_start;
        if (n >= 11U) {
            const volatile uint8_t *p = &s_rx[s_line_start];
            if ((p[0] == ':')  && (p[1] == '0') && (p[2] == '0') &&
                (p[3] == '0') && (p[4] == '0') && (p[5] == '0') &&
                (p[6] == '0') && (p[7] == '0') && (p[8] == '1') &&
                (p[9] == 'F') && (p[10] == 'F')) {
                s_rx_eof = 1U;
            }
        }
        s_line_start = s_rx_len + 1U;
    }

    s_rx[s_rx_len++] = c;
}

static int hex_nib(uint8_t c)
{
    if ((c >= '0') && (c <= '9')) {
        return (int)(c - '0');
    }
    if ((c >= 'A') && (c <= 'F')) {
        return (int)(c - 'A') + 10;
    }
    if ((c >= 'a') && (c <= 'f')) {
        return (int)(c - 'a') + 10;
    }
    return -1;
}

static int hex_byte(const uint8_t *p, uint8_t *out)
{
    int hi = hex_nib(p[0]);
    int lo = hex_nib(p[1]);

    if ((hi < 0) || (lo < 0)) {
        return -1;
    }
    *out = (uint8_t)((hi << 4) | lo);
    return 0;
}

/* Parse one Intel HEX line. Returns 0 on success, -1 on any error. */
static int ihex_parse(const uint8_t *line, uint32_t len,
                      uint8_t *type, uint16_t *addr,
                      uint8_t *data, uint8_t *dlen)
{
    const uint8_t *p = line + 1U; /* skip ':' */
    uint8_t count;
    uint8_t b;
    uint32_t sum;
    uint32_t i;

    if ((len < 11U) || (line[0] != ':')) {
        return -1;
    }
    if (hex_byte(p, &count) != 0) {
        return -1;
    }
    p += 2U;
    if (len < (11U + (uint32_t)count * 2U)) {
        return -1;
    }
    if (count > HEX_DATA_MAX) {
        return -1;
    }

    sum = count;

    /* 16-bit address: high byte first */
    if (hex_byte(p, &b) != 0) {
        return -1;
    }
    *addr = (uint16_t)((uint16_t)b << 8);
    sum += b;
    p += 2U;
    if (hex_byte(p, &b) != 0) {
        return -1;
    }
    *addr = (uint16_t)(*addr | (uint16_t)b);
    sum += b;
    p += 2U;

    if (hex_byte(p, type) != 0) {
        return -1;
    }
    sum += *type;
    p += 2U;

    for (i = 0U; i < count; i++) {
        if (hex_byte(p, &data[i]) != 0) {
            return -1;
        }
        sum += data[i];
        p += 2U;
    }

    if (hex_byte(p, &b) != 0) {
        return -1;
    }
    sum += b;

    /* Intel HEX checksum: sum of all decoded bytes = 0 (mod 256) */
    if ((sum & 0xFFU) != 0U) {
        return -1;
    }

    *dlen = count;
    return 0;
}

/* Serial shows "FAIL N"; names make call sites readable. */
typedef enum {
    DL_FAIL_PARAM_LOAD_INTENT     = 1,  /* enter download: load param */
    DL_FAIL_PARAM_SAVE_INTENT     = 2,  /* enter download: save DOWNLOADING */
    DL_FAIL_RX_OVERFLOW           = 3,  /* HEX text buffer full */
    DL_FAIL_RX_TIMEOUT            = 4,  /* no EOF before timeout */
    DL_FAIL_ERASE                 = 5,  /* pending-bank erase */
    DL_FAIL_WRITE_OR_EMPTY        = 6,  /* bad HEX lines or nothing written */
    DL_FAIL_PARAM_LOAD_VERIFYING  = 7,  /* before STATE_VERIFYING */
    DL_FAIL_PARAM_SAVE_VERIFYING  = 8,  /* save STATE_VERIFYING */
    DL_FAIL_PARAM_LOAD_PENDING    = 9,  /* before PENDING_BOOT + CRC store */
    DL_FAIL_PARAM_SAVE_PENDING    = 10  /* save PENDING_BOOT */
} download_fail_code_t;

static void download_fail(download_fail_code_t code)
{
    uint32_t n = (uint32_t)code;

    led_mask(DL_LEDS, 0);
    uart_puts("FAIL ");
    if (n >= 10U) {
        uart_putc((char)('0' + (char)(n / 10U)));
    }
    uart_putc((char)('0' + (char)(n % 10U)));
    uart_putc('\r');
    uart_putc('\n');
    while (1) {
        led_mask(DL_LED4, 1);
        delay_1ms(150U);
        led_mask(DL_LED4, 0);
        delay_1ms(150U);
    }
}

int32_t download_mode(uint32_t target_bank)
{
    param_record_t rec;
    uint32_t base;
    uint32_t base_hex;
    uint32_t pos;
    uint32_t timeout;
    uint32_t crc;
    uint32_t sector;
    int32_t err;
    int done;

    if ((target_bank != PARAM_BANK_A) && (target_bank != PARAM_BANK_B)) {
        return -1;
    }
    base = boot_bank_base(target_bank);
    s_target_base = base;

    /* ① record intent first: a power loss here stays in BL for retransmit */
    err = param_load(&rec);
    if (err != PARAM_OK) {
        download_fail(DL_FAIL_PARAM_LOAD_INTENT);
    }
    rec.pending_bank = target_bank;
    rec.state = STATE_DOWNLOADING;
    rec.boot_try_count = 0U;
    if (param_save(&rec) != PARAM_OK) {
        download_fail(DL_FAIL_PARAM_SAVE_INTENT);
    }

    /* reset receiver state */
    s_rx_len = 0U;
    s_line_start = 0U;
    s_rx_eof = 0U;
    s_rx_overflow = 0U;
    s_written_lines = 0U;
    s_bad_lines = 0U;
    download_uart_init();

    led_mask(DL_LED2 | DL_LED3, 1);
    uart_puts("DOWNLOAD READY (send Intel HEX, end with :00000001FF)\r\n");

    /* ② receive the entire text first; no flash ops while RX is live */
    timeout = RX_TIMEOUT_MS;
    while ((s_rx_eof == 0U) && (s_rx_overflow == 0U) && (timeout != 0U)) {
        delay_1ms(1U);
        timeout--;
        if ((timeout % 500U) == 0U) {
            led_mask(DL_LED1, 1);
            delay_1ms(20U);
            led_mask(DL_LED1, 0);
        }
    }
    if (s_rx_overflow != 0U) {
        download_fail(DL_FAIL_RX_OVERFLOW);
    }
    if (s_rx_eof == 0U) {
        download_fail(DL_FAIL_RX_TIMEOUT);
    }
    led_mask(DL_LED2 | DL_LED3, 0);

    /* ③ erase the whole pending bank before writing any line */
    uart_puts("ERASE...\r\n");
    led_mask(DL_LED2, 1);
    for (sector = 0U; sector < (0x100000U / FLASH_SECTOR_SIZE); sector++) {
        err = flash_erase_sector(base + sector * FLASH_SECTOR_SIZE);
        if (err != FLASH_OK) {
            download_fail(DL_FAIL_ERASE);
        }
        if ((sector % 32U) == 0U) {
            led_mask(DL_LED3, 1);
            delay_1ms(10U);
            led_mask(DL_LED3, 0);
        }
    }
    led_mask(DL_LED2, 0);

    /* ④ parse + write */
    base_hex = 0U;
    done = 0;
    pos = 0U;
    while ((pos < s_rx_len) && (done == 0)) {
        uint32_t end = pos;
        uint8_t type;
        uint16_t addr16;
        uint8_t data[HEX_DATA_MAX];
        uint8_t dlen;

        while ((end < s_rx_len) && (s_rx[end] != (uint8_t)'\n')) {
            end++;
        }
        if (end > pos) {
            if (ihex_parse((const uint8_t *)&s_rx[pos], end - pos, &type, &addr16, data, &dlen) == 0) {
                switch (type) {
                case 0x00U: {
                    uint32_t full = base_hex | (uint32_t)addr16;

                    if (((dlen & 3U) != 0U) || ((full & 3U) != 0U) ||
                        (full < base) || ((full + (uint32_t)dlen) > (base + 0x100000U))) {
                        /* address / length / bank-window reject (before FMC) */
                        s_bad_lines++;
                        uart_putc('!');
                    } else if (flash_write(full, data, (uint32_t)dlen) != FLASH_OK) {
                        /* FMC program / verify failed while writing */
                        s_bad_lines++;
                        uart_putc('.');
                    } else {
                        s_written_lines++;
                        uart_putc('*');
                    }
                    break;
                }
                case 0x04U: {
                    /* data[] already binary from ihex_parse; do not re-parse as ASCII */
                    if (dlen == 2U) {
                        uint32_t upper = ((uint32_t)data[0] << 8) | (uint32_t)data[1];

                        base_hex = upper << 16;
                    } else {
                        s_bad_lines++;
                        uart_putc('%'); /* bad 0x04 length */
                    }
                    break;
                }
                case 0x05U:
                    /* start linear address: BL uses its own vector — ignore, not an error */
                    uart_putc('-');
                    break;
                case 0x01U:
                    done = 1;
                    break;
                default:
                    /* unsupported TT (e.g. 02/03): skip, not counted as bad */
                    uart_putc('?');
                    break;
                }
            } else {
                s_bad_lines++;
                uart_putc('!');
            }
        }
        pos = end + 1U;
    }
    uart_puts("\r\n");

    if ((s_bad_lines != 0U) || (s_written_lines == 0U)) {
        download_fail(DL_FAIL_WRITE_OR_EMPTY);
    }

    /*
     * ⑧ VERIFYING：串口阶段名保留；整片擦写后立刻再 param_save 易把 FMC 卡死，
     * 故此处不落盘 VERIFYING，算完 CRC 后一次写入 PENDING_BOOT + fw_x_crc。
     * 断电语义仍靠开头的 DOWNLOADING；真比对在上电 ⑮。
     */
    uart_puts("VERIFYING\r\n");
    usart_interrupt_disable(USART0, USART_INT_RBNE);
    nvic_irq_disable(USART0_IRQn);

    /* One line only: CRC=xxxxxxxx (avoid redundant "CRC..." then "CRC=") */
    crc = crc32_flash(base, CRC32_IMAGE_SIZE);
    uart_puts("CRC=");
    {
        char tmp[9U];
        int i;

        for (i = 7; i >= 0; i--) {
            uint32_t nib = (crc >> (uint32_t)(i * 4)) & 0x0FU;

            tmp[(uint32_t)(7 - i)] = (char)((nib < 10U) ? ('0' + (char)nib) : ('A' + (char)(nib - 10U)));
        }
        tmp[8] = '\0';
        uart_puts(tmp);
    }
    uart_putc('\r');
    uart_putc('\n');

    /*
     * Do NOT param_save here — after 1MB program + CRC walk, FMC erase/write
     * of the param slot hangs intermittently. Stash bank+CRC in DTCM .noinit,
     * soft-reset (flash controller re-inits), boot_main commits PENDING.
     * Flash param still holds DOWNLOADING until that commit.
     */
    uart_puts("PENDING...\r\n");
    dl_commit_stash(target_bank, crc);
    uart_puts("RESET\r\n");
    uart_flush_tx();
    led_mask(DL_LEDS, 0);
    delay_1ms(20U);
    __DSB();
    NVIC_SystemReset();
    while (1) {
    }
}
