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
}

void download_uart_init(void)
{
    /* GD32H757V-START on-board CH340: USART0_TX=PB14, USART0_RX=PB15 (AF4).
     * (EVAL macros often use PA9/PA10 AF7 — wrong for this START USB-UART.) */
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_USART0);

    gpio_af_set(GPIOB, GPIO_AF_4, GPIO_PIN_14 | GPIO_PIN_15);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_14 | GPIO_PIN_15);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_60MHZ, GPIO_PIN_14);

    usart_deinit(USART0);
    usart_baudrate_set(USART0, DOWNLOAD_BAUDRATE);
    usart_word_length_set(USART0, USART_WL_8BIT);
    usart_stop_bit_set(USART0, USART_STB_1BIT);
    usart_parity_config(USART0, USART_PM_NONE);
    usart_hardware_flow_rts_config(USART0, USART_RTS_DISABLE);
    usart_hardware_flow_cts_config(USART0, USART_CTS_DISABLE);
    usart_transmit_config(USART0, USART_TRANSMIT_ENABLE);
    usart_receive_config(USART0, USART_RECEIVE_ENABLE);
    usart_interrupt_enable(USART0, USART_INT_RBNE);
    nvic_irq_enable(USART0_IRQn, 0U, 0U);
    usart_enable(USART0);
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

static int hex_to_u32(const uint8_t *s, uint32_t len, uint32_t *out)
{
    uint32_t v = 0U;
    uint32_t i;

    if (len == 0U) {
        return -1;
    }
    for (i = 0U; i < len; i++) {
        int n = hex_nib(s[i]);

        if (n < 0) {
            return -1;
        }
        v = (v << 4) | (uint32_t)n;
    }
    *out = v;
    return 0;
}

/* IEEE 802.3 CRC-32, identical to param.c so lesson 05 can verify it. */
static uint32_t flash_crc32(uint32_t base, uint32_t len)
{
    uint8_t buf[256U];
    uint32_t crc = 0xFFFFFFFFU;
    static const uint32_t table[16] = {
        0x00000000U, 0x1DB71064U, 0x3B6E20C8U, 0x26D930ACU,
        0x76DC4190U, 0x6B6B51F4U, 0x4DB26158U, 0x5005713CU,
        0xEDB88320U, 0xF00F9344U, 0xD6D6A3E8U, 0xCB61B38CU,
        0x9B64C2B0U, 0x86D3D2D4U, 0xA00AE278U, 0xBDBDF21CU
    };
    uint32_t off;

    for (off = 0U; off < len; off += sizeof(buf)) {
        uint32_t chunk = (len - off) > sizeof(buf) ? sizeof(buf) : (len - off);
        uint32_t i;

        flash_read(base + off, buf, chunk);
        for (i = 0U; i < chunk; i++) {
            crc ^= buf[i];
            crc = table[crc & 0x0FU] ^ (crc >> 4);
            crc = table[crc & 0x0FU] ^ (crc >> 4);
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

static void download_fail(uint32_t code)
{
    led_mask(DL_LEDS, 0);
    uart_puts("FAIL ");
    uart_putc((char)('0' + (char)(code & 0x0FU)));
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
        download_fail(1U);
    }
    rec.pending_bank = target_bank;
    rec.state = STATE_DOWNLOADING;
    rec.boot_try_count = 0U;
    if (param_save(&rec) != PARAM_OK) {
        download_fail(2U);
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
        download_fail(3U);
    }
    if (s_rx_eof == 0U) {
        download_fail(4U);
    }
    led_mask(DL_LED2 | DL_LED3, 0);

    /* D-cache may hold stale lines for the SRAM buffer touched by the ISR */
    SCB_InvalidateDCache_by_Addr((void *)(uintptr_t)s_rx, (int32_t)s_rx_len);

    /* ③ erase the whole pending bank before writing any line */
    uart_puts("ERASE...\r\n");
    led_mask(DL_LED2, 1);
    for (sector = 0U; sector < (0x100000U / FLASH_SECTOR_SIZE); sector++) {
        err = flash_erase_sector(base + sector * FLASH_SECTOR_SIZE);
        if (err != FLASH_OK) {
            download_fail(5U);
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
                        s_bad_lines++;
                        uart_putc('!');
                    } else if (flash_write(full, data, (uint32_t)dlen) != FLASH_OK) {
                        s_bad_lines++;
                        uart_putc('!');
                    } else {
                        s_written_lines++;
                        uart_putc('.');
                    }
                    break;
                }
                case 0x04U: {
                    uint32_t upper = 0U;

                    if ((dlen == 2U) && (hex_to_u32(data, 2U, &upper) == 0)) {
                        base_hex = upper << 16;
                    } else {
                        s_bad_lines++;
                        uart_putc('!');
                    }
                    break;
                }
                case 0x05U:
                    /* start linear address: BL uses its own vector, ignore */
                    break;
                case 0x01U:
                    done = 1;
                    break;
                default:
                    s_bad_lines++;
                    uart_putc('!');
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
        download_fail(6U);
    }

    /* ⑤ whole-bank CRC, written into the parameter record */
    crc = flash_crc32(base, 0x100000U);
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

    if (param_load(&rec) != PARAM_OK) {
        download_fail(7U);
    }
    if (target_bank == PARAM_BANK_B) {
        rec.fw_b_crc = crc;
    } else {
        rec.fw_a_crc = crc;
    }
    rec.state = STATE_PENDING_BOOT;
    rec.pending_bank = target_bank;
    rec.boot_try_count = 0U;
    if (param_save(&rec) != PARAM_OK) {
        download_fail(8U);
    }

    uart_puts("RESET\r\n");
    led_mask(DL_LEDS, 0);
    delay_1ms(50U);
    NVIC_SystemReset();

    return 0; /* not reached */
}
