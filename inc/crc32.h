/*!
    \file    crc32.h
    \brief   IEEE 802.3 / zlib CRC-32 (reflected), shared by download + boot
*/

#ifndef CRC32_H
#define CRC32_H

#include <stdint.h>

/* App bank window size used for image fingerprint (A/B each 1MB) */
#define CRC32_IMAGE_SIZE  0x100000U

/* Buffer CRC: INIT 0xFFFFFFFF, XOROUT 0xFFFFFFFF, poly reflected 0xEDB88320 */
uint32_t crc32_buf(const uint8_t *data, uint32_t len);

/* Flash-mapped CRC over [base, base+len), via flash_read (D-cache safe) */
uint32_t crc32_flash(uint32_t base, uint32_t len);

#endif /* CRC32_H */
