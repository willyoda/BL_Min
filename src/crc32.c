/*!
    \file    crc32.c
    \brief   IEEE 802.3 CRC-32 (nibble table), same family as param.c / zlib
*/

#include "crc32.h"
#include <string.h>

static const uint32_t s_crc_nibble_table[16] = {
    0x00000000U, 0x1DB71064U, 0x3B6E20C8U, 0x26D930ACU,
    0x76DC4190U, 0x6B6B51F4U, 0x4DB26158U, 0x5005713CU,
    0xEDB88320U, 0xF00F9344U, 0xD6D6A3E8U, 0xCB61B38CU,
    0x9B64C2B0U, 0x86D3D2D4U, 0xA00AE278U, 0xBDBDF21CU
};

uint32_t crc32_buf(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    uint32_t i;

    if ((data == 0) && (len != 0U)) {
        return 0U;
    }

    for (i = 0U; i < len; i++) {
        crc ^= data[i];
        crc = s_crc_nibble_table[crc & 0x0FU] ^ (crc >> 4);
        crc = s_crc_nibble_table[crc & 0x0FU] ^ (crc >> 4);
    }
    return crc ^ 0xFFFFFFFFU;
}

uint32_t crc32_flash(uint32_t base, uint32_t len)
{
    uint8_t buf[256U];
    uint32_t crc = 0xFFFFFFFFU;
    uint32_t off;

    /*
     * Raw Flash read only — avoid bulk SCB_*DCache during/after program.
     * Full-cache clean here previously preceded FMC hangs on the next param_save.
     */
    (void)0;

    for (off = 0U; off < len; off += sizeof(buf)) {
        uint32_t chunk = (len - off) > sizeof(buf) ? (uint32_t)sizeof(buf) : (len - off);
        uint32_t i;

        memcpy(buf, (const void *)(base + off), chunk);
        for (i = 0U; i < chunk; i++) {
            crc ^= buf[i];
            crc = s_crc_nibble_table[crc & 0x0FU] ^ (crc >> 4);
            crc = s_crc_nibble_table[crc & 0x0FU] ^ (crc >> 4);
        }
    }
    return crc ^ 0xFFFFFFFFU;
}
