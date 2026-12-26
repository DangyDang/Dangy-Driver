#ifndef CRC_H
#define CRC_H
#include <stdint.h>
#include <stddef.h>

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no bit reflection, no final XOR */
uint16_t crc16_update(uint16_t crc, uint8_t b);
uint16_t crc16_calc(const void *data, size_t len);
/* CRC-32 (IEEE 802.3, same as zlib.crc32) */
uint32_t crc32_calc(const void *data, size_t len);

#endif
