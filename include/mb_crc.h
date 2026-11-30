/*
 * mb_crc.h - CRC-16/MODBUS (poly 0xA001 reflected, init 0xFFFF, no final XOR).
 *
 * On the wire the CRC is transmitted low byte first.
 */
#ifndef MB_CRC_H
#define MB_CRC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MB_CRC_INIT 0xFFFFu

/* Continue a running CRC over `len` bytes. Start with MB_CRC_INIT. */
uint16_t mb_crc16_update(uint16_t crc, const uint8_t *data, size_t len);

/* CRC of a complete buffer. */
uint16_t mb_crc16(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* MB_CRC_H */
