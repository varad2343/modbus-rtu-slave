#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "fake_hal.h"
#include "mb_crc.h"
#include "unit.h"

/* Standard CRC-16/MODBUS check value for the ASCII string "123456789". */
static void crc_check_value(void)
{
    const uint8_t s[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK_EQ(mb_crc16(s, sizeof(s)), 0x4B37u);
}

/* Known request frames; the last two bytes are the CRC as sent on the
 * wire (low byte first). */
static void crc_known_frames(void)
{
    static const uint8_t f1[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x0A, 0xC5, 0xCD};
    /* Widely published Read Holding Registers example (slave 0x11, start
     * 0x006B, qty 3, the request used in the Modbus spec's FC03 section);
     * the CRC bytes were cross-checked with an independent bitwise CRC. */
    static const uint8_t f2[] = {0x11, 0x03, 0x00, 0x6B, 0x00, 0x03, 0x76, 0x87};
    static const uint8_t f3[] = {0x01, 0x06, 0x00, 0x01, 0x00, 0x03, 0x98, 0x0B};
    CHECK_EQ(mb_crc16(f1, 6), 0xCDC5u);
    CHECK_EQ(mb_crc16(f2, 6), 0x8776u);
    CHECK_EQ(mb_crc16(f3, 6), 0x0B98u);
    /* residue: CRC over frame including its CRC is 0 */
    CHECK_EQ(mb_crc16(f1, sizeof(f1)), 0u);
    CHECK_EQ(mb_crc16(f2, sizeof(f2)), 0u);
    CHECK_EQ(mb_crc16(f3, sizeof(f3)), 0u);
}

static void crc_empty_and_single(void)
{
    const uint8_t z = 0x00;
    CHECK_EQ(mb_crc16(NULL, 0), 0xFFFFu);
    CHECK_EQ(mb_crc16(&z, 1), ref_crc16(&z, 1));
    CHECK_EQ(mb_crc16(&z, 1), 0x40BFu);
}

/* Table implementation agrees with the independent bitwise reference on
 * random buffers of random length, and incremental == one-shot. */
static void crc_matches_bitwise_reference(void)
{
    uint8_t buf[300];
    int iter;
    srand(12345);
    for (iter = 0; iter < 2000; iter++) {
        size_t n = (size_t)(rand() % (int)sizeof(buf));
        size_t split = n ? (size_t)(rand() % (int)n) : 0;
        size_t i;
        uint16_t inc;
        for (i = 0; i < n; i++) {
            buf[i] = (uint8_t)rand();
        }
        CHECK_EQ(mb_crc16(buf, n), ref_crc16(buf, n));
        inc = mb_crc16_update(MB_CRC_INIT, buf, split);
        inc = mb_crc16_update(inc, buf + split, n - split);
        CHECK_EQ(inc, ref_crc16(buf, n));
    }
}

/* Every single-bit error in a frame is detected. */
static void crc_detects_all_single_bit_errors(void)
{
    uint8_t f[8] = {0x11, 0x03, 0x00, 0x6B, 0x00, 0x03, 0x76, 0x87};
    int bit;
    for (bit = 0; bit < 64; bit++) {
        f[bit / 8] ^= (uint8_t)(1u << (bit % 8));
        CHECK(mb_crc16(f, sizeof(f)) != 0u);
        f[bit / 8] ^= (uint8_t)(1u << (bit % 8));
    }
}

void run_crc_tests(void)
{
    RUN_TEST(crc_check_value);
    RUN_TEST(crc_known_frames);
    RUN_TEST(crc_empty_and_single);
    RUN_TEST(crc_matches_bitwise_reference);
    RUN_TEST(crc_detects_all_single_bit_errors);
}
