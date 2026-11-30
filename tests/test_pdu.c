/*
 * Hand-built frames in the Modbus serial-line ADU layout:
 *   [slave address][function code][data ...][CRC lo][CRC hi]
 * Requests are sent byte-by-byte through the RX state machine at line
 * speed; responses are compared byte-for-byte with literal expectations.
 */
#include <stdint.h>
#include <string.h>

#include "fake_hal.h"
#include "mb_crc.h"
#include "unit.h"

#define BAUD 19200u

static fixture_t F;

static void send_req(const uint8_t *req_no_crc, size_t n)
{
    uint8_t buf[MB_RTU_MAX_ADU + 8];
    memcpy(buf, req_no_crc, n);
    n = add_crc(buf, n);
    fx_clear_tx(&F);
    fx_transact(&F, buf, n);
}

/* exp is given without CRC; CRC (low byte first) is appended here using
 * the independent bitwise reference. */
static int response_is(const uint8_t *exp_no_crc, size_t m)
{
    uint8_t exp[MB_RTU_MAX_ADU + 2];
    memcpy(exp, exp_no_crc, m);
    m = add_crc(exp, m);
    if (F.hal.tx_count != 1 || F.hal.tx_len[0] != m) {
        return 0;
    }
    return memcmp(F.hal.tx[0], exp, m) == 0;
}

static int exception_is(uint8_t fc, uint8_t code)
{
    const uint8_t e[] = {T_ADDR, (uint8_t)(fc | 0x80u), code};
    return response_is(e, sizeof(e));
}

/* ---------------- FC 03 ---------------- */

static void fc03_spec_example(void)
{
    /* Widely published FC03 example frame, sent verbatim (CRC included). */
    static const uint8_t req[] = {0x11, 0x03, 0x00, 0x6B, 0x00, 0x03, 0x76, 0x87};
    static const uint8_t exp[] = {0x11, 0x03, 0x06, 0x10, 0x07, 0x10, 0x08, 0x10, 0x09};
    fx_init(&F, BAUD, 1000u);
    fx_clear_tx(&F);
    fx_transact(&F, req, sizeof(req));
    CHECK(response_is(exp, sizeof(exp)));
    CHECK_EQ(F.slave.stats.responses, 1u);
}

static void fc03_crc_low_byte_first_on_wire(void)
{
    static const uint8_t req[] = {0x11, 0x03, 0x00, 0x64, 0x00, 0x01};
    uint16_t crc;
    fx_init(&F, BAUD, 1000u);
    send_req(req, sizeof(req));
    CHECK_EQ(F.hal.tx_count, 1);
    CHECK_EQ(F.hal.tx_len[0], 7u);
    crc = ref_crc16(F.hal.tx[0], 5);
    CHECK_EQ(F.hal.tx[0][5], crc & 0xFFu);
    CHECK_EQ(F.hal.tx[0][6], crc >> 8);
}

static void fc03_whole_map_and_edges(void)
{
    static const uint8_t first[] = {0x11, 0x03, 0x00, 0x64, 0x00, 0x01};
    static const uint8_t last[] = {0x11, 0x03, 0x00, 0x77, 0x00, 0x01};
    static const uint8_t below[] = {0x11, 0x03, 0x00, 0x63, 0x00, 0x01};
    static const uint8_t past[] = {0x11, 0x03, 0x00, 0x77, 0x00, 0x02};
    static const uint8_t all[] = {0x11, 0x03, 0x00, 0x64, 0x00, 0x14};
    fx_init(&F, BAUD, 1000u);
    send_req(first, sizeof(first));
    {
        static const uint8_t e[] = {0x11, 0x03, 0x02, 0x10, 0x00};
        CHECK(response_is(e, sizeof(e)));
    }
    send_req(last, sizeof(last));
    {
        static const uint8_t e[] = {0x11, 0x03, 0x02, 0x10, 0x13};
        CHECK(response_is(e, sizeof(e)));
    }
    send_req(below, sizeof(below));
    CHECK(exception_is(0x03, MB_EX_ILLEGAL_DATA_ADDRESS));
    send_req(past, sizeof(past));
    CHECK(exception_is(0x03, MB_EX_ILLEGAL_DATA_ADDRESS));
    send_req(all, sizeof(all));
    CHECK_EQ(F.hal.tx_count, 1);
    CHECK_EQ(F.hal.tx_len[0], 3u + 40u + 2u);
    CHECK_EQ(F.hal.tx[0][2], 40u);
    CHECK_EQ(F.hal.tx[0][3 + 38], 0x10u);
    CHECK_EQ(F.hal.tx[0][3 + 39], 0x13u);
}

static void fc03_quantity_limits(void)
{
    static const uint8_t q0[] = {0x11, 0x03, 0x00, 0x64, 0x00, 0x00};
    static const uint8_t q126[] = {0x11, 0x03, 0x00, 0x64, 0x00, 0x7E};
    fx_init(&F, BAUD, 1000u);
    send_req(q0, sizeof(q0));
    CHECK(exception_is(0x03, MB_EX_ILLEGAL_DATA_VALUE));
    send_req(q126, sizeof(q126));
    CHECK(exception_is(0x03, MB_EX_ILLEGAL_DATA_VALUE));
}

/* quantity is checked before the address: qty 0x7E at an unmapped
 * address must give 03, not 02 */
static void exception_priority_value_before_address(void)
{
    static const uint8_t r1[] = {0x11, 0x03, 0x40, 0x00, 0x00, 0x7E};
    static const uint8_t r2[] = {0x11, 0x10, 0x40, 0x00, 0x00, 0x00, 0x00};
    fx_init(&F, BAUD, 1000u);
    send_req(r1, sizeof(r1));
    CHECK(exception_is(0x03, MB_EX_ILLEGAL_DATA_VALUE));
    send_req(r2, sizeof(r2));
    CHECK(exception_is(0x10, MB_EX_ILLEGAL_DATA_VALUE));
}

static void fc03_bad_pdu_length(void)
{
    static const uint8_t extra[] = {0x11, 0x03, 0x00, 0x64, 0x00, 0x01, 0x00};
    static const uint8_t shrt[] = {0x11, 0x03, 0x00, 0x64, 0x00};
    fx_init(&F, BAUD, 1000u);
    send_req(extra, sizeof(extra));
    CHECK(exception_is(0x03, MB_EX_ILLEGAL_DATA_VALUE));
    send_req(shrt, sizeof(shrt));
    CHECK(exception_is(0x03, MB_EX_ILLEGAL_DATA_VALUE));
}

/* ---------------- FC 04 ---------------- */

static void fc04_read_input(void)
{
    static const uint8_t req[] = {0x11, 0x04, 0x00, 0x08, 0x00, 0x02};
    static const uint8_t exp[] = {0x11, 0x04, 0x04, 0xA0, 0x08, 0xA0, 0x09};
    static const uint8_t past[] = {0x11, 0x04, 0x00, 0x09, 0x00, 0x02};
    fx_init(&F, BAUD, 1000u);
    send_req(req, sizeof(req));
    CHECK(response_is(exp, sizeof(exp)));
    send_req(past, sizeof(past));
    CHECK(exception_is(0x04, MB_EX_ILLEGAL_DATA_ADDRESS));
}

/* ---------------- FC 06 ---------------- */

static void fc06_write_single(void)
{
    static const uint8_t req[] = {0x11, 0x06, 0x00, 0x65, 0x12, 0x34};
    fx_init(&F, BAUD, 1000u);
    send_req(req, sizeof(req));
    CHECK(response_is(req, sizeof(req))); /* echo */
    CHECK_EQ(F.holding[1], 0x1234u);
    CHECK_EQ(F.hook_calls, 1);
    CHECK_EQ(F.hook_addr, 0x65u);
    CHECK_EQ(F.hook_count, 1u);
}

static void fc06_out_of_range_and_hook_reject(void)
{
    static const uint8_t lo[] = {0x11, 0x06, 0x00, 0x63, 0x00, 0x01};
    static const uint8_t hi[] = {0x11, 0x06, 0x00, 0x78, 0x00, 0x01};
    static const uint8_t ok[] = {0x11, 0x06, 0x00, 0x77, 0xBE, 0xEF};
    fx_init(&F, BAUD, 1000u);
    send_req(lo, sizeof(lo));
    CHECK(exception_is(0x06, MB_EX_ILLEGAL_DATA_ADDRESS));
    send_req(hi, sizeof(hi));
    CHECK(exception_is(0x06, MB_EX_ILLEGAL_DATA_ADDRESS));
    F.write_result = MB_EX_ILLEGAL_DATA_VALUE;
    send_req(ok, sizeof(ok));
    CHECK(exception_is(0x06, MB_EX_ILLEGAL_DATA_VALUE));
    CHECK_EQ(F.holding[19], 0x1013u); /* unchanged */
    F.write_result = MB_EX_NONE;
    send_req(ok, sizeof(ok));
    CHECK(response_is(ok, sizeof(ok)));
    CHECK_EQ(F.holding[19], 0xBEEFu);
}

/* ---------------- FC 16 ---------------- */

static void fc16_write_multiple(void)
{
    static const uint8_t req[] = {0x11, 0x10, 0x00, 0x64, 0x00, 0x02, 0x04,
                                  0xAB, 0xCD, 0x12, 0x34};
    static const uint8_t exp[] = {0x11, 0x10, 0x00, 0x64, 0x00, 0x02};
    fx_init(&F, BAUD, 1000u);
    send_req(req, sizeof(req));
    CHECK(response_is(exp, sizeof(exp)));
    CHECK_EQ(F.holding[0], 0xABCDu);
    CHECK_EQ(F.holding[1], 0x1234u);
    CHECK_EQ(F.holding[2], 0x1002u);
    CHECK_EQ(F.hook_count, 2u);
}

static void fc16_malformed(void)
{
    /* byte count says 4 but qty 3 */
    static const uint8_t bc[] = {0x11, 0x10, 0x00, 0x64, 0x00, 0x03, 0x04,
                                 0x00, 0x01, 0x00, 0x02};
    /* byte count ok, but one data byte too many in the frame */
    static const uint8_t ln[] = {0x11, 0x10, 0x00, 0x64, 0x00, 0x01, 0x02,
                                 0x00, 0x01, 0x55};
    /* truncated header */
    static const uint8_t hd[] = {0x11, 0x10, 0x00, 0x64, 0x00};
    /* qty 0 */
    static const uint8_t q0[] = {0x11, 0x10, 0x00, 0x64, 0x00, 0x00, 0x00};
    /* range exceeds map end (100+19, qty 2) */
    static const uint8_t rg[] = {0x11, 0x10, 0x00, 0x77, 0x00, 0x02, 0x04,
                                 0x00, 0x01, 0x00, 0x02};
    fx_init(&F, BAUD, 1000u);
    send_req(bc, sizeof(bc));
    CHECK(exception_is(0x10, MB_EX_ILLEGAL_DATA_VALUE));
    send_req(ln, sizeof(ln));
    CHECK(exception_is(0x10, MB_EX_ILLEGAL_DATA_VALUE));
    send_req(hd, sizeof(hd));
    CHECK(exception_is(0x10, MB_EX_ILLEGAL_DATA_VALUE));
    send_req(q0, sizeof(q0));
    CHECK(exception_is(0x10, MB_EX_ILLEGAL_DATA_VALUE));
    send_req(rg, sizeof(rg));
    CHECK(exception_is(0x10, MB_EX_ILLEGAL_DATA_ADDRESS));
    CHECK_EQ(F.holding[19], 0x1013u);
    CHECK_EQ(F.hook_calls, 0);
}

static void fc16_hook_failure_is_atomic(void)
{
    static const uint8_t req[] = {0x11, 0x10, 0x00, 0x64, 0x00, 0x03, 0x06,
                                  0x11, 0x11, 0x22, 0x22, 0x33, 0x33};
    fx_init(&F, BAUD, 1000u);
    F.write_result = MB_EX_SLAVE_DEVICE_FAILURE;
    send_req(req, sizeof(req));
    CHECK(exception_is(0x10, MB_EX_SLAVE_DEVICE_FAILURE));
    CHECK_EQ(F.holding[0], 0x1000u);
    CHECK_EQ(F.holding[1], 0x1001u);
    CHECK_EQ(F.holding[2], 0x1002u);
    /* an out-of-spec hook code is mapped to 04 */
    F.write_result = (mb_exception_t)0x0B;
    send_req(req, sizeof(req));
    CHECK(exception_is(0x10, MB_EX_SLAVE_DEVICE_FAILURE));
}

/* Large map: quantity limits are exactly 125 (read) and 123 (write). */
static void quantity_limits_on_large_map(void)
{
    static uint16_t big[200];
    mb_slave_t s;
    mb_config_t cfg;
    uint8_t req[MB_RTU_MAX_ADU + 8];
    uint8_t resp[MB_RTU_MAX_ADU];
    uint16_t n;
    uint16_t rl;
    uint16_t qty;

    fx_init(&F, BAUD, 0u); /* only to borrow its HAL callbacks */
    cfg = F.slave.cfg;
    cfg.regs.holding = big;
    cfg.regs.holding_start = 0;
    cfg.regs.holding_count = 200;
    cfg.regs.on_write = NULL;
    CHECK(mb_slave_init(&s, &cfg));

    for (qty = 124; qty <= 126; qty++) {
        uint8_t r[] = {T_ADDR, 0x03, 0x00, 0x00, 0x00, (uint8_t)qty};
        memcpy(req, r, sizeof(r));
        n = (uint16_t)add_crc(req, sizeof(r));
        rl = mb_process_adu(&s, req, n, resp);
        if (qty <= 125) {
            CHECK_EQ(rl, 3u + 2u * qty + 2u);
            CHECK_EQ(resp[1], 0x03u);
        } else {
            CHECK_EQ(rl, 5u);
            CHECK_EQ(resp[1], 0x83u);
            CHECK_EQ(resp[2], MB_EX_ILLEGAL_DATA_VALUE);
        }
    }
    for (qty = 122; qty <= 124; qty++) {
        uint16_t i;
        req[0] = T_ADDR;
        req[1] = 0x10;
        req[2] = 0;
        req[3] = 0;
        req[4] = 0;
        req[5] = (uint8_t)qty;
        req[6] = (uint8_t)(2u * qty);
        for (i = 0; i < 2u * qty; i++) {
            req[7 + i] = (uint8_t)i;
        }
        n = (uint16_t)add_crc(req, 7u + 2u * qty);
        if (n > MB_RTU_MAX_ADU) {
            /* qty 124 needs 257 bytes: cannot even be a legal RTU frame */
            rl = mb_process_adu(&s, req, n, resp);
            CHECK_EQ(rl, 0u);
            continue;
        }
        rl = mb_process_adu(&s, req, n, resp);
        if (qty <= 123) {
            CHECK_EQ(rl, 8u);
            CHECK_EQ(resp[1], 0x10u);
            CHECK_EQ(big[qty - 1u], (uint16_t)((((2u * qty - 2u) & 0xFFu) << 8) | ((2u * qty - 1u) & 0xFFu)));
        } else {
            CHECK_EQ(resp[1], 0x90u);
        }
    }
    /* FC16 qty 124 with a frame that fits: byte count field cannot reach
     * 248 within 256 bytes, so build it with a lying byte count. */
    {
        uint8_t r[] = {T_ADDR, 0x10, 0x00, 0x00, 0x00, 0x7C, 0xF8, 0x00, 0x00};
        memcpy(req, r, sizeof(r));
        n = (uint16_t)add_crc(req, sizeof(r));
        rl = mb_process_adu(&s, req, n, resp);
        CHECK_EQ(rl, 5u);
        CHECK_EQ(resp[1], 0x90u);
        CHECK_EQ(resp[2], MB_EX_ILLEGAL_DATA_VALUE);
    }
}

/* Map at the top of the address space: no 16-bit wrap-around. */
static void no_address_wraparound(void)
{
    static uint16_t top[16];
    mb_slave_t s;
    mb_config_t cfg;
    uint8_t req[16];
    uint8_t resp[MB_RTU_MAX_ADU];
    uint16_t n;
    fx_init(&F, BAUD, 0u);
    cfg = F.slave.cfg;
    cfg.regs.holding = top;
    cfg.regs.holding_start = 0xFFF0u;
    cfg.regs.holding_count = 16;
    CHECK(mb_slave_init(&s, &cfg));
    {
        uint8_t r[] = {T_ADDR, 0x03, 0xFF, 0xFF, 0x00, 0x01};
        memcpy(req, r, sizeof(r));
        n = (uint16_t)add_crc(req, sizeof(r));
        CHECK_EQ(mb_process_adu(&s, req, n, resp), 7u);
    }
    {
        uint8_t r[] = {T_ADDR, 0x03, 0xFF, 0xFF, 0x00, 0x02};
        memcpy(req, r, sizeof(r));
        n = (uint16_t)add_crc(req, sizeof(r));
        CHECK_EQ(mb_process_adu(&s, req, n, resp), 5u);
        CHECK_EQ(resp[2], MB_EX_ILLEGAL_DATA_ADDRESS);
    }
    cfg.regs.holding_count = 17; /* would extend past 0xFFFF */
    CHECK(!mb_slave_init(&s, &cfg));
}

/* ---------------- illegal function, addressing ---------------- */

static void illegal_functions(void)
{
    static const uint8_t fcs[] = {0x00, 0x01, 0x02, 0x05, 0x0F, 0x17, 0x2B, 0x83, 0xFF};
    size_t i;
    fx_init(&F, BAUD, 1000u);
    for (i = 0; i < sizeof(fcs); i++) {
        uint8_t req[] = {0x11, fcs[i], 0x00, 0x64, 0x00, 0x01};
        send_req(req, sizeof(req));
        CHECK(exception_is(fcs[i], MB_EX_ILLEGAL_FUNCTION));
    }
    /* function code only, no data */
    {
        uint8_t req[] = {0x11, 0x2B};
        send_req(req, sizeof(req));
        CHECK(exception_is(0x2B, MB_EX_ILLEGAL_FUNCTION));
    }
}

static void broadcast_writes_execute_silently(void)
{
    static const uint8_t w6[] = {0x00, 0x06, 0x00, 0x66, 0x55, 0xAA};
    static const uint8_t w16[] = {0x00, 0x10, 0x00, 0x67, 0x00, 0x01, 0x02, 0x77, 0x88};
    static const uint8_t rd[] = {0x00, 0x03, 0x00, 0x64, 0x00, 0x01};
    static const uint8_t bad[] = {0x00, 0x10, 0x00, 0x67, 0x00, 0x02, 0x02, 0x77, 0x88};
    static const uint8_t ill[] = {0x00, 0x2B, 0x0E};
    fx_init(&F, BAUD, 1000u);
    send_req(w6, sizeof(w6));
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.holding[2], 0x55AAu);
    send_req(w16, sizeof(w16));
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.holding[3], 0x7788u);
    send_req(rd, sizeof(rd));
    CHECK_EQ(F.hal.tx_count, 0);
    send_req(bad, sizeof(bad));
    CHECK_EQ(F.hal.tx_count, 0);
    send_req(ill, sizeof(ill));
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.slave.stats.exceptions, 0u);
}

static void other_slave_and_bad_crc_ignored(void)
{
    static const uint8_t other[] = {0x12, 0x03, 0x00, 0x64, 0x00, 0x01};
    uint8_t buf[16] = {0x11, 0x03, 0x00, 0x64, 0x00, 0x01};
    size_t n;
    fx_init(&F, BAUD, 1000u);
    send_req(other, sizeof(other));
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.slave.stats.not_for_us, 1u);

    n = add_crc(buf, 6);
    buf[n - 1] ^= 0x01u;
    fx_clear_tx(&F);
    fx_transact(&F, buf, n);
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.slave.stats.crc_errors, 1u);

    /* swapped CRC bytes must also be rejected */
    n = add_crc(buf, 6);
    {
        uint8_t t = buf[n - 1];
        buf[n - 1] = buf[n - 2];
        buf[n - 2] = t;
    }
    fx_clear_tx(&F);
    fx_transact(&F, buf, n);
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.slave.stats.crc_errors, 2u);
}

static void short_frames_ignored(void)
{
    uint8_t three[] = {0x11, 0x03, 0x00};
    uint8_t one[] = {0x11};
    fx_init(&F, BAUD, 1000u);
    fx_clear_tx(&F);
    fx_transact(&F, three, sizeof(three));
    fx_transact(&F, one, sizeof(one));
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.slave.stats.short_frames, 2u);
}

static void init_rejects_bad_config(void)
{
    mb_config_t cfg;
    mb_slave_t s;
    fx_init(&F, BAUD, 0u);
    cfg = F.slave.cfg;
    CHECK(mb_slave_init(&s, &cfg));
    cfg.address = 0;
    CHECK(!mb_slave_init(&s, &cfg));
    cfg.address = 248;
    CHECK(!mb_slave_init(&s, &cfg));
    cfg = F.slave.cfg;
    cfg.baud = 0;
    CHECK(!mb_slave_init(&s, &cfg));
    cfg = F.slave.cfg;
    cfg.hal.send = NULL;
    CHECK(!mb_slave_init(&s, &cfg));
    cfg = F.slave.cfg;
    cfg.regs.input = NULL;
    CHECK(!mb_slave_init(&s, &cfg));
    CHECK(!mb_slave_init(NULL, &F.slave.cfg));
}

void run_pdu_tests(void)
{
    RUN_TEST(fc03_spec_example);
    RUN_TEST(fc03_crc_low_byte_first_on_wire);
    RUN_TEST(fc03_whole_map_and_edges);
    RUN_TEST(fc03_quantity_limits);
    RUN_TEST(exception_priority_value_before_address);
    RUN_TEST(fc03_bad_pdu_length);
    RUN_TEST(fc04_read_input);
    RUN_TEST(fc06_write_single);
    RUN_TEST(fc06_out_of_range_and_hook_reject);
    RUN_TEST(fc16_write_multiple);
    RUN_TEST(fc16_malformed);
    RUN_TEST(fc16_hook_failure_is_atomic);
    RUN_TEST(quantity_limits_on_large_map);
    RUN_TEST(no_address_wraparound);
    RUN_TEST(illegal_functions);
    RUN_TEST(broadcast_writes_execute_silently);
    RUN_TEST(other_slave_and_bad_crc_ignored);
    RUN_TEST(short_frames_ignored);
    RUN_TEST(init_rejects_bad_config);
}
