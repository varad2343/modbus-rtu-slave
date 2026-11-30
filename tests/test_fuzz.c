/*
 * Randomised tests with fixed seeds (reproducible):
 *   1. random byte streams with random inter-byte gaps and poll rates,
 *      checking invariants on everything the slave transmits;
 *   2. valid frames with 1..3 flipped bits must never be answered;
 *   3. every truncation of a valid frame must never be answered;
 *   4. differential test of mb_process_adu() against a small, separately
 *      written reference model on random structured requests.
 */
#include <stdint.h>
#include <string.h>

#include "fake_hal.h"
#include "mb_crc.h"
#include "unit.h"

/* xorshift32: deterministic across platforms (unlike rand()). */
static uint32_t rng_state;
static uint32_t rnd(void)
{
    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return x;
}
static uint32_t rnd_below(uint32_t n)
{
    return n ? rnd() % n : 0u;
}

static fixture_t F;

/* Checks that a transmitted ADU is well formed. Returns 1 if valid. */
static int response_well_formed(const uint8_t *r, uint16_t n)
{
    uint8_t fc;
    if (n < 5u || n > MB_RTU_MAX_ADU) {
        return 0;
    }
    if (ref_crc16(r, n) != 0u) { /* residue of a correct CRC is 0 */
        return 0;
    }
    if (r[0] != T_ADDR) {
        return 0;
    }
    fc = r[1];
    if (fc & 0x80u) {
        return n == 5u && r[2] >= 1u && r[2] <= 4u;
    }
    switch (fc) {
    case 0x03:
    case 0x04:
        return r[2] >= 2u && r[2] <= 250u && (r[2] % 2u) == 0u && n == 5u + r[2];
    case 0x06:
    case 0x10:
        return n == 8u;
    default:
        return 0;
    }
}

/* Validate and drain everything transmitted so far. Returns the count. */
static int drain_tx(void)
{
    int k;
    int n = F.hal.tx_count;
    CHECK(n <= FAKE_TX_MAX);
    for (k = 0; k < n && k < FAKE_TX_MAX; k++) {
        CHECK(response_well_formed(F.hal.tx[k], F.hal.tx_len[k]));
    }
    fx_clear_tx(&F);
    return n;
}

static void fuzz_random_streams(void)
{
    static const uint32_t bauds[] = {9600, 19200, 115200};
    uint32_t seed;
    long total_bytes = 0;
    int total_tx = 0;
    int injected = 0;
    for (seed = 1; seed <= 30; seed++) {
        uint32_t baud = bauds[seed % 3u];
        int i;
        rng_state = seed * 2654435761u;
        fx_init(&F, baud, rnd());
        for (i = 0; i < 6000; i++) {
            uint8_t b;
            uint32_t mode = rnd_below(100);
            if (mode < 3) {
                /* drop a well-formed request (random fields) into the
                 * stream at line speed, so replies really happen */
                static const uint8_t fcs[] = {0x03, 0x04, 0x06, 0x10};
                uint8_t fr[16] = {T_ADDR, fcs[rnd_below(4)], 0x00,
                                  (uint8_t)(T_HOLD_START + rnd_below(24)), 0x00,
                                  (uint8_t)(1u + rnd_below(3))};
                size_t fl = 6;
                if (fr[1] == 0x10) {
                    fr[6] = (uint8_t)(2u * fr[5]);
                    memset(&fr[7], 0x5A, fr[6]);
                    fl = 7u + fr[6];
                }
                fl = add_crc(fr, fl);
                /* 2*t3.5 so that a reply sent during this wait (to earlier
                 * garbage) is followed by its own t3.5 turnaround */
                fx_advance(&F, 2u * F.slave.t35_us + 10u, 1u + rnd_below(400));
                total_tx += drain_tx();
                fx_send(&F, fr, fl, 0u);
                fx_advance(&F, F.slave.t35_us + 10u, 1u + rnd_below(400));
                /* every injected valid request gets exactly one reply */
                CHECK_EQ(F.hal.tx_count, 1);
                total_tx += drain_tx();
                total_bytes += (long)fl;
                injected++;
                continue;
            }
            /* mostly bytes addressed to us so that the PDU code runs */
            if (mode < 20) {
                b = T_ADDR;
            } else if (mode < 30) {
                static const uint8_t fcs[] = {0x03, 0x04, 0x06, 0x10};
                b = fcs[rnd_below(4)];
            } else {
                b = (uint8_t)rnd();
            }
            /* gap: usually back-to-back, sometimes near t1.5 / t3.5 */
            mode = rnd_below(100);
            if (mode < 80) {
                F.hal.now += F.slave.char_us;
            } else if (mode < 90) {
                F.hal.now += F.slave.char_us + rnd_below(2u * F.slave.t15_us);
            } else {
                fx_advance(&F, rnd_below(3u * F.slave.t35_us), 1u + rnd_below(400));
                F.hal.now += F.slave.char_us;
            }
            mb_slave_rx_byte(&F.slave, b);
            if (rnd_below(4) == 0) {
                (void)mb_slave_poll(&F.slave);
            }
            total_tx += drain_tx();
            total_bytes++;
        }
        fx_advance(&F, 3u * F.slave.t35_us, 100u);
        total_tx += drain_tx();
        CHECK_EQ(F.hal.crit_depth, 0);
        CHECK(F.slave.rx_len <= MB_RTU_MAX_ADU);
    }
    CHECK(injected > 1000);
    CHECK(total_tx >= injected);
    printf("        random streams: %ld bytes, %d injected requests, %d replies\n",
           total_bytes, injected, total_tx);
}

/* Random valid-CRC garbage via the RX path: every reply is checked. */
static void fuzz_valid_crc_garbage(void)
{
    int iter;
    int replies = 0;
    rng_state = 0xC0FFEEu;
    fx_init(&F, 19200, 0u);
    for (iter = 0; iter < 20000; iter++) {
        uint8_t req[MB_RTU_MAX_ADU + 2];
        size_t n = 1u + rnd_below(20);
        size_t i;
        req[0] = (rnd_below(4) == 0) ? (uint8_t)rnd() : (uint8_t)T_ADDR;
        for (i = 1; i < n; i++) {
            req[i] = (uint8_t)rnd();
        }
        if (n > 1 && rnd_below(2)) {
            static const uint8_t fcs[] = {0x03, 0x04, 0x06, 0x10};
            req[1] = fcs[rnd_below(4)];
        }
        n = add_crc(req, n);
        fx_clear_tx(&F);
        fx_transact(&F, req, n);
        if (F.hal.tx_count > 0) {
            CHECK_EQ(F.hal.tx_count, 1);
            CHECK(response_well_formed(F.hal.tx[0], F.hal.tx_len[0]));
            replies++;
        }
    }
    CHECK(replies > 1000); /* the generator really exercised the PDU code */
    printf("        valid-CRC garbage: 20000 frames, %d replies\n", replies);
}

/* 1..3 bit errors anywhere in a valid frame are always detected. */
static void fuzz_bit_flips_never_answered(void)
{
    static const uint8_t base[][11] = {
        {0x11, 0x03, 0x00, 0x64, 0x00, 0x02},
        {0x11, 0x04, 0x00, 0x00, 0x00, 0x0A},
        {0x11, 0x06, 0x00, 0x65, 0x12, 0x34},
        {0x11, 0x10, 0x00, 0x64, 0x00, 0x02, 0x04, 0xAB, 0xCD, 0x12, 0x34},
    };
    static const size_t len[] = {6, 6, 6, 11};
    int iter;
    rng_state = 0xBADC0DEu;
    fx_init(&F, 38400, 0u);
    for (iter = 0; iter < 4000; iter++) {
        uint8_t f[16];
        uint16_t before[T_HOLD_COUNT];
        size_t k = rnd_below(4);
        size_t n;
        uint32_t flips = 1u + rnd_below(3);
        uint32_t used[3] = {0xFFFFu, 0xFFFFu, 0xFFFFu};
        uint32_t j;
        memcpy(f, base[k], len[k]);
        n = add_crc(f, len[k]);
        for (j = 0; j < flips; j++) {
            uint32_t bit;
            do {
                bit = rnd_below((uint32_t)(n * 8u));
            } while (bit == used[0] || bit == used[1] || bit == used[2]);
            used[j] = bit;
            f[bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
        }
        memcpy(before, F.holding, sizeof(before));
        fx_clear_tx(&F);
        fx_transact(&F, f, n);
        CHECK_EQ(F.hal.tx_count, 0);
        CHECK(memcmp(before, F.holding, sizeof(before)) == 0);
    }
}

static void fuzz_truncations_never_answered(void)
{
    uint8_t f[16] = {0x11, 0x10, 0x00, 0x64, 0x00, 0x02, 0x04, 0xAB, 0xCD, 0x12, 0x34};
    size_t n = add_crc(f, 11);
    size_t cut;
    fx_init(&F, 9600, 0u);
    for (cut = 0; cut < n; cut++) {
        fx_clear_tx(&F);
        fx_transact(&F, f, cut);
        CHECK_EQ(F.hal.tx_count, 0);
    }
    fx_transact(&F, f, n);
    CHECK_EQ(F.hal.tx_count, 1);
}

/* ---------------- reference model ---------------- */

typedef struct {
    uint16_t hold[T_HOLD_COUNT];
    uint16_t in[T_IN_COUNT];
} model_t;

/* Returns 0 for success (and fills out[] for reads) or an exception code.
 * Written directly from the function-code descriptions in the Modbus
 * application protocol spec, deliberately without sharing code. */
static int model_exec(model_t *m, const uint8_t *pdu, size_t len, uint16_t *out, int *nout)
{
    int fc = pdu[0];
    long a;
    long q;
    long i;
    *nout = 0;
    if (fc == 3 || fc == 4) {
        long lo = (fc == 3) ? (long)T_HOLD_START : (long)T_IN_START;
        long cnt = (fc == 3) ? (long)T_HOLD_COUNT : (long)T_IN_COUNT;
        if (len != 5) return 3;
        a = pdu[1] * 256L + pdu[2];
        q = pdu[3] * 256L + pdu[4];
        if (q < 1 || q > 125) return 3;
        if (a < lo || a + q > lo + cnt) return 2;
        for (i = 0; i < q; i++) {
            out[i] = (fc == 3) ? m->hold[a - lo + i] : m->in[a - lo + i];
        }
        *nout = (int)q;
        return 0;
    }
    if (fc == 6) {
        if (len != 5) return 3;
        a = pdu[1] * 256L + pdu[2];
        if (a < (long)T_HOLD_START || a >= (long)(T_HOLD_START + T_HOLD_COUNT)) return 2;
        m->hold[a - (long)T_HOLD_START] = (uint16_t)(pdu[3] * 256 + pdu[4]);
        return 0;
    }
    if (fc == 16) {
        if (len < 6) return 3;
        a = pdu[1] * 256L + pdu[2];
        q = pdu[3] * 256L + pdu[4];
        if (q < 1 || q > 123 || pdu[5] != 2 * q || (long)len != 6 + 2 * q) return 3;
        if (a < (long)T_HOLD_START || a + q > (long)(T_HOLD_START + T_HOLD_COUNT)) return 2;
        for (i = 0; i < q; i++) {
            m->hold[a - (long)T_HOLD_START + i] = (uint16_t)(pdu[6 + 2 * i] * 256 + pdu[7 + 2 * i]);
        }
        return 0;
    }
    return 1;
}

static uint16_t near_value(uint16_t center, uint32_t spread)
{
    return (uint16_t)(center + rnd_below(2u * spread + 1u) - spread);
}

static void differential_against_model(void)
{
    model_t m;
    int iter;
    int counts[5] = {0, 0, 0, 0, 0};
    rng_state = 0x5EED1234u;
    fx_init(&F, 19200, 0u);
    F.slave.cfg.regs.on_write = NULL;
    memcpy(m.hold, F.holding, sizeof(m.hold));
    memcpy(m.in, F.input, sizeof(m.in));

    for (iter = 0; iter < 50000; iter++) {
        static const uint8_t fcs[] = {3, 4, 6, 16, 3, 4, 6, 16, 1, 5, 15, 0x83};
        uint8_t adu[MB_RTU_MAX_ADU + 2];
        uint8_t resp[MB_RTU_MAX_ADU];
        uint16_t out[130];
        int nout;
        size_t plen;
        size_t i;
        uint8_t *pdu = &adu[1];
        uint16_t addr;
        uint16_t qty;
        uint16_t rl;
        int ex;

        pdu[0] = fcs[rnd_below(sizeof(fcs))];
        addr = (rnd_below(2) ? near_value(T_HOLD_START, 25) : near_value(T_IN_START + 5u, 15));
        qty = (uint16_t)(rnd_below(8) == 0 ? near_value(124, 3) : rnd_below(25));
        pdu[1] = (uint8_t)(addr >> 8);
        pdu[2] = (uint8_t)addr;
        pdu[3] = (uint8_t)(qty >> 8);
        pdu[4] = (uint8_t)qty;
        plen = 5;
        if (pdu[0] == 16 && qty <= 123) {
            uint8_t bc = (uint8_t)(2u * qty);
            if (rnd_below(10) == 0) bc = (uint8_t)(bc + 1u);
            pdu[5] = bc;
            for (i = 0; i < 2u * qty; i++) pdu[6 + i] = (uint8_t)rnd();
            plen = 6u + 2u * qty;
        }
        if (rnd_below(20) == 0) {
            plen = (plen > 1u) ? plen - 1u : plen; /* truncated PDU */
        } else if (rnd_below(20) == 0 && plen < 250u) {
            pdu[plen] = (uint8_t)rnd(); /* trailing junk byte */
            plen++;
        }
        adu[0] = T_ADDR;
        rl = mb_process_adu(&F.slave, adu, (uint16_t)add_crc(adu, plen + 1u), resp);
        ex = model_exec(&m, pdu, plen, out, &nout);
        counts[ex]++;

        CHECK(rl > 0u);
        CHECK(response_well_formed(resp, rl));
        if (ex != 0) {
            CHECK_EQ(resp[1], pdu[0] | 0x80u);
            CHECK_EQ(resp[2], (unsigned)ex);
        } else if (pdu[0] == 3 || pdu[0] == 4) {
            CHECK_EQ(resp[2], 2u * (unsigned)nout);
            for (i = 0; i < (size_t)nout; i++) {
                CHECK_EQ((resp[3 + 2 * i] << 8) | resp[4 + 2 * i], out[i]);
            }
        } else {
            CHECK_EQ(resp[1], pdu[0]);
        }
        CHECK(memcmp(m.hold, F.holding, sizeof(m.hold)) == 0);
        if (g_failures > 50) {
            break; /* don't flood the log */
        }
    }
    /* make sure each outcome was really exercised */
    CHECK(counts[0] > 1000);
    CHECK(counts[1] > 1000);
    CHECK(counts[2] > 1000);
    CHECK(counts[3] > 1000);
    printf("        model diff: ok=%d ex01=%d ex02=%d ex03=%d\n",
           counts[0], counts[1], counts[2], counts[3]);
}

void run_fuzz_tests(void)
{
    RUN_TEST(fuzz_random_streams);
    RUN_TEST(fuzz_valid_crc_garbage);
    RUN_TEST(fuzz_bit_flips_never_answered);
    RUN_TEST(fuzz_truncations_never_answered);
    RUN_TEST(differential_against_model);
}
