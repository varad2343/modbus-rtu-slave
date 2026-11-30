/* Inter-character (t1.5) and inter-frame (t3.5) timing tests. */
#include <stdint.h>
#include <string.h>

#include "fake_hal.h"
#include "unit.h"

static fixture_t F;

/* 11 03 00 64 00 02 + CRC: read 2 holding registers */
static size_t make_read(uint8_t *buf)
{
    static const uint8_t r[] = {0x11, 0x03, 0x00, 0x64, 0x00, 0x02};
    memcpy(buf, r, sizeof(r));
    return add_crc(buf, sizeof(r));
}

static void char_times(void)
{
    CHECK_EQ(mb_char_time_us(9600), 1146u);
    CHECK_EQ(mb_t15_us(9600), 1719u);
    CHECK_EQ(mb_t35_us(9600), 4011u);
    CHECK_EQ(mb_t15_us(19200), 860u);
    CHECK_EQ(mb_t35_us(19200), 2006u);
    /* above 19200 baud the spec fixes 750 us / 1750 us */
    CHECK_EQ(mb_t15_us(19201), 750u);
    CHECK_EQ(mb_t35_us(38400), 1750u);
    CHECK_EQ(mb_t15_us(115200), 750u);
    CHECK_EQ(mb_t35_us(115200), 1750u);
    CHECK_EQ(mb_char_time_us(115200), 96u);
    CHECK_EQ(mb_t35_us(0), 0u);
}

/* Sweep the inter-character gap around t1.5 at several baud rates. */
static void gap_threshold_t15(void)
{
    static const uint32_t bauds[] = {1200, 9600, 19200, 38400, 115200};
    size_t b;
    for (b = 0; b < sizeof(bauds) / sizeof(bauds[0]); b++) {
        uint8_t buf[16];
        size_t n;
        uint32_t t15 = mb_t15_us(bauds[b]);
        fx_init(&F, bauds[b], 5000u);
        n = make_read(buf);

        fx_clear_tx(&F);
        fx_send(&F, buf, n, t15 - 1u); /* just inside */
        fx_advance(&F, 2u * F.slave.t35_us + 2u * F.slave.char_us, 20u);
        CHECK_EQ(F.hal.tx_count, 1);

        fx_clear_tx(&F);
        fx_send(&F, buf, n, t15); /* exactly t1.5: still allowed */
        fx_advance(&F, 2u * F.slave.t35_us + 2u * F.slave.char_us, 20u);
        CHECK_EQ(F.hal.tx_count, 1);

        fx_clear_tx(&F);
        fx_send(&F, buf, n, t15 + 1u); /* just over: frame is NOK */
        fx_advance(&F, 2u * F.slave.t35_us + 2u * F.slave.char_us, 20u);
        CHECK_EQ(F.hal.tx_count, 0);
        CHECK_EQ(F.slave.stats.timing_errors, 1u);

        /* the slave recovers for the next clean frame */
        fx_clear_tx(&F);
        fx_transact(&F, buf, n);
        CHECK_EQ(F.hal.tx_count, 1);
    }
}

/* Same sweep, but with poll() running in the main loop while the gap and
 * the next character are on the wire. A legal gap (<= t1.5 of silence)
 * must not be flagged just because poll() looked at the line meanwhile. */
static void gap_threshold_t15_with_polling(void)
{
    static const uint32_t bauds[] = {1200, 9600, 19200, 38400, 115200};
    size_t b;
    for (b = 0; b < sizeof(bauds) / sizeof(bauds[0]); b++) {
        uint8_t buf[16];
        size_t n;
        uint32_t t15 = mb_t15_us(bauds[b]);
        fx_init(&F, bauds[b], 5000u);
        n = make_read(buf);

        fx_clear_tx(&F);
        fx_send_polled(&F, buf, n, t15 - 1u, 20u);
        fx_advance(&F, 2u * F.slave.t35_us + 2u * F.slave.char_us, 20u);
        CHECK_EQ(F.hal.tx_count, 1);
        CHECK_EQ(F.slave.stats.timing_errors, 0u);

        fx_clear_tx(&F);
        fx_send_polled(&F, buf, n, t15 + 1u, 20u);
        fx_advance(&F, 2u * F.slave.t35_us + 2u * F.slave.char_us, 20u);
        CHECK_EQ(F.hal.tx_count, 0);
        CHECK_EQ(F.slave.stats.timing_errors, 1u);
    }
}

/* One gap between t1.5 and t3.5 in the middle of a frame: the whole frame
 * (and its tail) must be discarded, not split into two frames. */
static void mid_frame_gap_discards_frame(void)
{
    uint8_t buf[16];
    size_t n;
    fx_init(&F, 9600, 0u);
    n = make_read(buf);
    fx_clear_tx(&F);
    fx_send(&F, buf, 4, 0u);
    /* poll sees t1.5 expire (char + t1.5 + margin, still below t3.5) */
    fx_advance(&F, F.slave.char_us + F.slave.t15_us + 300u, 25u);
    CHECK_EQ(F.slave.state, MB_STATE_CONTROL_WAIT);
    fx_send(&F, buf + 4, n - 4, 0u);
    fx_advance(&F, 3u * F.slave.t35_us, 25u);
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.slave.stats.timing_errors, 1u);
    CHECK_EQ(F.slave.stats.crc_errors, 0u);
}

/* A gap of t3.5 or more inside the byte stream really is a frame
 * boundary: the head becomes a short/CRC-bad frame, the tail too. */
static void t35_gap_splits_frames(void)
{
    uint8_t buf[16];
    size_t n;
    fx_init(&F, 9600, 0u);
    n = make_read(buf);
    fx_clear_tx(&F);
    fx_send(&F, buf, 3, 0u);
    fx_advance(&F, F.slave.t35_us + 100u, 25u);
    fx_send(&F, buf + 3, n - 3, 0u);
    fx_advance(&F, F.slave.t35_us + 100u, 25u);
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.slave.stats.short_frames, 1u); /* 3 bytes */
    CHECK_EQ(F.slave.stats.crc_errors, 1u);   /* 5 bytes */
}

/* Back-to-back frames for other slaves, separated by exactly t3.5, are
 * each seen as a frame (no reply means no extra turnaround wait). */
static void back_to_back_frames(void)
{
    uint8_t other[16] = {0x22, 0x03, 0x00, 0x00, 0x00, 0x01};
    uint8_t mine[16];
    size_t no = add_crc(other, 6);
    size_t nm;
    fx_init(&F, 19200, 0u);
    nm = make_read(mine);
    fx_clear_tx(&F);
    fx_send(&F, other, no, 0u);
    fx_advance(&F, F.slave.t35_us, 10u);
    fx_send(&F, mine, nm, 0u);
    fx_advance(&F, F.slave.t35_us + 50u, 10u);
    CHECK_EQ(F.slave.stats.not_for_us, 1u);
    CHECK_EQ(F.hal.tx_count, 1);
}

/* Bytes arriving before the first t3.5 of silence after power-up are
 * ignored (the slave may have started in the middle of a frame). */
static void startup_requires_silence(void)
{
    uint8_t buf[16];
    size_t n = make_read(buf);
    mb_config_t cfg;
    fx_init(&F, 9600, 0u);
    cfg = F.slave.cfg;
    CHECK(mb_slave_init(&F.slave, &cfg)); /* re-init: state INITIAL */
    CHECK_EQ(F.slave.state, MB_STATE_INITIAL);
    fx_clear_tx(&F);
    fx_send(&F, buf, n, 0u);
    fx_advance(&F, F.slave.t35_us + 100u, 25u);
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.slave.state, MB_STATE_IDLE);
    fx_transact(&F, buf, n);
    CHECK_EQ(F.hal.tx_count, 1);
}

/* Free-running microsecond timer wraps from 0xFFFFFFFF to 0 mid-frame. */
static void timer_wraparound(void)
{
    uint8_t buf[16];
    size_t n;
    uint32_t start = 0xFFFFFFFFu - 3000u;
    fx_init(&F, 9600, start - mb_t35_us(9600) - 10u);
    n = make_read(buf);
    CHECK(F.hal.now < start + 1u);
    fx_clear_tx(&F);
    fx_transact(&F, buf, n);
    CHECK(F.hal.now < 100000u); /* we did wrap */
    CHECK_EQ(F.hal.tx_count, 1);

    /* gap violation spanning the wrap is still detected */
    fx_init(&F, 9600, 0xFFFFFFFFu - 2u * mb_t35_us(9600));
    fx_clear_tx(&F);
    fx_send(&F, buf, n, mb_t15_us(9600) + 50u);
    fx_advance(&F, 3u * F.slave.t35_us, 25u);
    CHECK(F.hal.now < 100000u);
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.slave.stats.timing_errors, 1u);

    /* last byte lands 500 us before the wrap; the t3.5 end-of-frame
     * silence is measured across the wrap by poll() */
    {
        uint32_t frame_us = (uint32_t)n * mb_char_time_us(9600);
        uint32_t t_after_init = 0xFFFFFFFFu - frame_us - 500u;
        fx_init(&F, 9600, t_after_init - (mb_t35_us(9600) + 10u));
        CHECK_EQ(F.hal.now, t_after_init);
        fx_clear_tx(&F);
        fx_send(&F, buf, n, 0u);
        CHECK_EQ(F.hal.now, 0xFFFFFFFFu - 500u);
        fx_advance(&F, 2u * F.slave.t35_us, 25u);
        CHECK(F.hal.now < 100000u);
        CHECK_EQ(F.hal.tx_count, 1);
    }
}

/* Continuous stream longer than 256 bytes: overrun, no reply, recovers. */
static void overrun_recovers(void)
{
    uint8_t junk[300];
    uint8_t buf[16];
    size_t n;
    size_t i;
    fx_init(&F, 115200, 0u);
    n = make_read(buf);
    for (i = 0; i < sizeof(junk); i++) {
        junk[i] = (uint8_t)(i * 7u);
    }
    memcpy(junk, buf, n); /* starts like a valid request */
    fx_clear_tx(&F);
    fx_transact(&F, junk, sizeof(junk));
    CHECK_EQ(F.hal.tx_count, 0);
    CHECK_EQ(F.slave.stats.overruns, 1u);
    fx_transact(&F, buf, n);
    CHECK_EQ(F.hal.tx_count, 1);
}

/* A late poll(): nobody polls for a long time; when the next frame's first
 * byte arrives, the earlier frame must still be processed intact. */
static void late_poll(void)
{
    uint8_t buf[16];
    uint8_t w[16] = {0x11, 0x06, 0x00, 0x64, 0xCA, 0xFE};
    size_t n;
    size_t nw = add_crc(w, 6);
    fx_init(&F, 9600, 0u);
    n = make_read(buf);
    fx_clear_tx(&F);
    fx_send(&F, w, nw, 0u);
    F.hal.now += 20u * F.slave.t35_us;       /* no polling */
    fx_send(&F, buf, n, 0u);                  /* next frame arrives */
    (void)mb_slave_poll(&F.slave);            /* first poll in ages */
    CHECK_EQ(F.hal.tx_count, 1);
    CHECK_EQ(F.holding[0], 0xCAFEu);
    CHECK_EQ(F.hal.tx_len[0], nw);
    CHECK(memcmp(F.hal.tx[0], w, nw) == 0);
    fx_advance(&F, 3u * F.slave.t35_us, 25u);
    CHECK_EQ(F.hal.tx_count, 1);             /* the truncated 2nd frame: no reply */
}

/* Critical sections are balanced and never nested. */
static void critical_sections_balanced(void)
{
    uint8_t buf[16];
    size_t n;
    fx_init(&F, 9600, 0u);
    n = make_read(buf);
    fx_transact(&F, buf, n);
    CHECK_EQ(F.hal.crit_depth, 0);
    CHECK_EQ(F.hal.crit_max, 1);
}

void run_timing_tests(void)
{
    RUN_TEST(char_times);
    RUN_TEST(gap_threshold_t15);
    RUN_TEST(gap_threshold_t15_with_polling);
    RUN_TEST(mid_frame_gap_discards_frame);
    RUN_TEST(t35_gap_splits_frames);
    RUN_TEST(back_to_back_frames);
    RUN_TEST(startup_requires_silence);
    RUN_TEST(timer_wraparound);
    RUN_TEST(overrun_recovers);
    RUN_TEST(late_poll);
    RUN_TEST(critical_sections_balanced);
}
