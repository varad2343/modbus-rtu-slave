#include "fake_hal.h"

#include <string.h>

static uint32_t fake_now(void *ctx)
{
    return ((fake_hal_t *)ctx)->now;
}

static void fake_send(void *ctx, const uint8_t *data, uint16_t len)
{
    fake_hal_t *h = (fake_hal_t *)ctx;
    if (h->tx_count < FAKE_TX_MAX) {
        memcpy(h->tx[h->tx_count], data, len);
        h->tx_len[h->tx_count] = len;
    }
    h->tx_count++;
}

static void fake_enter(void *ctx)
{
    fake_hal_t *h = (fake_hal_t *)ctx;
    h->crit_depth++;
    if (h->crit_depth > h->crit_max) {
        h->crit_max = h->crit_depth;
    }
}

static void fake_exit(void *ctx)
{
    ((fake_hal_t *)ctx)->crit_depth--;
}

static mb_exception_t hook(void *user, uint16_t addr, uint16_t count, const uint16_t *values)
{
    fixture_t *f = (fixture_t *)user;
    (void)values;
    f->hook_calls++;
    f->hook_addr = addr;
    f->hook_count = count;
    return f->write_result;
}

void fx_init(fixture_t *f, uint32_t baud, uint32_t t0)
{
    mb_config_t cfg;
    uint16_t i;
    memset(f, 0, sizeof(*f));
    for (i = 0; i < T_HOLD_COUNT; i++) {
        f->holding[i] = (uint16_t)(0x1000u + i);
    }
    for (i = 0; i < T_IN_COUNT; i++) {
        f->input[i] = (uint16_t)(0xA000u + i);
    }
    f->hal.now = t0;
    f->write_result = MB_EX_NONE;

    memset(&cfg, 0, sizeof(cfg));
    cfg.address = T_ADDR;
    cfg.baud = baud;
    cfg.hal.now_us = fake_now;
    cfg.hal.send = fake_send;
    cfg.hal.enter_critical = fake_enter;
    cfg.hal.exit_critical = fake_exit;
    cfg.hal.ctx = &f->hal;
    cfg.regs.holding = f->holding;
    cfg.regs.holding_start = T_HOLD_START;
    cfg.regs.holding_count = T_HOLD_COUNT;
    cfg.regs.input = f->input;
    cfg.regs.input_start = T_IN_START;
    cfg.regs.input_count = T_IN_COUNT;
    cfg.regs.on_write = hook;
    cfg.regs.user = f;
    (void)mb_slave_init(&f->slave, &cfg);
    fx_advance(f, mb_t35_us(baud) + 10u, 100u);
}

uint16_t ref_crc16(const uint8_t *d, size_t n)
{
    uint16_t crc = 0xFFFFu;
    size_t i;
    int b;
    for (i = 0; i < n; i++) {
        crc ^= d[i];
        for (b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0xA001u) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

size_t add_crc(uint8_t *buf, size_t n)
{
    uint16_t c = ref_crc16(buf, n);
    buf[n] = (uint8_t)(c & 0xFFu);
    buf[n + 1] = (uint8_t)(c >> 8);
    return n + 2;
}

void fx_send(fixture_t *f, const uint8_t *d, size_t n, uint32_t extra_gap_us)
{
    size_t i;
    uint32_t ct = f->slave.char_us;
    for (i = 0; i < n; i++) {
        f->hal.now += ct + (i > 0 ? extra_gap_us : 0u);
        mb_slave_rx_byte(&f->slave, d[i]);
    }
}

void fx_send_polled(fixture_t *f, const uint8_t *d, size_t n, uint32_t extra_gap_us,
                    uint32_t poll_step_us)
{
    size_t i;
    uint32_t ct = f->slave.char_us;
    for (i = 0; i < n; i++) {
        uint32_t span = ct + (i > 0 ? extra_gap_us : 0u);
        uint32_t done = 0;
        /* poll while the gap and the character are on the wire */
        while (span - done > poll_step_us) {
            f->hal.now += poll_step_us;
            done += poll_step_us;
            (void)mb_slave_poll(&f->slave);
        }
        f->hal.now += span - done;
        mb_slave_rx_byte(&f->slave, d[i]);
    }
}

void fx_advance(fixture_t *f, uint32_t us, uint32_t step)
{
    uint32_t done = 0;
    while (done < us) {
        uint32_t s = (us - done < step) ? (us - done) : step;
        f->hal.now += s;
        done += s;
        (void)mb_slave_poll(&f->slave);
    }
}

void fx_transact(fixture_t *f, const uint8_t *d, size_t n)
{
    /* Wait long enough for end-of-frame (t3.5), the reply, and the t3.5
     * turnaround a master leaves after our reply. */
    fx_send(f, d, n, 0u);
    fx_advance(f, 2u * f->slave.t35_us + 2u * f->slave.char_us, 50u);
}

void fx_clear_tx(fixture_t *f)
{
    f->hal.tx_count = 0;
    memset(f->hal.tx_len, 0, sizeof(f->hal.tx_len));
}
