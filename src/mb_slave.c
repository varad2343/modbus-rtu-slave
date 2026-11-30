/*
 * mb_slave.c - Modbus RTU slave core: framing state machine + PDU handling.
 *
 * Timing model
 * ------------
 * mb_slave_rx_byte() is expected to run when a character has been fully
 * received (e.g. from the RXNE interrupt), so a byte timestamp marks the
 * END of that character. Therefore:
 *   silence after the last byte (seen from poll) = now - last_rx
 *   silence before a new byte                    = delta - char_time
 * All time arithmetic is unsigned 32-bit, so a wrapping timer is handled.
 */
#include "mb_slave.h"

#include <stddef.h>
#include <string.h>

#include "mb_crc.h"

#define MB_FAST_BAUD_LIMIT 19200u
#define MB_FAST_T15_US     750u
#define MB_FAST_T35_US     1750u
#define MB_BITS_PER_CHAR   11u   /* start + 8 data + parity/stop + stop */

/* ------------------------------------------------------------------ */
/* Character-time helpers                                             */
/* ------------------------------------------------------------------ */

static uint32_t div_ceil_u32(uint32_t num, uint32_t den)
{
    return (num / den) + ((num % den) != 0u ? 1u : 0u);
}

uint32_t mb_char_time_us(uint32_t baud)
{
    return (baud == 0u) ? 0u : div_ceil_u32(MB_BITS_PER_CHAR * 1000000u, baud);
}

uint32_t mb_t15_us(uint32_t baud)
{
    if (baud == 0u) {
        return 0u;
    }
    if (baud > MB_FAST_BAUD_LIMIT) {
        return MB_FAST_T15_US;
    }
    /* 1.5 * 11 bits = 16.5 bit times */
    return div_ceil_u32(16500000u, baud);
}

uint32_t mb_t35_us(uint32_t baud)
{
    if (baud == 0u) {
        return 0u;
    }
    if (baud > MB_FAST_BAUD_LIMIT) {
        return MB_FAST_T35_US;
    }
    /* 3.5 * 11 bits = 38.5 bit times */
    return div_ceil_u32(38500000u, baud);
}

/* ------------------------------------------------------------------ */
/* Small helpers                                                      */
/* ------------------------------------------------------------------ */

static uint16_t get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

static void lock(mb_slave_t *s)
{
    if (s->cfg.hal.enter_critical != NULL) {
        s->cfg.hal.enter_critical(s->cfg.hal.ctx);
    }
}

static void unlock(mb_slave_t *s)
{
    if (s->cfg.hal.exit_critical != NULL) {
        s->cfg.hal.exit_critical(s->cfg.hal.ctx);
    }
}

static uint32_t now_us(const mb_slave_t *s)
{
    return s->cfg.hal.now_us(s->cfg.hal.ctx);
}

/* true if [start, start+qty) lies inside [base, base+count) */
static bool range_ok(uint16_t start, uint16_t qty, uint16_t base, uint16_t count)
{
    uint32_t lo = start;
    uint32_t hi = (uint32_t)start + (uint32_t)qty;
    return (lo >= base) && (hi <= (uint32_t)base + (uint32_t)count);
}

static mb_exception_t sanitize_hook_result(mb_exception_t ex)
{
    switch (ex) {
    case MB_EX_NONE:
    case MB_EX_ILLEGAL_FUNCTION:
    case MB_EX_ILLEGAL_DATA_ADDRESS:
    case MB_EX_ILLEGAL_DATA_VALUE:
    case MB_EX_SLAVE_DEVICE_FAILURE:
        return ex;
    default:
        return MB_EX_SLAVE_DEVICE_FAILURE;
    }
}

/* ------------------------------------------------------------------ */
/* PDU handlers. Each returns the response PDU length (>0) on success  */
/* or 0 with *ex set to the exception code.                            */
/* ------------------------------------------------------------------ */

static uint16_t fc_read_regs(mb_slave_t *s, const uint8_t *pdu, uint16_t len,
                             uint8_t *rpdu, mb_exception_t *ex)
{
    const mb_regmap_t *r = &s->cfg.regs;
    const bool holding = (pdu[0] == MB_FC_READ_HOLDING);
    const uint16_t *table = holding ? r->holding : r->input;
    const uint16_t base = holding ? r->holding_start : r->input_start;
    const uint16_t count = holding ? r->holding_count : r->input_count;
    uint16_t start;
    uint16_t qty;
    uint16_t i;

    if (len != 5u) {
        *ex = MB_EX_ILLEGAL_DATA_VALUE;
        return 0;
    }
    start = get_be16(&pdu[1]);
    qty = get_be16(&pdu[3]);
    if (qty < 1u || qty > MB_MAX_READ_QTY) {
        *ex = MB_EX_ILLEGAL_DATA_VALUE;
        return 0;
    }
    if (!range_ok(start, qty, base, count)) {
        *ex = MB_EX_ILLEGAL_DATA_ADDRESS;
        return 0;
    }
    rpdu[0] = pdu[0];
    rpdu[1] = (uint8_t)(qty * 2u);
    for (i = 0; i < qty; i++) {
        put_be16(&rpdu[2u + 2u * i], table[(uint16_t)(start - base) + i]);
    }
    return (uint16_t)(2u + 2u * qty);
}

static uint16_t fc_write_single(mb_slave_t *s, const uint8_t *pdu, uint16_t len,
                                uint8_t *rpdu, mb_exception_t *ex)
{
    const mb_regmap_t *r = &s->cfg.regs;
    uint16_t addr;
    uint16_t value;

    if (len != 5u) {
        *ex = MB_EX_ILLEGAL_DATA_VALUE;
        return 0;
    }
    addr = get_be16(&pdu[1]);
    value = get_be16(&pdu[3]);
    if (!range_ok(addr, 1u, r->holding_start, r->holding_count)) {
        *ex = MB_EX_ILLEGAL_DATA_ADDRESS;
        return 0;
    }
    if (r->on_write != NULL) {
        mb_exception_t hx = sanitize_hook_result(r->on_write(r->user, addr, 1u, &value));
        if (hx != MB_EX_NONE) {
            *ex = hx;
            return 0;
        }
    }
    r->holding[addr - r->holding_start] = value;
    memcpy(rpdu, pdu, 5u); /* normal response is an echo of the request */
    return 5u;
}

static uint16_t fc_write_multiple(mb_slave_t *s, const uint8_t *pdu, uint16_t len,
                                  uint8_t *rpdu, mb_exception_t *ex)
{
    const mb_regmap_t *r = &s->cfg.regs;
    uint16_t start;
    uint16_t qty;
    uint16_t byte_count;
    uint16_t i;

    if (len < 6u) {
        *ex = MB_EX_ILLEGAL_DATA_VALUE;
        return 0;
    }
    start = get_be16(&pdu[1]);
    qty = get_be16(&pdu[3]);
    byte_count = pdu[5];
    if (qty < 1u || qty > MB_MAX_WRITE_QTY || byte_count != (uint16_t)(qty * 2u) ||
        len != (uint16_t)(6u + byte_count)) {
        *ex = MB_EX_ILLEGAL_DATA_VALUE;
        return 0;
    }
    if (!range_ok(start, qty, r->holding_start, r->holding_count)) {
        *ex = MB_EX_ILLEGAL_DATA_ADDRESS;
        return 0;
    }
    for (i = 0; i < qty; i++) {
        s->wr_scratch[i] = get_be16(&pdu[6u + 2u * i]);
    }
    if (r->on_write != NULL) {
        mb_exception_t hx = sanitize_hook_result(r->on_write(r->user, start, qty, s->wr_scratch));
        if (hx != MB_EX_NONE) {
            *ex = hx;
            return 0;
        }
    }
    for (i = 0; i < qty; i++) {
        r->holding[(uint16_t)(start - r->holding_start) + i] = s->wr_scratch[i];
    }
    rpdu[0] = pdu[0];
    put_be16(&rpdu[1], start);
    put_be16(&rpdu[3], qty);
    return 5u;
}

/* ------------------------------------------------------------------ */
/* ADU processing (no timing)                                          */
/* ------------------------------------------------------------------ */

static uint16_t finish_adu(mb_slave_t *s, uint8_t *resp, uint16_t pdu_len)
{
    uint16_t crc;
    resp[0] = s->cfg.address;
    crc = mb_crc16(resp, (size_t)pdu_len + 1u);
    resp[pdu_len + 1u] = (uint8_t)(crc & 0xFFu); /* CRC low byte first */
    resp[pdu_len + 2u] = (uint8_t)(crc >> 8);
    return (uint16_t)(pdu_len + 3u);
}

uint16_t mb_process_adu(mb_slave_t *s, const uint8_t *adu, uint16_t len,
                        uint8_t *resp)
{
    const uint8_t *pdu;
    uint16_t pdu_len;
    uint16_t rx_crc;
    uint16_t rlen = 0;
    bool bcast;
    mb_exception_t ex = MB_EX_NONE;
    uint8_t fc;

    if (len < MB_RTU_MIN_ADU) {
        s->stats.short_frames++;
        return 0;
    }
    if (len > MB_RTU_MAX_ADU) {
        s->stats.overruns++;
        return 0;
    }
    rx_crc = (uint16_t)(adu[len - 2u] | ((uint16_t)adu[len - 1u] << 8));
    if (mb_crc16(adu, (size_t)len - 2u) != rx_crc) {
        s->stats.crc_errors++;
        return 0;
    }
    if (adu[0] != s->cfg.address && adu[0] != MB_BROADCAST_ADDRESS) {
        s->stats.not_for_us++;
        return 0;
    }
    s->stats.frames_ok++;
    bcast = (adu[0] == MB_BROADCAST_ADDRESS);
    pdu = &adu[1];
    pdu_len = (uint16_t)(len - 3u);
    fc = pdu[0];

    switch (fc) {
    case MB_FC_READ_HOLDING:
    case MB_FC_READ_INPUT:
        if (bcast) {
            return 0; /* reads make no sense as broadcast: ignore */
        }
        rlen = fc_read_regs(s, pdu, pdu_len, &resp[1], &ex);
        break;
    case MB_FC_WRITE_SINGLE:
        rlen = fc_write_single(s, pdu, pdu_len, &resp[1], &ex);
        break;
    case MB_FC_WRITE_MULTIPLE:
        rlen = fc_write_multiple(s, pdu, pdu_len, &resp[1], &ex);
        break;
    default:
        ex = MB_EX_ILLEGAL_FUNCTION;
        break;
    }

    if (bcast) {
        return 0; /* broadcast: action done (if valid), never reply */
    }
    if (ex != MB_EX_NONE) {
        resp[1] = (uint8_t)(fc | 0x80u);
        resp[2] = (uint8_t)ex;
        s->stats.exceptions++;
        return finish_adu(s, resp, 2u);
    }
    s->stats.responses++;
    return finish_adu(s, resp, rlen);
}

/* ------------------------------------------------------------------ */
/* Init / RX state machine / poll                                      */
/* ------------------------------------------------------------------ */

bool mb_slave_init(mb_slave_t *s, const mb_config_t *cfg)
{
    if (s == NULL || cfg == NULL) {
        return false;
    }
    if (cfg->address < 1u || cfg->address > 247u || cfg->baud == 0u) {
        return false;
    }
    if (cfg->hal.now_us == NULL || cfg->hal.send == NULL) {
        return false;
    }
    if ((cfg->regs.holding_count > 0u && cfg->regs.holding == NULL) ||
        (cfg->regs.input_count > 0u && cfg->regs.input == NULL)) {
        return false;
    }
    if ((uint32_t)cfg->regs.holding_start + cfg->regs.holding_count > 0x10000u ||
        (uint32_t)cfg->regs.input_start + cfg->regs.input_count > 0x10000u) {
        return false;
    }
    memset(s, 0, sizeof(*s));
    s->cfg = *cfg;
    s->char_us = mb_char_time_us(cfg->baud);
    s->t15_us = mb_t15_us(cfg->baud);
    s->t35_us = mb_t35_us(cfg->baud);
    s->state = MB_STATE_INITIAL;
    s->last_rx_us = now_us(s);
    return true;
}

void mb_slave_rx_byte(mb_slave_t *s, uint8_t byte)
{
    const uint32_t now = now_us(s);
    const uint32_t delta = now - s->last_rx_us;
    const uint32_t silence = (delta > s->char_us) ? (delta - s->char_us) : 0u;

    switch (s->state) {
    case MB_STATE_INITIAL:
        /* Any activity restarts the initial t3.5 wait. */
        break;

    case MB_STATE_IDLE:
        s->rx_len = 0;
        s->rx_bad = false;
        s->rx_overrun = false;
        s->rx_buf[s->rx_len++] = byte;
        s->state = MB_STATE_RECEPTION;
        break;

    case MB_STATE_RECEPTION:
    case MB_STATE_CONTROL_WAIT:
        if (silence >= s->t35_us) {
            /* poll() was late: the previous frame already ended. Hand it
             * over and drop this byte (the next frame is lost anyway). */
            s->state = MB_STATE_FRAME_READY;
            break;
        }
        if (silence > s->t15_us || s->state == MB_STATE_CONTROL_WAIT) {
            if (!s->rx_bad) {
                s->stats.timing_errors++;
            }
            s->rx_bad = true;
            s->state = MB_STATE_CONTROL_WAIT;
            break;
        }
        if (s->rx_len >= MB_RTU_MAX_ADU) {
            s->rx_bad = true;
            s->rx_overrun = true;
            break;
        }
        s->rx_buf[s->rx_len++] = byte;
        break;

    case MB_STATE_FRAME_READY:
    default:
        /* Core busy with a frame: drop. */
        break;
    }
    s->last_rx_us = now;
}

bool mb_slave_poll(mb_slave_t *s)
{
    uint32_t now;
    uint32_t silence;
    uint16_t len;
    bool bad;
    bool overrun;
    bool handled = false;
    uint16_t rlen = 0;

    lock(s);
    now = now_us(s);
    silence = now - s->last_rx_us;
    switch (s->state) {
    case MB_STATE_INITIAL:
        if (silence >= s->t35_us) {
            s->state = MB_STATE_IDLE;
        }
        break;
    case MB_STATE_RECEPTION:
    case MB_STATE_CONTROL_WAIT:
        if (silence >= s->t35_us) {
            s->state = MB_STATE_FRAME_READY;
        } else if (silence > s->char_us + s->t15_us) {
            /* A character that started within t1.5 would have finished
             * by now, so t1.5 has certainly expired. (Checking only
             * silence > t1.5 here would wrongly reject a legal byte that
             * is still on the wire.) */
            s->state = MB_STATE_CONTROL_WAIT;
        }
        break;
    default:
        break;
    }
    if (s->state != MB_STATE_FRAME_READY) {
        unlock(s);
        return false;
    }
    len = s->rx_len;
    bad = s->rx_bad;
    overrun = s->rx_overrun;
    unlock(s);

    /* In FRAME_READY the RX path does not touch rx_buf, so no lock. */
    if (overrun) {
        s->stats.overruns++;
    } else if (!bad) {
        uint32_t before = s->stats.frames_ok;
        rlen = mb_process_adu(s, s->rx_buf, len, s->tx_buf);
        handled = (s->stats.frames_ok != before);
        if (rlen > 0u) {
            /* Bytes that arrive while we transmit (e.g. RS-485 echo) are
             * dropped because the state is still FRAME_READY. */
            s->cfg.hal.send(s->cfg.hal.ctx, s->tx_buf, rlen);
        }
    }

    lock(s);
    s->rx_len = 0;
    s->rx_bad = false;
    s->rx_overrun = false;
    if (rlen > 0u) {
        /* After our own transmission, require t3.5 of line silence. */
        s->state = MB_STATE_INITIAL;
        s->last_rx_us = now_us(s);
    } else {
        /* No reply: the t3.5 that ended this frame already separates it
         * from the next one, so we can receive immediately. */
        s->state = MB_STATE_IDLE;
    }
    unlock(s);
    return handled;
}
