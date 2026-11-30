/* fake_hal.h - virtual-time HAL used by the host tests. */
#ifndef FAKE_HAL_H
#define FAKE_HAL_H

#include <stddef.h>
#include <stdint.h>

#include "mb_slave.h"

#define FAKE_TX_MAX 16

typedef struct {
    uint32_t now;                 /* virtual microsecond clock */
    uint8_t  tx[FAKE_TX_MAX][MB_RTU_MAX_ADU];
    uint16_t tx_len[FAKE_TX_MAX];
    int      tx_count;
    int      crit_depth;          /* to verify enter/exit pairing */
    int      crit_max;
} fake_hal_t;

/* register map used by most tests */
#define T_HOLD_START 100u
#define T_HOLD_COUNT 20u
#define T_IN_START   0u
#define T_IN_COUNT   10u
#define T_ADDR       0x11u

typedef struct {
    fake_hal_t     hal;
    mb_slave_t     slave;
    uint16_t       holding[T_HOLD_COUNT];
    uint16_t       input[T_IN_COUNT];
    mb_exception_t write_result;  /* returned by the write hook */
    int            hook_calls;
    uint16_t       hook_addr;
    uint16_t       hook_count;
} fixture_t;

/* Initialise the fixture at `baud`, starting the clock at `t0`, and
 * advance past the initial t3.5 so the slave is IDLE. */
void fx_init(fixture_t *f, uint32_t baud, uint32_t t0);

/* Bitwise reference CRC (independent of the table in src/). */
uint16_t ref_crc16(const uint8_t *d, size_t n);

/* Append the CRC (low byte first) to `pdu_with_addr` (n bytes) -> n+2 */
size_t add_crc(uint8_t *buf, size_t n);

/* Transmit bytes at line speed: each byte's timestamp is one char time
 * after the previous one, plus `extra_gap_us` of silence. */
void fx_send(fixture_t *f, const uint8_t *d, size_t n, uint32_t extra_gap_us);

/* Same as fx_send, but mb_slave_poll() is called every `poll_step_us`
 * while each gap and character is on the wire (like a main loop). */
void fx_send_polled(fixture_t *f, const uint8_t *d, size_t n, uint32_t extra_gap_us,
                    uint32_t poll_step_us);

/* Advance the clock by `us`, calling poll every `step` us. */
void fx_advance(fixture_t *f, uint32_t us, uint32_t step);

/* Send a frame at line speed, then wait 2*t3.5 + 2 chars with polling. */
void fx_transact(fixture_t *f, const uint8_t *d, size_t n);

/* Reset captured TX. */
void fx_clear_tx(fixture_t *f);

#endif
