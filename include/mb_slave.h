/*
 * mb_slave.h - Portable Modbus RTU slave (server).
 *
 * Supported function codes:
 *   0x03 Read Holding Registers
 *   0x04 Read Input Registers
 *   0x06 Write Single Register
 *   0x10 Write Multiple Registers
 *
 * Framing follows the Modbus over Serial Line specification V1.02,
 * section 2.5.1.1 (RTU transmission mode): a silent interval of at least
 * 3.5 character times delimits frames, and a gap of more than 1.5
 * character times inside a frame makes the frame invalid.
 *
 * Usage:
 *   mb_slave_init(&s, &cfg);
 *   UART RX ISR:   mb_slave_rx_byte(&s, byte);
 *   main loop:     mb_slave_poll(&s);
 */
#ifndef MB_SLAVE_H
#define MB_SLAVE_H

#include <stdbool.h>
#include <stdint.h>

#include "mb_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MB_RTU_MAX_ADU       256u  /* address + PDU(253) + CRC(2) */
#define MB_RTU_MIN_ADU       4u    /* address + function + CRC(2) */
#define MB_BROADCAST_ADDRESS 0u

#define MB_FC_READ_HOLDING   0x03u
#define MB_FC_READ_INPUT     0x04u
#define MB_FC_WRITE_SINGLE   0x06u
#define MB_FC_WRITE_MULTIPLE 0x10u

#define MB_MAX_READ_QTY      125u  /* 0x7D */
#define MB_MAX_WRITE_QTY     123u  /* 0x7B */

typedef enum {
    MB_EX_NONE                 = 0x00,
    MB_EX_ILLEGAL_FUNCTION     = 0x01,
    MB_EX_ILLEGAL_DATA_ADDRESS = 0x02,
    MB_EX_ILLEGAL_DATA_VALUE   = 0x03,
    MB_EX_SLAVE_DEVICE_FAILURE = 0x04
} mb_exception_t;

/*
 * Write hook: called before any holding register is modified, with the
 * full set of new values. Return MB_EX_NONE to accept (the core then
 * commits all values), or an exception code to reject the whole write.
 * May be NULL (all writes accepted).
 */
typedef mb_exception_t (*mb_write_hook_t)(void *user, uint16_t addr,
                                          uint16_t count,
                                          const uint16_t *values);

typedef struct {
    uint16_t       *holding;        /* may be NULL if holding_count == 0 */
    uint16_t        holding_start;  /* Modbus address of holding[0] */
    uint16_t        holding_count;

    const uint16_t *input;          /* may be NULL if input_count == 0 */
    uint16_t        input_start;    /* Modbus address of input[0] */
    uint16_t        input_count;

    mb_write_hook_t on_write;
    void           *user;
} mb_regmap_t;

typedef struct {
    uint8_t      address;   /* 1..247 */
    uint32_t     baud;      /* used to derive t1.5 and t3.5 */
    mb_hal_t     hal;
    mb_regmap_t  regs;
} mb_config_t;

typedef enum {
    MB_STATE_INITIAL = 0,   /* waiting for first t3.5 of silence */
    MB_STATE_IDLE,          /* ready to receive */
    MB_STATE_RECEPTION,     /* receiving a frame */
    MB_STATE_CONTROL_WAIT,  /* t1.5 elapsed, waiting for t3.5 */
    MB_STATE_FRAME_READY    /* complete frame waiting to be processed */
} mb_state_t;

typedef struct {
    uint32_t frames_ok;       /* valid frames addressed to us (incl. bcast) */
    uint32_t crc_errors;
    uint32_t timing_errors;   /* t1.5 violations inside a frame */
    uint32_t overruns;        /* frame longer than MB_RTU_MAX_ADU */
    uint32_t short_frames;    /* fewer than MB_RTU_MIN_ADU bytes */
    uint32_t not_for_us;      /* valid frame, other slave address */
    uint32_t exceptions;      /* exception responses sent */
    uint32_t responses;       /* normal responses sent */
} mb_stats_t;

typedef struct {
    mb_config_t cfg;
    uint32_t    t15_us;       /* max silence allowed between two bytes */
    uint32_t    t35_us;       /* min silence that ends a frame */
    volatile mb_state_t state;
    volatile uint32_t   last_rx_us;
    volatile uint16_t   rx_len;
    volatile bool       rx_bad;   /* timing error or overrun seen */
    volatile bool       rx_overrun;
    uint32_t    char_us;      /* one 11-bit character time */
    uint8_t     rx_buf[MB_RTU_MAX_ADU];
    uint8_t     tx_buf[MB_RTU_MAX_ADU];
    uint16_t    wr_scratch[MB_MAX_WRITE_QTY]; /* FC16 staging, keeps stack small */
    mb_stats_t  stats;
} mb_slave_t;

/* Returns false on invalid configuration (address 0 or >247, baud 0,
 * missing required HAL callbacks, NULL register arrays with count > 0). */
bool mb_slave_init(mb_slave_t *s, const mb_config_t *cfg);

/* Feed one received byte. Safe to call from the UART RX interrupt. */
void mb_slave_rx_byte(mb_slave_t *s, uint8_t byte);

/* Run timers and process a completed frame. Call often (at least once per
 * t1.5) from the main loop or a timer interrupt. Returns true if a frame
 * addressed to this slave was processed during this call. */
bool mb_slave_poll(mb_slave_t *s);

/* Character-time helpers (exposed for tests and ports). */
uint32_t mb_char_time_us(uint32_t baud);
uint32_t mb_t15_us(uint32_t baud);
uint32_t mb_t35_us(uint32_t baud);

/*
 * Process one complete ADU (address + PDU + CRC) without any timing.
 * Writes the response ADU into `resp` and returns its length, or 0 if no
 * response must be sent (bad CRC, other address, broadcast, too short).
 * `resp` must hold MB_RTU_MAX_ADU bytes.
 */
uint16_t mb_process_adu(mb_slave_t *s, const uint8_t *adu, uint16_t len,
                        uint8_t *resp);

#ifdef __cplusplus
}
#endif

#endif /* MB_SLAVE_H */
