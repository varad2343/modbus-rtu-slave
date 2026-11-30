/*
 * mb_hal.h - Hardware abstraction layer for the Modbus RTU slave.
 *
 * The protocol core never touches hardware directly. A port supplies:
 *   - a free-running microsecond clock (any 32-bit counter that wraps
 *     modulo 2^32 is fine; only differences are used),
 *   - a transmit function that sends a complete ADU (the port is
 *     responsible for RS-485 driver-enable around the transmission),
 *   - optional critical-section hooks, used when the receive path runs
 *     in an interrupt and mb_slave_poll() runs in the main loop.
 */
#ifndef MB_HAL_H
#define MB_HAL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct mb_hal {
    /* Current time in microseconds (wraps modulo 2^32). Required. */
    uint32_t (*now_us)(void *ctx);

    /* Transmit `len` bytes. Should return only after the last stop bit
     * has left the UART (the core restarts its t3.5 timer on return and
     * reuses the buffer). If the port returns earlier (DMA), it must keep
     * the receiver disabled until transmission ends, otherwise an RS-485
     * echo of the reply could be received as a request. Required. */
    void (*send)(void *ctx, const uint8_t *data, uint16_t len);

    /* Optional: disable / re-enable the UART RX interrupt (or all
     * interrupts) around shared-state access. May be NULL. */
    void (*enter_critical)(void *ctx);
    void (*exit_critical)(void *ctx);

    /* Opaque pointer passed back to every callback. */
    void *ctx;
} mb_hal_t;

#ifdef __cplusplus
}
#endif

#endif /* MB_HAL_H */
