/*
 * mb_port_m0plus.c - Example HAL glue for a Cortex-M0+ target.
 *
 * This file is only compile-checked (arm-none-eabi-gcc, -mcpu=cortex-m0plus).
 * It has never been linked or run on real hardware. The board_* functions
 * below must be supplied by the board support code (UART driver, a 1 MHz
 * free-running timer, an RS-485 driver-enable GPIO).
 *
 * Wiring:
 *   USARTx RXNE interrupt  -> mb_port_uart_rx_isr(byte)
 *   main loop / SysTick    -> mb_port_poll()
 */
#include <stddef.h>
#include <stdint.h>

#include "mb_port_m0plus.h"
#include "mb_slave.h"

/* ---- supplied by board support code (not part of this project) ---- */
extern uint32_t board_timer_us(void);                 /* free-running 32-bit, 1 MHz */
extern void     board_uart_write_blocking(const uint8_t *data, uint16_t len);
extern void     board_uart_wait_tx_complete(void);    /* TC flag: last stop bit sent */
extern void     board_rs485_de(int enable);           /* driver-enable pin */

static mb_slave_t g_slave;
static uint32_t   g_primask;

static uint32_t port_now_us(void *ctx)
{
    (void)ctx;
    return board_timer_us();
}

static void port_send(void *ctx, const uint8_t *data, uint16_t len)
{
    (void)ctx;
    board_rs485_de(1);
    board_uart_write_blocking(data, len);
    board_uart_wait_tx_complete();  /* do not drop DE before the last stop bit */
    board_rs485_de(0);
}

static void port_enter_critical(void *ctx)
{
    uint32_t primask;
    (void)ctx;
    __asm volatile("mrs %0, primask" : "=r"(primask));
    __asm volatile("cpsid i" ::: "memory");
    g_primask = primask;
}

static void port_exit_critical(void *ctx)
{
    (void)ctx;
    __asm volatile("msr primask, %0" ::"r"(g_primask) : "memory");
}

int mb_port_init(uint8_t address, uint32_t baud, uint16_t *holding, uint16_t n_holding,
                 const uint16_t *input, uint16_t n_input)
{
    mb_config_t cfg;
    cfg.address = address;
    cfg.baud = baud;
    cfg.hal.now_us = port_now_us;
    cfg.hal.send = port_send;
    cfg.hal.enter_critical = port_enter_critical;
    cfg.hal.exit_critical = port_exit_critical;
    cfg.hal.ctx = NULL;
    cfg.regs.holding = holding;
    cfg.regs.holding_start = 0;
    cfg.regs.holding_count = n_holding;
    cfg.regs.input = input;
    cfg.regs.input_start = 0;
    cfg.regs.input_count = n_input;
    cfg.regs.on_write = NULL;
    cfg.regs.user = NULL;
    return mb_slave_init(&g_slave, &cfg) ? 0 : -1;
}

void mb_port_uart_rx_isr(uint8_t byte)
{
    mb_slave_rx_byte(&g_slave, byte);
}

void mb_port_poll(void)
{
    (void)mb_slave_poll(&g_slave);
}
