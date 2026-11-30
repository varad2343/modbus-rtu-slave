/* mb_port_m0plus.h - example Cortex-M0+ glue (compile-checked only). */
#ifndef MB_PORT_M0PLUS_H
#define MB_PORT_M0PLUS_H

#include <stdint.h>

int  mb_port_init(uint8_t address, uint32_t baud, uint16_t *holding, uint16_t n_holding,
                  const uint16_t *input, uint16_t n_input);
void mb_port_uart_rx_isr(uint8_t byte);
void mb_port_poll(void);

#endif
