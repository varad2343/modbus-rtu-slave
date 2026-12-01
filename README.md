# modbus-rtu-slave

![modbus-rtu-slave technical overview](docs/figure.jpg)

A portable Modbus RTU slave (server) written in C11, with a small hardware
abstraction layer, an RTU framing state machine driven by inter-character
timing, and a host test suite that runs on any PC with GCC.

## Features

- **Function codes**
  - 0x03 Read Holding Registers
  - 0x04 Read Input Registers
  - 0x06 Write Single Register
  - 0x10 Write Multiple Registers
- **Exceptions**
  - 01 illegal function
  - 02 illegal data address
  - 03 illegal data value
  - 04 slave device failure, returned by the application write hook

  Checks run in the order the spec gives: function code, then quantity and format, then address range, then execution.
- **Limits:** quantity is 1..125 for reads and 1..123 for writes. For FC16 the byte count must equal 2 × quantity and the PDU length must match the byte count exactly.
- **Broadcast (address 0):** writes are executed and never answered. Reads and invalid requests are ignored silently.
- **Atomic FC16 writes:** an application hook sees all the new values before any register changes. If the hook rejects the write, nothing changes.
- **CRC-16/MODBUS:** table-driven, with the table in flash. It is sent low byte first.
- **RTU framing state machine** (Modbus over Serial Line V1.02, §2.5.1.1). The states are `INITIAL`, `IDLE`, `RECEPTION`, `CONTROL_WAIT` and `FRAME_READY`.
  - A frame ends after t3.5 of silence.
  - A gap longer than t1.5 inside a frame makes the whole frame invalid, including its tail.
  - Above 19200 baud the fixed values t1.5 = 750 µs and t3.5 = 1750 µs are used.
  - After power-up, and after the slave's own reply, the line must stay silent for t3.5 before reception starts.
  - All timing uses unsigned 32-bit differences, so a wrapping µs timer works.
- **Hardware abstraction (`include/mb_hal.h`):** the port provides a µs clock, a transmit function and optional critical-section hooks. The RX path, `mb_slave_rx_byte()`, can be called from the UART interrupt. Frame processing, `mb_slave_poll()`, runs in the main loop.
- **Diagnostic counters:** CRC errors, timing errors, overruns, short frames, frames for other slaves, exceptions sent and replies sent.
- **No dynamic memory, no stdio, no floating point.** The core needs only `<stdint.h>`, `<stdbool.h>`, `<stddef.h>` and `<string.h>`.

```
include/        mb_slave.h  mb_hal.h  mb_crc.h       public API
src/            mb_slave.c  mb_crc.c                 protocol core
port/cortex_m0plus/                                  example HAL glue (compile-checked only)
tests/          unit tests, fake HAL with virtual time, fuzz + reference model
tools/          mutation_check.py (injected-bug check)
run_tests.py    the one command
```

## How to run

Requirements: Python 3, a host C compiler (`$CC`, or `gcc` on PATH), and
`arm-none-eabi-gcc` on PATH for the Cortex-M0+ compile check.

```sh
python run_tests.py               # build + run all host tests, then Cortex-M0+ compile check
python run_tests.py --sanitize    # host tests with -fsanitize=address,undefined (Linux GCC/Clang)
python run_tests.py --skip-arm    # host tests only
python tools/mutation_check.py    # inject known bugs, confirm the tests catch every one
```

`run_tests.py` exits non-zero if the build fails, any check fails, or the
ARM compiler is missing or reports an error.

The core is compiled with `-std=c11 -Wall -Wextra -Wpedantic -Wconversion
-Wsign-conversion -Wshadow -Wstrict-prototypes -Wmissing-prototypes -Werror`
for both the host and the ARM target.

### Using it on a target

```c
static uint16_t holding[32], input[16];
mb_slave_t slave;
mb_config_t cfg = {
    .address = 17, .baud = 19200,
    .hal  = { .now_us = my_us_timer, .send = my_rs485_send, .ctx = NULL },
    .regs = { .holding = holding, .holding_start = 0, .holding_count = 32,
              .input = input, .input_start = 0, .input_count = 16 },
};
mb_slave_init(&slave, &cfg);
/* UART RX ISR: */ mb_slave_rx_byte(&slave, byte);
/* main loop:   */ mb_slave_poll(&slave);
```

See `port/cortex_m0plus/mb_port_m0plus.c` for a fuller example. It drives RS-485 driver-enable and uses a PRIMASK critical section.

## Tests

All tests run on the host against a fake HAL. The fake HAL has a virtual microsecond clock, so every timing case is deterministic.

| Group | What it checks |
|---|---|
| `crc` (5 tests) | "123456789" → 0x4B37, three widely published example frames (`01 03 00 00 00 0A C5 CD`, `11 03 00 6B 00 03 76 87`, `01 06 00 01 00 03 98 0B`; their CRC bytes were also confirmed with a separate bitwise implementation), residue = 0, table vs. an independent bitwise implementation on 2000 random buffers, incremental = one-shot, all single-bit errors detected |
| `pdu` (19 tests) | Requests hand-built in the ADU layout and fed byte-by-byte through the RX state machine. Responses are compared byte-for-byte with literal expected frames. Covers every function code, every exception, quantity limits at 0/1/123/124/125/126, address edges, address-space top (no 16-bit wrap), PDU length errors, FC16 byte-count errors, atomic hook rejection, broadcast, other slave address, bad CRC, swapped CRC bytes, short frames and invalid configs. |
| `timing` (11 tests) | t1.5/t3.5 values at several baud rates. Gap sweep at exactly t1.5 − 1, t1.5 and t1.5 + 1 µs at 1200/9600/19200/38400/115200 baud, both without polling and with `poll()` running every 20 µs during the gap. A mid-frame t1.5 violation discards the frame. A t3.5 gap splits frames. Back-to-back frames. Startup silence. µs timer wrap-around during a frame and during end-of-frame detection. Overrun above 256 bytes. A late `poll()`. Balanced critical sections. |
| `fuzz` (5 tests, fixed seeds) | (1) 30 random byte streams with random gaps and poll rates, with valid requests injected: every injected request gets exactly one reply, and every transmitted frame is checked for valid CRC, address, function and length. (2) 20 000 random frames with valid CRC through the RX path. (3) 4 000 valid frames with 1–3 flipped bits are never answered and never change registers. (4) Every truncation of a valid frame gets no reply. (5) A differential test of 50 000 random structured requests against a separately written reference model of the spec (responses, exception codes and register contents). |

## Measured results

The following were measured on the development machine: Windows 11, GCC 16.2.0 (MinGW-w64 UCRT), and Arm GNU Toolchain 12.2.1.

- `python run_tests.py`: **40 tests, 489 511 checks, 0 failures.** The Cortex-M0+ compile check passed. The same result was obtained with `CC` set to the full compiler path.
- Fuzz statistics printed by the suite:
  - random streams: 224 299 bytes, with 5 350 valid requests injected and 5 350 replies
  - valid-CRC garbage: 20 000 frames, 14 274 replies, all well-formed
  - differential model test: 2 694 normal responses, plus exceptions 01 = 16 619, 02 = 24 931 and 03 = 5 756, with no mismatches
- `python tools/mutation_check.py`: **8 of 8 injected bugs caught.**

  | Injected bug | Caught by (examples) |
  |---|---|
  | Response CRC sent high byte first | `fc03_crc_low_byte_first_on_wire`, `fc03_spec_example`, … |
  | One wrong entry in the CRC table | `crc_matches_bitwise_reference`, `differential_against_model` |
  | FC16 byte count not compared with 2 × qty | `fc16_malformed`, `differential_against_model` |
  | Register range check one past the end | `fc03_whole_map_and_edges`, `fc06_out_of_range_and_hook_reject`, … |
  | t1.5 gap not checked in the RX path | `gap_threshold_t15`, `gap_threshold_t15_with_polling`, `timer_wraparound` |
  | Slave answers broadcasts | `broadcast_writes_execute_silently` |
  | Address checked before quantity (02 instead of 03) | `exception_priority_value_before_address`, `fc03_quantity_limits` |
  | `poll()` silence breaks when the µs timer wraps | `timer_wraparound` |

  An earlier candidate mutant raised the FC16 limit from 123 to 125, and it survived. On inspection it is an *equivalent* mutant: with a correct byte-count check, 124 registers need a 257-byte ADU, which already exceeds the 256-byte RTU maximum. That candidate was replaced, and the explanation is kept here because it shows the limit is enforced in two places.
- Cortex-M0+ object sizes (`arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -Os -ffreestanding`, from `arm-none-eabi-size`):

  | Object | text | data | bss |
  |---|---|---|---|
  | `mb_crc.o` (incl. 512-byte table) | 568 | 0 | 0 |
  | `mb_slave.o` | 1568 | 0 | 0 |
  | `mb_port_m0plus.o` (one `mb_slave_t` instance) | 196 | 0 | 872 |

  These are object-file sizes before linking. A linked image would also include any library routines the code uses, such as `memcpy`, `memset` and integer division. These were not measured.

## Limitations

- **Never run on hardware.** The Cortex-M0+ port has only been compiled; it has not been linked, flashed or tested on a board. All behaviour above was verified only on the host, with simulated time.
- The CI workflow (Ubuntu, including the ASan/UBSan run) is written but has not been executed. The sanitizer build has not been run locally either.
- Only FC 03/04/06/16 are implemented. There is no support for coils or discrete inputs (01/02/05/0F), diagnostics (08), FC 17/23/2B, or ASCII mode.
- Character timing assumes 11-bit characters (8 data bits + parity + stop, or 8N2). Ports that use 8N1 (10 bits) without changing `MB_BITS_PER_CHAR` get slightly long t1.5/t3.5 values.
- Timing accuracy depends on how quickly the port calls `mb_slave_rx_byte()` after each character (interrupt latency) and on the µs timer resolution. If `poll()` is late, a frame is still processed correctly, but the first bytes of a following frame are dropped (`late_poll` test).
- Byte timestamps mark the *end* of each character, so the core cannot see when a character *starts*. Suppose the next character starts between 2.5 and 3.5 character times after the previous one ended. If `poll()` runs during that gap, it closes the frame once t3.5 of silence has passed, and the late character then begins a new frame. The spec would instead mark the first frame as invalid. Gaps detected in the RX path itself are handled as the spec requires.
- `send()` is expected to block until the last stop bit has left the UART. With a non-blocking or DMA port, the receiver must stay disabled until transmission ends, otherwise an RS-485 echo of the reply could be received.
- One slave instance per UART. The register map is plain arrays plus one write hook. There is no per-register read callback.
- The reference model in the fuzz test was written from the same reading of the spec as the implementation. It catches coding errors, but it cannot catch a shared misreading of the spec.
