# esp_twai_mcp251xfd

An ESP-IDF driver for the Microchip MCP2518FD and MCP2517FD CAN FD controllers. It implements the `esp_driver_twai` node interface (`struct twai_node_base`), so code written for the on-chip TWAI controller (`twai_node_transmit()`, `twai_node_enable()`, the event callbacks) runs on the MCP251xFD unchanged. The node supports classic CAN and CAN FD up to 64 bytes with bit rate switching.

Requires ESP-IDF 6.0 or later. Apache-2.0.

## Where it comes from

| Part | Source |
|---|---|
| Node layout and factory (`twai_new_node_*`) | Espressif `esp_twai_mcp2515` (esp-twai-components) |
| Register map, init order, FIFO handling | Zephyr `drivers/can/can_mcp251xfd` |
| Errata list and workarounds | Microchip DS80000789 / DS80000792, as worked around in the Linux `mcp251xfd` driver (consulted only; no Linux code is used) |

## Design

- `src/mcp251xfd_core.c` is plain C with no RTOS or ESP-IDF calls. The host tests in `test/host` drive it against a simulated chip (`test/host/fakes/sim_mcp251xfd.c`).
- `src/esp_twai_mcp251xfd.c` wraps the core in the TWAI node interface. A worker task owns the SPI bus. The INT# interrupt only wakes that task, and the task services the chip until INT# reads high again. This avoids the SPI-in-ISR collision and the stuck falling-edge interrupt reported in esp-twai-components issue #11, which was seen on a LILYGO T-2CAN.

## Errata and integrity measures

| Issue | What the driver does |
|---|---|
| SPI clock limit, 0.85 × SYSCLK / 2 | 16 MHz by default with a 40 MHz crystal. Faster settings are refused. |
| MAB under/overflow from SPI gaps (SERRIF) | Each object goes in one DMA transaction. A system error is counted and the mode is restored. |
| ECC single-error correction unreliable | ECC is on, and any error counts as a damaged word. A damaged received frame is dropped and counted. A damaged frame waiting to be sent stops the chip in restricted mode; the driver writes it again from its own copy and puts the mode back. If the chip did not stop, the frame is reported as failed. After three repairs of the same frame everything queued is failed. RAM is zeroed at init. |
| FIFOCI can be wrong | Not used. A receive batch is sized from the half-full flag, starts at the user address, which is checked against the driver's own tail index, and stops at a timestamp that runs backwards. |
| TEF object flagged before it is written | Every frame carries a running sequence number. A stale event is retried, never reported as the wrong frame. |
| No CERRIF on the way down from warning or passive | The error counters are polled while the node is not error-active. |
| Corrupted reads | Every read uses READ_CRC and retries up to 3 times. |
| Corrupted writes | Writes use WRITE_CRC; single bytes use WRITE_SAFE, which the chip refuses when damaged. A transmit object is checked against the chip's CRC error flag before UINC/TXREQ releases it, so a frame damaged on the wire is rewritten, never sent. |
| Auto-recovery from bus-off | A bus-off chip is held in configuration mode until `twai_node_recover()`, as the TWAI API expects. |

Frames go out in the order they were queued: the driver uses a TX FIFO, not the priority-ordered TXQ.

## Differences from the on-chip TWAI node

- Callbacks run in the worker task, not in an ISR. Callbacks written with FromISR calls work as they are.
- `twai_node_disable()` reports every frame not yet sent through `on_tx_done` with `is_tx_success = false`.
- With `fail_retry_cnt` of 0 (one shot) or more than 0 (three attempts), a frame that runs out of attempts also fails every frame queued behind it.
- Only mask filters are supported. Range filters, dual filters and ID lists are not.
- `twai_mcp251xfd_get_stats()` returns the counters behind the table above.

## Use

```c
spi_bus_config_t bus = {.sclk_io_num = 12, .mosi_io_num = 11, .miso_io_num = 13,
                        .quadwp_io_num = -1, .quadhd_io_num = -1,
                        .max_transfer_sz = 128};
spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);

twai_mcp251xfd_node_config_t cfg = {
    .io_cfg = {.cs_gpio = 10, .int_gpio = 8},
    .bit_timing = {.bitrate = 500000},
    .data_timing = {.bitrate = 2000000},   /* 0 for classic CAN only */
    .fail_retry_cnt = -1,
    .tx_queue_depth = 16,
    .task_core = -1,
};
twai_node_handle_t node;
twai_new_node_mcp251xfd(SPI2_HOST, &cfg, &node);
```

## Tests

- Host: `cmake -S test/host -B test/host/build && ctest --test-dir test/host/build -R mcp251xfd`. This covers SPI framing and CRC, bit timing, RAM layout, transmit order, receive FIFO wrap, and each workaround above through fault injection.
- Hardware: `test_apps/loopback` runs the chip in internal loopback, with nothing driven onto the CAN pins. It checks classic and FD frames of every length, a 2000-frame ordered burst, and the driver counters. It prints `MCP251XFD LOOPBACK PASS` or `FAIL`. The pins are set for the LILYGO T-2Can-FD.
