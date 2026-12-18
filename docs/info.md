<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project implements a full-duplex **AMBA APB4 UART IP core** paired with an **SPI-to-APB4 Slave Bridge** (`spi2apb`) running at `25 MHz` (`top_spi2apb_uart` wrapped in `tt_um_trankien2408_apb_uart`).

* **SPI-to-APB4 Bridge (`spi2apb`)**: Uses 7-byte SPI Mode 0 frames (`CPOL=0, CPHA=0, MSB-first`) synchronized into the `25 MHz` `clk` domain via 2-FF synchronizers to read/write the 7 APB4 UART registers (`TXDATA`, `RXDATA`, `CFG`, `CTRL`, `STAT`, `BAUD`, `IER`).
* **Fractional Baud Generator (`baud_rate_gen`)**: 13-bit integer + 4-bit fractional accumulator producing a 16x oversampling tick up to `921,600` baud at `25 MHz`.
* **UART TX & RX (`uart_tx`, `uart_rx`)**: Supports 5–8 data bits, None/Odd/Even parity, 1–2 stop bits, hardware flow control (`cts_n`/`rts_n`), error detection (`parity_err`, `frame_err`, `overrun`), and active-high level-triggered `irq`.

## How to test

1. Apply `25 MHz` clock on `clk`, drive `ena = 1`, pull `rst_n` low then release high.
2. Keep `ui_in[2]` (`SPI_CS_N`) high when idle and `ui_in[1]` (`UART_CTS_N`) low to allow transmission.
3. Configure `BAUD` (`reg 0x5`) and `CFG` (`reg 0x2`) over SPI (`ui_in[2..4]`, `uo_out[2]`), write a byte to `TXDATA` (`reg 0x0`), and trigger transmission via `CTRL[0]` (`reg 0x3`).
4. Observe serial data on `uo_out[0]` (`UART_TX`) and status/interrupt pins on `uo_out[3..6]`.

## External hardware

Optional USB-UART adapter or host MCU (e.g., ESP32 / Raspberry Pi) acting as SPI Master and UART Peer connected to `ui[0..4]` and `uo[0..6]`.
