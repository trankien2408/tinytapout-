# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


def pack_ui(rx=1, cts_n=0, cs_n=1, sclk=0, mosi=0):
    return (
        ((mosi & 1) << 4)
        | ((sclk & 1) << 3)
        | ((cs_n & 1) << 2)
        | ((cts_n & 1) << 1)
        | (rx & 1)
    )


async def spi_frame(dut, rw, reg_idx, wdata=0):
    """Send 7-byte SPI Mode 0 frame (f_sclk = f_clk / 20 <= f_clk / 10)."""
    cmd = ((rw & 1) << 7) | (reg_idx & 0x0F)
    tx_bytes = [
        cmd,
        0x00,
        (wdata >> 24) & 0xFF,
        (wdata >> 16) & 0xFF,
        (wdata >> 8) & 0xFF,
        wdata & 0xFF,
        0x00,
    ]
    rx_bytes = []

    dut.ui_in.value = pack_ui(rx=1, cts_n=0, cs_n=0, sclk=0, mosi=0)
    await ClockCycles(dut.clk, 10)

    for b in tx_bytes:
        rbyte = 0
        for bit in range(7, -1, -1):
            mosi = (b >> bit) & 1
            dut.ui_in.value = pack_ui(rx=1, cts_n=0, cs_n=0, sclk=0, mosi=mosi)
            await ClockCycles(dut.clk, 10)
            dut.ui_in.value = pack_ui(rx=1, cts_n=0, cs_n=0, sclk=1, mosi=mosi)
            await ClockCycles(dut.clk, 5)
            miso = (int(dut.uo_out.value) >> 2) & 1
            rbyte = (rbyte << 1) | miso
            await ClockCycles(dut.clk, 5)
        rx_bytes.append(rbyte)

    dut.ui_in.value = pack_ui(rx=1, cts_n=0, cs_n=1, sclk=0, mosi=0)
    await ClockCycles(dut.clk, 12)

    rdata = (rx_bytes[2] << 24) | (rx_bytes[3] << 16) | (rx_bytes[4] << 8) | rx_bytes[5]
    status = rx_bytes[6]
    return rdata, status


@cocotb.test()
async def test_project(dut):
    dut._log.info("Start tt_um_trankien2408_apb_uart Tiny Tapeout test")

    # 25 MHz clock (40 ns period)
    clock = Clock(dut.clk, 40, unit="ns")
    cocotb.start_soon(clock.start())

    # Reset
    dut.ena.value = 1
    dut.uio_in.value = 0
    dut.ui_in.value = pack_ui(rx=1, cts_n=0, cs_n=1, sclk=0, mosi=0)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    # Check idle reset state: uo_out[0]=tx(1), [1]=rts_n(0), [3]=tx_done(1), [4]=rx_done(0), [6]=irq(0)
    uo_rst = int(dut.uo_out.value)
    assert (uo_rst & 0x01) == 1, f"Expected UART TX idle high, got uo_out=0x{uo_rst:02x}"
    assert ((uo_rst >> 1) & 1) == 0, f"Expected RTS_N=0 after reset, got uo_out=0x{uo_rst:02x}"
    assert ((uo_rst >> 3) & 1) == 1, f"Expected TX_DONE=1 after reset, got uo_out=0x{uo_rst:02x}"
    assert ((uo_rst >> 6) & 1) == 0, f"Expected IRQ=0 after reset, got uo_out=0x{uo_rst:02x}"

    # Write IER (0x6) = 0x05 -> tx_done IRQ enabled, so uo_out[6] (irq) should go high
    _, st = await spi_frame(dut, rw=1, reg_idx=0x6, wdata=0x00000005)
    assert st == 0x00, f"IER write status expected 0x00, got 0x{st:02x}"
    assert ((int(dut.uo_out.value) >> 6) & 1) == 1, "Expected IRQ=1 when IER[0]=1 and tx_done=1"

    rdata, st = await spi_frame(dut, rw=0, reg_idx=0x6)
    assert st == 0x00 and rdata == 0x00000005, f"IER readback mismatch: data=0x{rdata:08x}, st=0x{st:02x}"

    # Clear IER
    _, st = await spi_frame(dut, rw=1, reg_idx=0x6, wdata=0x00000000)
    assert st == 0x00
    assert ((int(dut.uo_out.value) >> 6) & 1) == 0, "Expected IRQ=0 after clearing IER"

    # Write & readback BAUD (0x5) = 0x000000D9 (div_int=217 for 115200 @ 25MHz)
    _, st = await spi_frame(dut, rw=1, reg_idx=0x5, wdata=0x000000D9)
    assert st == 0x00
    rdata, st = await spi_frame(dut, rw=0, reg_idx=0x5)
    assert st == 0x00 and rdata == 0x000000D9, f"BAUD readback mismatch: data=0x{rdata:08x}, st=0x{st:02x}"

    dut._log.info("All Tiny Tapeout SPI-APB-UART checks passed!")
