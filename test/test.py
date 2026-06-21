# SPDX-FileCopyrightText: © 2026 Prof. Santhosh Sivasubramani, IIT Delhi
# SPDX-License-Identifier: Apache-2.0
#
# Cocotb tests for tt_um_santhosh_cim_bist_gf.

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


# ----------------------------------------------------------------
# Reset
# ----------------------------------------------------------------
async def reset_dut(dut):
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 1  # CS high (inactive), MOSI=0, SCK=0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


# ----------------------------------------------------------------
# SPI helpers (16-bit frame, R/Wn + 7-bit addr + 8-bit data, MSB first).
# Pinout on uio: [0]=CSn, [1]=MOSI, [3]=SCK, [2]=MISO (out).
# ----------------------------------------------------------------
CS_BIT   = 0
MOSI_BIT = 1
MISO_BIT = 2
SCK_BIT  = 3


def _bus(cs, sck, mosi):
    return ((cs & 1) << CS_BIT) | ((sck & 1) << SCK_BIT) | ((mosi & 1) << MOSI_BIT)


async def spi_write(dut, addr, data, tail=8):
    frame = ((addr & 0x7F) << 8) | (data & 0xFF)  # R/W bit = 0 (write)
    # Idle: CS high
    dut.uio_in.value = _bus(1, 0, 0)
    await ClockCycles(dut.clk, 4)
    # Assert CS
    dut.uio_in.value = _bus(0, 0, 0)
    await ClockCycles(dut.clk, 4)
    for i in range(16):
        bit = (frame >> (15 - i)) & 1
        # Setup on falling edge
        dut.uio_in.value = _bus(0, 0, bit)
        await ClockCycles(dut.clk, 4)
        # Rising edge of SCK (slave samples)
        dut.uio_in.value = _bus(0, 1, bit)
        await ClockCycles(dut.clk, 4)
    # De-assert SCK, release CS
    dut.uio_in.value = _bus(0, 0, 0)
    await ClockCycles(dut.clk, 4)
    dut.uio_in.value = _bus(1, 0, 0)
    if tail:
        await ClockCycles(dut.clk, tail)


async def spi_read(dut, addr):
    frame = (1 << 15) | ((addr & 0x7F) << 8)  # R/W bit = 1 (read)
    dut.uio_in.value = _bus(1, 0, 0)
    await ClockCycles(dut.clk, 4)
    dut.uio_in.value = _bus(0, 0, 0)
    await ClockCycles(dut.clk, 4)
    data = 0
    for i in range(16):
        bit = (frame >> (15 - i)) & 1
        dut.uio_in.value = _bus(0, 0, bit)
        await ClockCycles(dut.clk, 4)
        dut.uio_in.value = _bus(0, 1, bit)
        await ClockCycles(dut.clk, 2)
        if i >= 8:
            miso = (int(dut.uio_out.value) >> MISO_BIT) & 1
            data = ((data << 1) | miso) & 0xFF
        await ClockCycles(dut.clk, 2)
    dut.uio_in.value = _bus(0, 0, 0)
    await ClockCycles(dut.clk, 4)
    dut.uio_in.value = _bus(1, 0, 0)
    await ClockCycles(dut.clk, 8)
    return data


# ----------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------
async def wait_bist_done(dut, timeout=2000):
    """Wait for STATUS bit7 (bist_done_sticky) to go high."""
    for _ in range(timeout):
        await ClockCycles(dut.clk, 1)
        if (int(dut.uo_out.value) >> 1) & 1:
            return
    raise AssertionError("BIST did not complete within timeout")


async def wait_cim_done(dut, timeout=1000):
    for _ in range(timeout):
        await ClockCycles(dut.clk, 1)
        if (int(dut.uo_out.value) >> 2) & 1:
            return
    raise AssertionError("CIM did not complete within timeout")


def status_from(byte):
    return {
        "bist_done":  (byte >> 7) & 1,
        "cim_done":   (byte >> 6) & 1,
        "fault_ever": (byte >> 5) & 1,
        "busy":       (byte >> 4) & 1,
    }


# ----------------------------------------------------------------
# Tests
# ----------------------------------------------------------------
@cocotb.test()
async def test_01_reset_state(dut):
    """After reset: all status bits low, busy low, cells all zero."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    assert int(dut.uo_out.value) & 0x0F == 0, "status/busy should all be zero after reset"
    # Read CTRL = 0
    assert await spi_read(dut, 0x00) == 0x00
    # Read all cell rows = 0
    for r in range(8):
        await spi_write(dut, 0x02, r)
        assert await spi_read(dut, 0x03) == 0x00, f"cell row {r} should be 0"


@cocotb.test()
async def test_02_spi_write_readback_ctrl(dut):
    """CTRL register write/readback (start bits clear immediately, rest latch)."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    # Set irq_en=1, mode=2'b10, abort=0 → 8'b1000_1000 = 0x88
    await spi_write(dut, 0x00, 0x88)
    rb = await spi_read(dut, 0x00)
    assert rb == 0x88, f"CTRL readback={rb:#04x}, expected 0x88"


@cocotb.test()
async def test_03_cell_write_readback_per_row(dut):
    """Write each row with distinct pattern, read back individually."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    patterns = [0xA5, 0x5A, 0xFF, 0x00, 0x12, 0x34, 0x56, 0x78]
    for r, p in enumerate(patterns):
        await spi_write(dut, 0x02, r)     # ROW_SEL = r
        await spi_write(dut, 0x03, p)     # CELL_ROW = p
    for r, p in enumerate(patterns):
        await spi_write(dut, 0x02, r)
        rb = await spi_read(dut, 0x03)
        assert rb == p, f"row {r} got {rb:#04x}, expected {p:#04x}"


@cocotb.test()
async def test_04_bist_march_clean(dut):
    """March BIST on clean (reset) cells should produce zero faults."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x01, 0x00)      # PATTERN = march
    await spi_write(dut, 0x00, 0x01)      # CTRL = start_bist
    await wait_bist_done(dut)
    fc = await spi_read(dut, 0x09)
    assert fc == 0, f"March fault count should be 0 on clean cells, got {fc}"
    status = status_from(await spi_read(dut, 0x0A))
    assert status["bist_done"] == 1
    assert status["fault_ever"] == 0


@cocotb.test()
async def test_05_bist_checkerboard_clean(dut):
    """Checkerboard BIST should produce zero faults on clean cells."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x01, 0x01)      # PATTERN = checkerboard
    await spi_write(dut, 0x00, 0x01)
    await wait_bist_done(dut)
    fc = await spi_read(dut, 0x09)
    assert fc == 0, f"checkerboard fault count={fc}"


@cocotb.test()
async def test_06_bist_diagonal_clean(dut):
    """Diagonal BIST should produce zero faults on clean cells."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x01, 0x02)      # PATTERN = diagonal
    await spi_write(dut, 0x00, 0x01)
    await wait_bist_done(dut)
    fc = await spi_read(dut, 0x09)
    assert fc == 0, f"diagonal fault count={fc}"


@cocotb.test()
async def test_07_bist_cell_after_checkerboard(dut):
    """After checkerboard BIST, cells should hold the checkerboard pattern."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x01, 0x01)      # checkerboard
    await spi_write(dut, 0x00, 0x01)
    await wait_bist_done(dut)
    # Expected: row r, bit c set iff (r^c) even, i.e., for row 0: bits 0,2,4,6 = 0x55
    # (from pattern_byte: b[c] = ~((row[0]) ^ (c[0])) — for row 0 LSB=0, bit0=~0=1, bit1=~1=0)
    expected = {r: 0x55 if (r & 1) == 0 else 0xAA for r in range(8)}
    for r in range(8):
        await spi_write(dut, 0x02, r)
        rb = await spi_read(dut, 0x03)
        assert rb == expected[r], (
            f"after checkerboard, row {r} = {rb:#04x}, expected {expected[r]:#04x}"
        )


@cocotb.test()
async def test_08_bist_cell_after_diagonal(dut):
    """After diagonal BIST, cell[r] should have only bit r set."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x01, 0x02)      # diagonal
    await spi_write(dut, 0x00, 0x01)
    await wait_bist_done(dut)
    for r in range(8):
        await spi_write(dut, 0x02, r)
        rb = await spi_read(dut, 0x03)
        assert rb == (1 << r), (
            f"after diagonal, row {r} = {rb:#04x}, expected {1<<r:#04x}"
        )


@cocotb.test()
async def test_09_bist_injected_fault(dut):
    """With ui_in[1]=inject_fault, cell[0][0] mismatches -> fault map logged."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    dut.ui_in.value = 0b0000_0010   # inject_fault = 1
    await spi_write(dut, 0x01, 0x02)   # diagonal
    await spi_write(dut, 0x00, 0x01)
    await wait_bist_done(dut)
    fc = await spi_read(dut, 0x09)
    assert fc >= 1, f"inject_fault should produce at least 1 fault, got {fc}"
    # Fault map row 0 should have bit 0 set
    await spi_write(dut, 0x07, 0)     # FAULT_SEL = row 0
    fm0 = await spi_read(dut, 0x08)
    assert (fm0 & 0x01) == 1, f"fault_row[0]={fm0:#04x}, expected bit 0 set"
    status = status_from(await spi_read(dut, 0x0A))
    assert status["fault_ever"] == 1


@cocotb.test()
async def test_10_fault_map_clear(dut):
    """CTRL clear_fault_map bit wipes fault map and fault_ever sticky."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    dut.ui_in.value = 0b0000_0010
    await spi_write(dut, 0x01, 0x02)
    await spi_write(dut, 0x00, 0x01)
    await wait_bist_done(dut)
    # Confirm fault first
    assert await spi_read(dut, 0x09) >= 1
    dut.ui_in.value = 0
    # Clear
    await spi_write(dut, 0x00, 0x10)   # clear_fault_map
    await ClockCycles(dut.clk, 10)
    assert await spi_read(dut, 0x09) == 0
    await spi_write(dut, 0x07, 0)
    assert await spi_read(dut, 0x08) == 0
    status = status_from(await spi_read(dut, 0x0A))
    assert status["fault_ever"] == 0


@cocotb.test()
async def test_11_cim_all_zero_input(dut):
    """CIM with input_vec=0 should produce accumulator=0 regardless of cells."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    # Load arbitrary cells
    for r in range(8):
        await spi_write(dut, 0x02, r)
        await spi_write(dut, 0x03, 0xFF)
    await spi_write(dut, 0x04, 0x00)   # INPUT_VEC = 0
    await spi_write(dut, 0x00, 0x02)   # start_cim
    await wait_cim_done(dut)
    lo = await spi_read(dut, 0x05)
    hi = await spi_read(dut, 0x06)
    assert ((hi << 8) | lo) == 0, f"accum should be 0, got {(hi<<8)|lo}"


@cocotb.test()
async def test_12_cim_all_ones(dut):
    """CIM with all cells=0xFF and input_vec=0xFF -> accum = 8*8 = 64."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    for r in range(8):
        await spi_write(dut, 0x02, r)
        await spi_write(dut, 0x03, 0xFF)
    await spi_write(dut, 0x04, 0xFF)
    await spi_write(dut, 0x00, 0x02)
    await wait_cim_done(dut)
    lo = await spi_read(dut, 0x05)
    hi = await spi_read(dut, 0x06)
    assert ((hi << 8) | lo) == 64, f"accum should be 64, got {(hi<<8)|lo}"


@cocotb.test()
async def test_13_cim_diagonal_weights(dut):
    """Cells = diagonal (row r has only bit r), input_vec=0xFF -> accum=8 (1 per row)."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    for r in range(8):
        await spi_write(dut, 0x02, r)
        await spi_write(dut, 0x03, 1 << r)
    await spi_write(dut, 0x04, 0xFF)
    await spi_write(dut, 0x00, 0x02)
    await wait_cim_done(dut)
    lo = await spi_read(dut, 0x05)
    hi = await spi_read(dut, 0x06)
    assert ((hi << 8) | lo) == 8


@cocotb.test()
async def test_14_cim_selective_input(dut):
    """Cells = 0xAA everywhere (4 ones per row), input_vec=0x05 -> 2 rows active -> 8."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    for r in range(8):
        await spi_write(dut, 0x02, r)
        await spi_write(dut, 0x03, 0xAA)
    await spi_write(dut, 0x04, 0x05)    # rows 0 and 2 active
    await spi_write(dut, 0x00, 0x02)
    await wait_cim_done(dut)
    lo = await spi_read(dut, 0x05)
    hi = await spi_read(dut, 0x06)
    assert ((hi << 8) | lo) == 8, f"got {(hi<<8)|lo}"


@cocotb.test()
async def test_15_cim_done_sticky_w1c(dut):
    """cim_done is sticky; W1C via STATUS bit 6 clears it."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x04, 0x00)
    await spi_write(dut, 0x00, 0x02)
    await wait_cim_done(dut)
    assert status_from(await spi_read(dut, 0x0A))["cim_done"] == 1
    await spi_write(dut, 0x0A, 0x40)   # W1C bit 6
    await ClockCycles(dut.clk, 5)
    assert status_from(await spi_read(dut, 0x0A))["cim_done"] == 0


@cocotb.test()
async def test_16_bist_done_sticky_w1c(dut):
    """bist_done is sticky; W1C via STATUS bit 7 clears it."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x01, 0x00)
    await spi_write(dut, 0x00, 0x01)
    await wait_bist_done(dut)
    assert status_from(await spi_read(dut, 0x0A))["bist_done"] == 1
    await spi_write(dut, 0x0A, 0x80)
    await ClockCycles(dut.clk, 5)
    assert status_from(await spi_read(dut, 0x0A))["bist_done"] == 0


@cocotb.test()
async def test_17_busy_flag_during_cim(dut):
    """Busy flag should be high during CIM and low after done."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x04, 0xFF)
    # Fire start_cim with tail=0 so we can poll immediately after CS release
    await spi_write(dut, 0x00, 0x02, tail=0)
    # Poll for busy high within first 30 cycles (MAC runs ~10 cycles)
    saw_busy = False
    for _ in range(30):
        await ClockCycles(dut.clk, 1)
        if int(dut.uo_out.value) & 0x01:
            saw_busy = True
            break
    assert saw_busy, "busy never went high during CIM op"
    await wait_cim_done(dut)
    # After done, busy should be low
    await ClockCycles(dut.clk, 5)
    assert (int(dut.uo_out.value) & 0x01) == 0, "busy should be low after cim_done"


@cocotb.test()
async def test_18_external_start_bist(dut):
    """ui_in[0] rising edge starts BIST without SPI."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x01, 0x00)   # march pattern
    dut.ui_in.value = 0
    await ClockCycles(dut.clk, 2)
    dut.ui_in.value = 1                 # rising edge
    await ClockCycles(dut.clk, 5)
    dut.ui_in.value = 0
    await wait_bist_done(dut)


@cocotb.test()
async def test_19_uio_bist_running(dut):
    """uio_out[4] (bist_running) high while BIST in progress."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x01, 0x00)
    await spi_write(dut, 0x00, 0x01)
    saw_run = False
    for _ in range(200):
        await ClockCycles(dut.clk, 1)
        if (int(dut.uio_out.value) >> 4) & 1:
            saw_run = True
            break
    assert saw_run, "bist_running (uio_out[4]) never went high"
    await wait_bist_done(dut)


@cocotb.test()
async def test_20_irq_masked_when_disabled(dut):
    """irq_en=0 -> uio_out[6] stays 0 even after BIST completes."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x01, 0x00)
    await spi_write(dut, 0x00, 0x01)
    await wait_bist_done(dut)
    await ClockCycles(dut.clk, 20)
    assert ((int(dut.uio_out.value) >> 6) & 1) == 0, "irq should be low with irq_en=0"


@cocotb.test()
async def test_21_irq_asserted_when_enabled(dut):
    """irq_en=1 + BIST done -> uio_out[6] high. Clearing sticky drops it."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x01, 0x00)
    await spi_write(dut, 0x00, 0x81)    # irq_en=1, start_bist=1
    await wait_bist_done(dut)
    await ClockCycles(dut.clk, 5)
    assert ((int(dut.uio_out.value) >> 6) & 1) == 1, "irq should be high with irq_en=1"
    # Clear bist_done sticky via W1C
    await spi_write(dut, 0x0A, 0x80)
    await ClockCycles(dut.clk, 5)
    assert ((int(dut.uio_out.value) >> 6) & 1) == 0, "irq should drop after sticky clear"


@cocotb.test()
async def test_22_back_to_back_cim_ops(dut):
    """Run CIM twice with different inputs, verify each result."""
    cocotb.start_soon(Clock(dut.clk, 40, unit="ns").start())
    await reset_dut(dut)
    for r in range(8):
        await spi_write(dut, 0x02, r)
        await spi_write(dut, 0x03, 0x0F)   # 4 ones per row
    # First op: input 0x01 -> only row 0 -> 4
    await spi_write(dut, 0x04, 0x01)
    await spi_write(dut, 0x00, 0x02)
    await wait_cim_done(dut)
    lo = await spi_read(dut, 0x05)
    hi = await spi_read(dut, 0x06)
    assert ((hi << 8) | lo) == 4, f"first op got {(hi<<8)|lo}"
    # Clear sticky
    await spi_write(dut, 0x0A, 0x40)
    await ClockCycles(dut.clk, 5)
    # Second op: input 0xFF -> all 8 rows -> 32
    await spi_write(dut, 0x04, 0xFF)
    await spi_write(dut, 0x00, 0x02)
    await wait_cim_done(dut)
    lo = await spi_read(dut, 0x05)
    hi = await spi_read(dut, 0x06)
    assert ((hi << 8) | lo) == 32, f"second op got {(hi<<8)|lo}"
