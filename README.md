# tt_um_santhosh_cim_bist_gf

![CI](https://github.com/SanthoshSivasubramani/tt_um_santhosh_cim_bist_gf/actions/workflows/gds.yaml/badge.svg)

**Tile 6 of TTGF26a Scenario B** — neuromorphic IP suite on GlobalFoundries 180 nm (gf180mcuD).

Compute-in-Memory (CIM) peripheral controller with on-tile Built-In Self-Test
and a persistent, host-readable fault map. 1x1 GF180 tile, 25 MHz signoff,
SPI-programmable.

## What it does

The block maintains an 8x8 1-bit "crossbar" cell array (the behavioural
stand-in for a memristive or SRAM CIM array). A host can:

1. **Run BIST** — march (write-0/read, write-1/read), checkerboard, or
   diagonal pattern. Each cell is written, read back, and any mismatch is
   XOR-latched into a 64-bit fault map. A saturating 8-bit counter records
   the total fault count, and a sticky `fault_ever` flag latches across runs.
2. **Run CIM compute** — host writes an 8-bit input vector to 0x04; the FSM
   walks rows 0..7 and, for every row where the input bit is 1, adds the
   row's popcount into a 16-bit accumulator. This is the digital stand-in
   for a 1-bit-weight column sum.
3. **Inspect** — cell values, fault map, accumulator, and sticky status are
   all readable via SPI. Status bits are W1C.

`ui_in[1]=1` during BIST forces a deterministic mismatch on `cell[0][0]` so
the fault-map path is continuously exercisable on silicon without needing a
real defect.

## Register map

| Addr | Name | Description |
|:----:|:-----|:------------|
| 0x00 | CTRL | `{irq_en, -, abort, clear_fault_map, mode[1:0], start_bist, start_cim}` |
| 0x01 | PATTERN | `{6'b0, pat[1:0]}` — 00=march, 01=checkerboard, 10=diagonal |
| 0x02 | ROW_SEL | which cell row (0..7) the next CELL_ROW access targets |
| 0x03 | CELL_ROW | read/write `cell[ROW_SEL]` (8 bits, cols 0..7) |
| 0x04 | INPUT_VEC | 8-bit input vector for CIM: bit i selects row i |
| 0x05 | ACCUM_LO | low byte of CIM accumulator (read-only) |
| 0x06 | ACCUM_HI | high byte of CIM accumulator (read-only) |
| 0x07 | FAULT_SEL | which fault-map row (0..7) the next FAULT_ROW read returns |
| 0x08 | FAULT_ROW | fault_map[FAULT_SEL] (read-only; XOR of expected vs read) |
| 0x09 | FAULT_COUNT | saturating 8-bit count of faulty cells in last BIST |
| 0x0A | STATUS | `{bist_done, cim_done, fault_ever, busy, 4'b0}` (W1C on [7:5]) |

SPI frame: 16 bits `{R/Wn, 7-bit addr, 8-bit data}`, mode 0, MSB first.

## Pinout

| Pin | Dir | Function |
|:---:|:---:|:--------:|
| ui[0]  | in  | `start_ext` (rising edge → start BIST) |
| ui[1]  | in  | `inject_fault` (force cell[0][0] mismatch during BIST) |
| uo[0]  | out | `busy` |
| uo[1]  | out | `bist_done` (sticky) |
| uo[2]  | out | `cim_done` (sticky) |
| uo[3]  | out | `fault_ever` (sticky) |
| uo[4]  | out | `accum_zero && cim_done` |
| uo[7:5]| out | `accum[10:8]` (debug) |
| uio[0] | in  | `spi_cs_n` |
| uio[1] | in  | `spi_mosi` |
| uio[2] | out | `spi_miso` |
| uio[3] | in  | `spi_sck` |
| uio[4] | out | `bist_running` |
| uio[5] | out | `cim_running` |
| uio[6] | out | `irq` (`irq_en & (bist_done | cim_done)`) |

## Verification

Local: 22/22 cocotb tests pass against the RTL (`cd test && python run_tests.py`).
CI (TinyTapeout/tt-gds-action@ttgf26a) produces a clean gds/precheck/gl_test
run on every push.

## Novelty

First TTGF tile to expose a persistent, cell-level, host-readable defect
signature via a BIST-driven sticky fault map. Pairs naturally with
`tt_um_santhosh_rsd_char_gf` (Tile 8) for end-to-end memristor
characterisation, and with `tt_um_santhosh_xbar_ctrl_gf` (Tile 3) for a full
memristive-crossbar diagnostic flow.

## License

Apache-2.0
