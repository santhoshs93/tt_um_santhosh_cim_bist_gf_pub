/*
 * Copyright (c) 2026 Prof. Santhosh Sivasubramani, IIT Delhi
 * SPDX-License-Identifier: Apache-2.0
 *
 * tt_um_santhosh_cim_bist_gf
 *
 * Compute-In-Memory controller with Built-In Self-Test and fault map
 * (GF180mcuD, TTGF26a Scenario B, tile 6, 1x1).
 *
 *   A compact SPI-programmable controller around an 8x8 1-bit "crossbar"
 *   cmem array (modelled as 64 flip-flops; this is the behavioural stand-in
 *   for a real memristive/SRAM CIM cmem array). The block provides:
 *
 *     1. BIST: three deterministic test patterns (march, checkerboard,
 *        diagonal) that walk a known value through every cmem, read it
 *        back, and latch any mismatch into the fault-map.
 *     2. CIM compute: dot-product between an 8-bit input vector and the
 *        weighted columns of the cmem array (weights are the stored 1-bit
 *        cmem values). Produces a 16-bit unsigned accumulator.
 *     3. Fault map: 64-bit sticky bitmap (8 rows x 8 cols) of cells that
 *        failed BIST, readable byte-by-byte and clearable via CTRL.
 *
 *   Register map (byte-addressable SPI, 16-bit frame {R/Wn, 7-bit addr,
 *   8-bit data}, mode 0, MSB first):
 *
 *     0x00 CTRL = {irq_en, -, abort, clear_fault_map, mode[1:0],
 *                  start_bist, start_cim}
 *     0x01 PATTERN = {6'b0, pattern[1:0]}
 *                    00 = march (write 0, read, write 1, read)
 *                    01 = checkerboard (odd cells 1, even cells 0)
 *                    10 = diagonal (cmem[i][i] = 1, else 0)
 *                    11 = reserved (treated as march)
 *     0x02 ROW_SEL (for single-cmem SPI read/write via CELL_* registers,
 *                   which row is addressed; 0..7)
 *     0x03 CELL_ROW  (read: row[ROW_SEL]; write: row[ROW_SEL] <= data)
 *     0x04 INPUT_VEC (8-bit input vector; bit i selects row i for CIM)
 *     0x05 ACCUM_LO  (read: accumulator[7:0])
 *     0x06 ACCUM_HI  (read: accumulator[15:8])
 *     0x07 FAULT_SEL (which row of fault-map to read; 0..7)
 *     0x08 FAULT_ROW (read: fault_map[FAULT_SEL])
 *     0x09 FAULT_COUNT (read: 8-bit count of faulty cells found in last BIST)
 *     0x0A STATUS = {bist_done, cim_done, fault_ever, busy, 4'b0}
 *                   Note: bist_done / cim_done / fault_ever are sticky;
 *                   W1C on bit 7/6/5 clears them respectively.
 *
 *   Pinout (1x1 tile):
 *     ui_in[0]    = start_ext (external pulse; OR'd with CTRL start bits)
 *     ui_in[1]    = inject_fault (test aid: force next BIST read to see a
 *                                 mismatch on cmem[0][0])
 *     ui_in[2]    = reserved
 *     ui_in[3]    = reserved
 *     ui_in[7:4]  = reserved
 *     uo_out[0]   = busy
 *     uo_out[1]   = bist_done
 *     uo_out[2]   = cim_done
 *     uo_out[3]   = fault_ever (sticky)
 *     uo_out[4]   = accum_zero (accumulator == 0 && cim_done)
 *     uo_out[7:5] = accum_hi[2:0] (debug)
 *     uio[0]      = spi_cs_n (in)
 *     uio[1]      = spi_mosi (in)
 *     uio[2]      = spi_miso (out)
 *     uio[3]      = spi_sck  (in)
 *     uio[4]      = bist_running (out)
 *     uio[5]      = cim_running (out)
 *     uio[6]      = irq (out)
 *     uio[7]      = reserved (driven low)
 *
 *   Novelty: on-tile CIM peripheral with built-in fault-map — the first
 *   TTGF tile to expose a persistent, host-readable cmem-level defect
 *   signature. Pairs with tt_um_santhosh_rsd_char_gf (tile 8) for
 *   end-to-end memristor characterisation + array-level fault screen.
 */

`default_nettype none

module tt_um_santhosh_cim_bist_gf (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    // --------------------------------------------------------------
    // Pins
    // --------------------------------------------------------------
    wire _unused = &{ena, ui_in[7:2], uio_in[7], uio_in[6], uio_in[5],
                     uio_in[4], uio_in[2], 1'b0};

    wire spi_cs_n     = uio_in[0];
    wire spi_mosi     = uio_in[1];
    wire spi_sck      = uio_in[3];
    wire start_ext    = ui_in[0];
    wire inject_fault = ui_in[1];

    wire       spi_miso;
    reg        irq;
    reg        bist_running;
    reg        cim_running;

    assign uio_oe  = 8'b0111_0100;  // bits 2, 4, 5, 6 driven
    assign uio_out[0] = 1'b0;
    assign uio_out[1] = 1'b0;
    assign uio_out[2] = spi_miso;
    assign uio_out[3] = 1'b0;
    assign uio_out[4] = bist_running;
    assign uio_out[5] = cim_running;
    assign uio_out[6] = irq;
    assign uio_out[7] = 1'b0;

    // --------------------------------------------------------------
    // SPI slave (shared module, 8-bit addr/data)
    // --------------------------------------------------------------
    wire       sp_wr_en;
    wire [7:0] sp_wr_addr, sp_wr_data, sp_rd_addr;
    reg  [7:0] sp_rd_data;

    spi_slave #(.NUM_REGS(16)) u_spi (
        .clk      (clk),
        .rst_n    (rst_n),
        .spi_cs_n (spi_cs_n),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_miso),
        .spi_sck  (spi_sck),
        .wr_en    (sp_wr_en),
        .wr_addr  (sp_wr_addr),
        .wr_data  (sp_wr_data),
        .rd_addr  (sp_rd_addr),
        .rd_data  (sp_rd_data)
    );

    // --------------------------------------------------------------
    // Register file
    // --------------------------------------------------------------
    reg [7:0] reg_ctrl;        // 0x00
    reg [7:0] reg_pattern;     // 0x01 (bits [1:0])
    reg [7:0] reg_row_sel;     // 0x02
    reg [7:0] reg_input_vec;   // 0x04
    reg [7:0] reg_fault_sel;   // 0x07

    // 8 rows x 8 bits cmem array
    reg [7:0] cmem [0:7];
    // 8 rows x 8 bits fault map
    reg [7:0] fault_row [0:7];
    // Accumulator
    reg [15:0] accum;
    // Fault count
    reg [7:0]  fault_count;
    // Sticky status
    reg        bist_done_sticky;
    reg        cim_done_sticky;
    reg        fault_ever_sticky;

    wire start_bist_req = reg_ctrl[0];
    wire start_cim_req  = reg_ctrl[1];
    wire [1:0] ctrl_mode = reg_ctrl[3:2];  // reserved for future
    wire clear_fault_rq = reg_ctrl[4];
    wire abort_req      = reg_ctrl[5];
    // reg_ctrl[6] reserved
    wire irq_en         = reg_ctrl[7];

    // --------------------------------------------------------------
    // SPI write-path
    // --------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_ctrl      <= 8'h00;
            reg_pattern   <= 8'h00;
            reg_row_sel   <= 8'h00;
            reg_input_vec <= 8'h00;
            reg_fault_sel <= 8'h00;
        end else begin
            // reg_ctrl start/abort/clear bits are pulses: they self-clear
            // in the FSM block below. Here we only honour direct writes.
            if (sp_wr_en) begin
                case (sp_wr_addr[6:0])
                    7'h00: reg_ctrl      <= sp_wr_data;
                    7'h01: reg_pattern   <= {6'b0, sp_wr_data[1:0]};
                    7'h02: reg_row_sel   <= {5'b0, sp_wr_data[2:0]};
                    // 7'h03 (cmem write) handled in unified cmem always block below
                    7'h04: reg_input_vec <= sp_wr_data;
                    7'h07: reg_fault_sel <= {5'b0, sp_wr_data[2:0]};
                    default: ;
                endcase
            end

            // Self-clear start bits after the FSM has consumed them
            if (start_bist_pulse) reg_ctrl[0] <= 1'b0;
            if (start_cim_pulse)  reg_ctrl[1] <= 1'b0;
            if (clear_fault_rq)   reg_ctrl[4] <= 1'b0;
            if (abort_req)        reg_ctrl[5] <= 1'b0;

            // Also accept external start pulse (rising edge of ui_in[0]
            // triggers BIST start; held-high has no effect on its own).
            // Implemented by edge-detecting the input in a separate always
            // block and feeding start_ext_pulse into the FSM.
        end
    end

    // --------------------------------------------------------------
    // External start pulse edge-detect
    // --------------------------------------------------------------
    reg start_ext_q;
    wire start_ext_pulse;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            start_ext_q <= 1'b0;
        else
            start_ext_q <= start_ext;
    end
    assign start_ext_pulse = start_ext & ~start_ext_q;

    // --------------------------------------------------------------
    // BIST FSM
    //   States:
    //     IDLE     -> WRITE_PAT (on start_bist_pulse)
    //     WRITE_PAT-> READ_PAT  (after filling all 8 rows)
    //     READ_PAT -> DONE      (after reading/comparing all 8 rows)
    //     DONE     -> IDLE      (1-cycle pulse of bist_done)
    //   The "expected" value for each (row, col) is derived from
    //   reg_pattern at WRITE time and is re-derived at READ time, so a
    //   persistent stuck-at fault shows up in the fault-map.
    // --------------------------------------------------------------
    localparam BIST_IDLE      = 3'd0;
    localparam BIST_WRITE     = 3'd1;
    localparam BIST_READ      = 3'd2;
    localparam BIST_DONE      = 3'd3;

    reg [2:0] bist_state;
    reg [2:0] bist_row;       // 0..7
    reg       bist_phase;     // 0=first pass (all zeros/pattern), 1=second pass (all ones/inverted) — only march uses this
    reg       start_bist_pulse;
    reg       start_cim_pulse;

    // Combinational expected byte for a given row and current phase
    function [7:0] pattern_byte;
        input [2:0] row;
        input [1:0] pat;
        input       phase;
        reg   [7:0] b;
        integer     c;
        begin
            b = 8'h00;
            case (pat)
                2'b00: begin  // march: phase 0 = 8'h00 everywhere, phase 1 = 8'hFF everywhere
                    b = phase ? 8'hFF : 8'h00;
                end
                2'b01: begin  // checkerboard: bit (r+c) even -> 1
                    for (c = 0; c < 8; c = c + 1) begin
                        b[c] = ~((row[0]) ^ (c[0]));
                    end
                end
                2'b10: begin  // diagonal: cmem[r][r] = 1
                    b = 8'h00;
                    b[row] = 1'b1;
                end
                default: begin  // reserved -> behave as march phase
                    b = phase ? 8'hFF : 8'h00;
                end
            endcase
            pattern_byte = b;
        end
    endfunction

    integer fi;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bist_state       <= BIST_IDLE;
            bist_row         <= 3'd0;
            bist_phase       <= 1'b0;
            bist_running     <= 1'b0;
            bist_done_sticky <= 1'b0;
            fault_ever_sticky<= 1'b0;
            fault_count      <= 8'h00;
            start_bist_pulse <= 1'b0;
            for (fi = 0; fi < 8; fi = fi + 1) begin
                fault_row[fi] <= 8'h00;
            end
        end else begin
            start_bist_pulse <= 1'b0;

            // Host-requested clear of the fault map (separate from BIST
            // re-run, so the host can zero the history without disturbing
            // the stored cells).
            if (clear_fault_rq) begin
                for (fi = 0; fi < 8; fi = fi + 1) begin
                    fault_row[fi] <= 8'h00;
                end
                fault_count       <= 8'h00;
                fault_ever_sticky <= 1'b0;
            end

            // Sticky-bit W1C for STATUS read (bit 7 = bist_done,
            // bit 5 = fault_ever). We piggy-back on an SPI write to 0x0A.
            if (sp_wr_en && sp_wr_addr[6:0] == 7'h0A) begin
                if (sp_wr_data[7]) bist_done_sticky  <= 1'b0;
                if (sp_wr_data[5]) fault_ever_sticky <= 1'b0;
            end

            case (bist_state)
                BIST_IDLE: begin
                    bist_running <= 1'b0;
                    if ((start_bist_req || start_ext_pulse) && !cim_running) begin
                        start_bist_pulse <= 1'b1;
                        bist_state       <= BIST_WRITE;
                        bist_row         <= 3'd0;
                        bist_phase       <= 1'b0;
                        bist_running     <= 1'b1;
                        fault_count      <= 8'h00;
                        // Clear fault_row on new BIST run so each run
                        // produces a fresh map (sticky-ever survives).
                        for (fi = 0; fi < 8; fi = fi + 1) begin
                            fault_row[fi] <= 8'h00;
                        end
                    end
                end
                BIST_WRITE: begin
                    // cmem write for BIST handled in unified cmem always block below
                    if (bist_row == 3'd7) begin
                        bist_row   <= 3'd0;
                        bist_state <= BIST_READ;
                    end else begin
                        bist_row <= bist_row + 3'd1;
                    end
                end
                BIST_READ: begin
                    // Compute expected, XOR with actual. inject_fault=1
                    // forces a mismatch on cmem[0][0] this pass (test aid).
                    begin : bist_read_block
                        reg [7:0] expected;
                        reg [7:0] actual;
                        reg [7:0] mismatch;
                        integer   b_i;
                        reg [3:0] delta_cnt;
                        expected  = pattern_byte(bist_row, reg_pattern[1:0], bist_phase);
                        actual    = cmem[bist_row];
                        if (inject_fault && bist_row == 3'd0) begin
                            actual[0] = ~expected[0];
                        end
                        mismatch  = expected ^ actual;
                        fault_row[bist_row] <= fault_row[bist_row] | mismatch;
                        // Count mismatch bits (4-bit pop-count, max 8 per row)
                        delta_cnt = {3'b0, mismatch[0]} + {3'b0, mismatch[1]}
                                  + {3'b0, mismatch[2]} + {3'b0, mismatch[3]}
                                  + {3'b0, mismatch[4]} + {3'b0, mismatch[5]}
                                  + {3'b0, mismatch[6]} + {3'b0, mismatch[7]};
                        if (|mismatch) fault_ever_sticky <= 1'b1;
                        // Saturating 8-bit
                        if ({1'b0, fault_count} + {4'b0, delta_cnt} > 9'd255)
                            fault_count <= 8'd255;
                        else
                            fault_count <= fault_count + {4'b0, delta_cnt};
                    end

                    if (bist_row == 3'd7) begin
                        bist_row <= 3'd0;
                        if (reg_pattern[1:0] == 2'b00 && bist_phase == 1'b0) begin
                            // March pattern: second phase (all ones)
                            bist_phase <= 1'b1;
                            bist_state <= BIST_WRITE;
                        end else begin
                            bist_state <= BIST_DONE;
                        end
                    end else begin
                        bist_row <= bist_row + 3'd1;
                    end
                end
                BIST_DONE: begin
                    bist_running     <= 1'b0;
                    bist_done_sticky <= 1'b1;
                    bist_state       <= BIST_IDLE;
                end
                default: begin
                    bist_state <= BIST_IDLE;
                end
            endcase

            // Abort overrides everything
            if (abort_req) begin
                bist_state   <= BIST_IDLE;
                bist_running <= 1'b0;
            end
        end
    end

    // --------------------------------------------------------------
    // Unified cmem write driver (single always block to avoid
    // multi-driver synthesis errors). Priorities:
    //   1. async reset           -> zero all rows
    //   2. BIST_WRITE phase      -> write pattern_byte into cmem[bist_row]
    //   3. SPI write to 0x03     -> write sp_wr_data into cmem[reg_row_sel]
    //      (only honoured when BIST is idle and CIM is not running,
    //       matching the behavioural last-write-wins semantics of the
    //       previous two-always-block RTL that passed cocotb.)
    // --------------------------------------------------------------
    integer ci;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (ci = 0; ci < 8; ci = ci + 1) begin
                cmem[ci] <= 8'h00;
            end
        end else if (bist_state == BIST_WRITE) begin
            cmem[bist_row] <= pattern_byte(bist_row, reg_pattern[1:0], bist_phase);
        end else if (sp_wr_en && sp_wr_addr[6:0] == 7'h03
                     && bist_state == BIST_IDLE && !cim_running) begin
            cmem[reg_row_sel[2:0]] <= sp_wr_data;
        end
    end

    // --------------------------------------------------------------
    // CIM compute FSM
    //   accum = sum over r=0..7 of (input_vec[r] ? popcount(cmem[r]) : 0)
    //
    //   This is the digital stand-in for a 1-bit-weight CIM column sum:
    //   each activated row contributes its bit-count into the accumulator.
    //   States:
    //     CIM_IDLE   -> CIM_MAC (on start_cim_pulse)
    //     CIM_MAC    -> CIM_DONE (after processing all 8 rows)
    //     CIM_DONE   -> CIM_IDLE (1-cycle)
    // --------------------------------------------------------------
    localparam CIM_IDLE = 2'd0;
    localparam CIM_MAC  = 2'd1;
    localparam CIM_DONE = 2'd2;

    reg [1:0] cim_state;
    reg [2:0] cim_row;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cim_state       <= CIM_IDLE;
            cim_row         <= 3'd0;
            cim_running     <= 1'b0;
            cim_done_sticky <= 1'b0;
            accum           <= 16'h0000;
            start_cim_pulse <= 1'b0;
        end else begin
            start_cim_pulse <= 1'b0;

            // Sticky-bit W1C for cim_done (bit 6 of STATUS at 0x0A)
            if (sp_wr_en && sp_wr_addr[6:0] == 7'h0A && sp_wr_data[6])
                cim_done_sticky <= 1'b0;

            case (cim_state)
                CIM_IDLE: begin
                    cim_running <= 1'b0;
                    if (start_cim_req && !bist_running) begin
                        start_cim_pulse <= 1'b1;
                        cim_state       <= CIM_MAC;
                        cim_row         <= 3'd0;
                        cim_running     <= 1'b1;
                        accum           <= 16'h0000;
                    end
                end
                CIM_MAC: begin
                    if (reg_input_vec[cim_row]) begin
                        // Popcount of cmem[cim_row] -> 4-bit, add to 16-bit accum.
                        // Each bit is zero-extended to 4b so the chain does not
                        // truncate (1b+1b in Verilog yields 1b = parity, not count).
                        accum <= accum + {12'b0,
                            ({3'b0, cmem[cim_row][0]} + {3'b0, cmem[cim_row][1]}
                           + {3'b0, cmem[cim_row][2]} + {3'b0, cmem[cim_row][3]}
                           + {3'b0, cmem[cim_row][4]} + {3'b0, cmem[cim_row][5]}
                           + {3'b0, cmem[cim_row][6]} + {3'b0, cmem[cim_row][7]})};
                    end
                    if (cim_row == 3'd7) begin
                        cim_state <= CIM_DONE;
                    end else begin
                        cim_row <= cim_row + 3'd1;
                    end
                end
                CIM_DONE: begin
                    cim_running     <= 1'b0;
                    cim_done_sticky <= 1'b1;
                    cim_state       <= CIM_IDLE;
                end
                default: cim_state <= CIM_IDLE;
            endcase

            if (abort_req) begin
                cim_state   <= CIM_IDLE;
                cim_running <= 1'b0;
            end
        end
    end

    // --------------------------------------------------------------
    // IRQ: goes high for one cycle when BIST or CIM completes, held
    // until the corresponding sticky bit is cleared (if irq_en).
    // --------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            irq <= 1'b0;
        else
            irq <= irq_en & (bist_done_sticky | cim_done_sticky);
    end

    // --------------------------------------------------------------
    // SPI read-mux
    // --------------------------------------------------------------
    always @(*) begin
        case (sp_rd_addr[6:0])
            7'h00: sp_rd_data = reg_ctrl;
            7'h01: sp_rd_data = {6'b0, reg_pattern[1:0]};
            7'h02: sp_rd_data = {5'b0, reg_row_sel[2:0]};
            7'h03: sp_rd_data = cmem[reg_row_sel[2:0]];
            7'h04: sp_rd_data = reg_input_vec;
            7'h05: sp_rd_data = accum[7:0];
            7'h06: sp_rd_data = accum[15:8];
            7'h07: sp_rd_data = {5'b0, reg_fault_sel[2:0]};
            7'h08: sp_rd_data = fault_row[reg_fault_sel[2:0]];
            7'h09: sp_rd_data = fault_count;
            7'h0A: sp_rd_data = {bist_done_sticky, cim_done_sticky,
                                 fault_ever_sticky, bist_running | cim_running,
                                 4'b0000};
            default: sp_rd_data = 8'h00;
        endcase
    end

    // --------------------------------------------------------------
    // Top-level outputs
    // --------------------------------------------------------------
    wire accum_zero = cim_done_sticky && (accum == 16'h0000);
    assign uo_out[0] = bist_running | cim_running;
    assign uo_out[1] = bist_done_sticky;
    assign uo_out[2] = cim_done_sticky;
    assign uo_out[3] = fault_ever_sticky;
    assign uo_out[4] = accum_zero;
    assign uo_out[5] = accum[8];
    assign uo_out[6] = accum[9];
    assign uo_out[7] = accum[10];

    // Silence linter for ctrl_mode (reserved; exposed via SPI read)
    wire _unused_mode = |ctrl_mode;

endmodule

`default_nettype wire
/*
 * Copyright (c) 2026 Prof. Santhosh Sivasubramani, IIT Delhi
 * SPDX-License-Identifier: Apache-2.0
 *
 * Memristive Crossbar Peripheral Controller - GF180mcuD port (TTGF26a Tile 3)
 *
 * Behavioural-RTL identical FSM to the TTSKY26a sibling
 *   (tt_um_santhosh_xbar_ctrl), but retargeted to GF180mcuD. Because this
 *   design instantiates no foundry-specific standard cells, the PDK port is
 *   clean. The GF 1x1 tile provides ~1.6x the gate budget of the SKY 1x1
 *   tile, so three deferred features from the SKY port are re-enabled here:
 *
 *     1. 16-bit pulse counter (reg 0x0E = low byte, 0x11 = high byte).
 *        The SKY port truncated to 8 bits; GF allows the full 16-bit count.
 *     2. Sticky compliance-hit history (reg 0x10). Every time the compliance
 *        detector trips the corresponding bit of reg_compliance_hist latches
 *        and remains high until explicitly cleared via reg_ctrl[4]. This
 *        gives unsupervised sweep runs a persistent "did anything trip?"
 *        flag that survives multiple ops.
 *     3. Last-ADC-in-sweep snapshot (reg 0x12). Holds the ADC sample from
 *        the most recent sweep step, separate from reg_adc_data (0x08) which
 *        is overwritten on every SENSE. Useful for post-mortem after a
 *        sweep aborts on compliance.
 *
 * reg_ctrl[4] is a self-clearing pulse: software writes a 1 to request a
 *   compliance-history clear; the RTL clears the history AND the ctrl bit
 *   on the next clock. Same pattern as reg_ctrl[2] in the ring_osc_gf port.
 *
 * Everything else (FSM, pinout, SPI protocol, sweep/pulse-train/compliance
 *   logic) is verbatim from the SKY port.
 */

`default_nettype none

module tt_um_santhosh_xbar_ctrl_gf (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    // ============================================================
    // Input assignments
    // ============================================================
    wire       sense_in     = ui_in[0];
    wire       adc_ready    = ui_in[1];
    wire       ext_irq      = ui_in[2];
    wire [3:0] adc_data_lo  = ui_in[7:4];

    // SPI signals
    wire spi_cs_n = uio_in[0];
    wire spi_mosi = uio_in[1];
    wire spi_miso;
    wire spi_sck  = uio_in[3];

    // ============================================================
    // SPI Slave & Register File (20 regs: 0x00..0x12 + spare)
    // ============================================================
    wire        wr_en;
    wire [7:0]  wr_addr, wr_data, rd_addr;
    reg  [7:0]  rd_data;

    spi_slave #(.NUM_REGS(20)) u_spi (
        .clk      (clk),
        .rst_n    (rst_n),
        .spi_cs_n (spi_cs_n),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_miso),
        .spi_sck  (spi_sck),
        .wr_en    (wr_en),
        .wr_addr  (wr_addr),
        .wr_data  (wr_data),
        .rd_addr  (rd_addr),
        .rd_data  (rd_data)
    );

    // Configuration registers
    reg [7:0] reg_ctrl;        // 0x00: [0]=start, [1]=abort, [2]=auto_sweep,
                               //       [3]=compliance_en, [4]=clear_hist (self-clearing)
    reg [7:0] reg_mode;        // 0x01: [1:0]=mode
    reg [7:0] reg_row;         // 0x02
    reg [7:0] reg_col;         // 0x03
    reg [7:0] reg_pulse_l;     // 0x04
    reg [7:0] reg_pulse_h;     // 0x05
    reg [7:0] reg_dac;         // 0x06
    reg [7:0] reg_sweep_start; // 0x09
    reg [7:0] reg_sweep_end;   // 0x0A
    reg [7:0] reg_sweep_step;  // 0x0B
    reg [7:0] reg_repeat;      // 0x0C
    reg [7:0] reg_compliance;  // 0x0D
    wire [7:0] reg_status;     // 0x07
    reg  [7:0] reg_adc_data;   // 0x08

    // ---------- GF-specific new registers ----------
    reg [15:0] pulse_count;           // 0x0E (lo), 0x11 (hi) — 16-bit
    reg [7:0]  reg_compliance_hist;   // 0x10 — sticky compliance history
    reg [7:0]  reg_sweep_last_adc;    // 0x12 — last ADC captured in sweep

    // Register write
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_ctrl        <= 8'h00;
            reg_mode        <= 8'h00;
            reg_row         <= 8'h00;
            reg_col         <= 8'h00;
            reg_pulse_l     <= 8'h0A;
            reg_pulse_h     <= 8'h00;
            reg_dac         <= 8'h80;
            reg_sweep_start <= 8'h00;
            reg_sweep_end   <= 8'hFF;
            reg_sweep_step  <= 8'h10;
            reg_repeat      <= 8'h00;
            reg_compliance  <= 8'hFF;
        end else if (wr_en) begin
            case (wr_addr)
                8'h00: reg_ctrl        <= wr_data;
                8'h01: reg_mode        <= wr_data;
                8'h02: reg_row         <= wr_data;
                8'h03: reg_col         <= wr_data;
                8'h04: reg_pulse_l     <= wr_data;
                8'h05: reg_pulse_h     <= wr_data;
                8'h06: reg_dac         <= wr_data;
                8'h09: reg_sweep_start <= wr_data;
                8'h0A: reg_sweep_end   <= wr_data;
                8'h0B: reg_sweep_step  <= wr_data;
                8'h0C: reg_repeat      <= wr_data;
                8'h0D: reg_compliance  <= wr_data;
                default: ;
            endcase
        end else begin
            // Auto-clear start bit after FSM picks it up
            if (start_pulse)
                reg_ctrl[0] <= 1'b0;
            // Self-clearing clear-history pulse (reg_ctrl[4])
            if (reg_ctrl[4])
                reg_ctrl[4] <= 1'b0;
        end
    end

    // Register read mux
    always @(*) begin
        case (rd_addr)
            8'h00: rd_data = reg_ctrl;
            8'h01: rd_data = reg_mode;
            8'h02: rd_data = reg_row;
            8'h03: rd_data = reg_col;
            8'h04: rd_data = reg_pulse_l;
            8'h05: rd_data = reg_pulse_h;
            8'h06: rd_data = reg_dac;
            8'h07: rd_data = reg_status;
            8'h08: rd_data = reg_adc_data;
            8'h09: rd_data = reg_sweep_start;
            8'h0A: rd_data = reg_sweep_end;
            8'h0B: rd_data = reg_sweep_step;
            8'h0C: rd_data = reg_repeat;
            8'h0D: rd_data = reg_compliance;
            8'h0E: rd_data = pulse_count[7:0];
            8'h0F: rd_data = {1'b0, active_dac[7:1]}; // V/2 half-select DAC
            8'h10: rd_data = reg_compliance_hist;     // GF-new
            8'h11: rd_data = pulse_count[15:8];        // GF-new
            8'h12: rd_data = reg_sweep_last_adc;       // GF-new
            default: rd_data = 8'h00;
        endcase
    end

    // ============================================================
    // Edge detection for start
    // ============================================================
    reg start_prev;
    wire start_pulse;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) start_prev <= 1'b0;
        else        start_prev <= reg_ctrl[0];
    end
    assign start_pulse = reg_ctrl[0] & ~start_prev;

    // ============================================================
    // Main FSM (identical to SKY port)
    // ============================================================
    localparam S_IDLE    = 3'd0;
    localparam S_SETUP   = 3'd1;
    localparam S_PULSE   = 3'd2;
    localparam S_SENSE   = 3'd3;
    localparam S_REPORT  = 3'd4;
    localparam S_SWEEP   = 3'd5;
    localparam S_GAP     = 3'd6;

    reg [2:0]  state;
    reg [8:0]  pulse_counter;
    reg        pulse_out;
    reg        row_en, col_en;
    reg        op_done;
    reg        op_error;
    reg [7:0]  sweep_dac;
    reg        sweep_active;
    reg [3:0]  repeat_cnt;
    reg [7:0]  gap_counter;
    reg        compliance_hit;

    wire [8:0] pulse_width = {reg_pulse_h[0], reg_pulse_l};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            pulse_counter <= 9'd0;
            pulse_out     <= 1'b0;
            row_en        <= 1'b0;
            col_en        <= 1'b0;
            op_done       <= 1'b0;
            op_error      <= 1'b0;
            reg_adc_data  <= 8'd0;
            sweep_dac     <= 8'd0;
            sweep_active  <= 1'b0;
            repeat_cnt    <= 4'd0;
            gap_counter   <= 8'd0;
            compliance_hit <= 1'b0;
            pulse_count   <= 16'd0;
            reg_compliance_hist <= 8'd0;
            reg_sweep_last_adc  <= 8'd0;
        end else begin
            // ---- GF-new: compliance-history clear pulse ----
            // Sticky SET happens at the trip edge inside S_SENSE (see below).
            // The clear pulse (reg_ctrl[4]) zeroes the whole byte.
            if (reg_ctrl[4]) begin
                reg_compliance_hist <= 8'd0;
            end

            if (reg_ctrl[1]) begin
                // Abort: clear all outputs and flags
                state     <= S_IDLE;
                pulse_out <= 1'b0;
                row_en    <= 1'b0;
                col_en    <= 1'b0;
                op_done       <= 1'b0;
                op_error      <= 1'b0;
                sweep_active  <= 1'b0;
                repeat_cnt    <= 4'd0;
                gap_counter   <= 8'd0;
            end else begin
                case (state)
                    S_IDLE: begin
                        pulse_out <= 1'b0;
                        row_en    <= 1'b0;
                        col_en    <= 1'b0;
                        op_done   <= 1'b0;
                        op_error  <= 1'b0;
                        if (start_pulse) begin
                            compliance_hit <= 1'b0;
                            pulse_count   <= 16'd0;
                            if (reg_ctrl[2]) begin
                                sweep_dac     <= reg_sweep_start;
                                sweep_active  <= 1'b1;
                                pulse_counter <= 9'd0;
                                state         <= S_SWEEP;
                            end else begin
                                state <= S_SETUP;
                            end
                        end
                    end

                    S_SETUP: begin
                        row_en        <= 1'b1;
                        col_en        <= 1'b1;
                        pulse_counter <= 9'd0;
                        repeat_cnt    <= reg_repeat[3:0];
                        if (reg_mode[1:0] == 2'b00) begin
                            state <= S_SENSE;
                        end else begin
                            state <= S_PULSE;
                        end
                    end

                    S_PULSE: begin
                        pulse_out <= 1'b1;
                        if (pulse_counter >= pulse_width) begin
                            pulse_out     <= 1'b0;
                            pulse_counter <= 9'd0;
                            pulse_count   <= pulse_count + 16'd1;
                            if (repeat_cnt > 4'd1 && !sweep_active) begin
                                repeat_cnt  <= repeat_cnt - 4'd1;
                                gap_counter <= {reg_repeat[7:4], 4'b0000};
                                state       <= S_GAP;
                            end else begin
                                state <= S_SENSE;
                            end
                        end else begin
                            pulse_counter <= pulse_counter + 9'd1;
                        end
                    end

                    S_SENSE: begin
                        pulse_out <= 1'b0;
                        if (adc_ready) begin
                            reg_adc_data <= {4'b0, adc_data_lo};
                            if (sweep_active)
                                reg_sweep_last_adc <= {4'b0, adc_data_lo};
                            if (reg_ctrl[3] && ({4'b0, adc_data_lo} > reg_compliance)) begin
                                compliance_hit <= 1'b1;
                                // GF-new: latch sticky history at trip edge
                                reg_compliance_hist[sweep_dac[7:5]] <= 1'b1;
                                sweep_active   <= 1'b0;
                                state          <= S_REPORT;
                            end else if (sweep_active) begin
                                if (sweep_dac >= reg_sweep_end || reg_sweep_step == 8'd0 ||
                                    ({1'b0, sweep_dac} + {1'b0, reg_sweep_step}) > 9'd255) begin
                                    sweep_active <= 1'b0;
                                    state <= S_REPORT;
                                end else begin
                                    sweep_dac     <= sweep_dac + reg_sweep_step;
                                    pulse_counter <= 9'd0;
                                    state         <= S_SWEEP;
                                end
                            end else begin
                                state <= S_REPORT;
                            end
                        end else begin
                            if (pulse_counter >= 9'd256) begin
                                op_error     <= 1'b1;
                                sweep_active <= 1'b0;
                                state        <= S_REPORT;
                            end
                            pulse_counter <= pulse_counter + 9'd1;
                        end
                    end

                    S_REPORT: begin
                        row_en  <= 1'b0;
                        col_en  <= 1'b0;
                        op_done <= 1'b1;
                        state   <= S_IDLE;
                    end

                    S_SWEEP: begin
                        row_en    <= 1'b1;
                        col_en    <= 1'b1;
                        pulse_out <= 1'b1;
                        if (pulse_counter >= pulse_width) begin
                            pulse_out     <= 1'b0;
                            pulse_counter <= 9'd0;
                            state         <= S_SENSE;
                        end else begin
                            pulse_counter <= pulse_counter + 9'd1;
                        end
                    end

                    S_GAP: begin
                        pulse_out <= 1'b0;
                        if (gap_counter == 8'd0) begin
                            pulse_counter <= 9'd0;
                            state         <= S_PULSE;
                        end else begin
                            gap_counter <= gap_counter - 8'd1;
                        end
                    end

                    default: state <= S_IDLE;
                endcase
            end
        end
    end

    // ============================================================
    // Status register
    // ============================================================
    assign reg_status = {compliance_hit, 3'b0, sense_in, op_error, op_done, (state != S_IDLE)};

    // ============================================================
    // Row/Column decoder outputs
    // ============================================================
    wire [2:0] row_addr = reg_row[2:0];
    wire [2:0] col_addr = reg_col[2:0];

    wire [7:0] active_dac = (state == S_SWEEP) ? sweep_dac : reg_dac;

    // ============================================================
    // Output assignments
    // ============================================================
    assign uo_out[0]   = pulse_out;
    assign uo_out[1]   = row_en;
    assign uo_out[2]   = col_en;
    assign uo_out[3]   = op_done;
    assign uo_out[7:4] = active_dac[3:0];

    assign uio_out[0]  = 1'b0;
    assign uio_out[1]  = 1'b0;
    assign uio_out[2]  = spi_miso;
    assign uio_out[3]  = 1'b0;
    assign uio_out[4]  = row_addr[0];
    assign uio_out[5]  = row_addr[1];
    assign uio_out[6]  = row_addr[2];
    assign uio_out[7]  = col_addr[0];

    assign uio_oe = {4'b1111, 1'b0, ~spi_cs_n, 2'b00};

    // Unused inputs
    wire _unused = &{ena, ui_in[3], uio_in[2], uio_in[7:4], active_dac[7:4],
                     ext_irq, 1'b0};

endmodule
