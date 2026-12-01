// AES3 / S-PDIF biphase-mark receiver (oversampling, fixed nominal rate).
//
// Decodes one AES3-style stream into subframes. Written for the Behringer
// Ultranet use case: 192 kHz frame rate, 24-bit audio, channel id in the two
// LSBs of the audio word (the AES3 "aux" bits). Nothing here is Ultranet
// specific though; any AES3/S-PDIF stream at FS_HZ decodes.
//
// Method: the input is sampled with clk, the time between edges is measured
// in clock cycles and classified as 1, 2 or 3 unit intervals (UI, half a bit
// cell). Preambles are the only place a 3 UI pulse occurs, so a 3 UI pulse
// resynchronises the decoder. Data cells: one 2 UI pulse = bit 0, two 1 UI
// pulses = bit 1.
//
// Lock: set after LOCK_GOOD_SUBFRAMES consecutive clean subframes. Once
// locked, sporadic decode errors only cost the affected subframe; lock is
// dropped when errors pile up (err_cnt reaches UNLOCK_ERRORS, each clean
// subframe decrements it) or when the signal disappears.
//
// Requires CLK_HZ >= ~16 x (128 * FS_HZ) for comfortable classification,
// i.e. >= 100 MHz at 192 kHz. 150 MHz gives 1T/2T/3T = 6.1/12.2/18.3 clocks.

`timescale 1ns / 1ps

module aes3_rx #(
    parameter integer CLK_HZ = 150_000_000,
    parameter integer FS_HZ  = 192_000
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        din,

    output reg         sf_valid,   // 1-clock strobe, outputs below are valid
    output reg  [23:0] sf_audio,   // time slots 4..27, bit 0 = slot 4 (LSB / aux bit 0)
    output reg         sf_v,       // validity
    output reg         sf_u,       // user data
    output reg         sf_c,       // channel status
    output reg         sf_p,       // parity bit as received
    output reg         sf_perr,    // parity error (slots 4..31 not even)
    output reg         sf_b,       // 1 = subframe B (preamble W/Y), 0 = subframe A (M/X or B/Z)
    output reg         sf_z,       // 1 = block start (preamble B/Z)
    output reg         locked,     // decoding a usable stream

    // diagnostics
    output wire        dbg_signal,      // edges are arriving
    output reg         dbg_pre,         // 1-clock: a 3 UI pulse (preamble) was seen
    output reg         dbg_err,         // 1-clock: decoder resynchronised after a bad pulse
    output reg         dbg_pulse_valid, // 1-clock: a pulse was measured
    output reg  [7:0]  dbg_pulse_cnt    // its length in clocks
);

    // ------------------------------------------------------------------
    // Pulse classification thresholds. UI = half a bit cell.
    // UI_X8 = clocks per UI in 1/8 units; 150 MHz / 24.576 MHz = 6.1 -> 48.
    // (CLK_HZ * 8 stays below 2^31 for CLK_HZ < 268 MHz.)
    // UI in clocks = UI_X8 / 8, so n UI = UI_X8 * 2n / 16.
    // ------------------------------------------------------------------
    //
    // Measured on a real Ultranet link through a MAX3280E at 150 MHz
    // (tools/mojo_diag.py): 1 UI pulses land at 4..7 clocks, 2 UI at
    // 11..15, 3 UI at 18..21. Short pulses come in short and long ones
    // long, so the class boundaries are not at the nominal midpoints:
    // the 2/3 UI boundary sits at 2.75 UI and the upper limit at 4 UI.
    localparam integer UI_X8  = (CLK_HZ * 8) / (FS_HZ * 128);
    localparam integer TH_MIN = (UI_X8 * 1)  / 16;   // 0.5  UI : shorter is a glitch
    localparam integer TH_12  = (UI_X8 * 3)  / 16;   // 1.5  UI : below -> 1 UI
    localparam integer TH_23  = (UI_X8 * 11) / 32;   // 2.75 UI : below -> 2 UI   (17 clocks)
    localparam integer TH_MAX = (UI_X8 * 8)  / 16;   // 4    UI : above -> invalid (24 clocks)
    localparam integer LOCK_GOOD_SUBFRAMES = 32;
    localparam integer UNLOCK_ERRORS = 15;
    // No edge for this many clocks -> signal gone (8 UI never happens in AES3)
    localparam integer IDLE_LIMIT = UI_X8;           // 8 UI in clocks

    // ------------------------------------------------------------------
    // Input synchroniser and pulse width measurement
    // ------------------------------------------------------------------
    reg [2:0] sync;
    always @(posedge clk) sync <= {sync[1:0], din};
    wire edge_det = sync[2] ^ sync[1];

    reg [7:0] cnt;
    reg       pulse_valid;
    reg [1:0] pulse_len;      // 1,2,3 = UI ; 0 = invalid
    reg       no_signal;

    assign dbg_signal = ~no_signal;

    always @(posedge clk) begin
        if (rst) begin
            cnt             <= 8'd0;
            pulse_valid     <= 1'b0;
            pulse_len       <= 2'd0;
            no_signal       <= 1'b1;
            dbg_pulse_valid <= 1'b0;
            dbg_pulse_cnt   <= 8'd0;
        end else begin
            pulse_valid     <= 1'b0;
            dbg_pulse_valid <= 1'b0;
            if (edge_det) begin
                cnt             <= 8'd1;
                pulse_valid     <= 1'b1;
                dbg_pulse_valid <= 1'b1;
                dbg_pulse_cnt   <= cnt;
                no_signal       <= 1'b0;
                if      (cnt < TH_MIN) pulse_len <= 2'd0;
                else if (cnt < TH_12)  pulse_len <= 2'd1;
                else if (cnt < TH_23)  pulse_len <= 2'd2;
                else if (cnt < TH_MAX) pulse_len <= 2'd3;
                else                   pulse_len <= 2'd0;
            end else begin
                if (cnt != 8'hff) cnt <= cnt + 8'd1;
                if (cnt >= IDLE_LIMIT) no_signal <= 1'b1;
            end
        end
    end

    // ------------------------------------------------------------------
    // Preamble detection and biphase decoding
    // Preambles, as UI pulse lengths after the leading 3:
    //   B/Z (block start, subframe A): 3 1 1 3
    //   M/X (subframe A)             : 3 3 1 1
    //   W/Y (subframe B)             : 3 2 1 2
    // ------------------------------------------------------------------
    localparam [1:0] S_IDLE  = 2'd0,   // wait for a 3 UI pulse
                     S_PRE   = 2'd1,   // collect the three pulses after it
                     S_DATA  = 2'd2,   // expect a data cell
                     S_DATA2 = 2'd3;   // second half of a '1' cell

    reg [1:0]  state;
    reg [1:0]  pre0, pre1;
    reg [1:0]  pre_idx;
    reg [4:0]  bitcnt;
    reg [27:0] shreg;
    reg        cur_b, cur_z;
    reg [5:0]  good_cnt;
    reg [4:0]  err_cnt;

    wire [27:0] shreg_next1 = {1'b1, shreg[27:1]};
    wire [27:0] shreg_next0 = {1'b0, shreg[27:1]};
    wire        last_bit    = (bitcnt == 5'd27);

    task output_subframe;
        input [27:0] w;
        begin
            sf_audio <= w[23:0];
            sf_v     <= w[24];
            sf_u     <= w[25];
            sf_c     <= w[26];
            sf_p     <= w[27];
            sf_perr  <= ^w;          // even parity over slots 4..31 -> XOR must be 0
            sf_b     <= cur_b;
            sf_z     <= cur_z;
            sf_valid <= 1'b1;
            // lock bookkeeping for a clean subframe
            if (err_cnt != 5'd0) err_cnt <= err_cnt - 5'd1;
            if (good_cnt != LOCK_GOOD_SUBFRAMES) good_cnt <= good_cnt + 6'd1;
            else                                 locked   <= 1'b1;
        end
    endtask

    task decode_error;
        begin
            dbg_err <= 1'b1;
            if (locked) begin
                if (err_cnt == UNLOCK_ERRORS) begin
                    locked   <= 1'b0;
                    good_cnt <= 6'd0;
                    err_cnt  <= 5'd0;
                end else begin
                    err_cnt <= err_cnt + 5'd1;
                end
            end else begin
                good_cnt <= 6'd0;
            end
            if (pulse_len == 2'd3) begin pre_idx <= 2'd0; state <= S_PRE; end
            else                   state <= S_IDLE;
        end
    endtask

    always @(posedge clk) begin
        if (rst) begin
            state    <= S_IDLE;
            pre_idx  <= 2'd0;
            bitcnt   <= 5'd0;
            shreg    <= 28'd0;
            cur_b    <= 1'b0;
            cur_z    <= 1'b0;
            sf_valid <= 1'b0;
            sf_audio <= 24'd0;
            sf_v     <= 1'b0;
            sf_u     <= 1'b0;
            sf_c     <= 1'b0;
            sf_p     <= 1'b0;
            sf_perr  <= 1'b0;
            sf_b     <= 1'b0;
            sf_z     <= 1'b0;
            good_cnt <= 6'd0;
            err_cnt  <= 5'd0;
            locked   <= 1'b0;
            dbg_pre  <= 1'b0;
            dbg_err  <= 1'b0;
        end else begin
            sf_valid <= 1'b0;
            dbg_pre  <= pulse_valid & (pulse_len == 2'd3);
            dbg_err  <= 1'b0;

            if (no_signal) begin
                state    <= S_IDLE;
                good_cnt <= 6'd0;
                err_cnt  <= 5'd0;
                locked   <= 1'b0;
            end else if (pulse_valid) begin
                case (state)
                    S_IDLE: begin
                        if (pulse_len == 2'd3) begin
                            pre_idx <= 2'd0;
                            state   <= S_PRE;
                        end
                    end

                    S_PRE: begin
                        if (pre_idx == 2'd0) begin
                            pre0 <= pulse_len; pre_idx <= 2'd1;
                        end else if (pre_idx == 2'd1) begin
                            pre1 <= pulse_len; pre_idx <= 2'd2;
                        end else begin
                            bitcnt <= 5'd0;
                            case ({pre0, pre1, pulse_len})
                                {2'd1, 2'd1, 2'd3}: begin cur_b <= 1'b0; cur_z <= 1'b1; state <= S_DATA; end
                                {2'd3, 2'd1, 2'd1}: begin cur_b <= 1'b0; cur_z <= 1'b0; state <= S_DATA; end
                                {2'd2, 2'd1, 2'd2}: begin cur_b <= 1'b1; cur_z <= 1'b0; state <= S_DATA; end
                                default: decode_error;
                            endcase
                        end
                    end

                    S_DATA: begin
                        if (pulse_len == 2'd2) begin
                            shreg  <= shreg_next0;
                            bitcnt <= bitcnt + 5'd1;
                            if (last_bit) begin
                                output_subframe(shreg_next0);
                                state <= S_IDLE;
                            end
                        end else if (pulse_len == 2'd1) begin
                            state <= S_DATA2;
                        end else begin
                            decode_error;
                        end
                    end

                    S_DATA2: begin
                        if (pulse_len == 2'd1) begin
                            shreg  <= shreg_next1;
                            bitcnt <= bitcnt + 5'd1;
                            if (last_bit) begin
                                output_subframe(shreg_next1);
                                state <= S_IDLE;
                            end else begin
                                state <= S_DATA;
                            end
                        end else begin
                            decode_error;
                        end
                    end
                endcase
            end
        end
    end

endmodule
