// Diagnostics over the Mojo's AVR serial bridge.
//
// Every 2^WINDOW_BITS clocks a packet is sent with a histogram of measured
// pulse lengths (in clocks, bins 0..31, 31 = 31 or longer) plus counters,
// so the signal quality at the decoder input can be judged from the PC.
//
// Packet (big endian):
//   0xA5 0x5A
//   32 x uint16  pulse length histogram, bin = clocks between edges
//   uint16       decode errors in the window
//   uint16       subframes decoded in the window
//   uint16       48 kHz groups published in the window
//   8 x uint16   per TDM channel: peak |sample| in the window, bits [23:8] of the
//                24-bit magnitude (0xFFFF = full scale; an audio level meter
//                independent of the DSP side)
//   uint8        flags: bit0 signal, bit1 rx locked, bit2 dpll locked,
//                       bit3 seq error, bit4 parity error
//   uint8        packet sequence number

`timescale 1ns / 1ps

module diag_uart #(
    parameter integer WINDOW_BITS = 19       // 2^19 / 150 MHz = 3.5 ms
) (
    input  wire       clk,
    input  wire       rst,

    input  wire       pulse_valid,
    input  wire [7:0] pulse_cnt,
    input  wire       err_strobe,
    input  wire       sf_strobe,
    input  wire       frame_strobe,
    input  wire [191:0] frame_data,     // valid with frame_strobe, 8 x 24-bit words, ch0 in bits [23:0]
    input  wire [7:0] flags,

    output reg  [7:0] tx_data,
    output reg        tx_new,
    input  wire       tx_busy
);

    localparam integer NBYTES = 2 + 64 + 6 + 16 + 2;

    reg [15:0] bin [0:31];
    reg [15:0] shadow [0:31];
    reg [15:0] errs, sfs, frames;
    reg [15:0] errs_s, sfs_s, frames_s;
    reg [15:0] act [0:7];
    reg [15:0] act_s [0:7];
    reg [7:0]  flags_s, seq;
    reg [WINDOW_BITS-1:0] wcnt;
    reg        send_req;

    wire       window_end = &wcnt;

    // register the pulse event so that the 32 bin incrementers only see a
    // 5-bit compare in front of them (timing at 150 MHz)
    reg       pv_r;
    reg [4:0] idx_r;
    always @(posedge clk) begin
        pv_r  <= pulse_valid;
        idx_r <= (pulse_cnt > 8'd31) ? 5'd31 : pulse_cnt[4:0];
    end

    // per channel magnitude of the current group's sample (two's complement -> abs),
    // registered: frame_data is stable for the whole 48 kHz period, so the peak
    // compare runs one clock after frame_strobe (abs + compare do not fit 150 MHz)
    reg  [15:0] mag [0:7];
    reg         fs_r;
    genvar g;
    generate
        for (g = 0; g < 8; g = g + 1) begin : magn
            wire [23:0] w = frame_data[24*g +: 24];
            wire [23:0] a = w[23] ? (~w + 24'd1) : w;
            always @(posedge clk) mag[g] <= a[23:8];
        end
    endgenerate
    always @(posedge clk) fs_r <= frame_strobe & ~rst;

    integer i;
    always @(posedge clk) begin
        if (rst) begin
            for (i = 0; i < 32; i = i + 1) begin bin[i] <= 16'd0; shadow[i] <= 16'd0; end
            for (i = 0; i < 8; i = i + 1) begin act[i] <= 16'd0; act_s[i] <= 16'd0; end
            errs <= 16'd0; sfs <= 16'd0; frames <= 16'd0;
            errs_s <= 16'd0; sfs_s <= 16'd0; frames_s <= 16'd0;
            flags_s <= 8'd0; seq <= 8'd0;
            wcnt <= {WINDOW_BITS{1'b0}};
            send_req <= 1'b0;
        end else begin
            wcnt     <= wcnt + 1'b1;
            send_req <= 1'b0;
            if (window_end) begin
                for (i = 0; i < 32; i = i + 1) begin shadow[i] <= bin[i]; bin[i] <= 16'd0; end
                for (i = 0; i < 8; i = i + 1) begin act_s[i] <= act[i]; act[i] <= 16'd0; end
                errs_s   <= errs;   errs   <= 16'd0;
                sfs_s    <= sfs;    sfs    <= 16'd0;
                frames_s <= frames; frames <= 16'd0;
                flags_s  <= flags;
                seq      <= seq + 8'd1;
                send_req <= 1'b1;
            end else begin
                for (i = 0; i < 32; i = i + 1)
                    if (pv_r && idx_r == i && bin[i] != 16'hffff) bin[i] <= bin[i] + 16'd1;
                if (err_strobe   && errs   != 16'hffff) errs   <= errs   + 16'd1;
                if (sf_strobe    && sfs    != 16'hffff) sfs    <= sfs    + 16'd1;
                if (frame_strobe && frames != 16'hffff) frames <= frames + 16'd1;
                for (i = 0; i < 8; i = i + 1)
                    if (fs_r && mag[i] > act[i])
                        act[i] <= mag[i];
            end
        end
    end

    // byte selection, two register stages: the histogram half (a 64:1 mux)
    // and the counter half are selected separately, then merged. Valid two
    // cycles after byte_idx changes, which the T_GAP states guarantee.
    reg [7:0] byte_idx;
    reg [7:0] sel_hist, sel_misc;
    reg       sel_is_hist;
    always @(posedge clk) begin
        sel_is_hist <= (byte_idx >= 8'd2) && (byte_idx < 8'd66);
        sel_hist    <= byte_idx[0] ? shadow[(byte_idx - 2) >> 1][7:0]
                                   : shadow[(byte_idx - 2) >> 1][15:8];
        case (byte_idx)
            8'd0:  sel_misc <= 8'hA5;
            8'd1:  sel_misc <= 8'h5A;
            8'd66: sel_misc <= errs_s[15:8];
            8'd67: sel_misc <= errs_s[7:0];
            8'd68: sel_misc <= sfs_s[15:8];
            8'd69: sel_misc <= sfs_s[7:0];
            8'd70: sel_misc <= frames_s[15:8];
            8'd71: sel_misc <= frames_s[7:0];
            8'd72, 8'd74, 8'd76, 8'd78, 8'd80, 8'd82, 8'd84, 8'd86: sel_misc <= act_s[(byte_idx - 72) >> 1][15:8];
            8'd73, 8'd75, 8'd77, 8'd79, 8'd81, 8'd83, 8'd85, 8'd87: sel_misc <= act_s[(byte_idx - 72) >> 1][7:0];
            8'd88: sel_misc <= flags_s;
            8'd89: sel_misc <= seq;
            default: sel_misc <= 8'h00;
        endcase
    end
    reg [7:0] cur_byte_r;
    always @(posedge clk) cur_byte_r <= sel_is_hist ? sel_hist : sel_misc;

    // sender: one byte at a time, wait for the UART (and the AVR) in between
    localparam [1:0] T_IDLE = 2'd0, T_WAIT = 2'd1, T_GAP = 2'd2, T_GAP2 = 2'd3;
    reg [1:0] tstate;

    always @(posedge clk) begin
        if (rst) begin
            tstate   <= T_IDLE;
            byte_idx <= 8'd0;
            tx_new   <= 1'b0;
            tx_data  <= 8'd0;
        end else begin
            tx_new <= 1'b0;
            case (tstate)
                T_IDLE: if (send_req) begin byte_idx <= 8'd0; tstate <= T_GAP; end
                T_WAIT: if (!tx_busy) begin
                            tx_data  <= cur_byte_r;
                            tx_new   <= 1'b1;
                            byte_idx <= byte_idx + 8'd1;
                            tstate   <= T_GAP;
                        end
                T_GAP:  tstate <= T_GAP2;   // UART raises busy, byte mux stage 1
                T_GAP2: begin               // byte mux stage 2
                            if (byte_idx == NBYTES) tstate <= T_IDLE;
                            else                    tstate <= T_WAIT;
                        end
                default: tstate <= T_IDLE;
            endcase
        end
    end

endmodule
