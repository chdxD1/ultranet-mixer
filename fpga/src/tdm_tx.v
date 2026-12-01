// TDM / I2S transmitter with a digital PLL that locks the bit clock to the
// incoming Ultranet stream.
//
// Output format (SLOTS = 8, I2S = 0: ADAU1466 serial input, slave mode):
//   BCLK  = 12.288 MHz (256 x 48 kHz), data changes on the falling edge
//   FS    = one BCLK wide pulse at 48 kHz (SigmaStudio: "LRCLK pulse")
//   SDATA = 8 slots x 32 bits, MSB first, 24-bit audio left justified,
//           first data bit DATA_DELAY BCLKs after the FS rising edge
// Output format (SLOTS = 2, I2S = 1: PCM5102A and friends):
//   BCLK  = 3.072 MHz (64 x 48 kHz)
//   FS    = LRCK, 50 % duty, low during slot 0 (left)
//   SDATA = 2 slots x 32 bits, MSB first, MSB one BCLK after the LRCK edge
//
// Clocking: an NCO running on clk produces BCLK. Its frequency word is
// steered by a PI loop so that the 48 kHz reference strobe (the moment the
// demultiplexer has a complete group of 8 words) always lands at the same
// position inside the frame, TARGET_LEAD BCLKs before the frame start. The
// frame data is latched at the frame start and shifted out.
//
// BCLK jitter is one clk period p-p (6.7 ns at 150 MHz). Fine for an ASRC
// input or a DAC with its own PLL (PCM5102A), not a hi-fi master clock.

`timescale 1ns / 1ps

module tdm_tx #(
    parameter integer CLK_HZ      = 150_000_000,
    parameter integer BCLK_HZ     = 12_288_000,
    parameter integer SLOTS       = 8,      // 32-bit slots per frame (2 or 8)
    parameter integer I2S         = 0,      // 1: FS is a 50 % LRCK instead of a pulse
    parameter integer DATA_DELAY  = 1,      // 0 or 1 BCLK after FS
    parameter integer TARGET_LEAD = 4,      // ref strobe this many BCLKs before frame start
    parameter integer KP_SHIFT    = 13,     // proportional gain (see notes in file)
    parameter integer KI_SHIFT    = 8       // integral gain
) (
    input  wire         clk,
    input  wire         rst,

    input  wire         ref_strobe,     // 48 kHz: new frame_data available
    input  wire [191:0] frame_data,     // slot s takes [24*s +: 24]
    input  wire         mute,           // output zeros (input not locked)

    output reg          bclk,
    output reg          fs,
    output reg          sdata,
    output reg          dpll_locked
);

    localparam integer FB = SLOTS * 32;             // bits per frame
    localparam integer PB = (SLOTS <= 2) ? 6 : (SLOTS <= 4) ? 7 : 8;   // bits of the position counter (XST: no $clog2 here)
    localparam integer EB = PB + 8;                 // bits of the phase error

    // ------------------------------------------------------------------
    // NCO. Ticks at 2 x BCLK_HZ, each tick toggles BCLK.
    // FW_NOM = 2^32 * 2 * BCLK_HZ / CLK_HZ   (64-bit constant arithmetic)
    // ------------------------------------------------------------------
    localparam [63:0] FW_NOM64 = ((64'd1 << 32) * (2 * BCLK_HZ)) / CLK_HZ;
    localparam [31:0] FW_NOM   = FW_NOM64[31:0];
    localparam signed [31:0] FW_INT_MAX  = 32'sd1 << 26;  // clamp integral
    localparam signed [31:0] FW_PROP_MAX = 32'sd1 << 25;  // clamp proportional

    reg  [31:0]        ph;
    reg  signed [31:0] fw_int;
    reg  signed [31:0] fw_prop;
    reg  [31:0]        fw;
    wire [32:0]        ph_sum = {1'b0, ph} + {1'b0, fw};
    reg                tick;

    // ------------------------------------------------------------------
    // Frame position, counted on the BCLK falling edge.
    // ------------------------------------------------------------------
    reg [PB-1:0] pos;
    reg [FB-1:0] shreg;
    reg [FB-1:0] latched;

    // slot 0 in the top bits so that it is shifted out first (MSB first)
    wire [FB-1:0] frame_ordered;
    genvar s;
    generate
        for (s = 0; s < SLOTS; s = s + 1) begin : order
            assign frame_ordered[FB-1-32*s -: 32] = mute ? 32'd0 : {frame_data[24*s +: 24], 8'd0};
        end
    endgenerate

    localparam [PB-1:0] POS_MAX   = {PB{1'b1}};
    localparam [PB-1:0] START_POS = (DATA_DELAY + FB - 1) % FB;

    wire [PB-1:0] pos_inc = pos + 1'b1;

    always @(posedge clk) begin
        if (rst) begin
            ph      <= 32'd0;
            fw      <= FW_NOM;
            tick    <= 1'b0;
            bclk    <= 1'b0;
            fs      <= 1'b0;
            sdata   <= 1'b0;
            pos     <= {PB{1'b0}};
            shreg   <= {FB{1'b0}};
            latched <= {FB{1'b0}};
        end else begin
            fw   <= FW_NOM + fw_int + fw_prop;
            ph   <= ph_sum[31:0];
            tick <= ph_sum[32];
            if (tick) begin
                bclk <= ~bclk;
                if (bclk) begin
                    // falling edge of BCLK: advance the frame, update outputs
                    pos <= pos_inc;
                    if (I2S) fs <= pos_inc[PB-1];        // LRCK: high during the second slot
                    else     fs <= (pos == POS_MAX);     // pulse during bit period 0
                    if (pos == POS_MAX)
                        latched <= frame_ordered;        // grab the group for this frame

                    if (pos == START_POS) begin
                        if (DATA_DELAY == 0) begin
                            sdata <= frame_ordered[FB-1];
                            shreg <= {frame_ordered[FB-2:0], 1'b0};
                        end else begin
                            sdata <= latched[FB-1];
                            shreg <= {latched[FB-2:0], 1'b0};
                        end
                    end else begin
                        sdata <= shreg[FB-1];
                        shreg <= {shreg[FB-2:0], 1'b0};
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------------
    // Phase detector and PI loop. Position inside the frame with 1/256 BCLK
    // resolution: {pos, bclk, ph[31:25]}. Error is measured when ref_strobe
    // arrives; target is TARGET_LEAD BCLKs before pos wraps to 0.
    // The loop gain in time units does not depend on BCLK_HZ or SLOTS.
    // ------------------------------------------------------------------
    localparam [PB-1:0] LEADP  = TARGET_LEAD;
    localparam [EB-1:0] TARGET = {{PB{1'b0}} - LEADP, 8'd0};

    wire          bclk_next = tick ? ~bclk : bclk;
    wire [PB-1:0] pos_next  = (tick & bclk) ? pos_inc : pos;
    wire [EB-1:0] fpos = {pos_next, bclk_next, ph[31:25]};
    wire signed [EB-1:0] err  = fpos - TARGET;          // wraps: frame is 2^EB units
    // the error is registered on the strobe and the loop runs one clock
    // later: the 6-level path pos -> err -> PI -> clamp does not fit 150 MHz
    reg  signed [EB-1:0] err_q;
    reg                  strobe_q;
    wire signed [31:0]   err32 = {{(32-EB){err_q[EB-1]}}, err_q};
    reg  signed [31:0] fw_int_next;
    reg  signed [31:0] fw_prop_next;
    reg  [3:0]         lock_cnt;

    always @(posedge clk) begin
        strobe_q <= ref_strobe & ~rst;
        if (ref_strobe) err_q <= err;
    end

    always @(posedge clk) begin
        if (rst) begin
            fw_int      <= 32'sd0;
            fw_prop     <= 32'sd0;
            lock_cnt    <= 4'd0;
            dpll_locked <= 1'b0;
        end else if (strobe_q) begin
            fw_prop_next = -(err32 <<< KP_SHIFT);
            if      (fw_prop_next >  FW_PROP_MAX) fw_prop <=  FW_PROP_MAX;
            else if (fw_prop_next < -FW_PROP_MAX) fw_prop <= -FW_PROP_MAX;
            else                                  fw_prop <= fw_prop_next;
            fw_int_next = fw_int - (err32 <<< KI_SHIFT);
            if      (fw_int_next >  FW_INT_MAX) fw_int <=  FW_INT_MAX;
            else if (fw_int_next < -FW_INT_MAX) fw_int <= -FW_INT_MAX;
            else                                fw_int <= fw_int_next;

            // locked when the strobe stays within +-1/4 BCLK of the target
            if (err32 < 32'sd64 && err32 > -32'sd64) begin
                if (lock_cnt != 4'd15) lock_cnt <= lock_cnt + 4'd1;
                else                   dpll_locked <= 1'b1;
            end else begin
                lock_cnt    <= 4'd0;
                dpll_locked <= 1'b0;
            end
        end
    end

endmodule
