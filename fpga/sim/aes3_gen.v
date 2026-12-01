// Testbench stimulus: an Ultranet-like AES3 stream.
// 192 kHz frames, 24-bit audio, channel id (frame index mod 4) in the two
// LSBs, 192-frame blocks with a Z preamble. UI_PS sets the unit interval in
// picoseconds, so the source clock can be offset from nominal (40690 ps is
// nominal 24.576 MHz; 40682 is about +200 ppm).
//
// Audio payload for channel ch (0..7) in 48 kHz period k:
//   { ch+1 (8 bits), k (14 bits), id (2 bits) }
// The history outputs hold the last three complete groups with the id bits
// zeroed, as the FPGA strips them.

`timescale 1ps / 1ps

module aes3_gen #(
    parameter integer UI_PS = 40690,
    parameter         EXT   = 0          // 1: audio from ext_audio instead of the counter pattern
) (
    input  wire [191:0] ext_audio,       // ch0 in [23:0]; the two LSBs are replaced by the id
    output reg          dout,
    output reg  [191:0] hist0,     // most recent complete group (ch0 in [23:0])
    output reg  [191:0] hist1,
    output reg  [191:0] hist2,
    output reg  [31:0]  groups     // groups sent so far
);

    initial begin
        dout   = 1'b0;
        hist0  = 192'd0;
        hist1  = 192'd0;
        hist2  = 192'd0;
        groups = 32'd0;
    end

    // emit one UI with the given level
    task ui;
        input level;
        begin
            dout = level;
            #(UI_PS);
        end
    endtask

    // preambles as 8 UI levels, for a line that was low before (inverted if high)
    //   Z/B : 1110 1000   X/M : 1110 0010   Y/W : 1110 0100
    task preamble;
        input [7:0] pat;
        integer i;
        reg inv;
        begin
            inv = dout;   // previous level
            for (i = 7; i >= 0; i = i - 1)
                ui(pat[i] ^ inv);
        end
    endtask

    // biphase mark: transition at every cell start, extra one mid cell for '1'
    task bit_cell;
        input b;
        begin
            ui(~dout);
            if (b) ui(~dout);
            else   ui(dout);
        end
    endtask

    task subframe;
        input        is_b;     // subframe B (Y/W preamble)
        input        is_z;     // block start (only with is_b = 0)
        input [23:0] audio;
        input        v, u, c;
        integer i;
        reg [27:0] w;
        reg p;
        begin
            w = {1'b0, c, u, v, audio};
            p = ^w;                      // make slots 4..31 even parity
            w[27] = p;
            if (is_b)      preamble(8'b1110_0100);
            else if (is_z) preamble(8'b1110_1000);
            else           preamble(8'b1110_0010);
            for (i = 0; i < 28; i = i + 1)
                bit_cell(w[i]);          // LSB first
        end
    endtask

    integer frame;        // 0..191 inside block
    integer k;            // 48 kHz period counter
    reg [1:0]  id;
    reg [7:0]  cha, chb;
    reg [13:0] k14;
    reg [23:0] a, b;
    reg [191:0] cur;

    initial begin
        #1000;
        frame = 0;
        k     = 0;
        cur   = 192'd0;
        forever begin
            id = frame[1:0];
            cha = 2*id + 1;                              // ch = 2*id   (subframe A)
            chb = 2*id + 2;                              // ch = 2*id+1 (subframe B)
            k14 = k;
            if (EXT) begin
                a = {ext_audio[(2*id)*24   +: 24]};
                b = {ext_audio[(2*id+1)*24 +: 24]};
                a[1:0] = id;
                b[1:0] = id;
            end else begin
                a  = {cha, k14, id};
                b  = {chb, k14, id};
            end
            subframe(1'b0, (frame == 0), a, 1'b0, 1'b0, frame[5]);
            subframe(1'b1, 1'b0,         b, 1'b0, 1'b0, frame[5]);
            cur[(2*id)*24   +: 24] = {a[23:2], 2'b00};
            cur[(2*id+1)*24 +: 24] = {b[23:2], 2'b00};
            if (id == 2'd3) begin
                // group complete
                hist2  = hist1;
                hist1  = hist0;
                hist0  = cur;
                groups = groups + 1;
                k      = k + 1;
            end
            frame = (frame == 191) ? 0 : frame + 1;
        end
    end

endmodule
