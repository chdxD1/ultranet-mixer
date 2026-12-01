// Testbench monitor: I2S receiver (64 fs, 24-bit in 32-bit slots, MSB one
// BCLK after the LRCK edge, left while LRCK is low).

`timescale 1ps / 1ps

module i2s_mon (
    input  wire        bclk,
    input  wire        lrck,
    input  wire        sd,
    output reg  [23:0] left,
    output reg  [23:0] right,
    output reg  [31:0] frames      // completed L+R pairs
);

    reg        lrck_q = 1'b0;
    reg        armed  = 1'b0;
    integer    bit_i  = 0;         // index of the bit sampled on the next rising edge
    reg [31:0] sh     = 32'd0;
    reg        cur    = 1'b0;      // 0 left, 1 right

    initial begin
        left = 24'd0; right = 24'd0; frames = 32'd0;
    end

    always @(posedge bclk) begin
        // the last bit of a slot is sampled on the same edge that first shows
        // the next LRCK level, so finish the running slot first
        if (armed) begin
            sh[31 - bit_i] = sd;
            if (bit_i == 31) begin
                if (cur) begin right = sh[31:8]; frames = frames + 1; end
                else            left  = sh[31:8];
                armed = 1'b0;
            end
            bit_i = bit_i + 1;
        end
        if (lrck != lrck_q) begin
            cur   = lrck;
            bit_i = 0;
            armed = 1'b1;
        end
        lrck_q = lrck;
    end

endmodule
