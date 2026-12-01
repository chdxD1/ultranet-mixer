// Testbench monitor: receives TDM8 (32-bit slots, MSB first, FS pulse,
// DATA_DELAY BCLKs between FS and MSB) and checks every slot against the
// generator's recent groups.

`timescale 1ps / 1ps

module tdm_mon #(
    parameter integer DATA_DELAY = 1,
    parameter         NAME       = "lane"
) (
    input  wire         bclk,
    input  wire         fs,
    input  wire         sd,
    input  wire [191:0] hist0,
    input  wire [191:0] hist1,
    input  wire [191:0] hist2,
    input  wire         check_en,
    output reg  [31:0]  frames,
    output reg  [31:0]  errors
);

    reg [255:0] sh;
    integer     bitidx;      // index of the bit sampled at this rising edge
    reg         armed;

    initial begin
        frames = 0;
        errors = 0;
        bitidx = -1;
        armed  = 0;
        sh     = 0;
    end

    integer s;
    reg [23:0] got, e0, e1, e2;
    reg bad;

    always @(posedge bclk) begin
        // finish the running frame first: with DATA_DELAY = 1 its last bit
        // is sampled on the same edge that sees the next FS
        if (armed) begin
            if (bitidx >= 0) sh[255 - bitidx] = sd;
            if (bitidx == 255) begin
                frames = frames + 1;
                if (check_en) begin
                    bad = 0;
                    for (s = 0; s < 8; s = s + 1) begin
                        got = sh[255 - 32*s -: 24];
                        e0  = hist0[24*s +: 24];
                        e1  = hist1[24*s +: 24];
                        e2  = hist2[24*s +: 24];
                        if (got !== e0 && got !== e1 && got !== e2) begin
                            bad = 1;
                            $display("%0t %s: slot %0d got %06x, expected one of %06x %06x %06x",
                                     $time, NAME, s, got, e0, e1, e2);
                        end
                        if (sh[255 - 32*s - 24 -: 8] !== 8'd0) begin
                            bad = 1;
                            $display("%0t %s: slot %0d padding not zero", $time, NAME, s);
                        end
                    end
                    if (bad) errors = errors + 1;
                end
                armed = 0;
            end
            bitidx = bitidx + 1;
        end
        if (fs) begin
            // FS is high during bit period 0; the MSB is sampled DATA_DELAY
            // edges after this one (so at this edge itself when DATA_DELAY = 0)
            armed  = 1;
            if (DATA_DELAY == 0) begin
                sh[255] = sd;
                bitidx  = 1;
            end else begin
                bitidx  = 1 - DATA_DELAY;
            end
        end
    end

endmodule
