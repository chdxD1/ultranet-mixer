// Ultranet channel demultiplexer.
//
// One Ultranet pair is a 192 kHz AES3 stream carrying 8 channels: the four
// consecutive frames of one 48 kHz period carry channel ids 0..3 in the two
// LSBs of each audio word, subframe A/B gives the other bit. Same mapping as
// the Teensy firmware (ultranet_isr): index = id + 4*lr, which the SAI then
// pairs as (A id0, B id0) on I2S line 0 and so on. So the natural channel
// order is ch = 2*id + lr, i.e. the four AES3 frames are four stereo pairs.
//
// Output: 8 x 24-bit words, latched as a group when the last word of a
// 48 kHz period (subframe B, id 3) arrives.

`timescale 1ns / 1ps

module ultranet_demux #(
    parameter STRIP_ID_BITS = 1      // zero the two id LSBs in the audio words
) (
    input  wire         clk,
    input  wire         rst,

    input  wire         sf_valid,
    input  wire [23:0]  sf_audio,
    input  wire         sf_b,
    input  wire         sf_perr,
    input  wire         rx_locked,

    output reg          frame_valid,   // 1-clock strobe at 48 kHz: frame_data updated
    output reg  [191:0] frame_data,    // ch0 in [23:0] ... ch7 in [191:168]
    output reg          seq_err,       // ids did not arrive as 0,1,2,3 (sticky until next good group)
    output reg          par_err        // a parity error in the group (sticky until next good group)
);

    wire [1:0] id = sf_audio[1:0];
    wire [2:0] ch = {id, sf_b};        // 2*id + lr

    wire [23:0] word = STRIP_ID_BITS ? {sf_audio[23:2], 2'b00} : sf_audio;

    reg [23:0] buf0, buf1, buf2, buf3, buf4, buf5, buf6, buf7;
    reg [1:0]  expect_id;
    reg        group_bad;
    reg        group_perr;

    always @(posedge clk) begin
        if (rst) begin
            frame_valid <= 1'b0;
            frame_data  <= 192'd0;
            seq_err     <= 1'b0;
            par_err     <= 1'b0;
            expect_id   <= 2'd0;
            group_bad   <= 1'b0;
            group_perr  <= 1'b0;
            buf0 <= 24'd0; buf1 <= 24'd0; buf2 <= 24'd0; buf3 <= 24'd0;
            buf4 <= 24'd0; buf5 <= 24'd0; buf6 <= 24'd0; buf7 <= 24'd0;
        end else begin
            frame_valid <= 1'b0;

            if (sf_valid && rx_locked) begin
                // keep track of the id sequence to flag a scrambled group
                if (!sf_b) begin
                    if (id != expect_id) group_bad <= 1'b1;
                end
                if (sf_perr) group_perr <= 1'b1;

                case (ch)
                    3'd0: buf0 <= word;
                    3'd1: buf1 <= word;
                    3'd2: buf2 <= word;
                    3'd3: buf3 <= word;
                    3'd4: buf4 <= word;
                    3'd5: buf5 <= word;
                    3'd6: buf6 <= word;
                    3'd7: buf7 <= word;
                endcase

                if (sf_b) begin
                    expect_id <= id + 2'd1;
                    if (id == 2'd3) begin
                        // last word of the 48 kHz period: publish the group
                        frame_valid <= 1'b1;
                        frame_data  <= {word, buf6, buf5, buf4, buf3, buf2, buf1, buf0};
                        seq_err     <= group_bad;
                        par_err     <= group_perr;
                        group_bad   <= 1'b0;
                        group_perr  <= 1'b0;
                    end
                end
            end

            if (!rx_locked) begin
                expect_id  <= 2'd0;
                group_bad  <= 1'b0;
                group_perr <= 1'b0;
            end
        end
    end

endmodule
