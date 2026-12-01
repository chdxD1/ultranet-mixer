// 150 MHz side of the status path: free-running event counters per lane and
// a toggle-handshake snapshot for the 50 MHz status sender.
//
//   snap_req toggles -> counters copied into snap_counters -> snap_ack toggles.
// snap_counters only changes right after a request, so the slow side may
// read it at leisure once the ack has crossed.

`timescale 1ns / 1ps

module fast_status (
    input  wire        clk,
    input  wire        rst,

    input  wire [1:0]  err_strobe,
    input  wire [1:0]  sf_strobe,
    input  wire [1:0]  frame_strobe,

    input  wire        snap_req,
    output reg         snap_ack,
    output reg  [95:0] snap_counters      // lane0 err, sf, frames, lane1 err, sf, frames
);

    reg [15:0] c_err [0:1];
    reg [15:0] c_sf  [0:1];
    reg [15:0] c_fr  [0:1];
    reg [2:0]  req_sync;

    integer n;
    always @(posedge clk) begin
        if (rst) begin
            for (n = 0; n < 2; n = n + 1) begin c_err[n] <= 16'd0; c_sf[n] <= 16'd0; c_fr[n] <= 16'd0; end
            req_sync <= 3'b000;
            snap_ack <= 1'b0;
            snap_counters <= 96'd0;
        end else begin
            for (n = 0; n < 2; n = n + 1) begin
                if (err_strobe[n])   c_err[n] <= c_err[n] + 16'd1;
                if (sf_strobe[n])    c_sf[n]  <= c_sf[n]  + 16'd1;
                if (frame_strobe[n]) c_fr[n]  <= c_fr[n]  + 16'd1;
            end
            req_sync <= {req_sync[1:0], snap_req};
            if (req_sync[2] != req_sync[1]) begin
                snap_counters <= {c_fr[1], c_sf[1], c_err[1], c_fr[0], c_sf[0], c_err[0]};
                snap_ack      <= req_sync[1];
            end
        end
    end

endmodule
