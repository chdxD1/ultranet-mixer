// Host -> FPGA coefficient writes over the AVR serial bridge.
//
// Frame: C3 AH AL D3 D2 D1 D0 CK, CK = AH^AL^D3^D2^D1^D0 (see PROTOCOL.md).
// A frame with a bad checksum is dropped. More than TIMEOUT clocks between
// two bytes resets the parser to "waiting for C3". Addresses >= 0x200 are
// accepted (counted) but not written.

`timescale 1ns / 1ps

module ctrl_rx #(
    parameter integer TIMEOUT = 500_000      // 10 ms at 50 MHz
) (
    input  wire        clk,
    input  wire        rst,

    input  wire [7:0]  rx_data,
    input  wire        rx_new,

    output reg         cw_en,
    output reg  [8:0]  cw_addr,
    output reg  [31:0] cw_data,
    output reg  [7:0]  wr_count,
    output reg  [7:0]  bad_count
);

    reg [2:0]  idx;          // 0 = waiting for sync, 1..7 = byte position
    reg [15:0] addr;
    reg [31:0] data;
    reg [7:0]  ck;
    reg [19:0] tmo;

    always @(posedge clk) begin
        cw_en <= 1'b0;
        if (rst) begin
            idx <= 3'd0; wr_count <= 8'd0; bad_count <= 8'd0; tmo <= 20'd0; ck <= 8'd0;
        end else begin
            if (rx_new) begin
                tmo <= 20'd0;
                case (idx)
                    3'd0: if (rx_data == 8'hC3) begin idx <= 3'd1; ck <= 8'd0; end
                    3'd1: begin addr[15:8] <= rx_data; ck <= ck ^ rx_data; idx <= 3'd2; end
                    3'd2: begin addr[7:0]  <= rx_data; ck <= ck ^ rx_data; idx <= 3'd3; end
                    3'd3: begin data[31:24] <= rx_data; ck <= ck ^ rx_data; idx <= 3'd4; end
                    3'd4: begin data[23:16] <= rx_data; ck <= ck ^ rx_data; idx <= 3'd5; end
                    3'd5: begin data[15:8]  <= rx_data; ck <= ck ^ rx_data; idx <= 3'd6; end
                    3'd6: begin data[7:0]   <= rx_data; ck <= ck ^ rx_data; idx <= 3'd7; end
                    default: begin
                        idx <= 3'd0;
                        if (rx_data == ck) begin
                            wr_count <= wr_count + 8'd1;
                            if (addr[15:9] == 7'd0) begin
                                cw_en   <= 1'b1;
                                cw_addr <= addr[8:0];
                                cw_data <= data;
                            end
                        end else begin
                            bad_count <= bad_count + 8'd1;
                        end
                    end
                endcase
            end else if (idx != 3'd0) begin
                if (tmo == TIMEOUT[19:0]) idx <= 3'd0;
                else                      tmo <= tmo + 20'd1;
            end
        end
    end

endmodule
