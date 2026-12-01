// Status packet sender (PROTOCOL.md, version 2), 100 bytes every
// 2^WINDOW_BITS clocks. Runs in the 50 MHz mixer domain.
//
// Per window: ask the engine to swap its meter banks (so the packet sees a
// complete window), ask the 150 MHz side for a counter snapshot (toggle
// handshake), then stream the bytes through the AVR UART.

`timescale 1ns / 1ps

module status_uart #(
    parameter integer WINDOW_BITS = 20
) (
    input  wire        clk,
    input  wire        rst,

    // engine
    output reg         m_swap,
    input  wire        m_swapped,
    output reg  [4:0]  m_rd_idx,
    input  wire [31:0] m_rd_data,
    input  wire        overrun,
    output reg         overrun_clr,

    // counters in the fast domain (toggle handshake, snap_* are stable after ack)
    output reg         snap_req,
    input  wire        snap_ack,
    input  wire [95:0] snap_counters,    // 6 x u16, [15:0] first

    input  wire [7:0]  flags0,
    input  wire [7:0]  flags1,
    input  wire [7:0]  wr_count,

    // UART
    output reg  [7:0]  tx_data,
    output reg         tx_new,
    input  wire        tx_busy
);

    localparam integer NBYTES = 100;

`ifdef SIM
    localparam integer WB = 16;          // 1.3 ms windows in simulation
`else
    localparam integer WB = WINDOW_BITS;
`endif
    reg [WB-1:0] wcnt;
    reg [7:0] seq;
    reg [7:0] flags0_s, flags1_s, wr_s;
    reg [1:0] ack_sync;
    reg       ack_seen;

    always @(posedge clk) ack_sync <= {ack_sync[0], snap_ack};
    // snap_req toggles; the snapshot is valid once the synced ack equals the request
    wire ack_match = (ack_sync[1] == snap_req);

    localparam [2:0] S_IDLE = 3'd0, S_SWAP = 3'd1, S_SNAP = 3'd2, S_SEND = 3'd3, S_WAIT = 3'd4, S_GAP = 3'd5;
    reg [2:0] st;
    reg [6:0] bi;        // byte index 0..99
    reg       due;       // a window ended while a packet was still going out

    // byte selection (registered one cycle before use)
    wire [6:0]  mi      = bi - 7'd20;
    wire [4:0]  m_word  = mi[6:2];
    wire [1:0]  m_byte  = mi[1:0];
    wire [15:0] cnt_w   = snap_counters[16 * ((bi - 7'd8) >> 1) +: 16];

    reg [7:0] cur;
    always @(*) begin
        m_rd_idx = m_word;
        case (bi)
            7'd0:  cur = 8'hA5;
            7'd1:  cur = 8'h5A;
            7'd2:  cur = 8'd2;
            7'd3:  cur = seq;
            7'd4:  cur = wr_s;
            7'd5:  cur = flags0_s;
            7'd6:  cur = flags1_s;
            7'd7:  cur = 8'd0;
            default: begin
                if (bi < 7'd20)      cur = bi[0] ? cnt_w[7:0] : cnt_w[15:8];
                else case (m_byte)
                    2'd0: cur = m_rd_data[31:24];
                    2'd1: cur = m_rd_data[23:16];
                    2'd2: cur = m_rd_data[15:8];
                    default: cur = m_rd_data[7:0];
                endcase
            end
        endcase
    end
    reg [7:0] cur_r;
    always @(posedge clk) cur_r <= cur;

    always @(posedge clk) begin
        tx_new      <= 1'b0;
        overrun_clr <= 1'b0;
        if (rst) begin
            wcnt <= {WB{1'b0}}; seq <= 8'd0; st <= S_IDLE; bi <= 7'd0; due <= 1'b0;
            m_swap <= 1'b0; snap_req <= 1'b0; flags0_s <= 8'd0; flags1_s <= 8'd0; wr_s <= 8'd0;
        end else begin
            wcnt <= wcnt + 1'b1;
            if (&wcnt) due <= 1'b1;
            case (st)
                S_IDLE: if (due) begin
                            due    <= 1'b0;
                            m_swap <= 1'b1;
                            st     <= S_SWAP;
                        end
                S_SWAP: if (m_swapped) begin
                            m_swap   <= 1'b0;
                            snap_req <= ~snap_req;
                            flags0_s <= flags0;
                            flags1_s <= {flags1[7:3], overrun, flags1[1:0]};
                            overrun_clr <= 1'b1;
                            wr_s     <= wr_count;
                            st       <= S_SNAP;
                        end
                S_SNAP: if (ack_match) begin
                            bi <= 7'd0;
                            st <= S_GAP;
                        end
                S_WAIT: if (!tx_busy) begin
                            tx_data <= cur_r;
                            tx_new  <= 1'b1;
                            bi      <= bi + 7'd1;
                            st      <= S_GAP;
                        end
                S_GAP:  begin
                            if (bi == NBYTES) begin st <= S_IDLE; seq <= seq + 8'd1; end
                            else st <= S_WAIT;
                        end
                default: st <= S_IDLE;
            endcase
        end
    end

endmodule
