// Mojo V3 top level: two Ultranet pairs in.
//
// Two builds, selected with the MIXER / DIAG_LEDS macros (make MODE=mixer / MODE=tdm):
//
// MIXER (default): the 16 channels are mixed on the FPGA (mixer_engine.v)
//   and leave as I2S for a PCM5102A on i2s_* (and, mirrored, on the lane-0
//   TDM pins). Coefficients come in and status/meters go out over the AVR
//   serial bridge, see PROTOCOL.md. The ADAU1466 is not needed.
//
// TDM: each lane leaves as its own TDM8 stream for an ADAU1466 (two serial
//   input ports, both through the ASRCs); a diagnostics stream from lane 0
//   goes to the PC (diag_uart.v, tools/mojo_diag.py).
//
//   aes_in[n]   : AES3 pair n after the MAX3280E line receiver (3.3 V logic)
//   tdm_bclk[n] : 12.288 MHz bit clock, locked to pair n (TDM build)
//   tdm_fs[n]   : 48 kHz frame sync pulse
//   tdm_sd[n]   : 8 x 32-bit slots, channels 1..8 of pair n
//   i2s_*       : 64 fs I2S, 24 bit, locked to the reference lane (MIXER build)
//
// Clocks: 150 MHz for the decoders and the bit clock NCO, 50 MHz for the
// mixer engine and the host UART. Crossings use toggle synchronisers with
// data that is stable for a whole frame.
//
// LEDs (MIXER build):
//       0 rx0 locked, 1 rx1 locked, 2 i2s clock locked, 3 lane0 signal,
//       4 engine overrun, 5 coefficient write seen, 6 lane0 error, 7 heartbeat.
// LEDs (TDM build):
//       0 rx0 locked, 1 dpll0 locked, 2 rx0 group error,
//       4 rx1 locked, 5 dpll1 locked, 6 rx1 group error, 7 heartbeat.
// LEDs (TDM build with DIAG_LEDS, lane 0 only):
//       0 rx locked, 1 dpll locked, 2 id sequence error, 3 parity error,
//       4 edges arriving, 5 preambles seen, 6 decode errors, 7 heartbeat.

`timescale 1ns / 1ps


module ultranet_top (
    input  wire       clk,          // 50 MHz
    input  wire       rst_n,        // button, active low
    output wire [7:0] led,

    // Mojo AVR interface
    input  wire       cclk,
    output wire       spi_miso,
    input  wire       spi_ss,
    input  wire       spi_mosi,
    input  wire       spi_sck,
    output wire [3:0] spi_channel,
    input  wire       avr_tx,       // AVR -> FPGA serial
    output wire       avr_rx,       // FPGA -> AVR serial
    input  wire       avr_rx_busy,

    // Ultranet
    input  wire [1:0] aes_in,
    output wire [1:0] tdm_bclk,
    output wire [1:0] tdm_fs,
    output wire [1:0] tdm_sd,

    // I2S out (MIXER build)
    output wire       i2s_bclk,
    output wire       i2s_lrck,
    output wire       i2s_din
);

    localparam integer CLK_HZ  = 150_000_000;
    localparam integer SLOW_HZ =  50_000_000;

    // ------------------------------------------------------------------
    // Clocks and resets
    // ------------------------------------------------------------------
    wire sys_clk, slow_clk, pll_locked;
    clk_gen u_clk (.clk_in(clk), .clk_out(sys_clk), .clk_slow(slow_clk), .locked(pll_locked));

    reg [2:0] rst_sync = 3'b111;
    always @(posedge sys_clk)
        rst_sync <= {rst_sync[1:0], (~rst_n | ~pll_locked)};
    wire rst = rst_sync[2];

    reg [2:0] rst_sync_s = 3'b111;
    always @(posedge slow_clk)
        rst_sync_s <= {rst_sync_s[1:0], (~rst_n | ~pll_locked)};
    wire rst_s = rst_sync_s[2];

    // ------------------------------------------------------------------
    // Two identical decoders
    // ------------------------------------------------------------------
    wire [1:0] rx_locked, seq_err, par_err;
    wire [1:0] dbg_signal, dbg_pre, dbg_err, dbg_pulse_valid, sf_strobe, frame_strobe;
    wire [191:0] frame_data_lane [0:1];
    wire [7:0] dbg_pulse_cnt [0:1];

    genvar n;
    generate
        for (n = 0; n < 2; n = n + 1) begin : lane
            wire         sf_valid, sf_v, sf_u, sf_c, sf_p, sf_perr, sf_b, sf_z;
            wire [23:0]  sf_audio;

            aes3_rx #(.CLK_HZ(CLK_HZ), .FS_HZ(192_000)) u_rx (
                .clk(sys_clk), .rst(rst), .din(aes_in[n]),
                .sf_valid(sf_valid), .sf_audio(sf_audio),
                .sf_v(sf_v), .sf_u(sf_u), .sf_c(sf_c), .sf_p(sf_p), .sf_perr(sf_perr),
                .sf_b(sf_b), .sf_z(sf_z), .locked(rx_locked[n]),
                .dbg_signal(dbg_signal[n]), .dbg_pre(dbg_pre[n]), .dbg_err(dbg_err[n]),
                .dbg_pulse_valid(dbg_pulse_valid[n]), .dbg_pulse_cnt(dbg_pulse_cnt[n])
            );

            ultranet_demux #(.STRIP_ID_BITS(1)) u_demux (
                .clk(sys_clk), .rst(rst),
                .sf_valid(sf_valid), .sf_audio(sf_audio), .sf_b(sf_b), .sf_perr(sf_perr),
                .rx_locked(rx_locked[n]),
                .frame_valid(frame_strobe[n]), .frame_data(frame_data_lane[n]),
                .seq_err(seq_err[n]), .par_err(par_err[n])
            );

            assign sf_strobe[n] = sf_valid;
        end
    endgenerate

    // heartbeat
    reg [26:0] beat = 27'd0;
    always @(posedge sys_clk) beat <= beat + 27'd1;

    // UART between AVR bridge and whichever domain owns it
    wire [7:0] tx_data, rx_data;
    wire       tx_new, tx_busy, rx_new;

`ifdef MIXER
    // ==================================================================
    // MIXER build
    // ==================================================================

    // ---- 150 MHz: reference lane, frame hand-off, I2S clock ----------
    wire ref_lane   = ~rx_locked[0] & rx_locked[1];
    wire ref_strobe = ref_lane ? frame_strobe[1] : frame_strobe[0];
    wire any_lock   = |rx_locked;

    reg [383:0] mix_in = 384'd0;      // ch0..7 lane 0, ch8..15 lane 1
    reg         frame_tgl = 1'b0;
    always @(posedge sys_clk) begin
        if (ref_strobe) begin
            mix_in    <= { rx_locked[1] ? frame_data_lane[1] : 192'd0,
                           rx_locked[0] ? frame_data_lane[0] : 192'd0 };
            frame_tgl <= ~frame_tgl;
        end
    end

    // mixed samples back into the fast domain for the I2S shifter
    wire [23:0] out_l, out_r;
    wire        out_tgl;
    reg  [2:0]  out_sync = 3'b000;
    reg  [191:0] i2s_data = 192'd0;
    always @(posedge sys_clk) begin
        out_sync <= {out_sync[1:0], out_tgl};
        if (out_sync[2] ^ out_sync[1])
            i2s_data[47:0] <= {out_r, out_l};
    end

    wire dpll_locked;
    tdm_tx #(.CLK_HZ(CLK_HZ), .BCLK_HZ(3_072_000), .SLOTS(2), .I2S(1), .DATA_DELAY(1), .TARGET_LEAD(2)) u_i2s (
        .clk(sys_clk), .rst(rst),
        .ref_strobe(ref_strobe), .frame_data(i2s_data), .mute(~any_lock),
        .bclk(i2s_bclk), .fs(i2s_lrck), .sdata(i2s_din),
        .dpll_locked(dpll_locked)
    );
    assign tdm_bclk = {1'b0, i2s_bclk};
    assign tdm_fs   = {1'b0, i2s_lrck};
    assign tdm_sd   = {1'b0, i2s_din};

    // ---- counters snapshot (150 MHz side) ----------------------------
    wire        snap_req, snap_ack;
    wire [95:0] snap_counters;
    fast_status u_fast (
        .clk(sys_clk), .rst(rst),
        .err_strobe(dbg_err), .sf_strobe(sf_strobe), .frame_strobe(frame_strobe),
        .snap_req(snap_req), .snap_ack(snap_ack), .snap_counters(snap_counters)
    );

    // ---- 50 MHz: engine, host link ------------------------------------
    reg [2:0] ft_sync = 3'b000;
    always @(posedge slow_clk) ft_sync <= {ft_sync[1:0], frame_tgl};
    wire start = ft_sync[2] ^ ft_sync[1];

    wire        cw_en;
    wire [8:0]  cw_addr;
    wire [31:0] cw_data;
    wire [7:0]  wr_count, bad_count;
    wire        m_swap, m_swapped, overrun, overrun_clr;
    wire [4:0]  m_rd_idx;
    wire [31:0] m_rd_data;
    wire        eng_busy;

    mixer_engine u_eng (
        .clk(slow_clk), .rst(rst_s),
        .start_i(start), .mix_in(mix_in),
        .cw_en(cw_en), .cw_addr(cw_addr), .cw_data(cw_data),
        .out_l(out_l), .out_r(out_r), .out_tgl(out_tgl),
        .m_swap(m_swap), .m_swapped(m_swapped), .m_rd_idx(m_rd_idx), .m_rd_data(m_rd_data),
        .busy(eng_busy), .overrun(overrun), .overrun_clr(overrun_clr)
    );

    ctrl_rx #(.TIMEOUT(SLOW_HZ / 100)) u_ctrl (
        .clk(slow_clk), .rst(rst_s),
        .rx_data(rx_data), .rx_new(rx_new),
        .cw_en(cw_en), .cw_addr(cw_addr), .cw_data(cw_data),
        .wr_count(wr_count), .bad_count(bad_count)
    );

    wire [7:0] flags0 = {ref_lane, seq_err[1], seq_err[0], dbg_signal[1], dbg_signal[0], dpll_locked, rx_locked[1], rx_locked[0]};
    wire [7:0] flags1 = {5'd0, 1'b0, par_err[1], par_err[0]};

    status_uart #(.WINDOW_BITS(20)) u_status (
        .clk(slow_clk), .rst(rst_s),
        .m_swap(m_swap), .m_swapped(m_swapped), .m_rd_idx(m_rd_idx), .m_rd_data(m_rd_data),
        .overrun(overrun), .overrun_clr(overrun_clr),
        .snap_req(snap_req), .snap_ack(snap_ack), .snap_counters(snap_counters),
        .flags0(flags0), .flags1(flags1), .wr_count(wr_count),
        .tx_data(tx_data), .tx_new(tx_new), .tx_busy(tx_busy)
    );

    avr_interface #(.CLK_RATE(SLOW_HZ), .SERIAL_BAUD_RATE(500000)) u_avr (
        .clk(slow_clk), .rst(rst_s), .cclk(cclk),
        .spi_miso(spi_miso), .spi_mosi(spi_mosi), .spi_sck(spi_sck), .spi_ss(spi_ss),
        .spi_channel(spi_channel),
        .tx(avr_rx), .rx(avr_tx),
        .channel(4'hF), .new_sample(), .sample(), .sample_channel(),
        .tx_data(tx_data), .new_tx_data(tx_new), .tx_busy(tx_busy), .tx_block(avr_rx_busy),
        .rx_data(rx_data), .new_rx_data(rx_new)
    );

    // LEDs
    reg [21:0] wr_stretch = 22'd0, err_stretch = 22'd0;
    always @(posedge slow_clk) begin
        if (cw_en)               wr_stretch <= 22'h3fffff;
        else if (wr_stretch)     wr_stretch <= wr_stretch - 22'd1;
    end
    always @(posedge sys_clk) begin
        if (dbg_err[0])          err_stretch <= 22'h3fffff;
        else if (err_stretch)    err_stretch <= err_stretch - 22'd1;
    end
    assign led = { beat[26], (err_stretch != 0), (wr_stretch != 0), overrun,
                   dbg_signal[0], dpll_locked, rx_locked[1], rx_locked[0] };

`else
    // ==================================================================
    // TDM build (ADAU1466 downstream)
    // ==================================================================
    wire [1:0] dpll_locked;
    generate
        for (n = 0; n < 2; n = n + 1) begin : tdm
            tdm_tx #(.CLK_HZ(CLK_HZ), .BCLK_HZ(12_288_000), .SLOTS(8), .I2S(0), .DATA_DELAY(1), .TARGET_LEAD(4)) u_tx (
                .clk(sys_clk), .rst(rst),
                .ref_strobe(frame_strobe[n]), .frame_data(frame_data_lane[n]), .mute(~rx_locked[n]),
                .bclk(tdm_bclk[n]), .fs(tdm_fs[n]), .sdata(tdm_sd[n]),
                .dpll_locked(dpll_locked[n])
            );
        end
    endgenerate
    assign i2s_bclk = 1'b0;
    assign i2s_lrck = 1'b0;
    assign i2s_din  = 1'b0;

    avr_interface #(.CLK_RATE(CLK_HZ), .SERIAL_BAUD_RATE(500000)) u_avr (
        .clk(sys_clk), .rst(rst), .cclk(cclk),
        .spi_miso(spi_miso), .spi_mosi(spi_mosi), .spi_sck(spi_sck), .spi_ss(spi_ss),
        .spi_channel(spi_channel),
        .tx(avr_rx), .rx(avr_tx),
        .channel(4'hF), .new_sample(), .sample(), .sample_channel(),
        .tx_data(tx_data), .new_tx_data(tx_new), .tx_busy(tx_busy), .tx_block(avr_rx_busy),
        .rx_data(rx_data), .new_rx_data(rx_new)
    );

    wire [7:0] flags0 = {3'b000, par_err[0], seq_err[0], dpll_locked[0], rx_locked[0], dbg_signal[0]};

    diag_uart #(.WINDOW_BITS(19)) u_diag (
        .clk(sys_clk), .rst(rst),
        .pulse_valid(dbg_pulse_valid[0]), .pulse_cnt(dbg_pulse_cnt[0]),
        .err_strobe(dbg_err[0]), .sf_strobe(sf_strobe[0]), .frame_strobe(frame_strobe[0]),
        .frame_data(frame_data_lane[0]),
        .flags(flags0),
        .tx_data(tx_data), .tx_new(tx_new), .tx_busy(tx_busy)
    );

    // stretch one-clock strobes to ~28 ms so they are visible
    reg [21:0] pre_stretch = 22'd0, err_stretch = 22'd0;
    always @(posedge sys_clk) begin
        if (dbg_pre[0])          pre_stretch <= 22'h3fffff;
        else if (pre_stretch)    pre_stretch <= pre_stretch - 22'd1;
        if (dbg_err[0])          err_stretch <= 22'h3fffff;
        else if (err_stretch)    err_stretch <= err_stretch - 22'd1;
    end

`ifdef DIAG_LEDS
    assign led = { beat[26], (err_stretch != 0), (pre_stretch != 0), dbg_signal[0],
                   par_err[0], seq_err[0], dpll_locked[0], rx_locked[0] };
`else
    assign led = { beat[26], seq_err[1], dpll_locked[1], rx_locked[1],
                   1'b0,     seq_err[0], dpll_locked[0], rx_locked[0] };
`endif
`endif

endmodule
