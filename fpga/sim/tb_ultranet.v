// Top-level testbench: two Ultranet lanes with different clock offsets into
// ultranet_top, TDM outputs checked slot by slot.
//
//   lane 0: +200 ppm source   (UI 40682 ps)
//   lane 1: -150 ppm source   (UI 40696 ps)
//   FPGA clock 150 MHz (6667 ps period, ~ -50 ppm)

`timescale 1ps / 1ps

module tb_ultranet;

    reg clk = 1'b0;
    always #3333.5 clk = ~clk;      // 6667 ps period

    reg rst_n = 1'b0;
    reg avr_busy = 1'b0;            // AVR flow control: toggles after every byte it took
    wire avr_rx;

    wire [7:0] led;
    wire [1:0] aes_in, tdm_bclk, tdm_fs, tdm_sd;

    wire [191:0] h0_0, h1_0, h2_0, h0_1, h1_1, h2_1;
    wire [31:0]  groups0, groups1, frames0, frames1, errors0, errors1;

    aes3_gen #(.UI_PS(40682)) gen0 (.ext_audio(192'd0), .dout(aes_in[0]), .hist0(h0_0), .hist1(h1_0), .hist2(h2_0), .groups(groups0));
    aes3_gen #(.UI_PS(40696)) gen1 (.ext_audio(192'd0), .dout(aes_in[1]), .hist0(h0_1), .hist1(h1_1), .hist2(h2_1), .groups(groups1));

    ultranet_top dut (
        .clk(clk), .rst_n(rst_n), .led(led),
        .cclk(1'b1), .spi_miso(), .spi_ss(1'b1), .spi_mosi(1'b0), .spi_sck(1'b0),
        .spi_channel(), .avr_tx(1'b1), .avr_rx(avr_rx), .avr_rx_busy(avr_busy),
        .aes_in(aes_in), .tdm_bclk(tdm_bclk), .tdm_fs(tdm_fs), .tdm_sd(tdm_sd),
        .i2s_bclk(), .i2s_lrck(), .i2s_din()
    );

    reg check_en = 1'b0;

    tdm_mon #(.DATA_DELAY(1), .NAME("lane0")) mon0 (
        .bclk(tdm_bclk[0]), .fs(tdm_fs[0]), .sd(tdm_sd[0]),
        .hist0(h0_0), .hist1(h1_0), .hist2(h2_0), .check_en(check_en),
        .frames(frames0), .errors(errors0));
    tdm_mon #(.DATA_DELAY(1), .NAME("lane1")) mon1 (
        .bclk(tdm_bclk[1]), .fs(tdm_fs[1]), .sd(tdm_sd[1]),
        .hist0(h0_1), .hist1(h1_1), .hist2(h2_1), .check_en(check_en),
        .frames(frames1), .errors(errors1));

    // diagnostic UART (diag_uart.v): collect the bytes, check the packets at the end
    localparam integer BIT_PS = 2_000_000;      // 500 kbaud
    reg [7:0] rxbuf [0:4095];
    integer   rxn = 0;
    reg [7:0] rb;
    integer   ri;
    always @(negedge avr_rx) begin
        if (avr_rx === 1'b0) begin
            #(BIT_PS + BIT_PS / 2);
            for (ri = 0; ri < 8; ri = ri + 1) begin rb[ri] = avr_rx; #(BIT_PS); end
            rxbuf[rxn] = rb;
            rxn = rxn + 1;
            #(BIT_PS / 4) avr_busy = ~avr_busy;      // the AVR acknowledges the byte
        end
    end

    // packets are 90 bytes: A5 5A, 32 x u16 histogram, errs, subframes, groups,
    // 8 x u16 activity, flags, seq. The window is 2^19 clocks = 3.5 ms.
    integer pk, pkts = 0, diag_fails = 0, pi;
    task check_diag;
        integer groups, seq0, act0;
        begin
            pi = 0;
            while (pi + 90 <= rxn) begin
                if (rxbuf[pi] != 8'hA5 || rxbuf[pi + 1] != 8'h5A) begin
                    $display("FAIL: diag packet %0d at byte %0d: bad sync %02x %02x", pkts, pi, rxbuf[pi], rxbuf[pi + 1]);
                    diag_fails = diag_fails + 1;
                    pi = pi + 1;
                end else begin
                    groups = {rxbuf[pi + 70], rxbuf[pi + 71]};
                    act0   = {rxbuf[pi + 72], rxbuf[pi + 73]};
                    if (pkts == 0) seq0 = rxbuf[pi + 89];
                    else if (rxbuf[pi + 89] != ((seq0 + pkts) & 8'hff)) begin
                        $display("FAIL: diag packet %0d: seq %0d, expected %0d", pkts, rxbuf[pi + 89], (seq0 + pkts) & 8'hff);
                        diag_fails = diag_fails + 1;
                    end
                    // 3.5 ms at 48 kHz = 168 groups once locked; the first window may be short
                    if (pkts > 0 && (groups < 160 || groups > 176)) begin
                        $display("FAIL: diag packet %0d: %0d groups in the window, expected ~168", pkts, groups);
                        diag_fails = diag_fails + 1;
                    end
                    $display("diag packet %0d: seq %0d errs %0d subframes %0d groups %0d act0 %0d flags %02x",
                             pkts, rxbuf[pi + 89], {rxbuf[pi + 66], rxbuf[pi + 67]}, {rxbuf[pi + 68], rxbuf[pi + 69]},
                             groups, act0, rxbuf[pi + 88]);
                    pkts = pkts + 1;
                    pi = pi + 90;
                end
            end
            if (pkts < 2) begin
                $display("FAIL: only %0d diag packets (%0d bytes) received", pkts, rxn);
                diag_fails = diag_fails + 1;
            end
        end
    endtask

    // report lock events
    always @(posedge led[0]) $display("%0t lane0 rx locked", $time);
    always @(posedge led[1]) $display("%0t lane0 dpll locked", $time);
    always @(posedge led[4]) $display("%0t lane1 rx locked", $time);
    always @(posedge led[5]) $display("%0t lane1 dpll locked", $time);
    always @(negedge led[0]) $display("%0t lane0 rx LOST lock", $time);
    always @(negedge led[1]) $display("%0t lane0 dpll LOST lock", $time);

    // measure the TDM bit clock frequency over 1 ms at the end
    integer bclk_edges = 0, fs_edges = 0;
    always @(posedge tdm_bclk[0]) bclk_edges = bclk_edges + 1;
    always @(posedge tdm_fs[0])   fs_edges   = fs_edges + 1;

    integer f0_start, f1_start, e_start;
    initial begin
        #200_000 rst_n = 1'b1;

        // let both DPLLs settle
        #8_000_000_000;      // 8 ms
        $display("%0t settle done: groups %0d/%0d frames %0d/%0d fs edges %0d led=%b",
                 $time, groups0, groups1, frames0, frames1, fs_edges, led);
        if (!led[0] || !led[1] || !led[4] || !led[5]) begin
            $display("FAIL: not locked after 8 ms (led=%b)", led);
            $finish;
        end

        check_en = 1'b1;
        f0_start = frames0; f1_start = frames1;
        e_start  = bclk_edges;
        #1_000_000_000;      // 1 ms of checking
        $display("lane0 bclk over 1 ms: %0d edges (expect ~12288 +200 ppm = 12290)", bclk_edges - e_start);
        $display("checked frames: lane0 %0d lane1 %0d  errors: lane0 %0d lane1 %0d",
                 frames0 - f0_start, frames1 - f1_start, errors0, errors1);
        check_diag;
        if (errors0 == 0 && errors1 == 0 && (frames0 - f0_start) >= 45 && (frames1 - f1_start) >= 45 && diag_fails == 0)
            $display("PASS");
        else
            $display("FAIL");
        $finish;
    end

`ifdef DUMP
    initial begin
        $dumpfile("tb_ultranet.vcd");
        $dumpvars(0, tb_ultranet);
    end
`endif

endmodule
