// MIXER build testbench: two Ultranet lanes with constant samples, the host
// link driven like the AVR would (500 kbaud), I2S output decoded and
// compared with the expected mix; status packets parsed.
//
//   lane 0 ch c (0..7):  raw = (c+1) << 16          (24-bit, id bits zero)
//   lane 1 ch c (8..15): raw = -((c+1) << 16)
//
// Phase 1: defaults + gin[0] = 2.0, gl[1] = 0.5, fast gain smoothing
//          -> L = (2*1 + 0.5*2 + 3+5+7 - 9-11-13-15) << 16 = -30 << 16,
//             R = (2+4+6+8 - 10-12-14-16) << 16         = -32 << 16
// Phase 2: EQ band 0: B0 = 0.25, A1 = 0.5 -> DC gain 0.5
// Phase 3: compressor table entry for the detector bucket = 0.5 -> another 0.5
// Then: check the last status packet (flags, write count, meters).

`timescale 1ps / 1ps

module tb_mixer;

    reg clk = 1'b0;
    always #3333.5 clk = ~clk;      // 150 MHz

    reg rst_n = 1'b0;
    reg avr_tx = 1'b1;              // host -> FPGA serial
    reg avr_busy = 1'b0;            // AVR flow control: toggles after every byte it took
    wire avr_rx;                    // FPGA -> host
    wire [7:0] led;
    wire [1:0] aes_in, tdm_bclk, tdm_fs, tdm_sd;
    wire i2s_bclk, i2s_lrck, i2s_din;

    // constant audio
    reg [191:0] audio0, audio1;
    integer c;
    initial begin
        for (c = 0; c < 8; c = c + 1) begin
            audio0[24*c +: 24] = (c + 1) << 16;
            audio1[24*c +: 24] = -((c + 9) << 16);
        end
    end

    wire [191:0] h0, h1, h2, g0, g1, g2;
    wire [31:0] groups0, groups1;
    aes3_gen #(.UI_PS(40682), .EXT(1)) gen0 (.ext_audio(audio0), .dout(aes_in[0]), .hist0(h0), .hist1(h1), .hist2(h2), .groups(groups0));
    aes3_gen #(.UI_PS(40684), .EXT(1)) gen1 (.ext_audio(audio1), .dout(aes_in[1]), .hist0(g0), .hist1(g1), .hist2(g2), .groups(groups1));

    ultranet_top dut (
        .clk(clk), .rst_n(rst_n), .led(led),
        .cclk(1'b1), .spi_miso(), .spi_ss(1'b1), .spi_mosi(1'b0), .spi_sck(1'b0),
        .spi_channel(), .avr_tx(avr_tx), .avr_rx(avr_rx), .avr_rx_busy(avr_busy),
        .aes_in(aes_in), .tdm_bclk(tdm_bclk), .tdm_fs(tdm_fs), .tdm_sd(tdm_sd),
        .i2s_bclk(i2s_bclk), .i2s_lrck(i2s_lrck), .i2s_din(i2s_din)
    );

    wire [23:0] out_l, out_r;
    wire [31:0] frames;
    i2s_mon mon (.bclk(i2s_bclk), .lrck(i2s_lrck), .sd(i2s_din), .left(out_l), .right(out_r), .frames(frames));

    // ------------------------------------------------------------------
    // host UART model, 500 kbaud
    // ------------------------------------------------------------------
    localparam integer BIT_PS = 2_000_000;

    task uart_byte;
        input [7:0] b;
        integer i;
        begin
            avr_tx = 1'b0; #(BIT_PS);
            for (i = 0; i < 8; i = i + 1) begin avr_tx = b[i]; #(BIT_PS); end
            avr_tx = 1'b1; #(BIT_PS);
        end
    endtask

    integer writes = 0;
    task coef_write;
        input [15:0] addr;
        input [31:0] data;
        reg [7:0] ck;
        begin
            ck = addr[15:8] ^ addr[7:0] ^ data[31:24] ^ data[23:16] ^ data[15:8] ^ data[7:0];
            uart_byte(8'hC3);
            uart_byte(addr[15:8]); uart_byte(addr[7:0]);
            uart_byte(data[31:24]); uart_byte(data[23:16]); uart_byte(data[15:8]); uart_byte(data[7:0]);
            uart_byte(ck);
            writes = writes + 1;
            #(2 * BIT_PS);
        end
    endtask

    // receiver: bytes from the FPGA into a buffer, packets parsed at the end
    reg [7:0] rxbuf [0:65535];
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

    // ------------------------------------------------------------------
    // expectations
    // ------------------------------------------------------------------
    function integer q824;          // 24-bit raw -> 8.24 integer
        input [23:0] raw;
        begin
            q824 = $signed({{8{raw[23]}}, raw}) * 2;
        end
    endfunction

    function [7:0] bucket;          // PROTOCOL.md detector bucket of an 8.24 word
        input [31:0] e;
        integer p;
        reg [31:0] norm;
        begin
            p = 0;
            for (ri = 0; ri < 32; ri = ri + 1) if (e[ri]) p = ri;
            norm = e << (31 - p);
            bucket = (e == 0) ? 8'd0 : {p[4:0], norm[30:28]};
        end
    endfunction

    integer exp_l, exp_r, got_l, got_r, tol, fails = 0;
    task check_out;
        input [127:0] name;
        input integer el, er, t;
        begin
            got_l = $signed(out_l); got_r = $signed(out_r);
            if (got_l > el + t || got_l < el - t || got_r > er + t || got_r < er - t) begin
                $display("FAIL %0s: out L %0d R %0d, expected %0d %0d (+-%0d)", name, got_l, got_r, el, er, t);
                fails = fails + 1;
            end else
                $display("ok   %0s: out L %0d R %0d (expected %0d %0d)", name, got_l, got_r, el, er);
        end
    endtask

    // status packet fields
    integer pk, k, found;
    reg [7:0]  p_ver, p_seq, p_wr, p_f0, p_f1;
    reg [31:0] p_m [0:19];
    reg [15:0] p_cnt [0:5];

    integer idx;
    reg signed [63:0] l_sum, r_sum, ms_q;
    initial begin
        #200_000 rst_n = 1'b1;
        $display("waiting for lock ...");
        wait (led[0] && led[1] && led[2]);
        $display("%0t: both lanes and the I2S clock locked (led=%b)", $time, led);

        // ---- phase 1
        coef_write(16'h0000, 32'h02000000);     // gin[0] = 2.0
        coef_write(16'h0011, 32'h00800000);     // gl[1]  = 0.5
        coef_write(16'h0062, 32'h00800000);     // gatt   = 0.5
        coef_write(16'h0063, 32'h00800000);     // grel   = 0.5
        coef_write(16'h0060, 32'h00800000);     // att    = 0.5 (detector, for phase 3)
        coef_write(16'h0061, 32'h00800000);     // rel    = 0.5
        #2_000_000_000;                          // 2 ms
        exp_l = -30 << 16; exp_r = -32 << 16;
        check_out("phase1 mix", exp_l, exp_r, 1);

        // ---- phase 2: EQ band 0 one-pole, DC gain 0.5, written atomically via stage + commit
        coef_write(16'h0080, 32'h00400000);     // stage[0] = B0 = 0.25
        coef_write(16'h0081, 32'h00000000);     // B1
        coef_write(16'h0082, 32'h00000000);     // B2
        coef_write(16'h0083, 32'h00800000);     // A1 = 0.5
        coef_write(16'h0084, 32'h00000000);     // A2
        coef_write(16'h00A0, 32'h00050040);     // commit 5 words to 0x040
        #2_000_000_000;
        exp_l = -15 << 16; exp_r = -16 << 16;
        check_out("phase2 eq", exp_l, exp_r, 3);

        // ---- phase 3: compressor table around the expected bucket = 0.5
        l_sum = q824(exp_l[23:0]); r_sum = q824(exp_r[23:0]);
        ms_q = ((l_sum * l_sum) + (r_sum * r_sum)) >>> 24;           // 8.24 of L^2 + R^2
        idx = bucket(ms_q[31:0]);
        $display("detector: ms = %0d (8.24) -> bucket %0d", ms_q, idx);
        coef_write(16'h0100 + idx - 1, 32'h00800000);
        coef_write(16'h0100 + idx,     32'h00800000);
        coef_write(16'h0100 + idx + 1, 32'h00800000);
        #2_500_000_000;
        exp_l = (-15 << 16) / 2; exp_r = (-16 << 16) / 2;
        check_out("phase3 comp", exp_l, exp_r, 4);

        // ---- status packets: take the last complete one (windows are 1.3 ms in SIM)
        #4_000_000_000;
        found = -1;
        for (pk = 0; pk + 100 <= rxn; pk = pk + 1)
            if (rxbuf[pk] == 8'hA5 && rxbuf[pk + 1] == 8'h5A && rxbuf[pk + 2] == 8'd2) found = pk;
        if (found < 0) begin
            $display("FAIL: no status packet (%0d bytes received)", rxn);
            fails = fails + 1;
        end else begin
            p_ver = rxbuf[found + 2]; p_seq = rxbuf[found + 3]; p_wr = rxbuf[found + 4];
            p_f0 = rxbuf[found + 5]; p_f1 = rxbuf[found + 6];
            for (k = 0; k < 6; k = k + 1)
                p_cnt[k] = {rxbuf[found + 8 + 2 * k], rxbuf[found + 9 + 2 * k]};
            for (k = 0; k < 20; k = k + 1)
                p_m[k] = {rxbuf[found + 20 + 4 * k], rxbuf[found + 21 + 4 * k], rxbuf[found + 22 + 4 * k], rxbuf[found + 23 + 4 * k]};
            $display("status: %0d bytes, packet at %0d seq %0d wr_count %0d flags0 %b flags1 %b", rxn, found, p_seq, p_wr, p_f0, p_f1);
            $display("        counters lane0 err/sf/fr %0d/%0d/%0d lane1 %0d/%0d/%0d",
                     p_cnt[0], p_cnt[1], p_cnt[2], p_cnt[3], p_cnt[4], p_cnt[5]);
            $display("        meters ch0..3 %h %h %h %h  ch8 %h  outL %h outR %h  gain %h env %h",
                     p_m[0], p_m[1], p_m[2], p_m[3], p_m[8], p_m[16], p_m[17], p_m[18], p_m[19]);
            if (p_wr != writes[7:0]) begin $display("FAIL: wr_count %0d, sent %0d", p_wr, writes); fails = fails + 1; end
            if (p_f0[2:0] != 3'b111) begin $display("FAIL: lock flags %b", p_f0); fails = fails + 1; end
            if (p_f1[2]) begin $display("FAIL: engine overrun flagged"); fails = fails + 1; end
            if (p_m[0] != 32'h00040000) begin $display("FAIL: meter ch0 %h, expected 00040000 (2.0 * (1<<16) in 8.24)", p_m[0]); fails = fails + 1; end
            if (p_m[1] != 32'h00040000) begin $display("FAIL: meter ch1 %h, expected 00040000", p_m[1]); fails = fails + 1; end
            if (p_m[8] != 32'h00120000) begin $display("FAIL: meter ch8 %h, expected 00120000 (|-9<<16| * 2)", p_m[8]); fails = fails + 1; end
            if ($signed(p_m[16]) > (-exp_l) * 2 + 8 || $signed(p_m[16]) < (-exp_l) * 2 - 8) begin
                $display("FAIL: meter outL %h, expected about %h", p_m[16], (-exp_l) * 2); fails = fails + 1; end
            if (p_m[18] < 32'h007F0000 || p_m[18] > 32'h00810000) begin $display("FAIL: comp gain %h, expected ~0.5", p_m[18]); fails = fails + 1; end
            if (p_cnt[2] == 0 || p_cnt[5] == 0) begin $display("FAIL: frame counters zero"); fails = fails + 1; end
        end

        if (fails == 0) $display("PASS");
        else            $display("FAIL (%0d)", fails);
        $finish;
    end

    // safety net
    initial begin
        #40_000_000_000;
        $display("FAIL: timeout (led=%b)", led);
        $finish;
    end

`ifdef DUMP
    initial begin
        $dumpfile("tb_mixer.vcd");
        $dumpvars(0, tb_mixer);
    end
`endif

endmodule
