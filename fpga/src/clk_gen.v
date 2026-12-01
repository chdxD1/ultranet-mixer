// System clocks from the 50 MHz Mojo oscillator.
// Spartan-6 PLL_BASE: VCO = 50 * 12 = 600 MHz,
//   CLKOUT0 = 600 / 4  = 150 MHz  (AES3 decoders, TDM/I2S clock generation)
//   CLKOUT1 = 600 / 12 =  50 MHz  (mixer engine, host UART)
// In simulation (-DSIM) the testbench drives 150 MHz and the 50 MHz clock
// is derived by division.

`timescale 1ns / 1ps

module clk_gen (
    input  wire clk_in,     // 50 MHz
    output wire clk_out,    // 150 MHz
    output wire clk_slow,   // 50 MHz, phase related
    output wire locked
);

`ifdef SIM
    assign clk_out = clk_in;
    assign locked  = 1'b1;
    // 1 of 3 fast periods high, edges on the fast negedge so that the two
    // domains never switch in the same simulation time step
    reg [1:0] div = 2'd0;
    always @(negedge clk_in) div <= (div == 2'd2) ? 2'd0 : div + 2'd1;
    assign clk_slow = (div == 2'd0);
`else
    wire clkfb, clk0, clk1;

    PLL_BASE #(
        .BANDWIDTH          ("OPTIMIZED"),
        .CLK_FEEDBACK       ("CLKFBOUT"),
        .COMPENSATION       ("INTERNAL"),
        .DIVCLK_DIVIDE      (1),
        .CLKFBOUT_MULT      (12),
        .CLKFBOUT_PHASE     (0.000),
        .CLKOUT0_DIVIDE     (4),
        .CLKOUT0_PHASE      (0.000),
        .CLKOUT0_DUTY_CYCLE (0.500),
        .CLKOUT1_DIVIDE     (12),
        .CLKOUT1_PHASE      (0.000),
        .CLKOUT1_DUTY_CYCLE (0.500),
        .CLKIN_PERIOD       (20.000),
        .REF_JITTER         (0.010)
    ) pll (
        .CLKFBOUT (clkfb),
        .CLKOUT0  (clk0),
        .CLKOUT1  (clk1),
        .CLKOUT2  (),
        .CLKOUT3  (),
        .CLKOUT4  (),
        .CLKOUT5  (),
        .LOCKED   (locked),
        .CLKFBIN  (clkfb),
        .CLKIN    (clk_in),
        .RST      (1'b0)
    );

    BUFG bufg_clk  (.I(clk0), .O(clk_out));
    BUFG bufg_slow (.I(clk1), .O(clk_slow));
`endif

endmodule
