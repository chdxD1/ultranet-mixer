// Microcoded audio engine: 16 in, 2 out, 8.24 fixed point, one multiplier.
//
// Runs one pass of the program in mixer_ucode.vh per 48 kHz frame (start
// pulse). Program and hazard scheduling come from tools/gen_ucode.py; the
// hardware here is a straight pipeline with no interlocks:
//
//   issue (n) : state RAM read ra, coef RAM read rb, WB/LDX write, CIDX
//   n+1       : operands A, B; METER / MSTORE / OUT / ENV1 act on A
//   n+2       : product = A * B (64 bit)
//   n+3       : acc (+)= product, or env[u] += product
//
// Word format 8.24 everywhere (1.0 = 0x01000000), accumulator 24.48,
// saturation on every write-back. Envelope units keep 16.48 so that slow
// one-pole filters (release coefficients ~1e-4) do not stall in a deadband.
//
// Meters: 20 words, double banked. The engine writes bank `bank`, the status
// sender reads the other one through m_rd_*. m_swap (level) swaps banks the
// next time the engine is idle; m_swapped pulses once per swap.

`timescale 1ns / 1ps

module mixer_engine (
    input  wire         clk,
    input  wire         rst,

    input  wire         start_i,        // 1-clock pulse: mix_in holds a new frame
    input  wire [383:0] mix_in,         // 16 x 24-bit two's complement, ch0 in [23:0]

    // coefficient RAM write port (host)
    input  wire         cw_en,
    input  wire [8:0]   cw_addr,
    input  wire [31:0]  cw_data,

    // audio out, 24-bit; out_tgl flips when a new pair is complete
    output reg  [23:0]  out_l,
    output reg  [23:0]  out_r,
    output reg          out_tgl,

    // meters
    input  wire         m_swap,
    output reg          m_swapped,
    input  wire [4:0]   m_rd_idx,
    output wire [31:0]  m_rd_data,

    output reg          busy,
    output reg          overrun,        // sticky: start arrived while busy
    input  wire         overrun_clr
);

    localparam [3:0] OP_NOP = 4'd0, OP_MAC = 4'd1, OP_WB = 4'd2, OP_LDX = 4'd3, OP_METER = 4'd4,
                     OP_MSTORE = 4'd5, OP_OUTL = 4'd6, OP_OUTR = 4'd7, OP_ENV1 = 4'd8, OP_ENV2 = 4'd9,
                     OP_CIDX = 4'd10, OP_END = 4'd15;
    localparam [2:0] A_STATE = 3'd0, A_ONE = 3'd1, A_ENV0 = 3'd2, A_ENV1 = 3'd3, A_DIFF0 = 3'd4, A_DIFF1 = 3'd5;
    localparam [1:0] B_COEF = 2'd0, B_SAME = 2'd1, B_ENV0 = 2'd2, B_ENV1 = 2'd3;

    // ------------------------------------------------------------------
    // Memories
    // ------------------------------------------------------------------
    (* rom_style = "block" *)
    reg [31:0] rom  [0:511];
    (* ram_style = "block" *)
    reg [31:0] coef [0:511];
    (* ram_style = "block" *)
    reg [31:0] sram [0:255];
    reg [31:0] mram [0:63];        // meters, {bank, idx}

    integer k;
    initial begin
        `include "mixer_ucode.vh"
        `include "coef_defaults.vh"
        for (k = 0; k < 256; k = k + 1) sram[k] = 32'd0;
        for (k = 0; k < 64; k = k + 1) mram[k] = 32'd0;
    end

    // ------------------------------------------------------------------
    // Coefficient RAM write port: host writes, plus the atomic-update copier.
    // The host stages up to 32 words at CP_STAGE and then writes
    // {count[7:0] << 16 | target[8:0]} to CP_COMMIT; between two frames the
    // copier moves them to the target (a safeload). A frame that would start
    // during the copy is delayed until it is done (about count + 3 cycles).
    // ------------------------------------------------------------------
    localparam [8:0] CP_STAGE = 9'h080, CP_COMMIT = 9'h0A0;
    reg [31:0] crd;
    reg        cp_pend, cp_active, cp_we;
    reg [5:0]  cp_i;
    reg [7:0]  cp_cnt;
    reg [8:0]  cp_dst, cp_wa;
    reg [31:0] cp_wd;
    wire       cp_rd = cp_active;                       // copier owns the read port while active
    wire [8:0] cp_src = CP_STAGE + {3'd0, cp_i};
    wire       wr_en   = cw_en | cp_we;
    wire [8:0] wr_addr = cp_we ? cp_wa : cw_addr;
    wire [31:0] wr_data = cp_we ? cp_wd : cw_data;

    always @(posedge clk)
        if (wr_en) coef[wr_addr] <= wr_data;

    // frames are delayed while a copy is pending or running, so one frame never
    // sees half of an update
    reg  start_pend;
    wire start = (start_i | start_pend) & ~cp_active & ~cp_pend;
    always @(posedge clk) begin
        cp_we <= 1'b0;
        if (rst) begin
            cp_pend <= 1'b0; cp_active <= 1'b0; cp_i <= 6'd0; cp_cnt <= 8'd0; cp_dst <= 9'd0; start_pend <= 1'b0;
        end else begin
            if (cw_en && cw_addr == CP_COMMIT) begin
                cp_pend <= 1'b1;
                cp_cnt  <= (cw_data[23:16] > 8'd32) ? 8'd32 : cw_data[23:16];
                cp_dst  <= cw_data[8:0];
            end
            if (start_i && !start) start_pend <= 1'b1;
            if (start)             start_pend <= 1'b0;
            if (cp_pend && !cp_active && !busy && !start_i) begin
                cp_active <= 1'b1;
                cp_pend   <= 1'b0;
                cp_i      <= 6'd0;
            end else if (cp_active) begin
                // step i reads stage[i]; step i+1 writes it to dst+i
                cp_i  <= cp_i + 6'd1;
                cp_we <= (cp_i != 6'd0);
                cp_wd <= crd;
                cp_wa <= cp_dst + {3'd0, cp_i - 6'd1};
                if (cp_i == cp_cnt[5:0]) cp_active <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------
    // Sequencer
    // ------------------------------------------------------------------
    reg [8:0]  pc;
    reg [31:0] ins;
    reg        run;                 // fetching
    reg        valid0;              // ins holds an instruction to issue
    reg [2:0]  done_cnt;

    wire [3:0] op0     = valid0 ? ins[3:0] : OP_NOP;
    wire [2:0] a_sel0  = ins[6:4];
    wire [1:0] b_sel0  = ins[8:7];
    wire       load0   = ins[9];
    wire       rb_idx0 = ins[10];
    wire       u0      = ins[11];
    wire [7:0] ra0     = ins[19:12];
    wire [8:0] rb0     = ins[28:20];

    always @(posedge clk) begin
        if (rst) begin
            pc <= 9'd0; run <= 1'b0; valid0 <= 1'b0; busy <= 1'b0; overrun <= 1'b0;
        end else begin
            if (overrun_clr) overrun <= 1'b0;
            if (start) begin
                if (busy) overrun <= 1'b1;
                pc  <= 9'd0;
                run <= 1'b1;
                busy <= 1'b1;
            end else if (run) begin
                pc <= pc + 9'd1;
            end
            ins    <= rom[pc];
            valid0 <= run;
            if (valid0 && op0 == OP_END) begin
                run    <= 1'b0;
                valid0 <= 1'b0;
            end
            // the last pipeline effect of an instruction lands 4 cycles after issue
            if (done_cnt == 3'd0 && !run && !valid0) busy <= 1'b0;
        end
    end

    always @(posedge clk)
        if (rst || run || valid0) done_cnt <= 3'd5;
        else if (done_cnt != 3'd0) done_cnt <= done_cnt - 3'd1;

    // ------------------------------------------------------------------
    // Issue stage (n)
    // ------------------------------------------------------------------
    reg  [63:0] env  [0:1];         // 16.48 envelopes
    wire [31:0] env_hi0 = env[0][55:24];
    wire [31:0] env_hi1 = env[1][55:24];
    reg  [31:0] diff [0:1];
    reg  [1:0]  csel;
    reg  [7:0]  tidx;
    reg  signed [71:0] acc;

    // saturate the 24.48 accumulator to 8.24
    wire [47:0] acc_sh = acc[71:24];
    wire [31:0] acc_sat = (acc_sh[47:31] == {17{acc_sh[31]}}) ? acc_sh[31:0]
                        : (acc_sh[47] ? 32'h80000000 : 32'h7FFFFFFF);

    // 24-bit sample -> 8.24
    wire [23:0] ldx_sample = mix_in[24 * rb0[3:0] +: 24];
    wire [31:0] ldx_word   = {{7{ldx_sample[23]}}, ldx_sample, 1'b0};

    // bucket index of env0: msb position and the three bits below it
    reg  [4:0]  msb;
    integer     j;
    always @(*) begin
        msb = 5'd0;
        for (j = 0; j < 32; j = j + 1)
            if (env_hi0[j]) msb = j[4:0];
    end
    wire [31:0] env_norm = env_hi0 << (5'd31 - msb);
    wire [7:0]  bucket   = (env_hi0 == 32'd0) ? 8'd0 : {msb, env_norm[30:28]};

    // coefficient read address
    wire [8:0] c_addr = rb0 | (rb_idx0 ? {1'b0, tidx} : 9'd0) | ((op0 == OP_ENV2) ? {8'd0, csel[u0]} : 9'd0);

    reg [31:0] srd;
    always @(posedge clk) begin
        srd <= sram[ra0];
        crd <= coef[cp_rd ? cp_src : c_addr];
        if (op0 == OP_LDX) sram[ra0] <= ldx_word;
        if (op0 == OP_WB)  sram[ra0] <= acc_sat;
        if (op0 == OP_CIDX) tidx <= bucket;
    end

    // pipeline control
    reg [3:0] op1, op2, op3;
    reg [2:0] a_sel1;
    reg [1:0] b_sel1;
    reg       load1, load2, load3, u1, u2, u3;
    reg [4:0] midx1;
    always @(posedge clk) begin
        op1 <= rst ? OP_NOP : op0;  op2 <= op1;  op3 <= op2;
        a_sel1 <= a_sel0; b_sel1 <= b_sel0;
        load1 <= load0; load2 <= load1; load3 <= load2;
        u1 <= u0; u2 <= u1; u3 <= u2;
        midx1 <= rb0[4:0];
    end

    // ------------------------------------------------------------------
    // Operand stage (n+1)
    // ------------------------------------------------------------------
    reg [31:0] A, B;
    always @(*) begin
        case (a_sel1)
            A_ONE:   A = 32'h01000000;
            A_ENV0:  A = env_hi0;
            A_ENV1:  A = env_hi1;
            A_DIFF0: A = diff[0];
            A_DIFF1: A = diff[1];
            default: A = srd;
        endcase
        case (b_sel1)
            B_SAME:  B = A;
            B_ENV0:  B = env_hi0;
            B_ENV1:  B = env_hi1;
            default: B = crd;
        endcase
    end

    wire [31:0] absA  = A[31] ? (32'd0 - A) : A;
    wire [23:0] sat24 = (A[31:25] == {7{A[24]}}) ? A[24:1] : (A[31] ? 24'h800000 : 24'h7FFFFF);
    wire signed [32:0] dsub = $signed({A[31], A}) - $signed({1'b0, u1 ? env_hi1 : env_hi0});

    reg signed [31:0] mul_a, mul_b;
    reg [23:0] out_l_tmp;

    // meters: bank handling (swap once per rising edge of m_swap, when idle)
    reg        bank;
    reg        swap_q, swap_pend;
    reg [19:0] mvalid [0:1];
    wire [31:0] m_cur = mram[{bank, midx1}];
    wire        m_has = mvalid[bank][midx1];

    always @(posedge clk) begin
        mul_a <= A;
        mul_b <= B;
        m_swapped <= 1'b0;
        swap_q <= m_swap;
        if (rst) begin
            bank <= 1'b0; mvalid[0] <= 20'd0; mvalid[1] <= 20'd0; swap_pend <= 1'b0;
            out_l <= 24'd0; out_r <= 24'd0; out_tgl <= 1'b0; csel <= 2'b00;
            diff[0] <= 32'd0; diff[1] <= 32'd0;
        end else begin
            case (op1)
                OP_METER: begin
                    mram[{bank, midx1}] <= (m_has && m_cur >= absA) ? m_cur : absA;
                    mvalid[bank][midx1] <= 1'b1;
                end
                OP_MSTORE: begin
                    mram[{bank, midx1}] <= A;
                    mvalid[bank][midx1] <= 1'b1;
                end
                OP_OUTL: out_l_tmp <= sat24;
                OP_OUTR: begin
                    out_r   <= sat24;
                    out_l   <= out_l_tmp;
                    out_tgl <= ~out_tgl;
                end
                OP_ENV1: begin
                    diff[u1] <= dsub[31:0];
                    csel[u1] <= dsub[32];
                end
                default: ;
            endcase
            if (m_swap && !swap_q) swap_pend <= 1'b1;
            if (swap_pend && !busy && !start) begin
                bank      <= ~bank;
                mvalid[~bank] <= 20'd0;
                m_swapped <= 1'b1;
                swap_pend <= 1'b0;
            end
        end
    end

    // status sender reads the bank that is not being written
    wire        rd_bank = ~bank;
    assign m_rd_data = mvalid[rd_bank][m_rd_idx] ? mram[{rd_bank, m_rd_idx}] : 32'd0;

    // ------------------------------------------------------------------
    // Multiply (n+2) and accumulate (n+3)
    // ------------------------------------------------------------------
    reg signed [63:0] prod;
    always @(posedge clk) prod <= mul_a * mul_b;

    wire signed [71:0] prod_x = {{8{prod[63]}}, prod};
    wire signed [64:0] env_sum = $signed({env[u3][63], env[u3]}) + $signed({prod[63], prod});

    always @(posedge clk) begin
        if (rst) begin
            acc <= 72'sd0; env[0] <= 64'd0; env[1] <= 64'd0;
        end else begin
            if (op3 == OP_MAC)
                acc <= (load3 ? 72'sd0 : acc) + prod_x;
            if (op3 == OP_ENV2)
                env[u3] <= env_sum[64] ? 64'd0 : env_sum[63:0];    // never below zero
        end
    end

endmodule
