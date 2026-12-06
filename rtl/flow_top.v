// ============================================================================
// Module: flow_top (FLOW: 4-Lane D2Q9 Navier-Stokes CFD Accelerator SoC)
// Description:
//   Full-scale multi-lane CFD accelerator implementing:
//   1. Runtime-configurable BGK viscosity register (omega_q14 = 1/tau)
//   2. Streaming 2-row + 3-column stencil line buffer (GRID_W = 64)
//   3. K = 4 parallel Q2.14 LBM-CEU engines (3-phase shared multiplier trees)
//   4. 1-cycle Bounce-Back Obstacle Multiplexers (BB-Unit) per lane
// ============================================================================
module flow_top #(
    parameter GRID_W = 64
)(
    input  wire                clk,
    input  wire                rst_n,

    // Runtime Viscosity / Reynolds Number Configuration
    input  wire                cfg_wr_en,
    input  wire signed [15:0]  cfg_omega_q14,

    // Lane 0: Raw cell stream into 2-row + 3-col stencil window (or bypass)
    input  wire                bypass_win,
    input  wire                s_valid_in,
    input  wire                s_solid_in,
    input  wire signed [15:0]  s_f0, s_f1, s_f2, s_f3, s_f4,
                               s_f5, s_f6, s_f7, s_f8,

    // Lanes 1..3: Parallel SIMD tile channels (total K=4 parallel lanes)
    input  wire [2:0]          p_valid_in,
    input  wire [2:0]          p_solid_in,
    input  wire [143:0]        p_f_lane1,
    input  wire [143:0]        p_f_lane2,
    input  wire [143:0]        p_f_lane3,

    // Status & 4 parallel collided/bounce-backed D2Q9 outputs
    output wire [3:0]          in_ready,
    output wire [3:0]          valid_out,
    output wire [143:0]        out_lane0,
    output wire [143:0]        out_lane1,
    output wire [143:0]        out_lane2,
    output wire [143:0]        out_lane3
);
    // Runtime viscosity register (default omega = 1.9084 -> Q2.14 = 31267)
    reg signed [15:0] omega_reg;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            omega_reg <= 16'sd31267;
        else if (cfg_wr_en)
            omega_reg <= cfg_omega_q14;
    end

    // Streaming Line Buffer feeding Lane 0
    wire                win_valid, win_solid;
    wire signed [15:0]  wf0, wf1, wf2, wf3, wf4, wf5, wf6, wf7, wf8;

    stream_window #(
        .GRID_W(GRID_W)
    ) u_stream_win (
        .clk       (clk),
        .rst_n     (rst_n),
        .valid_in  (s_valid_in & in_ready[0]),
        .solid_in  (s_solid_in),
        .f_in_0(s_f0), .f_in_1(s_f1), .f_in_2(s_f2), .f_in_3(s_f3), .f_in_4(s_f4),
        .f_in_5(s_f5), .f_in_6(s_f6), .f_in_7(s_f7), .f_in_8(s_f8),
        .valid_out (win_valid),
        .solid_out (win_solid),
        .f_out_0(wf0), .f_out_1(wf1), .f_out_2(wf2), .f_out_3(wf3), .f_out_4(wf4),
        .f_out_5(wf5), .f_out_6(wf6), .f_out_7(wf7), .f_out_8(wf8)
    );

    wire                l0_val = bypass_win ? s_valid_in : win_valid;
    wire                l0_sol = bypass_win ? s_solid_in : win_solid;
    wire signed [15:0]  l0_i0  = bypass_win ? s_f0 : wf0;
    wire signed [15:0]  l0_i1  = bypass_win ? s_f1 : wf1;
    wire signed [15:0]  l0_i2  = bypass_win ? s_f2 : wf2;
    wire signed [15:0]  l0_i3  = bypass_win ? s_f3 : wf3;
    wire signed [15:0]  l0_i4  = bypass_win ? s_f4 : wf4;
    wire signed [15:0]  l0_i5  = bypass_win ? s_f5 : wf5;
    wire signed [15:0]  l0_i6  = bypass_win ? s_f6 : wf6;
    wire signed [15:0]  l0_i7  = bypass_win ? s_f7 : wf7;
    wire signed [15:0]  l0_i8  = bypass_win ? s_f8 : wf8;

    wire signed [15:0] l0_o0, l0_o1, l0_o2, l0_o3, l0_o4, l0_o5, l0_o6, l0_o7, l0_o8;
    lbm_ceu u_ceu_lane0 (
        .clk(clk), .rst_n(rst_n),
        .valid_in(l0_val), .is_solid(l0_sol), .omega_q14(omega_reg),
        .f_in_0(l0_i0), .f_in_1(l0_i1), .f_in_2(l0_i2), .f_in_3(l0_i3), .f_in_4(l0_i4),
        .f_in_5(l0_i5), .f_in_6(l0_i6), .f_in_7(l0_i7), .f_in_8(l0_i8),
        .in_ready(in_ready[0]),
        .valid_out(valid_out[0]),
        .f_out_0(l0_o0), .f_out_1(l0_o1), .f_out_2(l0_o2), .f_out_3(l0_o3), .f_out_4(l0_o4),
        .f_out_5(l0_o5), .f_out_6(l0_o6), .f_out_7(l0_o7), .f_out_8(l0_o8)
    );
    assign out_lane0 = {l0_o8, l0_o7, l0_o6, l0_o5, l0_o4, l0_o3, l0_o2, l0_o1, l0_o0};

    // Lanes 1..3 Parallel LBM-CEU Cores
    wire [143:0] p_lanes [1:3];
    assign p_lanes[1] = p_f_lane1;
    assign p_lanes[2] = p_f_lane2;
    assign p_lanes[3] = p_f_lane3;

    wire [143:0] out_lanes [1:3];
    assign out_lane1 = out_lanes[1];
    assign out_lane2 = out_lanes[2];
    assign out_lane3 = out_lanes[3];

    genvar k;
    generate
        for (k = 1; k <= 3; k = k + 1) begin : gen_ceu_lanes
            wire signed [15:0] po0, po1, po2, po3, po4, po5, po6, po7, po8;
            lbm_ceu u_ceu (
                .clk(clk), .rst_n(rst_n),
                .valid_in(p_valid_in[k-1]),
                .is_solid(p_solid_in[k-1]),
                .omega_q14(omega_reg),
                .f_in_0($signed(p_lanes[k][ 15:  0])),
                .f_in_1($signed(p_lanes[k][ 31: 16])),
                .f_in_2($signed(p_lanes[k][ 47: 32])),
                .f_in_3($signed(p_lanes[k][ 63: 48])),
                .f_in_4($signed(p_lanes[k][ 79: 64])),
                .f_in_5($signed(p_lanes[k][ 95: 80])),
                .f_in_6($signed(p_lanes[k][111: 96])),
                .f_in_7($signed(p_lanes[k][127:112])),
                .f_in_8($signed(p_lanes[k][143:128])),
                .in_ready(in_ready[k]),
                .valid_out(valid_out[k]),
                .f_out_0(po0), .f_out_1(po1), .f_out_2(po2), .f_out_3(po3), .f_out_4(po4),
                .f_out_5(po5), .f_out_6(po6), .f_out_7(po7), .f_out_8(po8)
            );
            assign out_lanes[k] = {po8, po7, po6, po5, po4, po3, po2, po1, po0};
        end
    endgenerate
endmodule
