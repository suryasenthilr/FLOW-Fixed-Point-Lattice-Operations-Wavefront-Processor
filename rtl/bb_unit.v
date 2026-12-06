// ============================================================================
// Module: bb_unit (Bounce-Back Obstacle Multiplexer)
// Description:
//   Enforces zero-slip solid wall boundary conditions in 1 clock cycle.
//   If is_solid == 1, reflects incoming D2Q9 populations to their opposite
//   lattice directions: f_out[opp(i)] <- f_in[i].
//   Zero retraining, arbitrary geometry via 1-bit obstacle mask.
// ============================================================================
module bb_unit (
    input  wire                is_solid,
    input  wire signed [15:0]  f_col_0, f_col_1, f_col_2, f_col_3, f_col_4,
                               f_col_5, f_col_6, f_col_7, f_col_8,
    input  wire signed [15:0]  f_in_0,  f_in_1,  f_in_2,  f_in_3,  f_in_4,
                               f_in_5,  f_in_6,  f_in_7,  f_in_8,
    output wire signed [15:0]  f_out_0, f_out_1, f_out_2, f_out_3, f_out_4,
                               f_out_5, f_out_6, f_out_7, f_out_8
);
    // D2Q9 opposite pairs:
    // 0<->0, 1(E)<->3(W), 2(N)<->4(S), 5(NE)<->7(SW), 6(NW)<->8(SE)
    assign f_out_0 = is_solid ? f_in_0 : f_col_0;
    assign f_out_1 = is_solid ? f_in_3 : f_col_1;
    assign f_out_2 = is_solid ? f_in_4 : f_col_2;
    assign f_out_3 = is_solid ? f_in_1 : f_col_3;
    assign f_out_4 = is_solid ? f_in_2 : f_col_4;
    assign f_out_5 = is_solid ? f_in_7 : f_col_5;
    assign f_out_6 = is_solid ? f_in_8 : f_col_6;
    assign f_out_7 = is_solid ? f_in_5 : f_col_7;
    assign f_out_8 = is_solid ? f_in_6 : f_col_8;
endmodule
