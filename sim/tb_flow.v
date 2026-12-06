`timescale 1ns/1ps

module tb_flow;
    reg clk;
    reg rst_n;
    reg cfg_wr_en;
    reg signed [15:0] cfg_omega_q14;
    reg bypass_win;
    reg s_valid_in;
    reg s_solid_in;
    reg signed [15:0] s_f0, s_f1, s_f2, s_f3, s_f4, s_f5, s_f6, s_f7, s_f8;

    reg [2:0] p_valid_in, p_solid_in;
    reg [143:0] p_f_lane1, p_f_lane2, p_f_lane3;

    wire [3:0] in_ready;
    wire [3:0] valid_out;
    wire [143:0] out_lane0, out_lane1, out_lane2, out_lane3;

    flow_top #(.GRID_W(64)) dut (
        .clk(clk), .rst_n(rst_n),
        .cfg_wr_en(cfg_wr_en), .cfg_omega_q14(cfg_omega_q14),
        .bypass_win(bypass_win),
        .s_valid_in(s_valid_in), .s_solid_in(s_solid_in),
        .s_f0(s_f0), .s_f1(s_f1), .s_f2(s_f2), .s_f3(s_f3), .s_f4(s_f4),
        .s_f5(s_f5), .s_f6(s_f6), .s_f7(s_f7), .s_f8(s_f8),
        .p_valid_in(p_valid_in), .p_solid_in(p_solid_in),
        .p_f_lane1(p_f_lane1), .p_f_lane2(p_f_lane2), .p_f_lane3(p_f_lane3),
        .in_ready(in_ready),
        .valid_out(valid_out),
        .out_lane0(out_lane0), .out_lane1(out_lane1),
        .out_lane2(out_lane2), .out_lane3(out_lane3)
    );

    initial clk = 0;
    always #5 clk = ~clk;

    localparam NUM_VECS = 256;
    reg [307:0] vecs [0:NUM_VECS-1];

    integer i, pass_cnt, fail_cnt;
    reg [15:0] v_omega;
    reg [3:0]  v_solid0, v_solid1, v_solid2, v_solid3;
    reg [143:0] v_in0, v_in1, v_in2, v_in3;
    reg [143:0] v_exp0, v_exp1, v_exp2, v_exp3;

    function [143:0] unpack_py_to_rtl;
        input [143:0] py_word;
        begin
            unpack_py_to_rtl = {
                py_word[ 15:  0], py_word[ 31: 16], py_word[ 47: 32],
                py_word[ 63: 48], py_word[ 79: 64], py_word[ 95: 80],
                py_word[111: 96], py_word[127:112], py_word[143:128]
            };
        end
    endfunction

    initial begin
        $dumpfile("sim/flow.vcd");
        $dumpvars(0, tb_flow);
        $readmemh("sim/lbm_test_vectors.hex", vecs);

        rst_n = 0; cfg_wr_en = 0; cfg_omega_q14 = 16'sd31267;
        bypass_win = 1'b1; s_valid_in = 0; s_solid_in = 0;
        s_f0=0; s_f1=0; s_f2=0; s_f3=0; s_f4=0; s_f5=0; s_f6=0; s_f7=0; s_f8=0;
        p_valid_in = 0; p_solid_in = 0;
        p_f_lane1 = 0; p_f_lane2 = 0; p_f_lane3 = 0;
        pass_cnt = 0; fail_cnt = 0;

        #25; rst_n = 1; #10;

        v_omega = vecs[0][307:292];
        @(negedge clk);
        cfg_wr_en = 1; cfg_omega_q14 = v_omega;
        @(negedge clk);
        cfg_wr_en = 0;

        $display("==================================================================");
        $display("   FLOW (K=4 LANES, GRID_W=64): BIT-EXACT VERIFICATION");
        $display("==================================================================");
        $display("[CONFIG] Runtime BGK Viscosity Omega (Q2.14) = %0d", $signed(v_omega));

        for (i = 0; i < NUM_VECS; i = i + 4) begin
            while (in_ready !== 4'b1111) @(posedge clk);
            @(negedge clk);

            v_solid0 = vecs[i+0][291:288]; v_in0 = unpack_py_to_rtl(vecs[i+0][287:144]); v_exp0 = unpack_py_to_rtl(vecs[i+0][143:0]);
            v_solid1 = vecs[i+1][291:288]; v_in1 = unpack_py_to_rtl(vecs[i+1][287:144]); v_exp1 = unpack_py_to_rtl(vecs[i+1][143:0]);
            v_solid2 = vecs[i+2][291:288]; v_in2 = unpack_py_to_rtl(vecs[i+2][287:144]); v_exp2 = unpack_py_to_rtl(vecs[i+2][143:0]);
            v_solid3 = vecs[i+3][291:288]; v_in3 = unpack_py_to_rtl(vecs[i+3][287:144]); v_exp3 = unpack_py_to_rtl(vecs[i+3][143:0]);

            s_valid_in = 1'b1; s_solid_in = v_solid0[0];
            s_f0 = v_in0[ 15:  0]; s_f1 = v_in0[ 31: 16]; s_f2 = v_in0[ 47: 32];
            s_f3 = v_in0[ 63: 48]; s_f4 = v_in0[ 79: 64]; s_f5 = v_in0[ 95: 80];
            s_f6 = v_in0[111: 96]; s_f7 = v_in0[127:112]; s_f8 = v_in0[143:128];

            p_valid_in = 3'b111;
            p_solid_in = {v_solid3[0], v_solid2[0], v_solid1[0]};
            p_f_lane1  = v_in1;
            p_f_lane2  = v_in2;
            p_f_lane3  = v_in3;

            @(posedge clk);
            @(negedge clk);
            s_valid_in = 1'b0;
            p_valid_in = 3'b000;

            while (valid_out !== 4'b1111) @(posedge clk);
            #1;
            if (out_lane0 === v_exp0 && out_lane1 === v_exp1 && out_lane2 === v_exp2 && out_lane3 === v_exp3) begin
                pass_cnt = pass_cnt + 4;
            end else begin
                fail_cnt = fail_cnt + 4;
                $display("[FAIL] Batch %0d mismatch!", i);
            end
            @(posedge clk);
        end

        $display("------------------------------------------------------------------");
        $display("[RESULT] Passed Cell Vectors (across K=4 parallel lanes): %0d / %0d", pass_cnt, NUM_VECS);
        $display("[RESULT] Failed Vectors: %0d", fail_cnt);
        if (fail_cnt == 0 && pass_cnt == NUM_VECS)
            $display(">>> TEST PASSED: 100%% BIT-EXACT 4-LANE Q2.14 MATCH WITH GOLDEN MODEL! <<<");
        else
            $display(">>> TEST FAILED! <<<");
        $display("==================================================================");
        $finish;
    end
endmodule
