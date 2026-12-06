`timescale 1ns/1ps

// True End-to-End Full-Grid Hardware Simulation of FLOW (K=4 Lanes)
// Steps an 80x40 D2Q9 fluid channel from t=0 purely through the synthesized RTL DUT.
module tb_full_grid;
    localparam NX = 64;
    localparam NY = 32;
    localparam NCELLS = NX * NY; // 2048 cells -> 512 batches of K=4 lanes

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

    wire [3:0] in_ready, valid_out;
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

    // Grid memories: 9 populations packed as 144-bit Q2.14 words
    reg [143:0] grid_curr [0:NCELLS-1];
    reg [143:0] grid_col  [0:NCELLS-1];
    reg [143:0] grid_next [0:NCELLS-1];
    reg         solid_mask[0:NCELLS-1];
    reg [143:0] inlet_cell;

    integer step, idx, x, y, nx_s, ny_s, fd;
    reg [8*64-1:0] fname;

    // Helper: extract signed 16-bit population k from 144-bit cell word
    function signed [15:0] get_f;
        input [143:0] w;
        input integer k;
        begin
            case (k)
                0: get_f = $signed(w[ 15:  0]);
                1: get_f = $signed(w[ 31: 16]);
                2: get_f = $signed(w[ 47: 32]);
                3: get_f = $signed(w[ 63: 48]);
                4: get_f = $signed(w[ 79: 64]);
                5: get_f = $signed(w[ 95: 80]);
                6: get_f = $signed(w[111: 96]);
                7: get_f = $signed(w[127:112]);
                8: get_f = $signed(w[143:128]);
                default: get_f = 16'sd0;
            endcase
        end
    endfunction

    reg signed [15:0] jx, jy;
    reg [143:0] c0, c1, c2, c3, w_tmp;

    integer MAX_STEPS;
    initial begin
        if (!$value$plusargs("STEPS=%d", MAX_STEPS)) MAX_STEPS = 1200;

        // Load t=0 initial fluid state & 1-bit obstacle mask generated for 64x32 channel
        $readmemh("sim/grid64x32_init.hex", grid_curr);
        $readmemh("sim/grid64x32_solid.hex", solid_mask);
        // Equilibrium inflow cell loaded from last slot or computed: compute in Python init
        inlet_cell = grid_curr[NX + 0]; // y=1, x=0 pure inflow equilibrium

        rst_n = 0; cfg_wr_en = 0; cfg_omega_q14 = 16'sd31267;
        bypass_win = 1'b1; s_valid_in = 0; s_solid_in = 0;
        s_f0=0; s_f1=0; s_f2=0; s_f3=0; s_f4=0; s_f5=0; s_f6=0; s_f7=0; s_f8=0;
        p_valid_in = 0; p_solid_in = 0;
        p_f_lane1 = 0; p_f_lane2 = 0; p_f_lane3 = 0;

        #25; rst_n = 1; #10;

        // Runtime BGK viscosity omega (Re=160 on 64x32, Q2.14 = 31606)
        @(negedge clk);
        cfg_wr_en = 1'b1;
        cfg_omega_q14 = 16'sd31606;
        @(negedge clk);
        cfg_wr_en = 1'b0;

        $display("[FLOW RTL SIM] Running %0d timesteps on 64x32 grid through K=4 Verilog DUT...", MAX_STEPS);

        for (step = 1; step <= MAX_STEPS; step = step + 1) begin
            // 1. Stream all 3200 cells in 800 batches of K=4 through actual FLOW DUT
            for (idx = 0; idx < NCELLS; idx = idx + 4) begin
                while (in_ready !== 4'b1111) @(posedge clk);
                @(negedge clk);

                c0 = grid_curr[idx + 0];
                c1 = grid_curr[idx + 1];
                c2 = grid_curr[idx + 2];
                c3 = grid_curr[idx + 3];

                s_valid_in = 1'b1;
                s_solid_in = solid_mask[idx + 0];
                s_f0 = c0[ 15:  0]; s_f1 = c0[ 31: 16]; s_f2 = c0[ 47: 32];
                s_f3 = c0[ 63: 48]; s_f4 = c0[ 79: 64]; s_f5 = c0[ 95: 80];
                s_f6 = c0[111: 96]; s_f7 = c0[127:112]; s_f8 = c0[143:128];

                p_valid_in = 3'b111;
                p_solid_in = {solid_mask[idx+3], solid_mask[idx+2], solid_mask[idx+1]};
                p_f_lane1  = c1;
                p_f_lane2  = c2;
                p_f_lane3  = c3;

                @(posedge clk);
                @(negedge clk);
                s_valid_in = 1'b0;
                p_valid_in = 3'b000;

                while (valid_out !== 4'b1111) @(posedge clk);
                #1;
                grid_col[idx + 0] = out_lane0;
                grid_col[idx + 1] = out_lane1;
                grid_col[idx + 2] = out_lane2;
                grid_col[idx + 3] = out_lane3;
            end

            // 2. D2Q9 Spatial Streaming + Channel BCs
            for (y = 0; y < NY; y = y + 1) begin
                for (x = 0; x < NX; x = x + 1) begin
                    idx = y * NX + x;
                    // Gather populations from neighbor cells
                    grid_next[idx][ 15:  0] = grid_col[y*NX + x][ 15:  0]; // f0 rest
                    grid_next[idx][ 31: 16] = grid_col[y*NX + ((x + NX - 1) % NX)][ 31: 16]; // f1 (+1, 0) from (x-1, y)
                    grid_next[idx][ 47: 32] = grid_col[((y + NY - 1) % NY)*NX + x][ 47: 32]; // f2 ( 0,+1) from (x, y-1)
                    grid_next[idx][ 63: 48] = grid_col[y*NX + ((x + 1) % NX)][ 63: 48];      // f3 (-1, 0) from (x+1, y)
                    grid_next[idx][ 79: 64] = grid_col[((y + 1) % NY)*NX + x][ 79: 64];      // f4 ( 0,-1) from (x, y+1)
                    grid_next[idx][ 95: 80] = grid_col[((y + NY - 1) % NY)*NX + ((x + NX - 1) % NX)][ 95: 80]; // f5 (+1,+1) from (x-1,y-1)
                    grid_next[idx][111: 96] = grid_col[((y + NY - 1) % NY)*NX + ((x + 1) % NX)][111: 96];      // f6 (-1,+1) from (x+1,y-1)
                    grid_next[idx][127:112] = grid_col[((y + 1) % NY)*NX + ((x + 1) % NX)][127:112];           // f7 (-1,-1) from (x+1,y+1)
                    grid_next[idx][143:128] = grid_col[((y + 1) % NY)*NX + ((x + NX - 1) % NX)][143:128];      // f8 (+1,-1) from (x-1,y+1)
                end
            end

            // Inlet (x=0, y=1..NY-2) & Outlet (x=NX-1, y=1..NY-2)
            for (y = 1; y < NY - 1; y = y + 1) begin
                grid_next[y*NX + 0]      = inlet_cell;
                grid_next[y*NX + (NX-1)] = grid_next[y*NX + (NX-2)];
            end

            for (idx = 0; idx < NCELLS; idx = idx + 1)
                grid_curr[idx] = grid_next[idx];

            // Dump real Verilog RTL velocity field (jx, jy) every 40 steps from step 320 onward
            if (step >= 320 && (step % 40 == 0)) begin
                $sformat(fname, "sim/rtl_frames/step_%04d.txt", step);
                fd = $fopen(fname, "w");
                for (idx = 0; idx < NCELLS; idx = idx + 1) begin
                    w_tmp = grid_curr[idx];
                    jx = (get_f(w_tmp,1) + get_f(w_tmp,5) + get_f(w_tmp,8))
                       - (get_f(w_tmp,3) + get_f(w_tmp,6) + get_f(w_tmp,7));
                    jy = (get_f(w_tmp,2) + get_f(w_tmp,5) + get_f(w_tmp,6))
                       - (get_f(w_tmp,4) + get_f(w_tmp,7) + get_f(w_tmp,8));
                    $fwrite(fd, "%0d %0d %0d\n", solid_mask[idx], jx, jy);
                end
                $fclose(fd);
                $display("[FLOW RTL SIM] Step %0d/%0d dumped from hardware DUT -> %0s", step, MAX_STEPS, fname);
            end
        end

        $display("[FLOW RTL SIM] Complete!");
        $finish;
    end
endmodule
