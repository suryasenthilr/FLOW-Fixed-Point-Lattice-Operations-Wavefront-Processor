// ============================================================================
// Module: stream_window (2-Row + 3-Column Streaming Stencil Line Buffer)
// Description:
//   Solves the on-chip SRAM bottleneck by streaming grid rows sequentially
//   through two 1-row shift-register line buffers and a 3x3 stencil window.
//   Gathers the 9 D2Q9 neighbor populations for the center cell (r1, c1) in
//   a single cycle without storing the entire 128x64 grid in flip-flops.
// ============================================================================
module stream_window #(
    parameter GRID_W = 128
)(
    input  wire                clk,
    input  wire                rst_n,
    input  wire                valid_in,
    input  wire                solid_in,
    input  wire signed [15:0]  f_in_0, f_in_1, f_in_2, f_in_3, f_in_4,
                               f_in_5, f_in_6, f_in_7, f_in_8,
    output reg                 valid_out,
    output reg                 solid_out,
    output reg  signed [15:0]  f_out_0, f_out_1, f_out_2, f_out_3, f_out_4,
                               f_out_5, f_out_6, f_out_7, f_out_8
);
    // Pack 9 x 16-bit populations + 1-bit solid = 145 bits per cell
    localparam CELL_W = 145;
    wire [CELL_W-1:0] din_pack = {
        solid_in,
        f_in_8, f_in_7, f_in_6, f_in_5, f_in_4, f_in_3, f_in_2, f_in_1, f_in_0
    };

    // Two row line-buffers (each depth = GRID_W - 3 to form a seamless 3x3 window)
    localparam LB_DEPTH = (GRID_W > 3) ? (GRID_W - 3) : 1;
    reg [CELL_W-1:0] row_buf0 [0:LB_DEPTH-1];
    reg [CELL_W-1:0] row_buf1 [0:LB_DEPTH-1];
    reg [$clog2(LB_DEPTH+1)-1:0] ptr;

    // 3x3 Stencil Window Registers: r0 (oldest/bottom), r1 (center), r2 (newest/top)
    reg [CELL_W-1:0] w_r0_c0, w_r0_c1, w_r0_c2;
    reg [CELL_W-1:0] w_r1_c0, w_r1_c1, w_r1_c2;
    reg [CELL_W-1:0] w_r2_c0, w_r2_c1, w_r2_c2;

    reg [15:0] warm_cnt;
    integer idx;

    wire [CELL_W-1:0] lb0_head = row_buf0[ptr];
    wire [CELL_W-1:0] lb1_head = row_buf1[ptr];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ptr       <= 0;
            warm_cnt  <= 16'd0;
            valid_out <= 1'b0;
            solid_out <= 1'b0;
            w_r0_c0 <= 0; w_r0_c1 <= 0; w_r0_c2 <= 0;
            w_r1_c0 <= 0; w_r1_c1 <= 0; w_r1_c2 <= 0;
            w_r2_c0 <= 0; w_r2_c1 <= 0; w_r2_c2 <= 0;
            f_out_0 <= 0; f_out_1 <= 0; f_out_2 <= 0; f_out_3 <= 0; f_out_4 <= 0;
            f_out_5 <= 0; f_out_6 <= 0; f_out_7 <= 0; f_out_8 <= 0;
            for (idx = 0; idx < LB_DEPTH; idx = idx + 1) begin
                row_buf0[idx] <= {CELL_W{1'b0}};
                row_buf1[idx] <= {CELL_W{1'b0}};
            end
        end else if (valid_in) begin
            // Shift 3x3 window horizontally and cascade through row buffers
            w_r2_c0 <= w_r2_c1;
            w_r2_c1 <= w_r2_c2;
            w_r2_c2 <= din_pack;

            row_buf1[ptr] <= w_r2_c0;
            w_r1_c0 <= w_r1_c1;
            w_r1_c1 <= w_r1_c2;
            w_r1_c2 <= lb1_head;

            row_buf0[ptr] <= w_r1_c0;
            w_r0_c0 <= w_r0_c1;
            w_r0_c1 <= w_r0_c2;
            w_r0_c2 <= lb0_head;

            if (ptr == LB_DEPTH - 1)
                ptr <= 0;
            else
                ptr <= ptr + 1'b1;

            if (warm_cnt < GRID_W + 2)
                warm_cnt <= warm_cnt + 1'b1;

            valid_out <= (warm_cnt >= GRID_W + 1);

            // Gather D2Q9 incoming populations for center cell (w_r1_c1):
            // solid_out from center cell bit [144]
            solid_out <= w_r1_c1[144];
            f_out_0   <= $signed(w_r1_c1[ 15:  0]); // Rest: center
            f_out_1   <= $signed(w_r1_c0[ 31: 16]); // East (+x) from West neighbor
            f_out_2   <= $signed(w_r0_c1[ 47: 32]); // North (+y) from South neighbor
            f_out_3   <= $signed(w_r1_c2[ 63: 48]); // West (-x) from East neighbor
            f_out_4   <= $signed(w_r2_c1[ 79: 64]); // South (-y) from North neighbor
            f_out_5   <= $signed(w_r0_c0[ 95: 80]); // NE (+x,+y) from SW neighbor
            f_out_6   <= $signed(w_r0_c2[111: 96]); // NW (-x,+y) from SE neighbor
            f_out_7   <= $signed(w_r2_c2[127:112]); // SW (-x,-y) from NE neighbor
            f_out_8   <= $signed(w_r2_c0[143:128]); // SE (+x,-y) from NW neighbor
        end else begin
            valid_out <= 1'b0;
        end
    end
endmodule
