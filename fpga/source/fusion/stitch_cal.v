`timescale 1ns / 1ps
//==============================================================================
// stitch_cal : 用 SAD 自动求左右目水平校准 dx
//   顺序扫描 dx = -DXR..+DXR; 每个 dx 在窗口 x∈[X0,X1) 上累加
//     SAD(dx) = Σ ( |dR|+|dG|+|dB| )，比较 L[x] 与 R[x-dx]
//   取 SAD 最小的 dx 输出到 dx_out (有符号)
//   左右目行缓冲由外部通过写口加载
//==============================================================================
module stitch_cal #(
    parameter W   = 640,
    parameter DXR = 128,      // 扫描 ±DXR
    parameter X0  = 128,      // 统计窗口(避开边缘, 保证 x-dx 落在 [0,W))
    parameter X1  = 512
)(
    input  wire               clk,
    input  wire               rst_n,

    input  wire               we_l,
    input  wire [9:0]         wa_l,
    input  wire [15:0]        wd_l,
    input  wire               we_r,
    input  wire [9:0]         wa_r,
    input  wire [15:0]        wd_r,

    input  wire               start,
    output reg                busy,
    output reg signed [9:0]   dx_out,
    output reg                done
);

reg [15:0] LB [0:W-1];
reg [15:0] RB [0:W-1];
always @(posedge clk) begin
    if (we_l) LB[wa_l] <= wd_l;
    if (we_r) RB[wa_r] <= wd_r;
end

//--------------------------------------------------------------------------
// 状态
//--------------------------------------------------------------------------
localparam S_IDLE = 3'd0, S_RD = 3'd1, S_ACC = 3'd2, S_NEXT = 3'd3, S_DONE = 3'd4;

reg [2:0]  st;
reg [9:0]  dx_idx;          // 0..2*DXR
reg [9:0]  x;               // X0..X1-1
reg [23:0] sad;
reg [23:0] best;
reg [9:0]  best_dx;

// 读地址
wire signed [11:0] dxs   = dx_idx - DXR;      // 当前 dx
wire signed [11:0] rcols = x - dxs;           // 从目读列 x-dx
wire [9:0] ra = x[9:0];
wire [9:0] rb = (rcols >= 0 && rcols < W) ? rcols[9:0] : 10'd0;

reg [15:0] l_d, r_d;
always @(posedge clk) begin
    l_d <= LB[ra];
    r_d <= RB[rb];
end

// 分量绝对差之和
function [15:0] adiff;
    input [15:0] a, b;
    reg [6:0] dr, dg, db;
    reg [6:0] ar, ag, ab, br_, bg, bb;
    begin
        ar = a[15:11]; ag = a[10:5]; ab = a[4:0];
        br_ = b[15:11]; bg = b[10:5]; bb = b[4:0];
        dr = (ar > br_) ? (ar - br_) : (br_ - ar);
        dg = (ag > bg)  ? (ag - bg)  : (bg - ag);
        db = (ab > bb)  ? (ab - bb)  : (bb - ab);
        adiff = dr + dg + db;
    end
endfunction

wire [15:0] diff = adiff(l_d, r_d);

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        st <= S_IDLE; dx_idx <= 10'd0; x <= X0[9:0]; sad <= 24'd0;
        best <= 24'hFFFFFF; best_dx <= 10'd0;
        busy <= 1'b0; dx_out <= 10'sd0; done <= 1'b0;
    end else begin
        done <= 1'b0;
        case (st)
        S_IDLE: begin
            busy <= 1'b0;
            if (start) begin
                dx_idx <= 10'd0;
                x      <= X0[9:0];
                sad    <= 24'd0;
                best   <= 24'hFFFFFF;
                best_dx<= 10'd0;
                busy   <= 1'b1;
                st     <= S_RD;
            end
        end
        S_RD:  st <= S_ACC;                         // 地址已给出, 下拍数据到
        S_ACC: begin
            sad <= sad + diff;
            if (x == X1[9:0] - 10'd1) st <= S_NEXT;
            else begin x <= x + 10'd1; st <= S_RD; end
        end
        S_NEXT: begin
            if (sad < best) begin best <= sad; best_dx <= dx_idx; end
            if (dx_idx == (2*DXR)) st <= S_DONE;
            else begin
                dx_idx <= dx_idx + 10'd1;
                x      <= X0[9:0];
                sad    <= 24'd0;
                st     <= S_RD;
            end
        end
        S_DONE: begin
            dx_out <= best_dx - DXR;
            busy   <= 1'b0;
            done   <= 1'b1;
            st     <= S_IDLE;
        end
        default: st <= S_IDLE;
        endcase
    end
end

endmodule
