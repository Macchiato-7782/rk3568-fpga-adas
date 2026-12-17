`timescale 1ns / 1ps
//==============================================================================
// stitch_engine : 左右目行缓冲 -> 按 dx 对齐 + 重叠区羽化融合 -> 输出融合行
//   设 d=|dx|, 输出宽 Wout = W + d
//     F[x] = 主目[x]                , x <  d
//          = 主目[x] ~ 从目[x-d] 羽化, d <= x < d+FW
//          = 从目[x-d]              , x >= d+FW
//   dx>=0: 主=左目(L), 从=右目(R);  dx<0: 主=右目, 从=左目
//   像素 RGB565: 融合按 R/G/B 分量分别进行
//   左右目行缓冲由外部(取数FSM)通过写口加载
//==============================================================================
module stitch_engine #(
    parameter W   = 640,     // 单目行宽
    parameter DXR = 128,     // |dx| <= DXR
    parameter FW  = 64       // 羽化带宽(像素)
)(
    input  wire               clk,
    input  wire               rst_n,
    input  wire signed [9:0]  dx,

    // 行缓冲写口
    input  wire               we_l,
    input  wire [9:0]         wa_l,
    input  wire [15:0]        wd_l,
    input  wire               we_r,
    input  wire [9:0]         wa_r,
    input  wire [15:0]        wd_r,

    input  wire               start,     // 触发输出一行
    output reg                busy,
    output reg                ov,        // 输出有效
    output reg  [15:0]        od,        // 融合像素
    output reg                olast      // 本行最后一个
);

//--------------------------------------------------------------------------
// 两组行缓冲 (简单双口: 写=外部, 读=引擎)
//--------------------------------------------------------------------------
reg [15:0] LB [0:W-1];
reg [15:0] RB [0:W-1];

always @(posedge clk) begin
    if (we_l) LB[wa_l] <= wd_l;
    if (we_r) RB[wa_r] <= wd_r;
end

//--------------------------------------------------------------------------
// dx / 主从 / 输出宽
//--------------------------------------------------------------------------
wire               dx_neg    = dx[9];
wire [9:0]         dabs      = dx_neg ? (~dx[9:0] + 10'd1) : dx[9:0];
wire [11:0]        wout      = {1'b0, W[10:0]} + {2'b0, dabs};
wire               major_is_l= !dx_neg;    // dx>=0: 主=L

//--------------------------------------------------------------------------
// run / 取数指针 (s0)
//--------------------------------------------------------------------------
reg        run;
reg [11:0] xs;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        run <= 1'b0;
        xs  <= 12'd0;
    end else if (!run) begin
        if (start) begin
            run <= 1'b1;
            xs  <= 12'd0;
        end
    end else begin
        if (xs >= (wout + 12'd2))
            run <= 1'b0;
        else
            xs <= xs + 12'd1;
    end
end

// s0 地址: 主目=x, 从目=x-d  (越界钳到 0, 防数组越界/未知态)
wire [9:0]  ra0 = (xs < {1'b0, W[10:0]}) ? xs[9:0] : 10'd0;
wire [11:0] xm0 = xs - {2'b0, dabs};
wire [9:0]  rb0 = (xm0 < {2'b0, W[9:0]}) ? xm0[9:0] : 10'd0;

//--------------------------------------------------------------------------
// s1: 同步读回 + 流水随路
//--------------------------------------------------------------------------
reg  [15:0] l_d, r_d;
reg         v1;
reg  [11:0] x1;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        l_d <= 16'd0; r_d <= 16'd0; v1 <= 1'b0; x1 <= 12'd0;
    end else begin
        l_d <= LB[ra0];
        r_d <= RB[rb0];
        v1  <= run;
        x1  <= xs;
    end
end

//--------------------------------------------------------------------------
// 融合计算 (s1 数据 -> 输出寄存器)
//--------------------------------------------------------------------------
wire [15:0] major = major_is_l ? l_d : r_d;
wire [15:0] minor = major_is_l ? r_d : l_d;

wire [11:0] d12    = {2'b0, dabs};
wire [11:0] fw_end = d12 + FW[11:0];
wire [11:0] rel    = (x1 > d12) ? (x1 - d12) : 12'd0;
wire [11:0] rel_c  = (rel > FW[11:0]) ? FW[11:0] : rel;

// beta = 从目权重 (0..256): = rel_c * 256 / FW (FW 为常数)
wire [19:0] beta_full = (rel_c * 20'd256) / FW[19:0];
wire [8:0]  beta      = beta_full[8:0];

wire seg_major = (x1 <  d12);
wire seg_minor = (x1 >= fw_end);

function [15:0] blend565;
    input [15:0] a;              // 主目
    input [15:0] b;              // 从目
    input signed [9:0] w;        // b 的权重 0..256 (signed: 保证有符号乘/算术移位)
    reg signed [11:0] rm, gm, bm, rn, gn, bn, rf, gf, bf;
    begin
        rm = (a >> 11) & 5'h1F;  gm = (a >> 5) & 6'h3F;  bm = a & 5'h1F;
        rn = (b >> 11) & 5'h1F;  gn = (b >> 5) & 6'h3F;  bn = b & 5'h1F;
        rf = rm + (((rn - rm) * w) >>> 8);
        gf = gm + (((gn - gm) * w) >>> 8);
        bf = bm + (((bn - bm) * w) >>> 8);
        if (rf < 0) rf = 0; else if (rf > 31) rf = 31;
        if (gf < 0) gf = 0; else if (gf > 63) gf = 63;
        if (bf < 0) bf = 0; else if (bf > 31) bf = 31;
        blend565 = {rf[4:0], gf[5:0], bf[4:0]};
    end
endfunction

wire [15:0] px_blend = blend565(major, minor, beta);
wire [15:0] px_out   = seg_major ? major : (seg_minor ? minor : px_blend);

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        ov <= 1'b0; od <= 16'd0; olast <= 1'b0; busy <= 1'b0;
    end else begin
        ov    <= v1 && (x1 < wout);              // 只输出 x1 < wout 的有效像素
        od    <= px_out;
        olast <= v1 && (x1 == (wout - 12'd1));
        busy  <= run;
    end
end

endmodule
