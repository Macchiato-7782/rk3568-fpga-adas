`timescale 1ns / 1ps
//==============================================================================
// colorbar_gen: 彩条信号源(当作第 4 路视频源)
//   输出 RGB565 8 色竖彩条(1280x720), 带帧同步 vs/de, 行为与相机通道一致
//   帧节奏: 一帧数据(1280*720) + 收尾 GUARD + vs 低 VS_LOW -> 下一帧
//   用途: 2x2 拼接的第 4 象限占位(静态竖彩条, 撕帧不可见)
//==============================================================================
module colorbar_gen #(
    parameter IMG_W     = 1280,
    parameter IMG_H     = 720,
    parameter GUARD     = 4096,     // 帧尾收尾拍数(等 W_FIFO 排空)
    parameter VS_LOW    = 64        // vs 低电平拍数(EOF 窗口)
)(
    input  wire        clk,          // 像素时钟(clk_50m)
    input  wire        rst_n,
    output reg         vs_o,         // 帧同步(高=帧内)
    output reg         de_o,         // 数据有效
    output reg  [15:0] data_o        // RGB565
);

localparam ACTIVE = IMG_W * IMG_H;   // 1280*720 = 921600
localparam TOTAL  = ACTIVE + GUARD + VS_LOW;   // 925760 < 2^20

reg [19:0] cnt;      // 帧内拍计数
reg [10:0] col;      // 行内列号(用于彩条颜色)

// 标准 8 色竖彩条(每色条 160px): 白黄青绿品红蓝黑
wire [15:0] bar_color;
reg  [15:0] bar_r;
always @(*) begin
    if      (col < 11'd160) bar_r = 16'hFFFF;   // 白
    else if (col < 11'd320) bar_r = 16'hFFE0;   // 黄
    else if (col < 11'd480) bar_r = 16'h07FF;   // 青
    else if (col < 11'd640) bar_r = 16'h07E0;   // 绿
    else if (col < 11'd800) bar_r = 16'hF81F;   // 品红
    else if (col < 11'd960) bar_r = 16'hF800;   // 红
    else if (col < 11'd1120) bar_r = 16'h001F;  // 蓝
    else                    bar_r = 16'h0000;   // 黑
end
assign bar_color = bar_r;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        cnt    <= 20'd0;
        col    <= 11'd0;
        vs_o   <= 1'b0;
        de_o   <= 1'b0;
        data_o <= 16'd0;
    end else begin
        de_o <= 1'b0;

        if (cnt < ACTIVE) begin
            // 有效像素区: 竖彩条, 列循环 0..IMG_W-1
            de_o   <= 1'b1;
            data_o <= bar_color;
            vs_o   <= 1'b1;
            if (col == IMG_W - 1) col <= 11'd0;
            else                  col <= col + 1'b1;
            cnt <= cnt + 1'b1;
        end else if (cnt < ACTIVE + GUARD) begin
            // 收尾: 停数据, 让写通道排空
            vs_o <= 1'b1;
            cnt  <= cnt + 1'b1;
        end else if (cnt < TOTAL - 1) begin
            // vs 低(EOF 窗口)
            vs_o <= 1'b0;
            cnt  <= cnt + 1'b1;
        end else begin
            // 下一帧
            vs_o <= 1'b1;
            cnt  <= 20'd0;
        end
    end
end

endmodule