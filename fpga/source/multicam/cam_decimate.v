`timescale 1ns / 1ps
//==============================================================================
// cam_decimate: 对"已行对齐"的像素流做降采样 / 裁取 (相机像素时钟域)
//   输入: IN_W x IN_H (cam_row_align 保证每行恰好 IN_W 个 de, 共 IN_H 行)
//   输出: OUT_W x OUT_H
//   水平: 从 col>=H_OFF 起, 每 H_STEP 个取 1 (H_STEP=1 即纯裁取), 取 OUT_W 个
//   垂直: 从 row>=V_OFF 起, 每 V_STEP 行取 1 行, 取 OUT_H 行
//   注: H_STEP/V_STEP 仅支持 1 或 2; H_OFF 取偶数
//==============================================================================
module cam_decimate #(
    parameter IN_W   = 1280,
    parameter IN_H   = 720,
    parameter OUT_W  = 640,
    parameter OUT_H  = 360,
    parameter H_OFF  = 0,
    parameter H_STEP = 2,
    parameter V_OFF  = 0,
    parameter V_STEP = 2
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        de,
    input  wire [15:0] data,
    output reg         de_o,
    output reg  [15:0] data_o
);

reg [11:0] col;    // 输入列 0..IN_W-1
reg [11:0] row;    // 输入行 0..IN_H-1
reg [11:0] ocol;   // 本行已输出像素数

wire h_ok   = (col >= H_OFF) && ((H_STEP == 1) ? 1'b1 : ~col[0]) && (ocol < OUT_W);
wire v_ok   = (row >= V_OFF) && ((V_STEP == 1) ? 1'b1 : ~row[0]);
wire pix_ok = h_ok && v_ok;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        col    <= 12'd0;
        row    <= 12'd0;
        ocol   <= 12'd0;
        de_o   <= 1'b0;
        data_o <= 16'd0;
    end else begin
        de_o   <= de && pix_ok;
        data_o <= data;
        if (de) begin
            if (h_ok) ocol <= ocol + 1'b1;
            if (col == IN_W - 1) begin
                col  <= 12'd0;
                ocol <= 12'd0;
                row  <= (row == IN_H - 1) ? 12'd0 : row + 1'b1;
            end else begin
                col <= col + 1'b1;
            end
        end
    end
end

endmodule
