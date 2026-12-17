`timescale 1ns / 1ps
//==============================================================================
// cam_row_align: 行对齐(保证每行恰好 H_ACTIVE 个像素, 每帧恰好 V_ACTIVE 行)
//   - 行内多于 H_ACTIVE 的像素丢弃
//   - 行内少于 H_ACTIVE 的像素补 0(防止拼接象限错位)
//   输入/输出均位于该路相机的 16bit 像素时钟域
//==============================================================================
module cam_row_align #(
    parameter H_ACTIVE = 1280,
    parameter V_ACTIVE = 720
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        vs,         // 帧同步
    input  wire        de,         // 数据有效
    input  wire [15:0] data,
    output reg         de_o,
    output reg  [15:0] data_o
);

localparam S_IDLE = 2'd0;   // 帧内等待新行
localparam S_ROW  = 2'd1;   // 有效行输出
localparam S_PAD  = 2'd2;   // 补行
localparam S_GAP  = 2'd3;   // 行间间隔

reg [1:0]  st;
reg [10:0] pix;             // 行内像素计数 0..H_ACTIVE
reg [10:0] row;             // 行计数 0..V_ACTIVE-1
reg        vs_d;

wire vs_rise = vs && !vs_d;
wire de_rise = de && !de_d;
reg  de_d;

always @(posedge clk) begin
    vs_d <= vs;
    de_d <= de;
end

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        st     <= S_IDLE;
        pix    <= 0;
        row    <= 0;
        de_o   <= 1'b0;
        data_o <= 16'd0;
    end else begin
        de_o <= 1'b0;
        if (vs_rise) begin
            st   <= S_ROW;
            pix  <= 0;
            row  <= 0;
        end else begin
            case (st)
            S_IDLE: begin
                if (de_rise && (row < V_ACTIVE)) begin
                    st  <= S_ROW;
                    pix <= 0;
                end
            end
            S_ROW: begin
                if (row >= V_ACTIVE) begin
                    st <= S_IDLE;
                end else if (de) begin
                    if (pix < H_ACTIVE) begin
                        de_o   <= 1'b1;
                        data_o <= data;
                        pix    <= pix + 1'b1;
                    end
                    // pix>=H_ACTIVE: 丢弃多余像素
                end else begin
                    if (pix < H_ACTIVE) begin
                        st <= S_PAD;          // 短行, 补零
                    end else begin
                        row <= row + 1'b1;
                        pix <= 0;
                        st  <= S_GAP;
                    end
                end
            end
            S_PAD: begin
                if (de_rise) begin
                    // 下一行提前到来
                    row <= row + 1'b1;
                    pix <= 0;
                    st  <= S_ROW;
                end else if (pix < H_ACTIVE) begin
                    de_o   <= 1'b1;
                    data_o <= 16'd0;
                    pix    <= pix + 1'b1;
                end else begin
                    row <= row + 1'b1;
                    pix <= 0;
                    st  <= S_GAP;
                end
            end
            S_GAP: begin
                if (de_rise) begin
                    pix <= 0;
                    st  <= S_ROW;
                end
            end
            default: begin
                st <= S_IDLE;
            end
            endcase
        end
    end
end

endmodule