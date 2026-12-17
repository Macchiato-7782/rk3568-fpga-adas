`timescale 1ns / 1ps
//==============================================================================
// TB 用 W_FIFO 行为模型(16bit 写 / 128bit 读), 端口与 IP 完全一致。
// 仿真时用它替代 project/ipcore/W_FIFO_16i_128o 的 IP(不要同时编译)。
// 说明: 仅用于功能仿真, 简化了跨时钟握手(指针同步2拍)。
//==============================================================================
module W_FIFO_16i_128o (
    input  wire         wr_clk,
    input  wire         wr_rst,
    input  wire         wr_en,
    input  wire [15:0]  wr_data,
    output wire         wr_full,
    output wire         almost_full,
    output wire [13:0]  wr_water_level,

    input  wire         rd_clk,
    input  wire         rd_rst,
    input  wire         rd_en,
    output reg  [127:0] rd_data,
    output wire         rd_empty,
    output wire         almost_empty,
    output wire [10:0]  rd_water_level
);
    localparam D = 8192;
    reg  [15:0] mem [0:D-1];
    reg  [13:0] wrp;
    reg  [13:0] rdp;
    reg  [13:0] wrp_d1, wrp_d2;
    integer i;

    //---- 写侧 ----
    always @(posedge wr_clk or posedge wr_rst) begin
        if (wr_rst) wrp <= 14'd0;
        else if (wr_en) wrp <= wrp + 14'd1;
    end
    always @(posedge wr_clk) begin
        if (wr_en) mem[wrp[12:0]] <= wr_data;
    end

    //---- 写指针同步到读域 ----
    always @(posedge rd_clk or posedge rd_rst) begin
        if (rd_rst) begin wrp_d1 <= 14'd0; wrp_d2 <= 14'd0; end
        else        begin wrp_d1 <= wrp;   wrp_d2 <= wrp_d1; end
    end

    wire [13:0] avail = wrp_d2 - rdp;          // 读域可见的输入字数
    assign wr_water_level = wrp;
    assign rd_water_level = avail >> 3;
    assign rd_empty       = (avail < 14'd8);
    assign almost_empty   = (avail < 14'd16);

    // 写满(粗略, 仅仿真)
    wire [13:0] used = wrp - rdp;
    assign wr_full     = (used > D - 16);
    assign almost_full = (used > D - 32);

    //---- 读侧: 每次 rd_en 且 avail>=8, 弹出一个 128bit 字 ----
    always @(posedge rd_clk or posedge rd_rst) begin
        if (rd_rst) begin
            rdp     <= 14'd0;
            rd_data <= 128'd0;
        end else if (rd_en && (avail >= 14'd8)) begin
            for (i = 0; i < 8; i = i + 1)
                rd_data[i*16 +: 16] <= mem[rdp[12:0] + i];
            rdp <= rdp + 14'd8;
        end
    end
endmodule
