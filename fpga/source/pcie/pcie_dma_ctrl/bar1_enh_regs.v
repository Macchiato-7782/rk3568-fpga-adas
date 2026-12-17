//==============================================================================
// bar1_enh_regs : 画面增强控制寄存器 (挂 DMA IP 的 BAR1 写总线)
//------------------------------------------------------------------------------
//  地址(空闲, 与控制器 0x100/0x110/0x120 及窗口 0x190/0x1A0 不冲突):
//    0x1C0 [2:0]  使能位(每路 1bit): bit0=以太网全幅, bit1=cmos2, bit2=cmos4
//    0x1C4 [19:0] LUT 写入端口(写一发一条): 
//         [1:0] 路选择   [3:2] 通道(0=R,1=G,2=B)   [11:4] 地址   [19:12] 数据
//  输出在 pclk_div2 域; LUT RAM 写时钟也用 pclk_div2(双时钟 RAM)
//==============================================================================
module bar1_enh_regs (
    input  wire         clk,          // pclk_div2 (DMA 域)
    input  wire         rst_n,
    input  wire         i_wr_en,      // bar1_wr_en
    input  wire [11:0]  i_wr_addr,    // bar1_wr_addr (取 [8:0] 解码, 同控制器)
    input  wire [127:0] i_wr_data,    // bar1_wr_data
    input  wire [15:0]  i_wr_byte_en, // bar1_wr_byte_en
    output reg  [2:0]   o_en,         // 每路增强使能
    output reg  [2:0]   o_we,         // LUT 写脉冲(每路 1bit, 按 stream 字段解码)
    output reg  [1:0]   o_wc,         // LUT 通道
    output reg  [7:0]   o_wa,         // LUT 地址
    output reg  [7:0]   o_wd          // LUT 数据
);

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        o_en <= 3'd0;
        o_we <= 3'b000;
        o_wc <= 2'd0;
        o_wa <= 8'd0;
        o_wd <= 8'd0;
    end else begin
        o_we <= 3'b000;
        if (i_wr_en && (&i_wr_byte_en)) begin
            if (i_wr_addr[8:0] == 9'h1C0)
                o_en <= i_wr_data[2:0];
            if (i_wr_addr[8:0] == 9'h1C4) begin
                o_wc <= i_wr_data[3:2];
                o_wa <= i_wr_data[11:4];
                o_wd <= i_wr_data[19:12];
                case (i_wr_data[1:0])       // 按 stream 字段只写对应那一路
                2'd0:    o_we <= 3'b001;
                2'd1:    o_we <= 3'b010;
                2'd2:    o_we <= 3'b100;
                default: o_we <= 3'b000;
                endcase
            end
        end
    end
end

endmodule
