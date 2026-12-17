//==============================================================================
// bar1_win_regs : 运行时"读窗口"寄存器 (挂 DMA IP 的 BAR1 写总线, 主机可达)
//------------------------------------------------------------------------------
//  背景: 本工程主机 BAR1 访问不走 APB 复用器(其主机侧在顶层接 0), 而是直接进
//        DMA IP 内部的 BAR 解码 (ips2l_pcie_dma_controller 解 0x100/0x110/0x120)。
//        因此窗口寄存器必须挂在同一根 bar1 写总线上, 复用同样的解码语义:
//          16B 对齐地址 + 全字节使能 + 取 wr_data[31:0]
//  地址(空闲, 与控制器寄存器不冲突):
//    0x190 [13:0]  窗口长度(单位 2560B 块); 0 = 使用默认(整帧 2340)
//    0x1A0 [27:8]  窗口基址(帧内字节偏移, 256B 对齐)
//  输出供 ddr_frame_rd 在换帧点锁存(同 pclk_div2 域, 无需 CDC)
//==============================================================================
module bar1_win_regs (
    input  wire         clk,          // pclk_div2 (DMA 域)
    input  wire         rst_n,
    input  wire         i_wr_en,      // bar1_wr_en
    input  wire [11:0]  i_wr_addr,    // bar1_wr_addr (与控制器一致取 [8:0] 解码)
    input  wire [127:0] i_wr_data,    // bar1_wr_data
    input  wire [15:0]  i_wr_byte_en, // bar1_wr_byte_en
    output reg  [13:0]  o_win_chunks,
    output reg  [27:0]  o_win_base
);

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        o_win_chunks <= 14'd0;
        o_win_base   <= 28'd0;
    end else if (i_wr_en && (&i_wr_byte_en)) begin
        if (i_wr_addr[8:0] == 9'h190)
            o_win_chunks <= i_wr_data[13:0];
        if (i_wr_addr[8:0] == 9'h1A0)
            o_win_base   <= {i_wr_data[27:8], 8'b0};
    end
end

endmodule
