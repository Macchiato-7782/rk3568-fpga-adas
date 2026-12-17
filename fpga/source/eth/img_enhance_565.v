//==============================================================================
// img_enhance_565 : RGB565 单路画面增强 (运行时 LUT)
//------------------------------------------------------------------------------
//   链路: 565 -> 展宽888(位复制) -> 3x256x8 查找表(可编程) -> 截回565
//   旁路: i_en=0 时原样透出(1 拍延迟, 与 LUT 通路同延迟, 切换不抖)
//   LUT 由主机经 bar1_enh_regs 写入(写时钟 = 控制域 wr_clk)
//==============================================================================
module img_enhance_565 (
    input  wire        pix_clk,
    input  wire        rst_n,
    input  wire        i_en,          // 来自控制域的使能电平(模块内 2FF 同步)
    input  wire        i_vs,
    input  wire        i_de,
    input  wire [15:0] i_data,
    output wire        o_vs,
    output wire        o_de,
    output wire [15:0] o_data,
    // LUT 写端口(控制域)
    input  wire        wr_clk,
    input  wire        i_we,
    input  wire [1:0]  i_wc,          // 0=R 1=G 2=B
    input  wire [7:0]  i_wa,
    input  wire [7:0]  i_wd
);

// ---- 565 -> 888 位复制展宽 ----
wire [7:0] r8 = {i_data[15:11], i_data[15:13]};   // 5bit 复制成 8bit
//   ★ FIX 2026-10-16: 原 {i_data[15:13], i_data[15:13]} 只有 6bit, 赋 8bit 高位补0
//     -> R 索引仅 0..63, 恒等表下 R 输出最大 7/31 => 开启增强后全图偏绿. 已改为完整5bit+高3位复制
wire [7:0] g8 = {i_data[10:5],  i_data[10:9] };   // 6bit 复制成 8bit
wire [7:0] b8 = {i_data[4:0],   i_data[4:2]  };   // 5bit 复制成 8bit

// ---- 3 通道 LUT ----
wire [7:0] lut_r, lut_g, lut_b;
wire we_r = i_we && (i_wc == 2'd0);
wire we_g = i_we && (i_wc == 2'd1);
wire we_b = i_we && (i_wc == 2'd2);

enh_lut_ram u_lut_r (
    .wr_clk(wr_clk), .wr_en(we_r), .wr_addr(i_wa), .wr_data(i_wd),
    .rd_clk(pix_clk), .rd_addr(r8), .rd_data(lut_r)
);
enh_lut_ram u_lut_g (
    .wr_clk(wr_clk), .wr_en(we_g), .wr_addr(i_wa), .wr_data(i_wd),
    .rd_clk(pix_clk), .rd_addr(g8), .rd_data(lut_g)
);
enh_lut_ram u_lut_b (
    .wr_clk(wr_clk), .wr_en(we_b), .wr_addr(i_wa), .wr_data(i_wd),
    .rd_clk(pix_clk), .rd_addr(b8), .rd_data(lut_b)
);

// ---- 使能 2FF 同步 ----
reg en_s0, en_s1;
always @(posedge pix_clk or negedge rst_n) begin
    if (!rst_n) begin en_s0 <= 1'b0; en_s1 <= 1'b0; end
    else begin en_s0 <= i_en; en_s1 <= en_s0; end
end

// ---- 同步/数据 1 拍延迟 (与 LUT 读延迟对齐) ----
reg vs_d1, de_d1;
reg [15:0] dt_d1;
always @(posedge pix_clk or negedge rst_n) begin
    if (!rst_n) begin vs_d1 <= 1'b0; de_d1 <= 1'b0; dt_d1 <= 16'd0; end
    else begin
        vs_d1 <= i_vs;
        de_d1 <= i_de;
        dt_d1 <= i_data;
    end
end

// ---- 截回 565 + 旁路选择 ----
wire [15:0] enh_data = {lut_r[7:3], lut_g[7:2], lut_b[7:3]};
assign o_data = en_s1 ? enh_data : dt_d1;
assign o_de   = de_d1;
assign o_vs   = vs_d1;

endmodule
