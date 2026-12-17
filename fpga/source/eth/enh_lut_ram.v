//==============================================================================
// enh_lut_ram : 256x8 双时钟查找表 RAM (写: 控制域 pclk_div2; 读: 像素域)
//   单库版本; app 在场景切换/渐变档时整表写入(每次更新 256 条)
//==============================================================================
module enh_lut_ram (
    input  wire        wr_clk,
    input  wire        wr_en,
    input  wire [7:0]  wr_addr,
    input  wire [7:0]  wr_data,
    input  wire        rd_clk,
    input  wire [7:0]  rd_addr,
    output reg  [7:0]  rd_data
);

reg [7:0] mem [0:255];

always @(posedge wr_clk) begin
    if (wr_en)
        mem[wr_addr] <= wr_data;
end

always @(posedge rd_clk) begin
    rd_data <= mem[rd_addr];
end

endmodule
