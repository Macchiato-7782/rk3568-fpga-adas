//==============================================================================
// W_FIFO_16i_128o : 行为级仿真模型 (仅仿真用, 不参与综合)
//   16bit 入 / 128bit 出, 8 个输入字组装 1 个输出字(首字在低 16bit)
//   首字直通(FWFT): rd_data 在 rd_en 之前就有效(与 Pango IP 行为一致)
//   水位 rd_water_level 单位 = 输出字数(128bit)
//   注意: 本模型假定 wr_clk 与 rd_clk 为同一时钟(仿真里两域用同一时钟)
//==============================================================================
`timescale 1ns / 1ps
module W_FIFO_16i_128o (
    input  wire         wr_clk,
    input  wire         wr_rst,
    input  wire         wr_en,
    input  wire [15:0]  wr_data,
    output wire         wr_full,
    output wire [12:0]  wr_water_level,

    input  wire         rd_clk,
    input  wire         rd_rst,
    input  wire         rd_en,
    output wire [127:0] rd_data,

    output wire         almost_full,
    output wire         rd_empty,
    output wire [10:0]  rd_water_level,
    output wire         almost_empty
);

localparam DEPTH = 512;                 // 输出字数

reg [127:0] mem [0:DEPTH-1];
reg [2:0]   acc_cnt;                    // 已凑的 16bit 数 0..7
reg [127:0] acc;                        // 组装缓冲
reg [9:0]   wrptr, rdptr;
reg [10:0]  wcnt;                       // 已存输出字数

wire wr_word = wr_en && !wr_full && (acc_cnt == 3'd7);
wire rd_word = rd_en && (wcnt != 0);

always @(posedge wr_clk) begin
    if (wr_rst) begin
        acc_cnt <= 3'd0;
        acc     <= 128'd0;
        wrptr   <= 10'd0;
        rdptr   <= 10'd0;
        wcnt    <= 11'd0;
    end else begin
        if (wr_en && !wr_full) begin
            acc <= {wr_data, acc[127:16]};
            if (acc_cnt == 3'd7) begin
                mem[wrptr] <= {wr_data, acc[127:16]};
                acc_cnt    <= 3'd0;
                wrptr      <= (wrptr == DEPTH-1) ? 10'd0 : wrptr + 1'b1;
            end else begin
                acc_cnt <= acc_cnt + 1'b1;
            end
        end
        if (rd_word)
            rdptr <= (rdptr == DEPTH-1) ? 10'd0 : rdptr + 1'b1;

        wcnt <= wcnt + (wr_word ? 1'b1 : 1'b0) - (rd_word ? 1'b1 : 1'b0);
    end
end

assign rd_data        = mem[rdptr];
assign rd_empty       = (wcnt == 0);
assign rd_water_level = wcnt;
assign wr_full        = (wcnt >= DEPTH-2);
assign almost_full    = (wcnt >= DEPTH-4);
assign wr_water_level = {wcnt, 3'b000};
assign almost_empty   = (wcnt == 0);

endmodule
