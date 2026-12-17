//==============================================================================
// R_FIFO_128i_128o : 行为级仿真模型 (仅仿真用)
//   128bit 入 / 128bit 出, 首字直通(FWFT)
//   注意: 假定 wr_clk 与 rd_clk 为同一时钟(仿真里两域用同一时钟)
//==============================================================================
`timescale 1ns / 1ps
module R_FIFO_128i_128o (
    input  wire         wr_clk,
    input  wire         wr_rst,
    input  wire         wr_en,
    input  wire [127:0] wr_data,
    output wire         wr_full,
    output wire [10:0]  wr_water_level,

    input  wire         rd_clk,
    input  wire         rd_rst,
    input  wire         rd_en,
    output wire [127:0] rd_data,

    output wire         almost_full,
    output wire         rd_empty,
    output wire [10:0]  rd_water_level,
    output wire         almost_empty
);

localparam DEPTH = 1024;

reg [127:0] mem [0:DEPTH-1];
reg [10:0]  wrptr, rdptr;
reg [11:0]  cnt;

wire do_wr = wr_en && !wr_full;
wire do_rd = rd_en && !rd_empty;

always @(posedge wr_clk) begin
    if (wr_rst) begin
        wrptr <= 11'd0;
        rdptr <= 11'd0;
        cnt   <= 12'd0;
    end else begin
        if (do_wr) begin
            mem[wrptr] <= wr_data;
            wrptr      <= (wrptr == DEPTH-1) ? 11'd0 : wrptr + 1'b1;
        end
        if (do_rd)
            rdptr <= (rdptr == DEPTH-1) ? 11'd0 : rdptr + 1'b1;

        cnt <= cnt + (do_wr ? 1'b1 : 1'b0) - (do_rd ? 1'b1 : 1'b0);
    end
end

assign rd_data        = mem[rdptr];
assign rd_empty       = (cnt == 0);
assign rd_water_level = cnt[10:0];
assign wr_full        = (cnt >= DEPTH-2);
assign almost_full    = (cnt >= DEPTH-32);
assign wr_water_level = cnt[10:0];
assign almost_empty   = (cnt <= 1);

endmodule
