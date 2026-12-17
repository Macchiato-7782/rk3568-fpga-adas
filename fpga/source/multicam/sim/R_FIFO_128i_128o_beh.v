`timescale 1ns / 1ps
// TB 用 R_FIFO_128i_128o 行为模型 (128bit 写 / 128bit 读, 异步)
module R_FIFO_128i_128o (
    input  wire          wr_clk,
    input  wire          wr_rst,
    input  wire          wr_en,
    input  wire [127:0]  wr_data,
    output wire          wr_full,
    output wire          almost_full,
    output wire [13:0]   wr_water_level,

    input  wire          rd_clk,
    input  wire          rd_rst,
    input  wire          rd_en,
    output reg  [127:0]  rd_data,
    output wire          rd_empty,
    output wire          almost_empty,
    output wire [10:0]   rd_water_level
);
    localparam D = 1024;
    reg  [127:0] mem [0:D-1];
    reg  [13:0]  wrp, rdp;
    reg  [13:0]  wrp_d1, wrp_d2;

    always @(posedge wr_clk or posedge wr_rst) begin
        if (wr_rst) wrp <= 14'd0;
        else if (wr_en) wrp <= wrp + 14'd1;
    end
    always @(posedge wr_clk) if (wr_en) mem[wrp[9:0]] <= wr_data;

    always @(posedge rd_clk or posedge rd_rst) begin
        if (rd_rst) begin wrp_d1 <= 14'd0; wrp_d2 <= 14'd0; end
        else        begin wrp_d1 <= wrp;    wrp_d2 <= wrp_d1; end
    end

    wire [13:0] avail = wrp_d2 - rdp;
    assign wr_full        = 1'b0;
    assign almost_full    = 1'b0;
    assign wr_water_level = wrp;
    assign rd_empty       = (avail == 14'd0);
    assign almost_empty   = (avail < 14'd2);
    assign rd_water_level = avail[10:0];

    always @(posedge rd_clk or posedge rd_rst) begin
        if (rd_rst) begin rdp <= 14'd0; rd_data <= 128'd0; end
        else if (rd_en && (avail > 14'd0)) begin
            rd_data <= mem[rdp[9:0]];
            rdp     <= rdp + 14'd1;
        end
    end
endmodule
