`timescale 1ns / 1ps
//==============================================================================
// tb_ddr_rd : 读端验证  ddr_frame_rd(rd_sel=1) + axi_rd_arb + 假DDR
//   假DDR 按地址返回带标记数据:  合成区(0..1.84MB)=C0DE..  融合区(4MB..)=F05E..  其它=0
//   观察: 读端 rd_data 流里各类字计数 (判断读的哪块/是否半零)
//==============================================================================
module tb_ddr_rd;
    localparam AW = 28;
    reg axi_clk = 0; always #2.5 axi_clk = ~axi_clk;   // 200MHz
    reg rd_clk  = 0; always #5   rd_clk  = ~rd_clk;    // 100MHz
    reg axi_reset = 1;

    // reader <-> arb(m0)
    wire [AW-1:0] rd_araddr; wire [3:0] rd_arlen; wire rd_arvalid; wire rd_arready;
    wire [127:0]  rd_rdata;  wire rd_rvalid, rd_rlast;
    // arb(m1) 不用
    wire m1_arready;
    // arb <-> DDR
    wire [AW-1:0] s_araddr; wire [3:0] s_arlen; wire s_arvalid; reg s_arready = 0;
    reg  [127:0]  s_rdata = 0; reg s_rvalid = 0, s_rlast = 0;

    // reader 其它
    reg          rd_en = 0;
    reg  [11:0]  dma_wr_addr = 12'h09F;
    wire [127:0] rdout; wire rd_empty;
    wire [1:0]   rd_frame_index_w;

    ddr_frame_rd #(
        .C_ADDR_W(AW), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
        .FRAME_SIZE(1280*720*2), .FRAME_CHUNKS(720), .FRAME_SHIFT(23), .FB_W(2),
        .FUSED_OFF(32'h0040_0000), .FUSED_SIZE(768*360*2)
    ) u_rd (
        .axi_clk(axi_clk), .axi_reset(axi_reset),
        .axi_araddr(rd_araddr), .axi_arlen(rd_arlen), .axi_arvalid(rd_arvalid), .axi_arready(rd_arready),
        .axi_rdata(rd_rdata), .axi_rvalid(rd_rvalid), .axi_rlast(rd_rlast),
        .rd_clk(rd_clk), .rd_rst(axi_reset), .rd_en(rd_en), .dma_wr_addr(dma_wr_addr),
        .rd_data(rdout), .rd_empty(rd_empty),
        .cur_frame_index(2'd0), .rd_sel(1'b1), .cur_read_frame(rd_frame_index_w)
    );

    axi_rd_arb #(.C_ADDR_W(AW)) u_arb (
        .clk(axi_clk), .rst_n(~axi_reset),
        .m0_araddr(rd_araddr), .m0_arlen(rd_arlen), .m0_arvalid(rd_arvalid), .m0_arready(rd_arready),
        .m0_rdata(rd_rdata), .m0_rvalid(rd_rvalid), .m0_rlast(rd_rlast),
        .m1_araddr(28'd0), .m1_arlen(4'd0), .m1_arvalid(1'b0), .m1_arready(m1_arready),
        .m1_rdata(), .m1_rvalid(), .m1_rlast(),
        .s_araddr(s_araddr), .s_arlen(s_arlen), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rdata(s_rdata), .s_rvalid(s_rvalid), .s_rlast(s_rlast)
    );

    // ---- 假 DDR: 按地址标记 ----
    function [127:0] ddr_data;
        input [AW-1:0] a;
        begin
            if ((a >= 28'h0040_0000) && (a < 28'h0040_0000 + 768*360*2))
                ddr_data = {16'hF05E, 48'd0, 48'd0, a[15:0]};
            else if (a < 1280*720*2)
                ddr_data = {16'hC0DE, 48'd0, 48'd0, a[15:0]};
            else
                ddr_data = 128'd0;
        end
    endfunction

    reg [1:0] sst; reg [AW-1:0] la; reg [3:0] bc;
    always @(posedge axi_clk or posedge axi_reset) begin
        if (axi_reset) begin s_arready<=0; s_rvalid<=0; s_rlast<=0; sst<=0; bc<=0; end
        else case (sst)
        0: begin s_arready<=1; s_rvalid<=0; s_rlast<=0;
                 if (s_arvalid && s_arready) begin la<=s_araddr; s_arready<=0; bc<=0; sst<=1; end end
        1: begin s_rdata<=ddr_data(la + {bc,4'd0}); s_rvalid<=1; s_rlast<=(bc==s_arlen);
                 if (bc==s_arlen) sst<=2; else begin bc<=bc+1; end end
        2: begin s_rvalid<=0; s_rlast<=0; s_arready<=1; sst<=0; end
        endcase
    end

    // ---- 驱动 dma_wr_addr 使其周期翻转 0x9F->0xA0 (供读端算帧边界) ----
    reg [3:0] ph = 0;
    always @(posedge rd_clk or posedge axi_reset) begin
        if (axi_reset) begin rd_en<=0; dma_wr_addr<=12'h09F; ph<=0; end
        else begin
            ph <= ph + 1;
            if (ph == 4'd3) begin
                rd_en <= 1'b1;
                dma_wr_addr <= (dma_wr_addr == 12'h09F) ? 12'h0A0 : 12'h09F;
            end else if (ph == 4'd5) rd_en <= 1'b0;
        end
    end

    // ---- 统计读端输出 ----
    integer nF, nC, nZ, nO;
    always @(posedge rd_clk) begin
        if (rd_en && !rd_empty) begin
            if (rdout[127:112] == 16'hF05E) nF = nF + 1;
            else if (rdout[127:112] == 16'hC0DE) nC = nC + 1;
            else if (rdout === 128'd0) nZ = nZ + 1;
            else nO = nO + 1;
        end
    end

    initial begin
        nF=0; nC=0; nZ=0; nO=0;
        repeat (10) @(posedge axi_clk);
        axi_reset = 0;
        repeat (60000) @(posedge axi_clk);
        $display("== 读端输出: F05E(融合)=%0d  C0DE(合成)=%0d  ZERO=%0d  OTHER=%0d ==", nF, nC, nZ, nO);
        if (nF > 0 && nC == 0 && nZ == 0) $display(" RESULT: PASS (读端只读到融合区、无零/无串区)");
        else if (nC > 0)                  $display(" RESULT: FAIL (读端读到了合成区 C0DE -> 地址/rd_sel 有问题)");
        else if (nZ > 0)                  $display(" RESULT: FAIL (读端出现零字)");
        else                              $display(" RESULT: ? (没读到数据, 检查 rd_en/帧边界)");
        $finish;
    end
    initial begin #4000000; $display("TIMEOUT F05E=%0d C0DE=%0d Z=%0d O=%0d", nF, nC, nZ, nO); $finish; end
endmodule
