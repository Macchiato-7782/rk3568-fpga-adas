`timescale 1ns / 1ps
//==============================================================================
// tb_concurrent : 写(cam4_quad_wr: 4相机+第5路) 与 读(ddr_frame_rd rd_sel=1)
//   同时对"同一块共享 DDR"操作 —— 复现板端融合图条纹
//   共享 DDR: 写口(aw/w/b) + 读口(ar/r), 单周期/拍, mem 以 addr[25:4] 索引
//==============================================================================
module tb_concurrent;
    localparam AW = 28;
    reg axi_clk = 0; always #2.5 axi_clk = ~axi_clk;
    reg rd_clk  = 0; always #5   rd_clk  = ~rd_clk;
    reg axi_reset = 1;

    // ---------------- 写口 ----------------
    wire [AW-1:0] w_awaddr; wire [3:0] w_awlen; wire w_awvalid; reg w_awready;
    wire [127:0]  w_wdata;  wire [15:0] w_wstrb; wire w_wvalid, w_wlast; reg w_wready;
    wire          w_bready;

    reg  [3:0]  pvs = 0, pde = 0; reg [63:0] pdat = 0;
    reg  [3:0]  ch_present = 4'b1111;
    wire [1:0]  frame_ready_fi;
    wire        frame_ready; wire [1:0] rd_frame_index_w;
    reg st_vs = 0, st_de = 0; reg [15:0] st_data = 0;
    reg [10:0] s5x = 0; reg [3:0] s5row = 0;

    cam4_quad_wr #(
        .C_ADDR_W(AW), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
        .QUAD_W(640), .QUAD_H(360), .STRIDE(2560), .QUAD_WB(1280),
        .FRAME_SHIFT(23), .FB_W(2),
        .QOFF_TL(0), .QOFF_TR(1280), .QOFF_BL(921600), .QOFF_BR(922880),
        .QOFF_ST(28'h0040_0000), .ST_W(768), .ST_H(360), .ST_STRIDE(1536),
        .CH_EN(4'b1111)
    ) u_wr (
        .axi_clk(axi_clk), .axi_reset(axi_reset),
        .axi_awaddr(w_awaddr), .axi_awlen(w_awlen), .axi_awvalid(w_awvalid), .axi_awready(w_awready),
        .axi_wdata(w_wdata), .axi_wstrb(w_wstrb), .axi_wvalid(w_wvalid), .axi_wlast(w_wlast),
        .axi_wready(w_wready), .axi_bready(w_bready),
        .cam_pclk({axi_clk,axi_clk,axi_clk,axi_clk}),
        .cam_vsync(pvs), .cam_de(pde), .cam_data(pdat),
        .st_vsync(st_vs), .st_de(st_de), .st_data(st_data),
        .rd_frame_index(rd_frame_index_w), .ch_present(ch_present),
        .frame_ready(frame_ready), .frame_index(frame_ready_fi)
    );

    // 4 相机: 640x360, 带消隐(每帧 400 行)
    reg [10:0] ccx = 0; reg [9:0] crow = 0;
    always @(posedge axi_clk) begin
        if (axi_reset) begin ccx<=0; crow<=0; end
        else if (ccx == 11'd647) begin ccx<=0; crow <= (crow==10'd400) ? 10'd0 : crow+1'b1; end
        else ccx <= ccx+1'b1;
    end
    always @* begin
        pvs = (crow<360) ? 4'b1111 : 4'b0000;
        pde = (crow<360 && ccx<640) ? 4'b1111 : 4'b0000;
        pdat[15:0]  = {5'd0, ccx[10:0]};        // ch0 = 像素号
        pdat[31:16] = {5'd0, ccx[10:0]} + 16'h8000;
        pdat[47:32] = {5'd0, crow[9:0], 1'b1};
        pdat[63:48] = {5'd0, crow[9:0], 1'b0};
    end
    // 第5路: 768x360, 带消隐(每帧 400 行)
    always @(posedge axi_clk) begin
        if (axi_reset) begin s5x<=0; s5row<=0; end
        else if (s5x == 11'd775) begin s5x<=0; s5row <= (s5row==4'd15) ? 4'd0 : s5row+1'b1; end
        else s5x <= s5x+1'b1;
    end
    always @* begin st_de = (s5x<768 && s5row<8); st_vs = (s5row<8); st_data = {2'b0, s5row[3:0], 1'b0, s5x[7:0]}; end

    // ---------------- 共享 DDR ----------------
    reg [127:0] mem [0:1048575];
    // 写口
    reg [3:0] wbc; reg [AW-1:0] wa; reg wact; integer nfor=0;
    always @(posedge axi_clk or posedge axi_reset) begin
        if (axi_reset) begin w_awready<=1; w_wready<=0; wact<=0; wbc<=0; nfor=0; end
        else begin
            if (w_awvalid && w_awready) begin wa<=w_awaddr; wact<=1; wbc<=0; w_awready<=0; w_wready<=1; end
            if (wact && w_wvalid && w_wready) begin
                mem[wa[25:4] + wbc] <= w_wdata;
                // 融合区地址上出现了非第5路(高位不为0)的数据?
                if ((wa[25:4]+wbc) >= 28'h0004_0000 && (wa[25:4]+wbc) < 28'h0004_8000 && (w_wdata[15:8] !== 8'd0)) begin
                    nfor = nfor + 1;
                    if (nfor <= 20)
                    $display("  !! 外路写入融合区 word=%h data=%h (gsel=%0d g0=%b g1=%b g2=%b g3=%b g4=%b)",
                             wa[25:4]+wbc, w_wdata, u_wr.gsel, u_wr.grant0, u_wr.grant1, u_wr.grant2, u_wr.grant3, u_wr.grant4);
                end
                if (wbc==w_awlen) begin wact<=0; w_awready<=1; w_wready<=0; end
                else wbc<=wbc+1;
            end
        end
    end

    // ---------------- 读口 + reader + arb ----------------
    wire [AW-1:0] rd_araddr; wire [3:0] rd_arlen; wire rd_arvalid; wire rd_arready;
    wire [127:0]  rd_rdata;  wire rd_rvalid, rd_rlast;
    wire m1_arready;
    wire [AW-1:0] s_araddr; wire [3:0] s_arlen; wire s_arvalid; reg s_arready = 0;
    reg  [127:0]  s_rdata = 0; reg s_rvalid = 0, s_rlast = 0;

    reg          rd_en = 0;
    reg  [11:0]  dma_wr_addr = 12'h09F;
    wire [127:0] rdout; wire rd_empty;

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
        .cur_frame_index(rd_frame_index_w), .rd_sel(1'b1), .cur_read_frame()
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
    reg [1:0] sst; reg [AW-1:0] la; reg [3:0] bc;
    always @(posedge axi_clk or posedge axi_reset) begin
        if (axi_reset) begin s_arready<=0; s_rvalid<=0; s_rlast<=0; sst<=0; bc<=0; end
        else case (sst)
        0: begin s_arready<=1; s_rvalid<=0; s_rlast<=0;
                 if (s_arvalid && s_arready) begin la<=s_araddr; s_arready<=0; bc<=0; sst<=1; end end
        1: begin s_rdata<=mem[la[25:4]+bc]; s_rvalid<=1; s_rlast<=(bc==s_arlen);
                 if (bc==s_arlen) sst<=2; else bc<=bc+1; end
        2: begin s_rvalid<=0; s_rlast<=0; s_arready<=1; sst<=0; end
        endcase
    end

    reg [3:0] ph = 0;
    always @(posedge rd_clk or posedge axi_reset) begin
        if (axi_reset) begin rd_en<=0; dma_wr_addr<=12'h09F; ph<=0; end
        else begin
            ph <= ph + 1;
            if (ph == 4'd3) begin rd_en<=1'b1; dma_wr_addr<=(dma_wr_addr==12'h09F)?12'h0A0:12'h09F; end
            else if (ph == 4'd5) rd_en<=1'b0;
        end
    end

    integer nF, nZ, nO;
    always @(posedge rd_clk) if (rd_en && !rd_empty) begin
        if (rdout === 128'd0) nZ = nZ + 1; else nF = nF + 1;
    end

    integer i;
    initial begin
        nF=0; nZ=0; nO=0;
        repeat (10) @(posedge axi_clk);
        axi_reset = 0;
        repeat (200000) @(posedge axi_clk);
        $display("== reader 输出: 非零=%0d  ZERO=%0d ==", nF, nZ);
        // dump 融合区 第0行 前24个128bit字
        $display("-- 融合区 word0..23 --");
        for (i=0;i<24;i=i+1) $display("  w[%0d] = %h", i, mem[28'h400000>>4 + i]);
        $finish;
    end
    initial begin #2000000; $display("TIMEOUT reader 非零=%0d ZERO=%0d", nF, nZ); $finish; end
endmodule
