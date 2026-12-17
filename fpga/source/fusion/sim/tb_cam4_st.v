`timescale 1ns / 1ps
//==============================================================================
// tb_cam4_st : 聚焦验证 cam4_quad_wr 的"第5路(融合流)"写出
//   只跑第5路(相机通道 CH_EN=0 全禁), 5th stream = 常量像素 P, 768x4, 行步长1536
//   期望: 写入地址落在融合区 [4MB, 4MB+768*4*2), 数据恒为 {8{P}}, 字数=768*4/8=384
//==============================================================================
module tb_cam4_st;
    reg axi_clk = 0; always #2.5 axi_clk = ~axi_clk;
    reg axi_reset = 1;

    wire [27:0]  awaddr; wire [3:0] awlen; wire awvalid; reg awready;
    wire [127:0] wdata;  wire [15:0] wstrb; wire wvalid, wlast; reg wready;
    wire bready;

    reg  [3:0]  pvs = 4'b0, pde = 4'b0;
    reg  [63:0] pdat = 64'b0;
    reg  [3:0]  ch_present = 4'b0000;
    reg  [1:0]  rd_frame_index = 2'd0;
    wire        frame_ready; wire [1:0] frame_index;

    // 第5路像素流 (先声明)
    reg         st_vs = 0, st_de = 0;
    reg  [15:0] st_data = 0;

    localparam [15:0]  P = 16'h0F0F;
    localparam [127:0] EXP = {8{P}};
    localparam [27:0]  ST_OFF = 28'h0040_0000;
    localparam integer ST_BYTES = 768*4*2;

    cam4_quad_wr #(
        .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
        .QUAD_W(1280), .QUAD_H(720), .STRIDE(5120), .QUAD_WB(2560),
        .FRAME_SHIFT(23), .FB_W(2),
        .QOFF_TL(0), .QOFF_TR(2560), .QOFF_BL(3686400), .QOFF_BR(3688960),
        .QOFF_ST(28'h0040_0000), .ST_W(768), .ST_H(4), .ST_STRIDE(1536),
        .CH_EN(4'b0000)
    ) dut (
        .axi_clk(axi_clk), .axi_reset(axi_reset),
        .axi_awaddr(awaddr), .axi_awlen(awlen), .axi_awvalid(awvalid), .axi_awready(awready),
        .axi_wdata(wdata), .axi_wstrb(wstrb), .axi_wvalid(wvalid), .axi_wlast(wlast),
        .axi_wready(wready), .axi_bready(bready),
        .cam_pclk({axi_clk, axi_clk, axi_clk, axi_clk}),
        .cam_vsync(pvs), .cam_de(pde), .cam_data(pdat),
        .st_vsync(st_vs), .st_de(st_de), .st_data(st_data),
        .rd_frame_index(rd_frame_index), .ch_present(ch_present),
        .frame_ready(frame_ready), .frame_index(frame_index)
    );

    // 第5路像素流: 768 px/行, 4 行, 行间 8 拍
    reg [10:0] sx = 0;
    reg [3:0]  srow = 0;
    always @(posedge axi_clk) begin
        if (axi_reset) begin sx <= 0; srow <= 0; end
        else begin
            st_de <= (sx < 11'd768);
            st_vs <= (srow < 4);
            if (sx == 11'd775) begin
                sx <= 0;
                if (srow < 4) srow <= srow + 1;
            end else sx <= sx + 1;
        end
    end
    always @* st_data = P;

    // 假 DDR 写从机 (用锁存地址 cur_addr)
    integer wcnt, mism, other, zero, dbg = 0;
    reg [27:0] cur_addr; reg bactive; reg [4:0] bcnt;
    always @(posedge axi_clk or posedge axi_reset) begin
        if (axi_reset) begin bactive<=0; bcnt<=0; awready<=1; wready<=0; cur_addr<=0; end
        else begin
            if (awvalid && awready) begin cur_addr<=awaddr; bactive<=1; bcnt<=0; awready<=0; wready<=1;
                 if (dbg < 6) $display("  AW addr=%h awlen=%0d", awaddr, awlen); end
            if (bactive && wready) begin
                if (dbg < 6) begin $display("  W  addr=%h data=%h", cur_addr, wdata); dbg = dbg + 1; end
                if ((cur_addr >= ST_OFF) && (cur_addr < ST_OFF + ST_BYTES)) begin
                    wcnt = wcnt + 1;
                    if (wdata !== EXP) begin mism = mism + 1; if (wdata === 128'd0) zero = zero + 1; end
                end else other = other + 1;
                if (bcnt == awlen) begin bactive<=0; awready<=1; wready<=0; end
                else bcnt <= bcnt + 5'd1;
            end
        end
    end

    initial begin
        wcnt=0; mism=0; other=0; zero=0;
        repeat (10) @(posedge axi_clk);
        axi_reset = 0;
        repeat (60000) @(posedge axi_clk);
        $display("ST words=%0d (exp384) mismatch=%0d zero=%0d other_addr=%0d", wcnt, mism, zero, other);
        if (mism == 0 && other == 0 && wcnt == 384) $display(" RESULT: PASS");
        else                                       $display(" RESULT: FAIL");
        $finish;
    end

    initial begin #400_000_000; $display("TIMEOUT words=%0d", wcnt); $finish; end
endmodule
