`timescale 1ns / 1ps
//==============================================================================
// tb_cam4_st5 : cam4_quad_wr 5 路并发写(4相机 + 第5路融合) + 确定性 DDR 写从口
//   目的: 直接看"融合区"写出来的数据对不对 (一刀切 写侧 vs 读侧)
//   4 相机: 常量 C0..C3 ;  第5路: 常量 P
//   期望: 融合区字全 = {8{P}}
//==============================================================================
module tb_cam4_st5;
    reg axi_clk = 0; always #2.5 axi_clk = ~axi_clk;   // 200MHz
    reg pix_clk = 0; always #12  pix_clk = ~pix_clk;   // ~41.7MHz (4相机)
    reg axi_reset = 1;

    wire [27:0] awaddr; wire [3:0] awlen; wire awvalid; reg awready;
    wire [127:0] wdata; wire [15:0] wstrb; wire wvalid, wlast; reg wready;

    reg  [3:0]  pvs = 0, pde = 0;  reg [63:0] pdat = 0;
    reg  [3:0]  ch_present = 4'b1111;
    reg  [1:0]  rd_frame_index = 2'd0;
    wire        frame_ready; wire [1:0] frame_index;

    reg st_vs = 0, st_de = 0; reg [15:0] st_data = 0;
    reg [10:0] s5x = 0; reg [3:0] s5row = 0;

    localparam [15:0] C0=16'h0101, C1=16'h0202, C2=16'h0303, C3=16'h0404, P=16'h0F0F;
    localparam [127:0] EXP5={8{P}};
    localparam [27:0]  OFF5=28'h0040_0000;

    cam4_quad_wr #(
        .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
        .QUAD_W(640), .QUAD_H(4), .STRIDE(2560), .QUAD_WB(1280),
        .FRAME_SHIFT(23), .FB_W(2),
        .QOFF_TL(0), .QOFF_TR(1280), .QOFF_BL(10240), .QOFF_BR(11520),
        .QOFF_ST(28'h0040_0000), .ST_W(768), .ST_H(4), .ST_STRIDE(1536),
        .CH_EN(4'b1111)
    ) dut (
        .axi_clk(axi_clk), .axi_reset(axi_reset),
        .axi_awaddr(awaddr), .axi_awlen(awlen), .axi_awvalid(awvalid), .axi_awready(awready),
        .axi_wdata(wdata), .axi_wstrb(wstrb), .axi_wvalid(wvalid), .axi_wlast(wlast),
        .axi_wready(wready), .axi_bready(),
        .cam_pclk({pix_clk,pix_clk,pix_clk,pix_clk}),
        .cam_vsync(pvs), .cam_de(pde), .cam_data(pdat),
        .st_vsync(st_vs), .st_de(st_de), .st_data(st_data),
        .rd_frame_index(rd_frame_index), .ch_present(ch_present),
        .frame_ready(frame_ready), .frame_index(frame_index)
    );

    // 4 相机流: 640 px/行 x 4 行, 行间 8 拍
    reg [10:0] cx = 0; reg [9:0] cy = 0;
    wire cact = (cx < 11'd640) && (cy < 10'd4);
    always @(posedge pix_clk) begin
        if (axi_reset) begin cx<=0; cy<=0; end
        else if (cx == 11'd647) begin cx<=0; if (cy<10'd6) cy<=cy+1'b1; end
        else cx <= cx+1'b1;
    end
    always @* begin
        pde = 4'b0; pvs = 4'b0;
        pdat[15:0]=C0; pdat[31:16]=C1; pdat[47:32]=C2; pdat[63:48]=C3;
        if (cact) pde = 4'b1111;
        if (cy < 10'd4) pvs = 4'b1111;
    end

    // 第5路流: 768 px/行 x 4 行 (组合驱动, 与通过的独立TB一致)
    always @(posedge axi_clk) begin
        if (axi_reset) begin s5x<=0; s5row<=0; end
        else if (s5x == 11'd775) begin s5x<=0; if (s5row<4) s5row<=s5row+1'b1; end
        else s5x <= s5x+1'b1;
    end
    always @* begin
        st_de   = (s5x < 11'd768);
        st_vs   = (s5row < 4);
        st_data = 16'h1100 + {12'd0, s5row};
    end

    // ---- 确定性 DDR 写从口 ----
    reg [27:0] cur_addr; reg bactive; reg [4:0] bcnt;
    integer w5, g5, b5, other;
    integer d5 = 0;
    always @(posedge axi_clk or posedge axi_reset) begin
        if (axi_reset) begin bactive<=1'b0; bcnt<=5'd0; awready<=1'b1; wready<=1'b0; cur_addr<=28'd0; end
        else begin
            if (awvalid && awready) begin cur_addr<=awaddr; bactive<=1'b1; bcnt<=5'd0; awready<=1'b0; wready<=1'b1; end
            if (bactive && wready && wvalid) begin
                if ((cur_addr >= OFF5) && (cur_addr < OFF5 + 768*4*2)) begin
                    w5 = w5 + 1;
                    if (wdata === {8{(16'h1100 + ((cur_addr - OFF5) / 1536))}}) g5 = g5 + 1; else b5 = b5 + 1;
                    if (d5 < 2) begin $display("  ST W addr=%h data=%h", cur_addr, wdata); d5=d5+1; end
                end else other = other + 1;
                if (bcnt == awlen) begin bactive<=1'b0; awready<=1'b1; wready<=1'b0; end
                else bcnt <= bcnt + 5'd1;
            end
        end
    end

    initial begin
        w5=0; g5=0; b5=0; other=0;
        repeat (10) @(posedge axi_clk);
        axi_reset = 0;
        repeat (60000) @(posedge axi_clk);
        $display("== 第5路(融合区): words=%0d good=%0d bad=%0d other=%0d ==", w5, g5, b5, other);
        if (w5 == 384 && g5 == 384 && b5 == 0)
            $display(" RESULT: PASS (5路写侧正常; other含相机象限属正常)");
        else
            $display(" RESULT: FAIL (5路写侧有问题)");
        $finish;
    end
    initial begin #3000000; $display("TIMEOUT w5=%0d", w5); $finish; end
endmodule
