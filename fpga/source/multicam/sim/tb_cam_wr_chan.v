`timescale 1ns / 1ps
//==============================================================================
// tb_cam_wr_chan : 单个 cam_wr_chan 的"同源 vs 异源时钟"对比
//   流: 常量 P, 768 px/行 x 4 行
//   从口写法照抄已验证的 tb_cam4_quad_wr (不按 wvalid 门控, 只查突发基址+数据)
//   用法: +define+SAMECLK -> pix_clk=axi_clk ; 不给 -> 异源
//==============================================================================
module tb_cam_wr_chan;
    reg axi_clk = 0; always #2.5 axi_clk = ~axi_clk;   // 200MHz
`ifdef SAMECLK
    reg pix_clk = 0; always #2.5 pix_clk = ~pix_clk;
`else
    reg pix_clk = 0; always #12  pix_clk = ~pix_clk;   // ~41.7MHz
`endif
    reg axi_reset = 1;

    wire [27:0] awaddr; wire [3:0] awlen; wire awvalid; reg awready;
    wire [127:0] wdata; wire [15:0] wstrb; wire wvalid, wlast; reg wready;
    wire bus_req, burst_busy, done_pulse;

    localparam [15:0]  P   = 16'h0F0F;
    localparam [127:0] EXP = {8{P}};

    // 流信号(先声明)
    reg pvs = 0, pde = 0; reg [15:0] pdat = 0;
    reg [10:0] px = 0; reg [9:0] ry = 0;
    wire active = (px < 11'd768) && (ry < 10'd4);

    cam_wr_chan #(
        .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
        .QUAD_W(768), .QUAD_H(4), .STRIDE(1536), .QUAD_WB(1536),
        .FRAME_SHIFT(23), .FB_W(2), .QOFF(28'h0040_0000)
    ) dut (
        .axi_clk(axi_clk), .axi_reset(axi_reset), .wr_frame(2'd0), .bus_grant(1'b1),
        .axi_awready(awready), .axi_wready(wready),
        .pix_clk(pix_clk), .pix_vsync(pvs), .pix_de(pde), .pix_data(pdat),
        .bus_req(bus_req), .burst_busy(burst_busy),
        .awaddr(awaddr), .awvalid(awvalid), .wdata(wdata), .wstrb(wstrb),
        .wvalid(wvalid), .wlast(wlast), .done_pulse(done_pulse)
    );

    always @(posedge pix_clk) begin
        if (axi_reset) begin px <= 0; ry <= 0; end
        else if (px == 11'd775) begin px <= 0; if (ry < 10'd10) ry <= ry + 1'b1; end
        else px <= px + 1'b1;
    end
    always @* begin
        pde = active;
        pvs = (ry < 10'd4);
        pdat = P;
    end

    // 假 AXI 写从口 (照抄 tb_cam4_quad_wr)
    reg [27:0] cur_addr; reg bactive; reg [4:0] bcnt;
    integer words, good, bad, other, dbg = 0;
    always @(posedge axi_clk or posedge axi_reset) begin
        if (axi_reset) begin bactive<=1'b0; bcnt<=5'd0; awready<=1'b1; wready<=1'b0; cur_addr<=28'd0; end
        else begin
            if (awvalid && awready) begin cur_addr<=awaddr; bactive<=1'b1; bcnt<=5'd0; awready<=1'b0; wready<=1'b1; end
            if (bactive && wready) begin
                if ((cur_addr >= 28'h0040_0000) && (cur_addr < 28'h0040_0000 + 768*4*2)) begin
                    words = words + 1;
                    if (wdata === EXP) good = good + 1; else bad = bad + 1;
                    if (dbg < 4) begin $display("  W addr=%h data=%h", cur_addr, wdata); dbg = dbg + 1; end
                end else other = other + 1;
                if (bcnt == awlen) begin bactive<=1'b0; awready<=1'b1; wready<=1'b0; end
                else bcnt <= bcnt + 5'd1;
            end
        end
    end

    initial begin
        words=0; good=0; bad=0; other=0;
        repeat (10) @(posedge axi_clk);
        axi_reset = 0;
        repeat (40000) @(posedge axi_clk);
`ifdef SAMECLK
        $display("== SAME-CLK : words=%0d good=%0d bad=%0d other=%0d ==", words, good, bad, other);
`else
        $display("== DIFF-CLK : words=%0d good=%0d bad=%0d other=%0d ==", words, good, bad, other);
`endif
        if (words == 384 && good == 384 && bad == 0 && other == 0) $display(" RESULT: PASS");
        else                                                   $display(" RESULT: FAIL");
        $finish;
    end

    initial begin #2000000; $display("TIMEOUT words=%0d", words); $finish; end
endmodule
