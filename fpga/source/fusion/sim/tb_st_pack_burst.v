`timescale 1ns / 1ps
//==============================================================================
// tb_st_pack_burst : 验证无 FIFO 的第5路(融合流)打包+突发写
//   流(axi_clk 域): 常量 P, 768 px/行 x 4 行
//   期望: 384 字, 数据恒 {8{P}}, 地址在融合区 [4MB,..), 无区外/零/错
//==============================================================================
module tb_st_pack_burst;
    reg clk = 0; always #2.5 clk = ~clk;   // 200MHz, 读写同源
    reg rst = 1;

    wire [27:0] awaddr; wire [3:0] awlen; wire awvalid; reg awready;
    wire [127:0] wdata; wire [15:0] wstrb; wire wvalid, wlast; reg wready;

    localparam [15:0]  P   = 16'h0F0F;
    localparam [127:0] EXP = {8{P}};

    // 流信号(先声明)
    reg pvs = 0, pde = 0; reg [15:0] pdat = 0;
    reg [10:0] px = 0; reg [9:0] ry = 0;
    wire active = (px < 11'd768) && (ry < 10'd4);

    st_pack_burst #(
        .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
        .QUAD_W(768), .QUAD_H(4), .STRIDE(1536), .QUAD_WB(1536),
        .FRAME_SHIFT(23), .FB_W(2), .QOFF(28'h0040_0000)
    ) dut (
        .axi_clk(clk), .axi_reset(rst), .wr_frame(2'd0), .bus_grant(1'b1),
        .axi_awready(awready), .axi_wready(wready),
        .pix_clk(clk), .pix_vsync(pvs), .pix_de(pde), .pix_data(pdat),
        .bus_req(), .burst_busy(),
        .awaddr(awaddr), .awvalid(awvalid), .wdata(wdata), .wstrb(wstrb),
        .wvalid(wvalid), .wlast(wlast), .done_pulse()
    );

    always @(posedge clk) begin
        if (rst) begin px <= 0; ry <= 0; end
        else if (px == 11'd775) begin px <= 0; if (ry < 10'd6) ry <= ry + 1'b1; end
        else px <= px + 1'b1;
    end
    always @* begin
        pde = active;
        pvs = (ry < 10'd4);     // 帧内高, 帧尾下降沿 -> EOF
        pdat = P;
    end

    reg [27:0] cur_addr; reg bactive; reg [4:0] bcnt;
    integer words, good, bad, other, dbg = 0;
    always @(posedge clk or posedge rst) begin
        if (rst) begin bactive<=0; bcnt<=0; awready<=1; wready<=0; cur_addr<=0; end
        else begin
            if (awvalid && awready) begin cur_addr<=awaddr; bactive<=1; bcnt<=0; awready<=0; wready<=1; end
            if (bactive && wready && wvalid) begin
                if ((cur_addr >= 28'h0040_0000) && (cur_addr < 28'h0040_0000 + 768*4*2)) begin
                    words = words + 1;
                    if (wdata === EXP) good = good + 1; else bad = bad + 1;
                    if (dbg < 3) begin $display("  W addr=%h data=%h", cur_addr, wdata); dbg=dbg+1; end
                end else other = other + 1;
                if (bcnt == awlen) begin bactive<=0; awready<=1; wready<=0; end
                else bcnt <= bcnt + 5'd1;
            end
        end
    end

    initial begin
        words=0; good=0; bad=0; other=0;
        repeat (10) @(posedge clk); rst = 0;
        repeat (60000) @(posedge clk);
        $display("== st_pack_burst : words=%0d good=%0d bad=%0d other=%0d ==", words, good, bad, other);
        if (words == 384 && good == 384 && bad == 0 && other == 0) $display(" RESULT: PASS");
        else                                                       $display(" RESULT: FAIL");
        $finish;
    end
    initial begin #2000000; $display("TIMEOUT words=%0d", words); $finish; end
endmodule
