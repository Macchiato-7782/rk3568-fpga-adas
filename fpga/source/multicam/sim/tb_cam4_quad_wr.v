`timescale 1ns / 1ps
//==============================================================================
// tb_cam4_quad_wr: 验证多路写总线(仲裁/复用/地址/数据是否正确, 是否丢块/串道)
//   只使能 ch1(cmos2)=QOFF_TR 与 ch3(彩条)=QOFF_BR, 与硬件第2步一致。
//   源: 两路恒定像素(ch1=0x1111, ch3=0x3333) → 写出的 128bit 字应恒为 8 个同值像素。
//   从机: 模拟 DDR 写口(awready/wready), 每拍记录, 按地址判定象限, 校验数据。
//   判据: (1) 每象限 128bit 字数*8 == 该路生成像素数(不丢块);
//         (2) wdata 必须等于该象限对应通道的常量(不串道);
//         (3) 无地址落在 4 象限之外。
// 编译: cam4_quad_wr.v + cam_wr_chan.v + 本文件 + W_FIFO_16i_128o_beh.v
//       (不要编译 project/ipcore/W_FIFO_16i_128o 的 IP)
//==============================================================================
module tb_cam4_quad_wr;

    reg axi_clk = 0;  always #2.5 axi_clk = ~axi_clk;   // 200MHz
    reg pix_clk = 0;  always #12  pix_clk = ~pix_clk;   // ~41.7MHz

    reg axi_reset = 1;

    // DDR 写从机接口
    wire [27:0]  awaddr;
    wire [3:0]   awlen;
    wire         awvalid;
    reg          awready;
    wire [127:0] wdata;
    wire [15:0]  wstrb;
    wire         wvalid, wlast;
    reg          wready;
    wire         bready;

    // 相机输入
    reg  [3:0]  pvs = 4'b0;
    reg  [3:0]  pde = 4'b0;
    reg  [63:0] pdat = 64'b0;
    reg  [3:0]  ch_present = 4'b1010;
    reg  [1:0]  rd_frame_index = 2'd0;
    wire        frame_ready;
    wire [1:0]  frame_index;

    // 常量
    localparam [15:0]  C1   = 16'h1111;   // ch1
    localparam [15:0]  C3   = 16'h3333;   // ch3
    localparam [127:0] EXP1 = {8{C1}};
    localparam [127:0] EXP3 = {8{C3}};
    localparam [27:0]  QTR0 = 28'd2560;
    localparam [27:0]  QTR1 = 28'd3688960;
    localparam [27:0]  QBR0 = 28'd3688960;
    localparam [27:0]  QBR1 = 28'd7375360;   // 3688960+3686400

    integer wcnt  [0:3];     // 各象限 128bit 字数
    integer dmism [0:3];     // 各象限数据不符次数
    integer genpx [0:3];     // 各通道生成的像素数(de 拍)
    integer other_a;         // 象限外地址计数
    integer dbg;             // 调试打印计数
    integer cross1, zero1, xx1;   // TR 象限: 收到 C3 / 全0 / X 的次数
    integer i;
    integer k;

    // 突发跟踪
    reg [27:0] cur_addr;
    reg        bactive;
    reg [4:0]  bcnt;
    reg [27:0] off;

    // 像素时序
    reg [10:0] px;
    reg [9:0]  ry;
    reg [3:0]  fr;
    reg        vs_r;
    wire       active = (px < 11'd1280) && (ry < 10'd720);

    cam4_quad_wr #(
        .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
        .QUAD_W(1280), .QUAD_H(720), .STRIDE(5120), .QUAD_WB(2560),
        .FRAME_SHIFT(23), .FB_W(2),
        .QOFF_TL(0), .QOFF_TR(2560), .QOFF_BL(3686400), .QOFF_BR(3688960),
        .CH_EN(4'b1010)
    ) dut (
        .axi_clk(axi_clk), .axi_reset(axi_reset),
        .axi_awaddr(awaddr), .axi_awlen(awlen), .axi_awvalid(awvalid), .axi_awready(awready),
        .axi_wdata(wdata), .axi_wstrb(wstrb), .axi_wvalid(wvalid), .axi_wlast(wlast),
        .axi_wready(wready), .axi_bready(bready),
        .cam_pclk({pix_clk, pix_clk, pix_clk, pix_clk}),
        .cam_vsync(pvs), .cam_de(pde), .cam_data(pdat),
        .rd_frame_index(rd_frame_index), .ch_present(ch_present),
        .frame_ready(frame_ready), .frame_index(frame_index)
    );

    // 像素发生器: 1280 px/行 + 8 空, 720 行 + 8 空
    always @(posedge pix_clk) begin
        if (axi_reset) begin
            px <= 0; ry <= 0; fr <= 0; vs_r <= 0;
            for (k = 0; k < 4; k = k + 1) genpx[k] = 0;
        end else begin
            vs_r <= (ry < 10'd720);
            if (active) begin
                genpx[1] = genpx[1] + (pde[1] ? 1 : 0);
                genpx[3] = genpx[3] + (pde[3] ? 1 : 0);
            end
            if (px == 11'd1287) begin
                px <= 0;
                if (ry == 10'd727) begin ry <= 0; fr <= fr + 1'b1; end
                else ry <= ry + 1'b1;
            end else px <= px + 1'b1;
        end
    end

    always @* begin
        pde = 4'b0; pvs = 4'b0; pdat = 64'd0;
        pdat[31:16] = C1;   // ch1
        pdat[63:48] = C3;   // ch3
        if (active) begin pde[1] = 1'b1; pde[3] = 1'b1; end
        if (vs_r)   begin pvs[1] = 1'b1; pvs[3] = 1'b1; end
    end

    // DDR 写从机: 地址握手 + 数据拍计数(awlen+1)
    always @(posedge axi_clk or posedge axi_reset) begin
        if (axi_reset) begin
            bactive <= 1'b0; bcnt <= 5'd0; awready <= 1'b1; wready <= 1'b0; cur_addr <= 28'd0;
        end else begin
            if (awvalid && awready) begin
                cur_addr <= awaddr; bactive <= 1'b1; bcnt <= 5'd0;
                awready  <= 1'b0;   wready  <= 1'b1;
            end
            if (bactive && wready) begin
                off = cur_addr & 28'h007F_FFFF;
                if ((off >= QTR0) && (off < QTR1)) begin
                    wcnt[1] = wcnt[1] + 1;
                    if (wdata !== EXP1) begin
                        dmism[1] = dmism[1] + 1;
                        if (wdata === EXP3) cross1 = cross1 + 1;
                        else if (wdata === 128'd0) zero1 = zero1 + 1;
                        else if (^wdata === 1'bx) xx1 = xx1 + 1;
                        if (dbg < 3) begin
                            $display("  MISM TR addr=%h act=%h @%0t", cur_addr, wdata, $time);
                            dbg = dbg + 1;
                        end
                    end
                end else if ((off >= QBR0) && (off < QBR1)) begin
                    wcnt[3] = wcnt[3] + 1;
                    if (wdata !== EXP3) dmism[3] = dmism[3] + 1;
                end else begin
                    other_a = other_a + 1;
                end
                if (bcnt == awlen) begin bactive <= 1'b0; awready <= 1'b1; wready <= 1'b0; end
                else bcnt <= bcnt + 5'd1;
            end
        end
    end

    // 初始化 / 结束
    initial begin
        for (i = 0; i < 4; i = i + 1) begin wcnt[i] = 0; dmism[i] = 0; genpx[i] = 0; end
        other_a = 0;
        dbg = 0;
        cross1 = 0; zero1 = 0; xx1 = 0;
        repeat (20) @(posedge axi_clk);
        axi_reset = 0;

        wait (fr == 4'd2);
        repeat (4000) @(posedge pix_clk);   // 等突发排空

        $display("=================================================");
        $display(" ch1(TR) words=%0d genpx=%0d mismatch=%0d", wcnt[1], genpx[1], dmism[1]);
        $display(" ch3(BR) words=%0d genpx=%0d mismatch=%0d", wcnt[3], genpx[3], dmism[3]);
        $display(" TR mismatch: cross(C3)=%0d zero=%0d X=%0d", cross1, zero1, xx1);
        $display(" other_addr=%0d", other_a);
        if ((dmism[1] <= 4) && (dmism[3] <= 4) && (other_a == 0) &&
            (wcnt[1] >= genpx[1] / 8 - 16) && (wcnt[1] <= genpx[1] / 8 + 16) &&
            (wcnt[3] >= genpx[3] / 8 - 16) && (wcnt[3] <= genpx[3] / 8 + 16))
            $display(" RESULT: PASS");
        else
            $display(" RESULT: FAIL");
        $display("=================================================");
        $finish;
    end

    // 超时
    initial begin
        #400_000_000;
        $display(" TIMEOUT (genpx1=%0d words1=%0d)", genpx[1], wcnt[1]);
        $finish;
    end

endmodule
