`timescale 1ns / 1ps
//==============================================================================
// tb_frame : 帧同步一致性检查
//   4相机(同步帧) + 第5路(由 frame_ready 触发, 模拟 stitch_top)
//   记录: 每次 wr_frame 变化 / 任一通道 frame_base 变化时, 打印全部 frame_base
//   目的: 第5路(cam 由 pix_vs 锁存)与相机(cam_vsync 锁存)的 frame_base 是否一致
//==============================================================================
module tb_frame;
    reg axi_clk = 0; always #2.5 axi_clk = ~axi_clk;
    reg axi_reset = 1;

    wire [27:0] awaddr; wire [3:0] awlen; wire awvalid; reg awready;
    wire [127:0] wdata; wire [15:0] wstrb; wire wvalid, wlast; reg wready;

    reg  [3:0]  pvs = 0, pde = 0; reg [63:0] pdat = 0;
    reg  [3:0]  ch_present = 4'b1111;
    wire        wr_frame_ready; wire [1:0] wr_frame_index;
    reg  [1:0]  rd_frame_index = 2'd0;

    reg st_vs = 0, st_de = 0; reg [15:0] st_data = 0;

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
        .cam_pclk({axi_clk,axi_clk,axi_clk,axi_clk}),
        .cam_vsync(pvs), .cam_de(pde), .cam_data(pdat),
        .st_vsync(st_vs), .st_de(st_de), .st_data(st_data),
        .rd_frame_index(rd_frame_index), .ch_present(ch_present),
        .frame_ready(wr_frame_ready), .frame_index(wr_frame_index)
    );

    // 4相机: 4 有效行 + 4 消隐行
    reg [10:0] ccx = 0; reg [3:0] crow = 0;
    always @(posedge axi_clk) begin
        if (axi_reset) begin ccx<=0; crow<=0; end
        else if (ccx == 11'd647) begin ccx<=0; crow <= (crow==4'd7) ? 4'd0 : crow+1'b1; end
        else ccx <= ccx+1'b1;
    end
    always @* begin
        pvs = (crow<4) ? 4'b1111 : 4'b0000;
        pde = (crow<4 && ccx<640) ? 4'b1111 : 4'b0000;
        pdat[15:0]={5'd0,ccx[10:0]}; pdat[31:16]={5'd0,ccx[10:0]}+16'h8000;
        pdat[47:32]={5'd0,crow,2'b01}; pdat[63:48]={5'd0,crow,2'b10};
    end

    // ---- 第5路"stitch 模型": frame_ready 后延迟触发, 4行x768px ----
    reg [2:0] sm; reg [10:0] spx; reg [3:0] srow; reg [2:0] drdy;
    always @(posedge axi_clk) begin
        if (axi_reset) begin sm<=0; spx<=0; srow<=0; st_de<=0; st_vs<=0; drdy<=0; end
        else begin
            drdy <= {drdy[1:0], wr_frame_ready};
            case (sm)
            0: begin st_de<=0; if (drdy[1]) begin st_vs<=1; spx<=0; srow<=0; sm<=1; end end
            1: begin st_vs<=0; sm<=2; end
            2: begin // 每行 768 px, 行间留 2 拍
                if (spx < 768) begin st_de<=1; spx<=spx+1; end
                else begin st_de<=0; spx<=0; if (srow==3) sm<=3; else begin srow<=srow+1; sm<=4; end end
                st_data <= {2'b0, srow[3:0], 1'b0, spx[7:0]};
            end
            4: begin st_de<=0; sm<=2; end
            3: begin st_de<=0; sm<=0; end
            endcase
        end
    end

    // 简单写从口
    reg [3:0] wbc; reg [27:0] wa; reg wact;
    always @(posedge axi_clk or posedge axi_reset) begin
        if (axi_reset) begin awready<=1; wready<=0; wact<=0; end
        else begin
            if (awvalid && awready) begin wa<=awaddr; wact<=1; wbc<=0; awready<=0; wready<=1; end
            if (wact && wvalid && wready) begin
                if (wbc==awlen) begin wact<=0; awready<=1; wready<=0; end else wbc<=wbc+1;
            end
        end
    end

    // ---- 监视: frame_base / wr_frame 变化 ----
    reg [1:0] l_wr=2'd0, l_b0=2'd0, l_b1=2'd0, l_b2=2'd0, l_b3=2'd0, l_b4=2'd0;
    always @(posedge axi_clk) begin
        if (!axi_reset) begin
            if (dut.wr_frame!==l_wr || dut.u_chan0.frame_base!==l_b0 || dut.u_chan1.frame_base!==l_b1 ||
                dut.u_chan2.frame_base!==l_b2 || dut.u_chan3.frame_base!==l_b3 || dut.u_chan4.frame_base!==l_b4) begin
                $display("t=%0t wr_frame=%0d | fb: c0=%0d c1=%0d c2=%0d c3=%0d ST=%0d | frame_index=%0d",
                    $time, dut.wr_frame, dut.u_chan0.frame_base, dut.u_chan1.frame_base,
                    dut.u_chan2.frame_base, dut.u_chan3.frame_base, dut.u_chan4.frame_base, wr_frame_index);
                l_wr=dut.wr_frame; l_b0=dut.u_chan0.frame_base; l_b1=dut.u_chan1.frame_base;
                l_b2=dut.u_chan2.frame_base; l_b3=dut.u_chan3.frame_base; l_b4=dut.u_chan4.frame_base;
            end
        end
    end

    initial begin
        repeat (10) @(posedge axi_clk);
        axi_reset = 0;
        repeat (20000) @(posedge axi_clk);
        $display("DONE");
        $finish;
    end
    initial begin #4000000; $display("TIMEOUT"); $finish; end
endmodule
