`timescale 1ns / 1ps
//==============================================================================
// tb_probe3 : 4相机 + 第5路 同时跑, 透视第5路每一拍的 wvalid/wready/data/per-beat地址
//   CH_EN=1111. 看第5路数据在"有相机竞争"时是否被破坏
//==============================================================================
module tb_probe3;
    reg axi_clk = 0; always #2.5 axi_clk = ~axi_clk;
    reg axi_reset = 1;

    wire [27:0] awaddr; wire [3:0] awlen; wire awvalid; reg awready;
    wire [127:0] wdata; wire [15:0] wstrb; wire wvalid, wlast; reg wready;

    reg  [3:0]  pvs = 0, pde = 0;  reg [63:0] pdat = 0;
    reg  [3:0]  ch_present = 4'b1111;
    reg  [1:0]  rd_frame_index = 2'd0;
    wire        frame_ready; wire [1:0] frame_index;

    reg st_vs = 0, st_de = 0; reg [15:0] st_data = 0;
    reg [10:0] s5x = 0; reg [3:0] s5row = 0;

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
        .frame_ready(frame_ready), .frame_index(frame_index)
    );

    // 4 相机流: 640px x 4行, 每相机不同图案
    reg [10:0] ccx = 0; reg [3:0] crow = 0;
    always @(posedge axi_clk) begin
        if (axi_reset) begin ccx<=0; crow<=0; end
        else if (ccx == 11'd647) begin ccx<=0; if (crow<4) crow<=crow+1'b1; end
        else ccx <= ccx+1'b1;
    end
    always @* begin
        pvs = (crow<4) ? 4'b1111 : 4'b0000;
        pde = (ccx<640) ? 4'b1111 : 4'b0000;
        pdat[15:0]   = 16'h1000 + {12'd0, ccx[3:0]};
        pdat[31:16]  = 16'h2000 + {12'd0, ccx[3:0]};
        pdat[47:32]  = 16'h3000 + {12'd0, ccx[3:0]};
        pdat[63:48]  = 16'h4000 + {12'd0, ccx[3:0]};
    end

    // 第5路流
    always @(posedge axi_clk) begin
        if (axi_reset) begin s5x<=0; s5row<=0; end
        else if (s5x == 11'd775) begin s5x<=0; if (s5row<4) s5row<=s5row+1'b1; end
        else s5x <= s5x+1'b1;
    end
    always @* begin
        st_de   = (s5x < 11'd768);
        st_vs   = (s5row < 4);
        st_data = {s5row[3:0], 1'b0, s5x[10:0]};   // (row<<12)|px : 全局唯一, 任何错位/半突发都能分辨
    end

    reg [27:0] cur_addr; reg bactive; reg [4:0] bb;
    integer nw; integer nburst=0; integer d5=0;
    reg [5:0] lbrd = 0; reg lbcnt = 0; reg lwv4 = 0;
    always @(posedge axi_clk) if (!axi_reset) begin
        if (dut.u_chan4.brd !== lbrd) begin
            if (!dut.grant4)
                $display("!! brd4 %0d -> %0d while grant4=0 (gsel=%0d wready=%b wv4=%b)", lbrd, dut.u_chan4.brd, dut.gsel, wready, dut.u_chan4.wvalid);
            lbrd = dut.u_chan4.brd;
        end
        if (dut.u_chan4.wvalid && wready && !dut.grant4)
            $display("!! 5th wvalid&&wready but grant4=0 (gsel=%0d)", dut.gsel);
    end
    always @(posedge axi_clk or posedge axi_reset) begin
        if (axi_reset) begin bactive<=0; bb<=0; awready<=1; wready<=0; cur_addr<=0; nw=0; nburst=0; end
        else begin
            if (awvalid && awready) begin
                cur_addr<=awaddr; bactive<=1; bb<=0; awready<=0; wready<=1;
                nburst = nburst + 1;
                if (nburst <= 30)
                    $display("  AW#%0d addr=%h len=%0d (row=%0d col=%0d)", nburst, awaddr, awlen,
                             dut.u_chan4.row, dut.u_chan4.col);
            end
            if (bactive && wready && wvalid) begin
                nw = nw + 1;
                if (((cur_addr + {23'd0,bb}*16) >= 28'h0040_0000) && ((cur_addr + {23'd0,bb}*16) < 28'h0040_8000) && (wdata[15:8] !== 8'd0)) begin
                    if (d5 < 12) $display("  !!FOREIGN word=%h data=%h gsel=%0d g4=%b", (cur_addr + {23'd0,bb}*16), wdata, dut.gsel, dut.grant4);
                    d5 = d5 + 1000;
                end
                if (cur_addr >= 28'h0040_0000 && cur_addr < 28'h0040_0000 + 6144 && d5 < 40) begin
                    $display("    beat addr=%h data=%h", cur_addr + {23'd0,bb}*16, wdata); d5=d5+1;
                end
                if (bb==awlen) begin bactive<=0; awready<=1; wready<=0; end
                else bb<=bb+1;
            end
        end
    end

    initial begin
        repeat (10) @(posedge axi_clk);
        axi_reset = 0;
        repeat (8000) @(posedge axi_clk);
        $display("DONE nw=%0d nburst=%0d", nw, nburst);
        $finish;
    end
    initial begin #1500000; $display("TIMEOUT nw=%0d nburst=%0d", nw, nburst); $finish; end
endmodule
