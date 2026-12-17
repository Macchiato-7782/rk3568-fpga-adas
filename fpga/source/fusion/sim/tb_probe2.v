`timescale 1ns / 1ps
//==============================================================================
// tb_probe2 : 打印每一次 AW(突发起址/长度) + 当时的 row/col, 数突发个数
//==============================================================================
module tb_probe2;
    reg axi_clk = 0; always #2.5 axi_clk = ~axi_clk;
    reg axi_reset = 1;

    wire [27:0] awaddr; wire [3:0] awlen; wire awvalid; reg awready;
    wire [127:0] wdata; wire [15:0] wstrb; wire wvalid, wlast; reg wready;

    reg  [3:0]  pvs = 0, pde = 0;  reg [63:0] pdat = 0;
    reg  [3:0]  ch_present = 4'b0000;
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
        .CH_EN(4'b0000)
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

    reg [27:0] cur_addr; reg bactive; reg [4:0] bb;
    integer nw; integer nburst=0; reg [3:0] lrow=-1; reg [3:0] lcol=-1;
    always @(posedge axi_clk or posedge axi_reset) begin
        if (axi_reset) begin bactive<=0; bb<=0; awready<=1; wready<=0; cur_addr<=0; nw=0; nburst=0; end
        else begin
            if (awvalid && awready) begin
                cur_addr<=awaddr; bactive<=1; bb<=0; awready<=0; wready<=1;
                nburst = nburst + 1;
                if (nburst <= 45)
                    $display("  AW#%0d addr=%h len=%0d (row=%0d col=%0d)", nburst, awaddr, awlen,
                             dut.u_chan4.row, dut.u_chan4.col);
            end
            if (bactive && wready && wvalid) begin
                nw = nw + 1;
                if (bb==awlen) begin bactive<=0; awready<=1; wready<=0; end
                else bb<=bb+1;
            end
        end
    end

    initial begin
        repeat (10) @(posedge axi_clk);
        axi_reset = 0;
        repeat (6000) @(posedge axi_clk);
        $display("DONE nw=%0d nburst=%0d final row=%0d col=%0d", nw, nburst, dut.u_chan4.row, dut.u_chan4.col);
        $finish;
    end
    initial begin #900000; $display("TIMEOUT nw=%0d nburst=%0d row=%0d col=%0d", nw, nburst, dut.u_chan4.row, dut.u_chan4.col); $finish; end
endmodule
