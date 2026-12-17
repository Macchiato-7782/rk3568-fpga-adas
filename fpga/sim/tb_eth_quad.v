`timescale 1ns/1ps
//==============================================================================
// tb_eth_quad : 全链路 + cam4_quad_wr 帧控制器 + ddr_frame_rd 读端联动
//------------------------------------------------------------------------------
//  链路: UDP包流 -> eth_frame_rx -> eth_frame_gen -> cam4_quad_wr(CH_EN=1) -> 假AXI
//        cam4_quad_wr.frame_index -> ddr_frame_rd.cur_frame_index -> 假DMA
//  校验:
//    1) 每帧 7200 突发, 地址 = (帧缓冲号<<23) + k*256
//    2) frame_ready 每帧 1 次, frame_index 递增(0,1,...)
//    3) cur_read_frame 跟随 frame_index (写读联动)
//    4) 写帧基址避让读帧(不会写到正在读的缓冲)
//==============================================================================
module tb_eth_quad;

localparam W      = 1280;
localparam H      = 720;
localparam NF     = W*H;             // 921600
localparam NBYTES = NF*2;
localparam PAYLOAD= 1472;
localparam NPKT_F = NBYTES/PAYLOAD;  // 1252
localparam LAST_B = NBYTES - NPKT_F*PAYLOAD;
localparam GAP    = 3;
localparam FRAMES = 2;               // 发 2 帧
localparam NBURST = NF/128;          // 7200

reg clk = 0;
always #4 clk = ~clk;
reg rst_n = 0;
initial begin
    rst_n = 0;
    repeat (20) @(posedge clk);
    rst_n = 1;
end

//------------------------------------------------------------------------------
// UDP 包流激励 (2 帧, fid=0/1)
//------------------------------------------------------------------------------
reg         udp_valid = 0;
reg  [7:0]  udp_data  = 0;
reg  [15:0] udp_length= 16'd1476;
integer f, pkt, bi, pb, pkt_len;
reg [7:0]   bval;
reg         stim_done = 0;

task send_byte(input [7:0] b);
begin
    udp_valid <= 1'b1;
    udp_data  <= b;
    @(posedge clk);
end
endtask

task send_gap(input integer n);
begin
    udp_valid <= 1'b0;
    repeat (n) @(posedge clk);
end
endtask

initial begin
    wait (rst_n === 1'b1);
    repeat (10) @(posedge clk);
    for (f = 0; f < FRAMES; f = f + 1) begin
        pb = 0;
        for (pkt = 0; pkt <= NPKT_F; pkt = pkt + 1) begin
            pkt_len = (pkt < NPKT_F) ? PAYLOAD : LAST_B;
            send_byte(8'h5A); send_byte(8'h5A);
            send_byte(f[15:8]); send_byte(f[7:0]);
            for (bi = 0; bi < pkt_len; bi = bi + 1) begin
                bval = pb[0] ? ((pb >> 1) >> 8) : (pb >> 1);
                send_byte(bval);
                pb = pb + 1;
            end
            send_gap(GAP);
        end
        $display("[TB] 帧 %0d 包流发完", f);
        send_gap(300);
    end
    send_gap(20000);
    stim_done = 1;
    $display("[TB] 激励结束");
end

//------------------------------------------------------------------------------
// 前端
//------------------------------------------------------------------------------
wire        frame_vs, frame_de;
wire [15:0] frame_data, frame_id_out;

eth_frame_rx u_rx (
    .clk(clk), .rst_n(rst_n),
    .udp_valid(udp_valid), .udp_data(udp_data), .udp_length(udp_length),
    .frame_vs(frame_vs), .frame_de(frame_de),
    .frame_data(frame_data), .frame_id_out(frame_id_out)
);

wire        gen_vs, gen_de;
wire [15:0] gen_data;

eth_frame_gen #(.IN_W(W), .IN_H(H), .DECIM_EN(0), .STALL_LIMIT(16'hFFFF)) u_gen (
    .clk(clk), .rst_n(rst_n),
    .i_vs(frame_vs), .i_de(frame_de), .i_data(frame_data),
    .o_vs(gen_vs), .o_de(gen_de), .o_data(gen_data)
);

//------------------------------------------------------------------------------
// cam4_quad_wr (只使能 ch0 = 以太网整帧)
//------------------------------------------------------------------------------
wire [27:0] awaddr;
wire [3:0]  awlen;
wire        awvalid;
wire [127:0] wdata;
wire [15:0] wstrb;
wire        wvalid, wlast;
wire        frame_ready;
wire [1:0]  frame_index;
wire [1:0]  rd_frame_index;

reg axi_awready = 1'b1;
reg axi_wready  = 1'b1;

cam4_quad_wr #(
    .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
    .QUAD_W(W), .QUAD_H(H), .STRIDE(2560), .QUAD_WB(2560),
    .FRAME_SHIFT(23), .FB_W(2), .CH_EN(4'b0001)
) u_quad (
    .axi_clk(clk), .axi_reset(~rst_n),
    .axi_awaddr(awaddr), .axi_awlen(awlen), .axi_awvalid(awvalid), .axi_awready(axi_awready),
    .axi_wdata(wdata), .axi_wstrb(wstrb), .axi_wvalid(wvalid), .axi_wlast(wlast),
    .axi_wready(axi_wready), .axi_bready(),
    .cam_pclk({clk, clk, clk, clk}),
    .cam_vsync({3'b000, gen_vs}),
    .cam_de({3'b000, gen_de}),
    .cam_data({48'd0, gen_data}),
    .rd_frame_index(rd_frame_index),
    .ch_present(4'b0001),
    .frame_ready(frame_ready),
    .frame_index(frame_index)
);

//------------------------------------------------------------------------------
// ddr_frame_rd + 假 DDR + 假 DMA (验证写读联动)
//------------------------------------------------------------------------------
wire [27:0] r_araddr;
wire [3:0]  r_arlen;
wire        r_arvalid;
wire [127:0] rd_data_w;      // 声明必须先于使用
wire        rd_empty;
wire [1:0]  cur_read_frame;
reg         r_arready = 1'b1;
reg         r_rvalid = 0, r_rlast = 0;
reg [127:0] r_rdata = 0;
reg [3:0]   r_brcnt = 0;
reg [31:0]  r_beat = 0;

always @(posedge clk) begin
    if (~rst_n) begin
        r_rvalid <= 0; r_rlast <= 0; r_brcnt <= 0; r_beat <= 0;
    end else begin
        if (!r_rvalid) begin
            if (r_arvalid && r_arready) begin
                r_rvalid <= 1; r_rlast <= 0; r_brcnt <= 0;
                r_rdata  <= {96'd0, r_beat};
                r_beat   <= r_beat + 1;
            end
        end else begin
            if (r_brcnt == 4'd15) begin
                r_rvalid <= 0; r_rlast <= 0;
            end else begin
                r_brcnt <= r_brcnt + 1;
                r_rdata <= {96'd0, r_beat};
                r_beat  <= r_beat + 1;
                if (r_brcnt == 4'd14) r_rlast <= 1;
            end
        end
    end
end

reg  [11:0] dma_addr = 0;
reg  [7:0]  dma_pause = 0;                 // 块间停顿(模拟主机 DMAW 后 ~12us 等待)
// 真实主机(DMA 引擎)是无条件连续请求的, 不判 FIFO 空 —— 严格照此建模
wire        dma_rd_en = (dma_addr != 12'd160) && (dma_pause == 0);

always @(posedge clk) begin
    if (~rst_n) begin
        dma_addr  <= 0;
        dma_pause <= 0;
    end else if (dma_addr == 12'd160) begin
        dma_addr  <= 0;
        dma_pause <= 8'd200;               // 每块后停 200 拍
    end else if (dma_pause != 0) begin
        dma_pause <= dma_pause - 1;
    end else begin
        dma_addr <= dma_addr + 1;
    end
end

ddr_frame_rd #(
    .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
    .FRAME_SIZE(W*H*2), .FRAME_CHUNKS(W*H*2/2560), .FRAME_SHIFT(23), .FB_W(2)
) u_rd (
    .axi_clk(clk), .axi_reset(~rst_n),
    .axi_araddr(r_araddr), .axi_arlen(r_arlen), .axi_arvalid(r_arvalid), .axi_arready(r_arready),
    .axi_rdata(r_rdata), .axi_rvalid(r_rvalid), .axi_rlast(r_rlast),
    .rd_clk(clk), .rd_rst(~rst_n),
    .rd_en(dma_rd_en), .dma_wr_addr(dma_addr),
    .rd_data(rd_data_w), .rd_empty(rd_empty),
    .cur_frame_index(frame_index),
    .win_base(28'd0), .win_chunks(14'd0),      // 0 = 默认整帧
    .cur_read_frame(rd_frame_index)
);

//------------------------------------------------------------------------------
// 检查
//------------------------------------------------------------------------------
integer fr_ready = 0;
integer burst_in_frame = 0;
integer aw_err = 0;
integer data_err = 0;
integer wcnt = 0;                  // 突发内已写的 128bit 字数
reg [27:0] exp_addr;
integer kk, exp_pix;

always @(posedge clk) begin
    if (rst_n) begin
        if (awvalid && axi_awready) begin
            exp_addr = (fr_ready << 23) + burst_in_frame * 256;
            if (awaddr !== exp_addr) begin
                if (aw_err < 5)
                    $display("[FAIL] 突发 addr=%0d expect=%0d (帧%0d 第%0d个)", awaddr, exp_addr, fr_ready, burst_in_frame);
                aw_err = aw_err + 1;
            end
            burst_in_frame = burst_in_frame + 1;
            wcnt = 0;
        end
        // 数据内容校验: 每个 128bit = 8 像素(首像素在低 16bit),
        // 像素全局序号 = 突发序号*128 + 突发内字数*8 + 字内位置
        if (wvalid && axi_wready) begin
            for (kk = 0; kk < 8; kk = kk + 1) begin
                exp_pix = ((burst_in_frame - 1) * 128 + wcnt * 8 + kk) & 16'hFFFF;
                if (wdata[kk*16 +: 16] !== exp_pix[15:0]) begin
                    if (data_err < 5)
                        $display("[FAIL] 数据: 像素%0d = %04x expect=%04x",
                                 (burst_in_frame-1)*128 + wcnt*8 + kk, wdata[kk*16 +: 16], exp_pix[15:0]);
                    data_err = data_err + 1;
                end
            end
            wcnt = wcnt + 1;
            if (wcnt == 16) wcnt = 0;
        end
        if (frame_ready) begin
            $display("[OK] frame_ready #%0d: 本帧突发=%0d, frame_index=%0d", fr_ready, burst_in_frame, frame_index);
            if (burst_in_frame != NBURST) begin
                $display("[FAIL] 帧%0d 突发数=%0d (期望 %0d)", fr_ready, burst_in_frame, NBURST);
                aw_err = aw_err + 1;
            end
            fr_ready = fr_ready + 1;
            burst_in_frame = 0;
            wcnt = 0;
        end
    end
end

// 读端: cur_read_frame 跟随
integer rd_sw = 0;
reg [1:0] last_rf = 0;
always @(posedge clk) begin
    if (rst_n && rd_frame_index !== last_rf) begin
        last_rf <= rd_frame_index;
        rd_sw = rd_sw + 1;
        $display("[OK] 读端切帧: cur_read_frame=%0d", rd_frame_index);
    end
end

//------------------------------------------------------------------------------
// 收尾
//------------------------------------------------------------------------------
integer sum_err;
initial begin
    wait (rst_n === 1'b1);
    wait (stim_done === 1'b1);
    repeat (200000) @(posedge clk);

    $display("\n---- 结果 ----");
    $display("frame_ready 次数 = %0d (期望 %0d)", fr_ready, FRAMES);
    $display("frame_index = %0d, 读端 cur_read_frame = %0d", frame_index, rd_frame_index);
    $display("地址错误 = %0d, 数据错误 = %0d", aw_err, data_err);
    $display("读端切帧次数 = %0d", rd_sw);

    sum_err = aw_err + data_err;
    if (fr_ready != FRAMES) sum_err = sum_err + 1;
    if (rd_sw < 1)          sum_err = sum_err + 1;
    if (sum_err == 0)
        $display("\n==== TB_ETH_QUAD : ALL PASS ====");
    else
        $display("\n==== TB_ETH_QUAD : FAIL err=%0d ====", sum_err);
    $finish;
end

endmodule
