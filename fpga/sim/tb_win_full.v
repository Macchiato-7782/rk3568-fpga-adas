`timescale 1ns/1ps
//==============================================================================
// tb_win_full: D 阶段闭环仿真 —— 7 路写全布局 + 运行时读窗口
//----------------------------------------------------------------------------
//  写侧: cam4_quad_wr 使能全部 7 路
//    ch0..3 = 四象限 640x360 (TL/TR/BL/BR), ch4 = 以太网全幅 1280x720@0x1C2000,
//    ch5 = 前视降采样 640x360@0x384000, ch6 = 后视降采样 640x360@0x3F4800 (行宽1280B)
//    每拍按"帧内地址反解"逐像素校验; 每世代写拍必须 = 288000 (4,608,000B/16B)
//  读侧: ddr_frame_rd(FRAME_SIZE=5,990,400, FRAME_CHUNKS=2340) + 假DMA
//    窗口序列(换帧点锁存):
//      默认(0,2340) -> M1(0,720) -> M2(0x1C2000,720) -> M3(0x384000,360)
//    校验: 每个间隔传输数=窗口块数(±1); 每次传输首字=按窗口基址反解的期望字;
//          读地址必须落在"当前帧槽 + 当前窗口"范围内
//  像素定义: 通道 ch 的像素(线性序号 idx) = (idx + ch*1000) & 0xFFFF
//==============================================================================
module tb_win_full;

localparam STRIDE  = 2560;
localparam QW      = 640;
localparam QH      = 360;
localparam OFF_AUX  = 28'd1843200;      // 以太网全幅
localparam OFF_AUX2 = 28'd3686400;      // 前视降采样 640x360
localparam OFF_AUX3 = 28'd4147200;      // 后视降采样 640x360 (紧跟前视)
localparam FRAME_BYTES  = 28'd5990400;   // 帧槽大小(读端默认整帧; 尾部 1,382,400B 不再写入)
localparam FULL_CHUNKS  = 2340;
localparam BEATS_PER_GEN = 288000;       // 实际写入 4,608,000B/帧 (288,000 拍)
localparam NF = 3;

//------------------------------------------------------------------------------
// 时钟/复位
//------------------------------------------------------------------------------
reg clk = 0;
always #4 clk = ~clk;
reg rst = 1;
initial begin repeat (20) @(posedge clk); rst = 0; end

//------------------------------------------------------------------------------
// 像素激励
//------------------------------------------------------------------------------
reg  [15:0] c0_d, c1_d, c2_d, c3_d, c4_d, c5_d, c6_d;
reg         c0_v, c1_v, c2_v, c3_v, c4_v, c5_v, c6_v;
reg         c0_e, c1_e, c2_e, c3_e, c4_e, c5_e, c6_e;
integer gi;

//------------------------------------------------------------------------------
// 写侧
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
reg [127:0] mem [0:(1<<21)-1];
wire        aw_hs = awvalid && axi_awready;
wire        w_hs  = wvalid  && axi_wready;
reg  [27:0] wr_addr_cur;
wire [27:0] cur_waddr = aw_hs ? awaddr : wr_addr_cur;
integer wr_err = 0;
integer wr_beats_gen = 0;
integer wr_beats_total = 0;
integer beats_r0 = 0, beats_r4 = 0, beats_r5 = 0, beats_r6 = 0;
integer pp;
reg [27:0] a_p;
reg [15:0] expv;

//------------------------------------------------------------------------------
// 读侧
//------------------------------------------------------------------------------
wire [27:0]  r_araddr;
wire [3:0]   r_arlen;
wire         r_arvalid;
wire [127:0] rd_data_w;
wire         rd_empty;
wire [1:0]   cur_read_frame;
reg          r_arready = 1'b1;
reg         dram_rvalid = 0, dram_rlast = 0;
reg [127:0] dram_read_data;
reg [4:0]   dram_beat = 0;
reg [27:0]  dram_base = 0;
reg  [11:0] dma_addr = 0;
reg  [15:0] dma_pause = 0;
wire        dma_rd_en = (dma_addr != 12'd160) && (dma_pause == 0);
integer xfer_cnt = 0;
integer last_sw_xfer = 0;
integer sw_cnt = 0;
integer intv_err = 0;
integer rd_chk_err = 0;
integer ar_err = 0;
reg [1:0] cur_rf_d = 0;
reg [127:0] exp_word;
integer delta;
integer exp_chunks;
integer tr1;
reg [27:0] exp_off;
integer k;

//------------------------------------------------------------------------------
// DUT: bar1_win_regs (闭环起点: 模拟主机 BAR1 写 0x190/0x1A0 -> 窗口寄存器)
//------------------------------------------------------------------------------
reg          bar1_wr_en      = 0;
reg  [11:0]  bar1_wr_addr    = 0;
reg  [127:0] bar1_wr_data    = 0;
reg  [15:0]  bar1_wr_byte_en = 0;
wire [13:0]  win_chunks;
wire [27:0]  win_base;
integer      win_err = 0;

bar1_win_regs u_win (
    .clk            (clk            ),
    .rst_n          (~rst           ),
    .i_wr_en        (bar1_wr_en     ),
    .i_wr_addr      (bar1_wr_addr   ),
    .i_wr_data      (bar1_wr_data   ),
    .i_wr_byte_en   (bar1_wr_byte_en),
    .o_win_chunks   (win_chunks     ),
    .o_win_base     (win_base       )
);

task automatic bar1_write;
    input [8:0]  a;
    input [27:0] d;
    begin
        @(posedge clk);
        bar1_wr_en      = 1'b1;
        bar1_wr_addr    = {3'b0, a};
        bar1_wr_data    = {96'b0, d};
        bar1_wr_byte_en = 16'hFFFF;
        @(posedge clk);
        bar1_wr_en      = 1'b0;
        bar1_wr_byte_en = 16'h0;
        @(posedge clk);
    end
endtask

// 当前帧实际生效窗口(换帧点采样)
reg [27:0] act_base   = 28'd0;
reg [13:0] act_chunks = FULL_CHUNKS[13:0];

//------------------------------------------------------------------------------
// 地址反解期望像素/字 (7 区)
//------------------------------------------------------------------------------
function [15:0] exp_pix_from_addr;
    input [27:0] a;
    integer row, cb, x, ch, idx, off;
    begin
        if (a < 28'd921600) begin                  // 拼图上半 (ch0 TL / ch1 TR)
            row = a / STRIDE;
            cb  = a % STRIDE;
            if (cb < 1280) begin ch = 0; x = cb/2; end
            else           begin ch = 1; x = (cb-1280)/2; end
            idx = row*QW + x;
        end else if (a < 28'd1843200) begin        // 拼图下半 (ch2 BL / ch3 BR)
            off = a - 28'd921600;
            row = off / STRIDE;
            cb  = off % STRIDE;
            if (cb < 1280) begin ch = 2; x = cb/2; end
            else           begin ch = 3; x = (cb-1280)/2; end
            idx = row*QW + x;
        end else if (a < OFF_AUX2) begin           // 以太网全幅 (ch4)
            off = a - OFF_AUX;
            row = off / STRIDE;
            x   = (off % STRIDE)/2;
            ch  = 4; idx = row*1280 + x;
        end else if (a < OFF_AUX3) begin           // 前视降采样 (ch5, 行宽1280B)
            off = a - OFF_AUX2;
            row = off / 1280;
            x   = (off % 1280)/2;
            ch  = 5; idx = row*QW + x;
        end else begin                             // 后视降采样 (ch6, 行宽1280B)
            off = a - OFF_AUX3;
            row = off / 1280;
            x   = (off % 1280)/2;
            ch  = 6; idx = row*QW + x;
        end
        exp_pix_from_addr = (idx + ch*1000) & 16'hFFFF;
    end
endfunction

function [127:0] word_of_8pix;
    input [27:0] byte_addr;
    integer qq;
    reg [15:0] pv;
    begin
        word_of_8pix = 128'd0;
        for (qq = 0; qq < 8; qq = qq + 1) begin
            pv = exp_pix_from_addr(byte_addr + qq*2);
            word_of_8pix[qq*16 +: 16] = pv;
        end
    end
endfunction

//------------------------------------------------------------------------------
// 激励任务
//------------------------------------------------------------------------------
task automatic send_chan;
    input integer ch;
    input integer w;
    input integer h;
    integer x, y;
    begin
        case (ch)
            0: c0_v = 1; 1: c1_v = 1; 2: c2_v = 1; 3: c3_v = 1;
            4: c4_v = 1; 5: c5_v = 1; 6: c6_v = 1;
        endcase
        for (y = 0; y < h; y = y + 1)
            for (x = 0; x < w; x = x + 1) begin
                case (ch)
                    0: begin c0_e = 1; c0_d = ((y*w+x) + 0*1000) & 16'hFFFF; end
                    1: begin c1_e = 1; c1_d = ((y*w+x) + 1*1000) & 16'hFFFF; end
                    2: begin c2_e = 1; c2_d = ((y*w+x) + 2*1000) & 16'hFFFF; end
                    3: begin c3_e = 1; c3_d = ((y*w+x) + 3*1000) & 16'hFFFF; end
                    4: begin c4_e = 1; c4_d = ((y*w+x) + 4*1000) & 16'hFFFF; end
                    5: begin c5_e = 1; c5_d = ((y*w+x) + 5*1000) & 16'hFFFF; end
                    6: begin c6_e = 1; c6_d = ((y*w+x) + 6*1000) & 16'hFFFF; end
                endcase
                @(posedge clk);
            end
        case (ch)
            0: begin c0_e = 0; c0_v = 0; end
            1: begin c1_e = 0; c1_v = 0; end
            2: begin c2_e = 0; c2_v = 0; end
            3: begin c3_e = 0; c3_v = 0; end
            4: begin c4_e = 0; c4_v = 0; end
            5: begin c5_e = 0; c5_v = 0; end
            6: begin c6_e = 0; c6_v = 0; end
        endcase
        repeat (4) @(posedge clk);
    end
endtask

//------------------------------------------------------------------------------
// DUT: cam4_quad_wr (7 路全开)
//------------------------------------------------------------------------------
cam4_quad_wr #(
    .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
    .QUAD_W(QW), .QUAD_H(QH), .STRIDE(STRIDE), .QUAD_WB(QW*2),
    .FRAME_SHIFT(23), .FB_W(2), .CH_EN(4'b1111),
    .AUX_EN(1),  .AUX_QUAD_W(1280),  .AUX_QUAD_H(720),
    .AUX_STRIDE(2560), .AUX_WB(2560), .AUX_QOFF(OFF_AUX),
    .AUX2_EN(1), .AUX2_QUAD_W(640), .AUX2_QUAD_H(360),
    .AUX2_STRIDE(1280), .AUX2_WB(1280), .AUX2_QOFF(OFF_AUX2),
    .AUX3_EN(1), .AUX3_QUAD_W(640),  .AUX3_QUAD_H(360),
    .AUX3_STRIDE(1280), .AUX3_WB(1280), .AUX3_QOFF(OFF_AUX3)
) u_quad (
    .axi_clk(clk), .axi_reset(rst),
    .axi_awaddr(awaddr), .axi_awlen(awlen), .axi_awvalid(awvalid), .axi_awready(axi_awready),
    .axi_wdata(wdata), .axi_wstrb(wstrb), .axi_wvalid(wvalid), .axi_wlast(wlast),
    .axi_wready(axi_wready), .axi_bready(),
    .cam_pclk({clk, clk, clk, clk, clk}),
    .cam_vsync({c4_v, c3_v, c2_v, c1_v, c0_v}),
    .cam_de({c4_e, c3_e, c2_e, c1_e, c0_e}),
    .cam_data({c4_d, c3_d, c2_d, c1_d, c0_d}),
    .ch_present(4'b1111),
    .aux_pclk(clk), .aux_vsync(c4_v), .aux_de(c4_e), .aux_data(c4_d), .aux_present(1'b1),
    .aux2_pclk(clk), .aux2_vsync(c5_v), .aux2_de(c5_e), .aux2_data(c5_d), .aux2_present(1'b1),
    .aux3_pclk(clk), .aux3_vsync(c6_v), .aux3_de(c6_e), .aux3_data(c6_d), .aux3_present(1'b1),
    .rd_frame_index(rd_frame_index),
    .frame_ready(frame_ready),
    .frame_index(frame_index)
);

//------------------------------------------------------------------------------
// DUT: ddr_frame_rd (全布局 2340 块 + 运行时窗口) + 假 DDR/假 DMA
//------------------------------------------------------------------------------
ddr_frame_rd #(
    .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
    .FRAME_SIZE(FRAME_BYTES), .FRAME_CHUNKS(FULL_CHUNKS), .FRAME_SHIFT(23), .FB_W(2)
) u_rd (
    .axi_clk(clk), .axi_reset(rst),
    .axi_araddr(r_araddr), .axi_arlen(r_arlen), .axi_arvalid(r_arvalid), .axi_arready(r_arready),
    .axi_rdata(dram_read_data), .axi_rvalid(dram_rvalid), .axi_rlast(dram_rlast),
    .rd_clk(clk), .rd_rst(rst),
    .rd_en(dma_rd_en), .dma_wr_addr(dma_addr),
    .rd_data(rd_data_w), .rd_empty(rd_empty),
    .cur_frame_index(frame_index),
    .win_base(win_base), .win_chunks(win_chunks),
    .cur_read_frame(rd_frame_index)
);

//------------------------------------------------------------------------------
// 写侧模型 + 校验
//------------------------------------------------------------------------------
always @(posedge clk) begin
    if (rst) begin
        wr_addr_cur <= 28'd0;
    end else begin
        if (w_hs) begin
            mem[cur_waddr[27:4]] <= wdata;
            wr_addr_cur <= cur_waddr + 28'd16;
        end else if (aw_hs) begin
            wr_addr_cur <= awaddr + 28'd16;
        end
        if (w_hs) begin
            wr_beats_gen = wr_beats_gen + 1;
            wr_beats_total = wr_beats_total + 1;
            if      ((cur_waddr & 28'h7F_FFFF) < 28'd1843200)  beats_r0 = beats_r0 + 1;
            else if ((cur_waddr & 28'h7F_FFFF) < OFF_AUX2)     beats_r4 = beats_r4 + 1;
            else if ((cur_waddr & 28'h7F_FFFF) < OFF_AUX3)     beats_r5 = beats_r5 + 1;
            else                                               beats_r6 = beats_r6 + 1;
            for (pp = 0; pp < 8; pp = pp + 1) begin
                a_p = cur_waddr + pp*2;
                if ((a_p & 28'h7F_FFFF) >= FRAME_BYTES) begin
                    wr_err = wr_err + 1;
                    if (wr_err < 5) $display("[WR-FAIL] 越界 addr=%h", a_p);
                end else begin
                    expv = exp_pix_from_addr(a_p & 28'h7F_FFFF);
                    if (wdata[pp*16 +: 16] !== expv) begin
                        wr_err = wr_err + 1;
                        if (wr_err < 8)
                            $display("[WR-FAIL] addr=%h(帧内%h) pix%0d got=%h exp=%h",
                                     a_p, a_p & 28'h7F_FFFF, pp, wdata[pp*16 +: 16], expv);
                    end
                end
            end
        end
        if (frame_ready) begin
            if (wr_beats_gen != BEATS_PER_GEN) begin
                wr_err = wr_err + 1;
                $display("[WR-FAIL] 世代 %0d 写拍数=%0d (期望 %0d)", frame_index, wr_beats_gen, BEATS_PER_GEN);
            end else
                $display("[WR-OK] 世代 %0d: %0d 写拍(7路整帧), 内容/地址全对", frame_index, BEATS_PER_GEN);
            wr_beats_gen = 0;
        end
    end
end

//------------------------------------------------------------------------------
// 假 DDR 读响应
//------------------------------------------------------------------------------
always @(posedge clk) begin
    if (rst) begin
        dram_rvalid <= 0; dram_rlast <= 0; dram_beat <= 0;
    end else if (!dram_rvalid) begin
        if (r_arvalid && r_arready) begin
            dram_rvalid <= 1;
            dram_rlast  <= 0;
            dram_beat   <= 0;
            dram_base   <= r_araddr;
            dram_read_data <= mem[r_araddr[27:4]];
        end
    end else begin
        if (dram_beat == 5'd15) begin
            dram_rvalid <= 0;
            dram_rlast  <= 0;
        end else begin
            dram_beat <= dram_beat + 1;
            dram_read_data <= mem[dram_base[27:4] + dram_beat + 1];
            if (dram_beat == 5'd14) dram_rlast <= 1;
        end
    end
end

// 读地址: 必须落在"当前帧槽 + 当前生效窗口"内
always @(posedge clk) begin
    if (!rst && r_arvalid && r_arready) begin
        if ((r_araddr & 28'h7F_FFFF) < act_base ||
            (r_araddr & 28'h7F_FFFF) >= (act_base + act_chunks*28'd2560) ||
            (r_araddr[27:23] !== {3'b0, rd_frame_index})) begin
            ar_err = ar_err + 1;
            if (ar_err < 6) $display("[RD-FAIL] 读地址越窗 %h (窗 base=%h chunks=%0d frame=%0d)",
                                     r_araddr, act_base, act_chunks, rd_frame_index);
        end
    end
end

//------------------------------------------------------------------------------
// 假 DMA (无条件逐拍采样) + 读侧检查
//------------------------------------------------------------------------------
always @(posedge clk) begin
    if (rst) begin
        dma_addr <= 12'd0;
        dma_pause <= 16'd0;
    end else if (dma_addr == 12'd160) begin
        dma_addr <= 12'd0;
        dma_pause <= 16'd200;
    end else if (dma_pause != 0) begin
        dma_pause <= dma_pause - 1;
    end else begin
        dma_addr <= dma_addr + 1;
    end
end

// 以 reader 的 frame_go 脉冲作间隔分界(写侧停流后 rd_frame_index 不变)
wire rd_fire = u_rd.frame_go;

always @(posedge clk) begin
    if (rst) begin
        xfer_cnt <= 0; sw_cnt <= 0; cur_rf_d <= 0;
        last_sw_xfer <= 0;
        act_base <= 28'd0; act_chunks <= FULL_CHUNKS[13:0];
    end else begin
        if (dma_addr == 12'd160) xfer_cnt <= xfer_cnt + 1;

        //---- 换帧: 校验上一间隔的传输数 + 采样下一间隔窗口 ----//
        if (rd_fire) begin
            if (sw_cnt >= 1 && sw_cnt <= 6) begin
                delta = xfer_cnt - last_sw_xfer;
                if (sw_cnt == 1)      exp_chunks = FULL_CHUNKS;   // 间隔1: 默认整帧
                else if (sw_cnt <= 3) exp_chunks = 720;           // 间隔2/3: M1 -> M2
                else                  exp_chunks = 360;           // 间隔4+: M3 (前视180+后视180)
                if (delta < exp_chunks-1 || delta > exp_chunks+1) begin
                    intv_err = intv_err + 1;
                    $display("[RD-FAIL] 间隔%0d 传输数=%0d 期望=%0d", sw_cnt, delta, exp_chunks);
                end else
                    $display("[RD-OK] 间隔%0d: 传输数=%0d (期望 %0d) 窗口 base=%h chunks=%0d",
                             sw_cnt, delta, exp_chunks, act_base, act_chunks);
            end
            last_sw_xfer <= xfer_cnt;
            act_base   <= win_base;                                        // 本次换帧锁存, 下一间隔生效
            act_chunks <= (win_chunks == 14'd0) ? FULL_CHUNKS[13:0] : win_chunks;
            sw_cnt = sw_cnt + 1;
        end

        //---- 每次传输首字内容校验(按当前生效窗口反解; 前两个间隔为启动期, 跳过) ----//
        if ((dma_addr == 12'd0) && (dma_pause == 0) && (sw_cnt >= 2)) begin
            tr1 = xfer_cnt - last_sw_xfer + 1;
            if (tr1 <= act_chunks) begin
                exp_off  = act_base + (tr1-1)*28'd2560;
                exp_word = word_of_8pix(exp_off);
                if (rd_data_w !== exp_word) begin
                    rd_chk_err = rd_chk_err + 1;
                    if (rd_chk_err < 8)
                        $display("[RD-FAIL] 间隔%0d 块%0d 首字=%h 期望=%h (off=%h)",
                                 sw_cnt, tr1-1, rd_data_w, exp_word, exp_off);
                end
            end
        end
    end
end

//------------------------------------------------------------------------------
// 窗口切换激励: M1 -> M2 -> M3 (在观察到换帧后设置, 下一帧锁存生效)
//------------------------------------------------------------------------------
initial begin
    wait (rst === 1'b0);
    wait (sw_cnt >= 1); repeat (20) @(posedge clk);
    bar1_write(9'h1A0, 28'h0000000); bar1_write(9'h190, 28'd720);   // M1 拼图
    wait (sw_cnt >= 2); repeat (20) @(posedge clk);
    bar1_write(9'h1A0, 28'h01C2000); bar1_write(9'h190, 28'd720);   // M2 以太网全幅
    wait (sw_cnt >= 3); repeat (20) @(posedge clk);
    bar1_write(9'h1A0, 28'h0384000); bar1_write(9'h190, 28'd360);   // M3 前视180+后视180
    // 干扰地址写(未解码)不应影响窗口寄存器
    bar1_write(9'h1B0, 28'h0DEAD00);
    if (win_base !== 28'h0384000 || win_chunks !== 14'd360) begin
        win_err = win_err + 1;
        $display("[WIN-FAIL] 非窗口地址写影响了寄存器: base=%h chunks=%0d", win_base, win_chunks);
    end else
        $display("[WIN-OK] BAR1 窗口寄存器(0x190/0x1A0)解码正确, 干扰地址无影响");
end

//------------------------------------------------------------------------------
// 主激励 + 收尾
//------------------------------------------------------------------------------
integer wr_beats_need = (NF-1)*BEATS_PER_GEN;

initial begin
    c0_v=0; c1_v=0; c2_v=0; c3_v=0; c4_v=0; c5_v=0; c6_v=0;
    c0_e=0; c1_e=0; c2_e=0; c3_e=0; c4_e=0; c5_e=0; c6_e=0;
    wait (rst === 1'b0);
    repeat (10) @(posedge clk);
    for (gi = 0; gi < NF; gi = gi + 1) begin
        fork
            send_chan(0, 640, 360);
            send_chan(1, 640, 360);
            send_chan(2, 640, 360);
            send_chan(3, 640, 360);
            send_chan(4, 1280, 720);
            send_chan(5, 640, 360);
            send_chan(6, 640, 360);
        join
        repeat (400) @(posedge clk);
    end
    repeat (4500000) @(posedge clk);
    $display("\n---- 结果 ----");
    $display("写侧: 写拍=%0d (期望 %0d), 内容/地址错误=%0d", wr_beats_total, NF*BEATS_PER_GEN, wr_err);
    $display("      区域拍数: 拼图/以太网/前视/后视 = %0d / %0d / %0d / %0d",
             beats_r0, beats_r4, beats_r5, beats_r6);
    $display("读侧: 换帧=%0d, 间隔块数错误=%0d, 首字内容错误=%0d, 越窗地址=%0d, 窗口寄存器错误=%0d",
             sw_cnt, intv_err, rd_chk_err, ar_err, win_err);
    if (wr_err == 0 && intv_err == 0 && rd_chk_err == 0 && ar_err == 0 && win_err == 0 &&
        wr_beats_total >= wr_beats_need && sw_cnt >= 5)
        $display("\n==== TB_WIN_FULL : ALL PASS ====");
    else
        $display("\n==== TB_WIN_FULL : FAIL ====");
    $finish;
end

endmodule
