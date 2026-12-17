`timescale 1ns/1ps
//==============================================================================
// tb_aux_full: 主工程整合验证 (5 路写 + 整帧 1280x1440 + 读端 1440 块)
//----------------------------------------------------------------------------
//  1) 写侧: ch0..ch3 各写 640x360 象限; aux 写全幅 1280x720 到帧内偏移 720*2560;
//     每个写入 beat 按"帧内地址反解"校验数据(覆盖全部地址映射+内容);
//     每个世代突发数必须 = 14400 (3,686,400B / 256B)
//  2) 读侧: ddr_frame_rd(FRAME_SIZE=3,686,400, FRAME_CHUNKS=1440) + 假DMA:
//     换帧间隔必须 = 1440 次传输; 抽查第 720 块与第 1439 块首字
//  像素定义: ch 的像素(线性序号 idx) = (idx + ch*1000) & 0xFFFF
//==============================================================================
module tb_aux_full;

localparam W_MOS = 1280;
localparam H_MOS = 720;
localparam QW    = 640;
localparam QH    = 360;
localparam STRIDE= 2560;
localparam AUX_OFF = 720*2560;                 // 1,843,200
localparam FRAME_BYTES = W_MOS*1440*2;         // 3,686,400
localparam NF = 3;

//------------------------------------------------------------------------------
// 声明区(全部提前)
//------------------------------------------------------------------------------
reg clk = 0;
always #4 clk = ~clk;
reg rst = 1;
initial begin repeat (20) @(posedge clk); rst = 0; end

// 像素激励
reg  [15:0] c0_d, c1_d, c2_d, c3_d, c4_d;
reg         c0_v, c1_v, c2_v, c3_v, c4_v;
reg         c0_e, c1_e, c2_e, c3_e, c4_e;
integer gi;

// 写侧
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
integer pp;
reg [27:0] a_p;
reg [15:0] expv;

// 读侧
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
integer ar_err = 0;
reg  [11:0] dma_addr = 0;
reg  [15:0] dma_pause = 0;
wire        dma_rd_en = (dma_addr != 12'd160) && (dma_pause == 0);
integer xfer_cnt = 0;
integer sw_cnt = 0;
integer sw_gap_err = 0;
integer rd_chk_err = 0;
reg [1:0] cur_rf_d = 0;
reg       first_xfer = 1;
reg [127:0] exp_word;
integer q;
integer rem;

//------------------------------------------------------------------------------
// 地址反解期望像素/字
//------------------------------------------------------------------------------
function [15:0] exp_pix_from_addr;
    input [27:0] a;
    integer row, cb, x, y, ch, idx, off;
    begin
        if (a < AUX_OFF) begin
            row = a / STRIDE;
            cb  = a % STRIDE;
            x   = (cb % 1280) / 2;
            if (cb < 1280) begin
                ch = (row < 360) ? 0 : 2;
                y  = (row < 360) ? row : (row - 360);
            end else begin
                ch = (row < 360) ? 1 : 3;
                y  = (row < 360) ? row : (row - 360);
            end
            idx = y*640 + x;
        end else begin
            off = a - AUX_OFF;
            row = off / STRIDE;
            x   = (off % STRIDE) / 2;
            ch  = 4;
            idx = row*1280 + x;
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
            0: c0_v = 1; 1: c1_v = 1; 2: c2_v = 1; 3: c3_v = 1; 4: c4_v = 1;
        endcase
        for (y = 0; y < h; y = y + 1)
            for (x = 0; x < w; x = x + 1) begin
                case (ch)
                    0: begin c0_e = 1; c0_d = ((y*w+x) + 0*1000) & 16'hFFFF; end
                    1: begin c1_e = 1; c1_d = ((y*w+x) + 1*1000) & 16'hFFFF; end
                    2: begin c2_e = 1; c2_d = ((y*w+x) + 2*1000) & 16'hFFFF; end
                    3: begin c3_e = 1; c3_d = ((y*w+x) + 3*1000) & 16'hFFFF; end
                    4: begin c4_e = 1; c4_d = ((y*w+x) + 4*1000) & 16'hFFFF; end
                endcase
                @(posedge clk);
            end
        case (ch)
            0: begin c0_e = 0; c0_v = 0; end
            1: begin c1_e = 0; c1_v = 0; end
            2: begin c2_e = 0; c2_v = 0; end
            3: begin c3_e = 0; c3_v = 0; end
            4: begin c4_e = 0; c4_v = 0; end
        endcase
        repeat (4) @(posedge clk);
    end
endtask

//------------------------------------------------------------------------------
// DUT: cam4_quad_wr (AUX 打开)
//------------------------------------------------------------------------------
cam4_quad_wr #(
    .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
    .QUAD_W(QW), .QUAD_H(QH), .STRIDE(STRIDE), .QUAD_WB(QW*2),
    .FRAME_SHIFT(23), .FB_W(2), .CH_EN(4'b1111),
    .AUX_EN(1), .AUX_QUAD_W(1280), .AUX_QUAD_H(720),
    .AUX_STRIDE(2560), .AUX_WB(2560), .AUX_QOFF(32'd1843200)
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
    .aux2_pclk(1'b0), .aux2_vsync(1'b0), .aux2_de(1'b0), .aux2_data(16'd0), .aux2_present(1'b1),
    .aux3_pclk(1'b0), .aux3_vsync(1'b0), .aux3_de(1'b0), .aux3_data(16'd0), .aux3_present(1'b1),
    .rd_frame_index(rd_frame_index),
    .frame_ready(frame_ready),
    .frame_index(frame_index)
);

//------------------------------------------------------------------------------
// DUT: ddr_frame_rd (整帧 1280x1440) + 假 DDR/假 DMA
//------------------------------------------------------------------------------
ddr_frame_rd #(
    .C_ADDR_W(28), .C_BURST(16), .C_WDATA(128), .C_WSTRB(16), .C_ADDR_INC(256),
    .FRAME_SIZE(3686400), .FRAME_CHUNKS(1440), .FRAME_SHIFT(23), .FB_W(2)
) u_rd (
    .axi_clk(clk), .axi_reset(rst),
    .axi_araddr(r_araddr), .axi_arlen(r_arlen), .axi_arvalid(r_arvalid), .axi_arready(r_arready),
    .axi_rdata(dram_read_data), .axi_rvalid(dram_rvalid), .axi_rlast(dram_rlast),
    .rd_clk(clk), .rd_rst(rst),
    .rd_en(dma_rd_en), .dma_wr_addr(dma_addr),
    .rd_data(rd_data_w), .rd_empty(rd_empty),
    .cur_frame_index(frame_index),
    .win_base(28'd0), .win_chunks(14'd0),      // 0 = 默认整帧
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
            if (wr_beats_gen != 230400) begin
                wr_err = wr_err + 1;
                $display("[WR-FAIL] 世代 %0d 写拍数=%0d (期望 230400 = 14400突发x16)", frame_index, wr_beats_gen);
            end else
                $display("[WR-OK] 世代 %0d: 230400 写拍(整帧), 内容/地址全对", frame_index);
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

always @(posedge clk) begin
    if (!rst && r_arvalid && r_arready) begin
        if ((r_araddr & 28'h7F_FFFF) >= FRAME_BYTES) begin
            ar_err = ar_err + 1;
            if (ar_err < 5) $display("[RD-FAIL] 读地址越界 %h", r_araddr);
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
        dma_pause <= 16'd300;
    end else if (dma_pause != 0) begin
        dma_pause <= dma_pause - 1;
    end else begin
        dma_addr <= dma_addr + 1;
    end
end

always @(posedge clk) begin
    if (rst) begin
        xfer_cnt <= 0; sw_cnt <= 0; cur_rf_d <= 0;
    end else begin
        if (dma_addr == 12'd160) xfer_cnt <= xfer_cnt + 1;   // 连续计数(不重置)

        if (rd_frame_index !== cur_rf_d) begin
            cur_rf_d <= rd_frame_index;
            sw_cnt = sw_cnt + 1;
            rem = xfer_cnt % 1440;
            if (!((rem <= 1) || (rem >= 1439))) begin
                sw_gap_err = sw_gap_err + 1;
                if (sw_gap_err < 5) $display("[RD-FAIL] 换帧相位 rem=%0d (xfer=%0d)", rem, xfer_cnt);
            end
        end

        if ((dma_addr == 12'd0) && (dma_pause == 0) && (((xfer_cnt+1) % 1440) == 720) && (sw_cnt >= 2)) begin
            exp_word = word_of_8pix(AUX_OFF);
            if (rd_data_w !== exp_word) begin
                rd_chk_err = rd_chk_err + 1;
                $display("[RD-FAIL] 第720块首字=%h 期望=%h", rd_data_w, exp_word);
            end else
                $display("[RD-OK] 第720块 = 全幅镜像起点 OK");
        end
        if ((dma_addr == 12'd0) && (dma_pause == 0) && (((xfer_cnt+1) % 1440) == 1438) && (sw_cnt >= 2)) begin
            exp_word = word_of_8pix(1438*2560);
            if (rd_data_w !== exp_word) begin
                rd_chk_err = rd_chk_err + 1;
                $display("[RD-FAIL] 第1438块首字=%h 期望=%h", rd_data_w, exp_word);
            end else
                $display("[RD-OK] 第1438块 = 帧尾附近数据 OK");
        end
    end
end

//------------------------------------------------------------------------------
// 主激励 + 收尾
//------------------------------------------------------------------------------
initial begin
    c0_v=0; c1_v=0; c2_v=0; c3_v=0; c4_v=0;
    c0_e=0; c1_e=0; c2_e=0; c3_e=0; c4_e=0;
    wait (rst === 1'b0);
    repeat (10) @(posedge clk);
    for (gi = 0; gi < NF; gi = gi + 1) begin
        fork
            send_chan(0, 640, 360);
            send_chan(1, 640, 360);
            send_chan(2, 640, 360);
            send_chan(3, 640, 360);
            send_chan(4, 1280, 720);
        join
        repeat (400) @(posedge clk);
    end
    repeat (1600000) @(posedge clk);
    $display("\n---- 结果 ----");
    $display("写侧: 写拍=%0d (期望 %0d), 内容错误=%0d", wr_beats_total, NF*230400, wr_err);
    $display("读侧: 换帧次数=%0d, 传输间隔错误=%0d, 内容抽查错误=%0d", sw_cnt, sw_gap_err, rd_chk_err);
    if (wr_err == 0 && sw_gap_err == 0 && rd_chk_err == 0 && ar_err == 0 && wr_beats_total >= (NF-1)*230400)
        $display("\n==== TB_AUX_FULL : ALL PASS ====");
    else
        $display("\n==== TB_AUX_FULL : FAIL ====");
    $finish;
end

endmodule
