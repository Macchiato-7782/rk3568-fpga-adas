`timescale 1ns / 1ps
//==============================================================================
// ddr_frame_rd: 拼接帧(2560x1440 RGB565)读通道 → R_FIFO(128→128) → PCIe DMA
//   帧边界检测(与参考工程一致, 精确):
//     主机每次 DMA 传输 640DW(160 个 128bit 字)时 o_dma_write_addr 走 0x9F→0xA0,
//     检测该翻转, 每传输计 1 次; 计满 FRAME_CHUNKS 次(每帧 2880 次传输)换帧。
//   空闲软复位: rd_en 连续 2^24 拍为低(主机停止/程序重启) → 计数清零并补一次换帧,
//     使读端帧边界重新对齐主机的一帧起点。
//   4 帧乒乓, 帧基址 = cur_read_frame << FRAME_SHIFT
//==============================================================================
module ddr_frame_rd #(
    parameter C_ADDR_W   = 28,
    parameter C_BURST    = 16,
    parameter C_WDATA    = 128,
    parameter C_WSTRB    = 16,
    parameter C_ADDR_INC = 256,
    parameter FRAME_SIZE = 2560*1440*2,
    parameter FRAME_CHUNKS = 2880,           // 每帧主机 DMA 传输次数(2560B/次)
    parameter FRAME_SHIFT= 23,
    parameter FB_W       = 2
)(
    input  wire                 axi_clk,
    input  wire                 axi_reset,

    output reg  [C_ADDR_W-1:0]  axi_araddr,
    output wire [3:0]           axi_arlen,
    output reg                  axi_arvalid,
    input  wire                 axi_arready,

    input  wire [C_WDATA-1:0]   axi_rdata,
    input  wire                 axi_rvalid,
    input  wire                 axi_rlast,

    input  wire                 rd_clk,       // pclk_div2 (与 DMA 同域)
    input  wire                 rd_rst,
    input  wire                 rd_en,        // o_dma_write_data_req
    input  wire [11:0]          dma_wr_addr,  // o_dma_write_addr (与 DMA 同域)
    output wire [C_WDATA-1:0]   rd_data,
    output wire                 rd_empty,

    input  wire [FB_W-1:0]      cur_frame_index,  // 最新已完成帧
    // 运行时读窗口(win_chunks=0 → 用参数默认整帧; 在换帧点生效)
    input  wire [27:0]          win_base,         // 帧内字节基址(256B 对齐)
    input  wire [13:0]          win_chunks,       // 长度(2560B 块)
    output reg  [FB_W-1:0]      cur_read_frame    // 当前正在读的帧(供写侧避让)
);

//--------------------------------------------------------------------------
// R_FIFO 128→128(异步: 写 axi_clk, 读 rd_clk)
//--------------------------------------------------------------------------
wire       rfifo_wfull;
reg        rfifo_wenb;
reg  [127:0] rfifo_wdata;
wire [10:0] rfifo_wlvl;
reg        rst_frame;   // 帧末软复位 (声明移到使用前)
wire       w_rfifo_rst = axi_reset || rst_frame;

R_FIFO_128i_128o u_rfifo (
    .wr_clk        (axi_clk       ),
    .wr_rst        (w_rfifo_rst   ),
    .wr_en         (rfifo_wenb    ),
    .wr_data       (rfifo_wdata   ),
    .wr_full       (              ),
    .wr_water_level(rfifo_wlvl    ),
    .rd_clk        (rd_clk        ),
    .rd_rst        (w_rfifo_rst   ),
    .rd_en         (rd_en         ),
    .rd_data       (rd_data       ),
    .almost_full   (rfifo_wfull   ),
    .rd_empty      (rd_empty      ),
    .rd_water_level(              ),
    .almost_empty  (              )
);

// 写数据打拍对齐(与 axi4_ctrl 一致)
always @(posedge axi_clk) begin
    rfifo_wdata <= axi_rdata;
    rfifo_wenb  <= axi_rvalid;
end

//--------------------------------------------------------------------------
// rd_clk 域: DMA 传输边界计数 (o_dma_write_addr 0x9F→0xA0, 每次传输 1 次)
//             + 空闲软复位重新对齐
//--------------------------------------------------------------------------
reg  [11:0] dma_addr_d1;
reg  [11:0] dma_addr_d2;
reg  [13:0] chunk_cnt;
reg  [23:0] idle_cnt;
reg         frame_go;

//---- 运行时读窗口 ----//
wire [13:0] win_chunks_s = (win_chunks == 14'd0) ? FRAME_CHUNKS[13:0] : win_chunks;
wire [27:0] win_base_s   = win_base;
wire [27:0] win_size_s   = win_chunks_s * 28'd2560;     // 字节长度
reg  [27:0] base_lat;
reg  [13:0] chunks_lat;
reg  [27:0] size_lat;

wire chunk_end = (dma_addr_d1 == 12'hA0) && (dma_addr_d2 == 12'h9F);
wire idle_ovf  = (idle_cnt == 24'hFFFFFF);
wire [13:0] chunks_sel = chunks_lat;     // 本帧块数(换帧点锁存)
wire        sw_ok;          // 换帧条件(见文件尾): 帧数据已全部推入且主机已取完

always @(posedge rd_clk or posedge rd_rst) begin
    if (rd_rst) begin
        dma_addr_d1 <= 12'd0;
        dma_addr_d2 <= 12'd0;
    end else begin
        dma_addr_d1 <= dma_wr_addr;
        dma_addr_d2 <= dma_addr_d1;
    end
end

always @(posedge rd_clk or posedge rd_rst) begin
    if (rd_rst) begin
        chunk_cnt  <= 14'd0;
        idle_cnt   <= 24'd0;
        frame_go   <= 1'b0;
        base_lat   <= 28'd0;
        chunks_lat <= FRAME_CHUNKS[13:0];
        size_lat   <= FRAME_SIZE[27:0];
    end else begin
        frame_go <= 1'b0;

        // 空闲检测: 主机停止读图/程序重启 → 计数清零并补一次换帧
        if (rd_en)               idle_cnt <= 24'd0;
        else if (idle_ovf)       idle_cnt <= 24'd0;   // 溢出后清零防重复
        else                     idle_cnt <= idle_cnt + 1'b1;

        if (idle_ovf) begin
            chunk_cnt  <= 14'd0;
            frame_go   <= 1'b1;
            base_lat   <= win_base_s;
            chunks_lat <= win_chunks_s;
            size_lat   <= win_size_s;
        end else if ((chunk_cnt >= chunks_sel - 1) && sw_ok) begin
            // 计满后, 必须等本帧数据"全部推入 FIFO 且主机全部取走"才换帧,
            // 否则 rst_frame 会把"已预取但主机还没取走"的帧尾冲掉 ->
            // 主机窗口的最后几块变成下一帧开头(画面混帧)
            chunk_cnt  <= 14'd0;
            frame_go   <= 1'b1;
            base_lat   <= win_base_s;      // 新窗口从下一帧开始生效
            chunks_lat <= win_chunks_s;
            size_lat   <= win_size_s;
        end else if (chunk_end) begin
            if (chunk_cnt < chunks_sel - 1)
                chunk_cnt <= chunk_cnt + 1'b1;
            // 计满后保持, 等上面的 sw_ok 条件成立再换帧
        end
    end
end

//--------------------------------------------------------------------------
// axi_clk 域: 帧读取状态机
//--------------------------------------------------------------------------
localparam RIDLE = 2'd0;
localparam RRST  = 2'd1;
localparam RRD   = 2'd2;

reg  [1:0]  st;
reg  [5:0]  rcnt;      // 复位窗口
reg  [22:0] raddr;     // 帧内字节偏移
reg         r_pend;    // 已发读地址但数据(rlast)未回 → 只允许一个突发在途
reg         go_s0, go_s1;

//---- 读窗口值同步到 axi 域(仅在换帧点变化, 准静态; 换帧脉冲 2FF 后 FSM 才启动, 时序充裕) ----//
reg [27:0] base_s0, base_s1;
reg [27:0] size_s0, size_s1;
always @(posedge axi_clk or posedge axi_reset) begin
    if (axi_reset) begin
        base_s0 <= 28'd0; base_s1 <= 28'd0;
        size_s0 <= 28'd0; size_s1 <= 28'd0;
    end else begin
        base_s0 <= base_lat; base_s1 <= base_s0;
        size_s0 <= size_lat; size_s1 <= size_s0;
    end
end

wire [22:0] cur_size = size_s1[22:0];

always @(posedge axi_clk or posedge axi_reset) begin
    if (axi_reset) begin
        st              <= RIDLE;
        rcnt            <= 6'd0;
        raddr           <= 23'd0;
        rst_frame       <= 1'b1;
        r_pend          <= 1'b0;
        axi_arvalid     <= 1'b0;
        axi_araddr      <= {C_ADDR_W{1'b0}};
        cur_read_frame  <= {FB_W{1'b0}};
        go_s0           <= 1'b0;
        go_s1           <= 1'b0;
    end else begin
        go_s0 <= frame_go;
        go_s1 <= go_s0;
        if (axi_arready) axi_arvalid <= 1'b0;

        case (st)
        RIDLE: begin
            if (go_s0 && !go_s1) begin
                cur_read_frame <= cur_frame_index;
                rst_frame      <= 1'b1;
                r_pend         <= 1'b0;
                rcnt           <= 6'd0;
                st             <= RRST;
            end
        end
        RRST: begin
            rcnt <= rcnt + 1'b1;
            if (rcnt >= 6'd30) begin
                rst_frame <= 1'b0;
                r_pend    <= 1'b0;
                raddr     <= 23'd0;
                st        <= RRD;
            end
        end
        RRD: begin
            // 每次只允许一个读突发在途(等 rlast), 并用 almost_full 节流,
            // 防止 DDR 同时返回多个突发把 R_FIFO 写溢出(丢字→撕裂)。
            if (!axi_arvalid && !r_pend && !rfifo_wfull && (raddr < cur_size)) begin
                axi_arvalid <= 1'b1;
                axi_araddr  <= ((cur_read_frame * 32'h0080_0000) + base_s1 + raddr);
                r_pend      <= 1'b1;
            end
            if (axi_arvalid && axi_arready) begin
                axi_arvalid <= 1'b0;
                raddr       <= raddr + C_ADDR_INC;
            end
            if (axi_rvalid && axi_rlast)
                r_pend <= 1'b0;
            if (!axi_arvalid && !r_pend && (raddr >= cur_size))
                st <= RIDLE;
        end
        default: st <= RIDLE;
        endcase
    end
end

assign axi_arlen = C_BURST - 1;

//--------------------------------------------------------------------------
// 2026-09-30 修复"块级混帧":
//   旧逻辑: chunk_cnt 计满 720 块立即换帧(rst_frame 冲 FIFO), 会丢掉"已预取
//   但主机还没取走"的帧尾; 主机 720 块窗口的最后若干块就变成下一帧开头
//   (画面: 上部分是当前帧, 下部分还是上一帧)。
//   新逻辑: 必须等 (a)本帧已全部推入 R_FIFO (读状态机回到 RIDLE) 且
//              (b)R_FIFO 已全部被 DMA 取空 (rd_empty) 才允许换帧。
//   2026-10-02 新增运行时读窗口: 块阈值 = chunks_lat(换帧点锁存), 字节长度 =
//   size_lat; 窗口值变化只影响下一帧, 读取起点 = 槽基址 + base_lat。
//--------------------------------------------------------------------------
reg rd_done_s0, rd_done_s1;
always @(posedge rd_clk or posedge rd_rst) begin
    if (rd_rst) begin
        rd_done_s0 <= 1'b0;
        rd_done_s1 <= 1'b0;
    end else begin
        rd_done_s0 <= (st == RIDLE);
        rd_done_s1 <= rd_done_s0;
    end
end
assign sw_ok = rd_done_s1 && rd_empty;

endmodule
