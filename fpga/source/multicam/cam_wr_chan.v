`timescale 1ns / 1ps
//==============================================================================
// cam_wr_chan: 单路相机 16bit 像素 → W_FIFO(16→128) → 象限 AXI 突发写
//   写地址 = 写帧基址 + 象限偏移 + 行*STRIDE + 列
//   EOF(VSYNC 下降沿)清空 FIFO 并复位行/列, 产生 done_pulse 通知帧控制器
//   说明: 本工程 DDR3 控制器不提供 wvalid/wlast/b 通道, 行为与 axi4_ctrl 写通道一致
//==============================================================================
module cam_wr_chan #(
    parameter C_ADDR_W   = 28,
    parameter C_BURST    = 16,      // 每突发 128-bit 字数
    parameter C_WDATA    = 128,
    parameter C_WSTRB    = 16,
    parameter C_ADDR_INC = 256,     // 每突发字节增量 (16*16)
    parameter QUAD_W     = 1280,
    parameter QUAD_H     = 720,
    parameter STRIDE     = 5120,    // 拼接帧行步长(字节)
    parameter QUAD_WB    = 2560,    // 每路行宽(字节)
    parameter COL_NUM    = QUAD_WB / C_ADDR_INC,   // 每行突发数 = 10
    parameter FRAME_SHIFT= 23,      // 每帧缓冲 2^23 = 8MB
    parameter FB_W       = 2,
    parameter QOFF       = 0        // 象限基址(字节, 帧内偏移)
)(
    input  wire                  axi_clk,
    input  wire                  axi_reset,
    input  wire [FB_W-1:0]       wr_frame,
    input  wire                  bus_grant,
    input  wire                  axi_awready,
    input  wire                  axi_wready,
    input  wire                  pix_clk,     // 16bit 像素时钟
    input  wire                  pix_vsync,
    input  wire                  pix_de,
    input  wire [15:0]           pix_data,
    output wire                  bus_req,
    output wire                  burst_busy,   // 正在突发(ST_DATA/ST_INC)
    output reg  [C_ADDR_W-1:0]   awaddr,
    output reg                   awvalid,
    output wire [C_WDATA-1:0]    wdata,
    output wire [C_WSTRB-1:0]    wstrb,
    output reg                   wvalid,
    output reg                   wlast,
    output reg                   done_pulse
);

wire [C_WDATA-1:0] wfifo_rdata;
wire               wfifo_empty;
wire [10:0]        wlvl;      // rd_water_level (axi_clk 域)
reg                w_rst;     // W_FIFO 复位(写/读侧共用)
wire               wfifo_ren;

W_FIFO_16i_128o u_wfifo (
    .wr_clk        (pix_clk        ),
    .wr_rst        (w_rst          ),
    .wr_en         (pix_de         ),
    .wr_data       (pix_data       ),
    .wr_full       (               ),
    .wr_water_level(               ),
    .rd_clk        (axi_clk        ),
    .rd_rst        (w_rst          ),
    .rd_en         (wfifo_ren      ),
    .rd_data       (wfifo_rdata    ),
    .almost_full   (               ),
    .rd_empty      (wfifo_empty    ),
    .rd_water_level(wlvl           ),
    .almost_empty  (               )
);

assign wstrb   = {C_WSTRB{1'b1}};
assign wdata   = wfifo_rdata;
assign wfifo_ren = wvalid && axi_wready;

localparam ST_IDLE = 2'd0;
localparam ST_DATA = 2'd1;
localparam ST_INC  = 2'd2;
localparam ST_EOF  = 2'd3;

reg [1:0]  st;
reg [3:0]  bcnt;      // 突发内已发字数
reg [9:0]  row;       // 行 0..QUAD_H
reg [3:0]  col;       // 行内突发序号 0..COL_NUM-1
reg [2:0]  eof_cnt;
reg [1:0]  r_sync;
reg        eof_pend;
reg [FB_W-1:0] frame_base;    // 本帧基址: EOF 后锁存全局帧号, 本帧数据只写进本帧缓冲
reg            base_latched;  // 新帧基址是否已锁存

wire eof_neg   = (r_sync == 2'b10);          // VSYNC 下降沿
wire vs_rise   = (r_sync == 2'b01);          // VSYNC 上升沿 = 帧开始
wire row_ok    = (row < QUAD_H);
wire have_burst = (wlvl >= C_BURST) && row_ok;
wire flush_burst = eof_pend && !wfifo_empty && row_ok;

// 需要总线的条件: 有足够数据突发, 或 EOF 需冲刷剩余数据, 或正处于突发中
assign bus_req = (st == ST_IDLE) ? (have_burst || flush_burst)
                                  : (st == ST_DATA || st == ST_INC);
assign burst_busy = (st == ST_DATA) || (st == ST_INC);

always @(posedge axi_clk or posedge axi_reset) begin
    if (axi_reset) begin
        st         <= ST_IDLE;
        bcnt       <= 4'd0;
        row        <= 10'd0;
        col        <= 4'd0;
        eof_cnt    <= 3'd0;
        r_sync     <= 2'b00;
        eof_pend   <= 1'b0;
        w_rst      <= 1'b1;
        frame_base <= {FB_W{1'b0}};
        base_latched <= 1'b0;
        awvalid    <= 1'b0;
        wvalid     <= 1'b0;
        wlast      <= 1'b0;
        awaddr     <= {C_ADDR_W{1'b0}};
        done_pulse <= 1'b0;
    end else begin
        done_pulse <= 1'b0;
        wlast      <= 1'b0;
        r_sync     <= {r_sync[0], pix_vsync};
        // 帧开始(vs 上升沿)锁存本帧缓冲号:
        //   原设计在 EOF 后的 ST_IDLE 锁存 wr_frame, 但那一拍 cam4_quad_wr 正好在
        //   推进 wr_frame, 非阻塞赋值导致锁存到旧值 -> 相邻帧写同一缓冲 -> 撕裂。
        //   改为在帧起始沿锁存, 此时 wr_frame 已是本帧的缓冲号。
        if (vs_rise) frame_base <= wr_frame;
        if (eof_neg) eof_pend <= 1'b1;
        if (axi_awready) awvalid <= 1'b0;

        case (st)
        ST_IDLE: begin
            w_rst <= 1'b0;            // 空闲时释放 FIFO 复位
            if (bus_grant && (have_burst || flush_burst)) begin
                awvalid <= 1'b1;
                wvalid  <= 1'b1;
                bcnt    <= 4'd0;
                awaddr  <= ((frame_base * 32'h0080_0000) + QOFF)
                           + (row * STRIDE) + (col * C_ADDR_INC);
                st      <= ST_DATA;
            end else if (eof_pend && (wfifo_empty || !row_ok)) begin
                w_rst    <= 1'b1;
                eof_pend <= 1'b0;
                row      <= 10'd0;
                col      <= 4'd0;
                eof_cnt  <= 3'd0;
                st       <= ST_EOF;
            end
        end
        ST_DATA: begin
            if (axi_wready) begin
                bcnt <= bcnt + 1'b1;
                if (bcnt >= C_BURST - 1) begin
                    wvalid <= 1'b0;
                    awvalid <= 1'b0;
                    wlast  <= 1'b1;
                    st     <= ST_INC;
                end
            end
        end
        ST_INC: begin
            if (col >= COL_NUM - 1) begin
                col <= 4'd0;
                if (row >= QUAD_H - 1)
                    row <= QUAD_H;      // 停在帧尾, 等 EOF 复位
                else
                    row <= row + 1'b1;
            end else begin
                col <= col + 1'b1;
            end
            st <= ST_IDLE;
        end
        ST_EOF: begin
            eof_cnt <= eof_cnt + 1'b1;
            if (eof_cnt >= 3'd4) begin
                w_rst        <= 1'b0;
                done_pulse   <= 1'b1;
                base_latched <= 1'b0;   // 新帧开始前重新锁存帧基址
                st           <= ST_IDLE;
            end
        end
        default: st <= ST_IDLE;
        endcase
    end
end

endmodule