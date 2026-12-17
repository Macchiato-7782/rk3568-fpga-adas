`timescale 1ns / 1ps
//==============================================================================
// st_pack_burst : 融合像素�?16bit) -> 同步打包 8x16=128 -> 突发�?(无跨时钟 FIFO)
//   接口�?cam_wr_chan 完全一�? 可直接替换第5�?融合�?�?cam_wr_chan�?//   依据: 融合流与写时钟同�? �?同步小缓�?按字数精确计�?"即可,
//         不用跨时钟位宽转�?FIFO(消除水位滞后/欠载隐患)�?//==============================================================================
module st_pack_burst #(
    parameter C_ADDR_W   = 28,
    parameter C_BURST    = 16,
    parameter C_WDATA    = 128,
    parameter C_WSTRB    = 16,
    parameter C_ADDR_INC = 256,
    parameter QUAD_W     = 768,
    parameter QUAD_H     = 360,
    parameter STRIDE     = 1536,
    parameter QUAD_WB    = 1536,
    parameter COL_NUM    = QUAD_WB / C_ADDR_INC,
    parameter FRAME_SHIFT= 23,
    parameter FB_W       = 2,
    parameter QOFF       = 0
)(
    input  wire                  axi_clk,
    input  wire                  axi_reset,
    input  wire [FB_W-1:0]       wr_frame,
    input  wire                  bus_grant,
    input  wire                  axi_awready,
    input  wire                  axi_wready,
    input  wire                  pix_clk,     // (同源, 内部�?axi_clk)
    input  wire                  pix_vsync,
    input  wire                  pix_de,
    input  wire [15:0]           pix_data,
    output wire                  bus_req,
    output wire                  burst_busy,
    output reg  [C_ADDR_W-1:0]   awaddr,
    output reg                   awvalid,
    output wire [C_WDATA-1:0]    wdata,
    output wire [C_WSTRB-1:0]    wstrb,
    output reg                   wvalid,
    output reg                   wlast,
    output reg                   done_pulse
);

//--------------------------------------------------------------------------
// 同步打包缓冲 (16bit x 8 -> 128bit)
//--------------------------------------------------------------------------
localparam WBUF_DEPTH = 64;

reg  [127:0] wbuf [0:WBUF_DEPTH-1];
reg  [5:0]   bwr, brd;
reg  [6:0]   bcnt;              // 可用 128bit 字数
reg  [2:0]   pcnt;
reg  [127:0] pword;
reg          clr;               // 帧末清空

// 新像素放高位 -> 第0像素最终落在 [15:0] (与 AXI 字序一致)
wire [127:0] p_word_v = {pix_data, pword[127:16]};
wire         p_push   = pix_de && (pcnt == 3'd7) && (bcnt < WBUF_DEPTH - 1);
wire         wbuf_empty = (bcnt == 0);
wire [10:0]  wlvl     = {4'd0, bcnt};

always @(posedge axi_clk or posedge axi_reset) begin
    if (axi_reset) begin
        pcnt <= 3'd0; pword <= 128'd0;
    end else if (clr) begin
        pcnt <= 3'd0; pword <= 128'd0;
    end else if (pix_de) begin
        pword <= p_word_v;
        pcnt  <= pcnt + 3'd1;
    end
end

wire wfifo_ren = wvalid && axi_wready;

always @(posedge axi_clk or posedge axi_reset) begin
    if (axi_reset) begin
        bwr <= 6'd0; brd <= 6'd0; bcnt <= 7'd0;
    end else if (clr) begin
        bwr <= 6'd0; brd <= 6'd0; bcnt <= 7'd0;
    end else begin
        if (p_push)                   begin wbuf[bwr] <= p_word_v; bwr <= bwr + 6'd1; end
        if (wfifo_ren && !wbuf_empty) brd <= brd + 6'd1;
        if (p_push && !(wfifo_ren && !wbuf_empty))      bcnt <= bcnt + 7'd1;
        else if (!p_push && (wfifo_ren && !wbuf_empty)) bcnt <= bcnt - 7'd1;
    end
end

assign wdata = wbuf[brd];
assign wstrb = {C_WSTRB{1'b1}};

//--------------------------------------------------------------------------
// 突发写状态机 (�?cam_wr_chan 一�?
//--------------------------------------------------------------------------
localparam ST_IDLE = 2'd0, ST_DATA = 2'd1, ST_INC = 2'd2, ST_EOF = 2'd3;

reg [1:0]  st;
reg [3:0]  bcnt_b;
reg [9:0]  row;
reg [3:0]  col;
reg [2:0]  eof_cnt;
reg [1:0]  r_sync;
reg        eof_pend;
reg [FB_W-1:0] frame_base;
reg        base_latched;

wire eof_neg     = (r_sync == 2'b10);
wire row_ok      = (row < QUAD_H);
wire have_burst  = (wlvl >= C_BURST) && row_ok;
wire flush_burst = eof_pend && !wbuf_empty && row_ok;

assign bus_req    = (st == ST_IDLE) ? (have_burst || flush_burst)
                                    : (st == ST_DATA || st == ST_INC);
assign burst_busy = (st == ST_DATA) || (st == ST_INC);

always @(posedge axi_clk or posedge axi_reset) begin
    if (axi_reset) begin
        st <= ST_IDLE; bcnt_b <= 4'd0; row <= 10'd0; col <= 4'd0; eof_cnt <= 3'd0;
        r_sync <= 2'b00; eof_pend <= 1'b0; frame_base <= {FB_W{1'b0}}; base_latched <= 1'b0;
        awvalid <= 1'b0; wvalid <= 1'b0; wlast <= 1'b0; awaddr <= {C_ADDR_W{1'b0}};
        done_pulse <= 1'b0; clr <= 1'b0;
    end else begin
        done_pulse <= 1'b0;
        wlast      <= 1'b0;
        clr        <= 1'b0;
        r_sync     <= {r_sync[0], pix_vsync};
        if (eof_neg) eof_pend <= 1'b1;
        if (axi_awready) awvalid <= 1'b0;

        case (st)
        ST_IDLE: begin
            if (!base_latched) begin
                frame_base   <= wr_frame;
                base_latched <= 1'b1;
            end else if (bus_grant && (have_burst || flush_burst)) begin
                awvalid <= 1'b1;
                wvalid  <= 1'b1;
                bcnt_b  <= 4'd0;
                awaddr  <= ((frame_base * 32'h0080_0000) + QOFF)
                           + (row * STRIDE) + (col * C_ADDR_INC);
                st      <= ST_DATA;
            end else if (eof_pend && (wbuf_empty || !row_ok)) begin
                clr      <= 1'b1;
                eof_pend <= 1'b0;
                row      <= 10'd0;
                col      <= 4'd0;
                eof_cnt  <= 3'd0;
                st       <= ST_EOF;
            end
        end
        ST_DATA: begin
            if (axi_wready) begin
                bcnt_b <= bcnt_b + 1'b1;
                if (bcnt_b >= C_BURST - 1) begin
                    wvalid  <= 1'b0;
                    awvalid <= 1'b0;
                    wlast   <= 1'b1;
                    st      <= ST_INC;
                end
            end
        end
        ST_INC: begin
            if (col >= COL_NUM - 1) begin
                col <= 4'd0;
                if (row >= QUAD_H - 1) row <= QUAD_H;
                else                   row <= row + 1'b1;
            end else begin
                col <= col + 1'b1;
            end
            st <= ST_IDLE;
        end
        ST_EOF: begin
            eof_cnt <= eof_cnt + 1'b1;
            if (eof_cnt >= 3'd4) begin
                done_pulse   <= 1'b1;
                base_latched <= 1'b0;
                st           <= ST_IDLE;
            end
        end
        default: st <= ST_IDLE;
        endcase
    end
end

endmodule
