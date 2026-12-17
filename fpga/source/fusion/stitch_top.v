`timescale 1ns / 1ps
//==============================================================================
// stitch_top : 双目融合顶层
//   - 自带 AXI 读主口(经 axi_rd_arb 共享 DDR), 逐 128bit 字(单拍突发)读
//     左目(TL)/右目(TR)行
//   - 写入 stitch_engine / stitch_cal 的行缓冲
//   - 每 CAL_DIV 帧在 CAL_ROW 行跑一次 SAD 标定 -> dx
//   - 逐行跑 stitch_engine -> 输出融合像素流(固定宽 OUTW, 尾部补 0)
//   读地址: base = frame_index<<23; 左目=base+y*STRIDE+w*16; 右目=+1280B
//==============================================================================
module stitch_top #(
    parameter C_ADDR_W = 28,
    parameter W        = 640,
    parameter H        = 360,
    parameter DXR      = 128,
    parameter FW       = 64,
    parameter STRIDE   = 2560,
    parameter OUTW     = 768,
    parameter CAL_DIV  = 8,
    parameter CAL_ROW  = 180
)(
    input  wire                clk,
    input  wire                rst_n,
    input  wire                en,
    input  wire                frame_tick,
    input  wire [1:0]          frame_index,

    output reg  [C_ADDR_W-1:0] m_araddr,
    output reg  [3:0]          m_arlen,
    output reg                 m_arvalid,
    input  wire                m_arready,
    input  wire [127:0]        m_rdata,
    input  wire                m_rvalid,
    input  wire                m_rlast,

    output reg                 pix_vs,
    output reg                 pix_de,
    output reg  [15:0]         pix_data,

    output reg                 busy,
    output reg  signed [9:0]   dx_out
);

//--------------------------------------------------------------------------
// 行缓冲写口
//--------------------------------------------------------------------------
reg         we_l, we_r;
reg  [9:0]  wa_l, wa_r;
reg  [15:0] wd_l, wd_r;

//--------------------------------------------------------------------------
// engine / cal
//--------------------------------------------------------------------------
reg         eng_start, cal_start;
wire        eng_busy, eng_ov, eng_olast;
wire [15:0] eng_od;
wire        cal_busy, cal_done;
wire signed [9:0] cal_dx;

stitch_engine #(.W(W), .DXR(DXR), .FW(FW)) u_eng (
    .clk(clk), .rst_n(rst_n), .dx(dx_out),
    .we_l(we_l), .wa_l(wa_l), .wd_l(wd_l),
    .we_r(we_r), .wa_r(wa_r), .wd_r(wd_r),
    .start(eng_start), .busy(eng_busy), .ov(eng_ov), .od(eng_od), .olast(eng_olast)
);

stitch_cal #(.W(W), .DXR(DXR), .X0(DXR), .X1(W-DXR)) u_cal (
    .clk(clk), .rst_n(rst_n),
    .we_l(we_l), .wa_l(wa_l), .wd_l(wd_l),
    .we_r(we_r), .wa_r(wa_r), .wd_r(wd_r),
    .start(cal_start), .busy(cal_busy), .dx_out(cal_dx), .done(cal_done)
);

//--------------------------------------------------------------------------
// 状态
//--------------------------------------------------------------------------
localparam [3:0]
    S_IDLE = 4'd0, S_AR  = 4'd1, S_RD  = 4'd2, S_WR  = 4'd3,
    S_CAL  = 4'd4, S_ENG = 4'd5, S_PAD = 4'd6, S_NEXT= 4'd7;

reg [3:0]   st;
reg [1:0]   fi_l;
reg [9:0]   y;
reg [7:0]   wcol;
reg [3:0]   wi;
reg [127:0] wd_reg;
reg         eye;
reg [3:0]   cal_cnt;
reg [15:0]  pad_cnt;
reg         eng_seen;

// 读地址
wire [C_ADDR_W-1:0] base  = { {(C_ADDR_W-25){1'b0}}, fi_l, 23'b0 };
wire [C_ADDR_W-1:0] raddr = base + (y * STRIDE) + (eye ? 28'd1280 : 28'd0) + (wcol * 28'd16);

// |dx|
wire [9:0] dx_abs = dx_out[9] ? (~dx_out[9:0] + 10'd1) : dx_out[9:0];

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        st <= S_IDLE; fi_l <= 2'd0; y <= 10'd0; wcol <= 8'd0; wi <= 4'd0;
        eye <= 1'b0; wd_reg <= 128'd0; cal_cnt <= 4'd0; pad_cnt <= 16'd0;
        eng_seen <= 1'b0;
        m_arvalid <= 1'b0; m_arlen <= 4'd0; m_araddr <= 0;
        we_l <= 0; we_r <= 0; wa_l <= 0; wa_r <= 0; wd_l <= 0; wd_r <= 0;
        pix_vs <= 0; pix_de <= 0; pix_data <= 0; busy <= 0;
        dx_out <= 10'sd0; eng_start <= 0; cal_start <= 0;
    end else begin
        pix_vs <= 1'b0;
        pix_de <= 1'b0;
        eng_start <= 1'b0;
        cal_start <= 1'b0;
        we_l <= 1'b0; we_r <= 1'b0;
        if (m_arready) m_arvalid <= 1'b0;

        case (st)
        S_IDLE: begin
            busy <= 1'b0;
            if (en && frame_tick) begin
                fi_l    <= frame_index;
                y       <= 10'd0;
                wcol    <= 8'd0;
                wi      <= 4'd0;
                eye     <= 1'b0;
                cal_cnt <= cal_cnt + 4'd1;
                busy    <= 1'b1;
                pix_vs  <= 1'b1;
                st      <= S_AR;
            end
        end

        S_AR: begin
            m_araddr  <= raddr;
            m_arlen   <= 4'd0;          // 单拍突发(1×128bit)
            m_arvalid <= 1'b1;
            st        <= S_RD;
        end

        S_RD: begin
            if (m_rvalid) begin
                wd_reg <= m_rdata;
                wi     <= 4'd0;
                st     <= S_WR;
            end
        end

        S_WR: begin
            if (eye == 1'b0) begin
                we_l <= 1'b1; wa_l <= (wcol << 3) + {6'd0, wi}; wd_l <= wd_reg[wi*16 +: 16];
            end else begin
                we_r <= 1'b1; wa_r <= (wcol << 3) + {6'd0, wi}; wd_r <= wd_reg[wi*16 +: 16];
            end
            if (wi == 4'd7) begin
                wi <= 4'd0;
                if (wcol == 8'd79) begin
                    wcol <= 8'd0;
                    if (eye == 1'b0) begin eye <= 1'b1; st <= S_AR; end
                    else begin
                        eye <= 1'b0;
                        if ((cal_cnt >= CAL_DIV) && (y == CAL_ROW[9:0])) begin
                            cal_start <= 1'b1; st <= S_CAL;
                        end else begin
                            eng_start <= 1'b1; eng_seen <= 1'b0; st <= S_ENG;
                        end
                    end
                end else begin
                    wcol <= wcol + 8'd1;
                    st   <= S_AR;
                end
            end else begin
                wi <= wi + 4'd1;
            end
        end

        S_CAL: begin
            if (cal_done) begin
                dx_out   <= cal_dx;
                cal_cnt  <= 4'd0;
                eng_start<= 1'b1;
                eng_seen <= 1'b0;
                st       <= S_ENG;
            end
        end

        S_ENG: begin
            if (eng_ov) begin
                pix_de   <= 1'b1;
                pix_data <= eng_od;
            end
            if (eng_busy) eng_seen <= 1'b1;
            else if (eng_seen) begin
                pad_cnt <= OUTW[15:0] - ({6'd0, W[9:0]} + {6'd0, dx_abs});
                st      <= S_PAD;
            end
        end

        S_PAD: begin
            if (pad_cnt == 16'd0) st <= S_NEXT;
            else begin
                pix_de <= 1'b1;
                // 行0 最后一个补白像素编码 |dx| (bit15=1 标记), 供 RK 读回做精确裁切
                pix_data <= (y == 10'd0 && pad_cnt == 16'd1) ? {6'b100000, dx_abs} : 16'd0;
                pad_cnt <= pad_cnt - 16'd1;
            end
        end

        S_NEXT: begin
            if (y >= H[9:0] - 10'd1) st <= S_IDLE;
            else begin y <= y + 10'd1; wcol <= 8'd0; eye <= 1'b0; st <= S_AR; end
        end

        default: st <= S_IDLE;
        endcase
    end
end

endmodule
