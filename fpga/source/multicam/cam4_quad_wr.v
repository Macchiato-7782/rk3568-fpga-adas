`timescale 1ns / 1ps
//==============================================================================
// cam4_quad_wr: 4 路相机 2x2 拼接写 DDR3
//   - 4 个 cam_wr_chan 各自写象限 (TL/TR/BL/BR), 每帧 2560x1440 RGB565
//   - 写帧指针轮询仲裁, 4 帧乒乓(写跳帧避让读帧)
//   - 全部 4 路写完一帧后: frame_ready 脉冲 + frame_index(已完成帧号)
//   - AXI 写接口与 axi4_ctrl 一致(DDR3 控制器无 wvalid/wlast/b 通道)
//==============================================================================
module cam4_quad_wr #(
    parameter C_ADDR_W   = 28,
    parameter C_BURST    = 16,
    parameter C_WDATA    = 128,
    parameter C_WSTRB    = 16,
    parameter C_ADDR_INC = 256,
    parameter QUAD_W     = 1280,
    parameter QUAD_H     = 720,
    parameter STRIDE     = 5120,
    parameter QUAD_WB    = 2560,
    parameter FRAME_SHIFT= 23,
    parameter FB_W       = 2,
    parameter QOFF_TL    = 0,
    parameter QOFF_TR    = QUAD_W*2,               // 右上: 行内偏移 = 象限宽(字节)
    parameter QOFF_BL    = QUAD_H*STRIDE,          // 左下: 行偏移
    parameter QOFF_BR    = QUAD_H*STRIDE + QUAD_W*2,
    parameter [3:0] CH_EN = 4'b1111,       // 通道使能掩码(实验隔离用: 1=参与写总线与帧完成)
    //--------------------------------------------------------------------------
    // 辅助第 5 路(全幅镜像通道; AUX_EN=0 时对原四路零影响)
    //   主工程集成: 以太网全幅 1280x720 写到拼图区下方(整帧 1280x1440)
    //--------------------------------------------------------------------------
    parameter        AUX_EN     = 0,
    parameter        AUX_QUAD_W = 1280,
    parameter        AUX_QUAD_H = 720,
    parameter        AUX_STRIDE = 2560,
    parameter        AUX_WB     = 2560,
    parameter [31:0] AUX_QOFF   = 32'd1843200,  // = 720*2560 (拼图区之后)
    //---- 辅助第 6 路: 前视(cmos2)全幅镜像 1280x720 ----
    parameter        AUX2_EN     = 0,
    parameter        AUX2_QUAD_W = 1280,
    parameter        AUX2_QUAD_H = 720,
    parameter        AUX2_STRIDE = 2560,
    parameter        AUX2_WB     = 2560,
    parameter [31:0] AUX2_QOFF   = 32'd3686400, // 以太网镜像之后
    //---- 辅助第 7 路: 后视(cmos4)小图镜像 640x360 (行宽 1280B) ----
    parameter        AUX3_EN     = 0,
    parameter        AUX3_QUAD_W = 640,
    parameter        AUX3_QUAD_H = 360,
    parameter        AUX3_STRIDE = 1280,
    parameter        AUX3_WB     = 1280,
    parameter [31:0] AUX3_QOFF   = 32'd5529600  // 前视镜像之后
)(
    input  wire                  axi_clk,
    input  wire                  axi_reset,

    output wire [C_ADDR_W-1:0]   axi_awaddr,
    output wire [3:0]            axi_awlen,
    output wire                  axi_awvalid,
    input  wire                  axi_awready,
    output wire [C_WDATA-1:0]    axi_wdata,
    output wire [C_WSTRB-1:0]    axi_wstrb,
    output wire                  axi_wvalid,
    output wire                  axi_wlast,
    input  wire                  axi_wready,
    output wire                  axi_bready,

    input  wire [3:0]            cam_pclk,     // 各路 16bit 像素时钟
    input  wire [3:0]            cam_vsync,    // 各路帧同步
    input  wire [3:0]            cam_de,       // 各路数据有效
    input  wire [63:0]           cam_data,     // 各路像素 [15:0]=cam0 ...[63:48]=cam3

    input  wire [FB_W-1:0]       rd_frame_index,   // 读端当前读取帧(防写撞读)
    input  wire [3:0]            ch_present,       // 各路是否参与帧完成判断(0=未初始化,不等它)
    //---- 辅助第 5 路输入(AUX_EN=0 时可不接) ----
    input  wire                  aux_pclk,
    input  wire                  aux_vsync,
    input  wire                  aux_de,
    input  wire [15:0]           aux_data,
    input  wire                  aux_present,
    //---- 辅助第 6 路输入(AUX2_EN=0 时可不接) ----
    input  wire                  aux2_pclk,
    input  wire                  aux2_vsync,
    input  wire                  aux2_de,
    input  wire [15:0]           aux2_data,
    input  wire                  aux2_present,
    //---- 辅助第 7 路输入(AUX3_EN=0 时可不接) ----
    input  wire                  aux3_pclk,
    input  wire                  aux3_vsync,
    input  wire                  aux3_de,
    input  wire [15:0]           aux3_data,
    input  wire                  aux3_present,
    output wire                  frame_ready,       // 一帧完成脉冲
    output wire [FB_W-1:0]       frame_index        // 已完成帧号
);

//--------------------------------------------------------------------------
// 4 路写通道
//--------------------------------------------------------------------------
wire bus_req0, bus_req1, bus_req2, bus_req3;
wire busy0, busy1, busy2, busy3;
wire [C_ADDR_W-1:0] aw0, aw1, aw2, aw3;
wire av0, av1, av2, av3;
wire [C_WDATA-1:0] wd0, wd1, wd2, wd3;
wire wv0, wv1, wv2, wv3;
wire wl0, wl1, wl2, wl3;
wire dp0, dp1, dp2, dp3;

// 提前声明(通道实例要用, 先引用后声明会让仿真器/综合器产生歧义)
reg  [FB_W-1:0] wr_frame;                       // 当前写帧(通道在 EOF 锁存)
reg             grant0, grant1, grant2, grant3, grant4, grant5, grant6; // 仲裁授权

cam_wr_chan #(
    .C_ADDR_W(C_ADDR_W), .C_BURST(C_BURST), .C_WDATA(C_WDATA), .C_WSTRB(C_WSTRB),
    .C_ADDR_INC(C_ADDR_INC), .QUAD_W(QUAD_W), .QUAD_H(QUAD_H),
    .STRIDE(STRIDE), .QUAD_WB(QUAD_WB), .FRAME_SHIFT(FRAME_SHIFT), .FB_W(FB_W),
    .QOFF(QOFF_TL)
) u_chan0 (
    .axi_clk(axi_clk), .axi_reset(axi_reset), .wr_frame(wr_frame),
    .bus_grant(grant0), .axi_awready(axi_awready), .axi_wready(axi_wready),
    .pix_clk(cam_pclk[0]), .pix_vsync(cam_vsync[0]), .pix_de(cam_de[0]),
    .pix_data(cam_data[15:0]),
    .bus_req(bus_req0), .burst_busy(busy0), .awaddr(aw0), .awvalid(av0), .wdata(wd0),
    .wstrb(), .wvalid(wv0), .wlast(wl0), .done_pulse(dp0)
);

cam_wr_chan #(
    .C_ADDR_W(C_ADDR_W), .C_BURST(C_BURST), .C_WDATA(C_WDATA), .C_WSTRB(C_WSTRB),
    .C_ADDR_INC(C_ADDR_INC), .QUAD_W(QUAD_W), .QUAD_H(QUAD_H),
    .STRIDE(STRIDE), .QUAD_WB(QUAD_WB), .FRAME_SHIFT(FRAME_SHIFT), .FB_W(FB_W),
    .QOFF(QOFF_TR)
) u_chan1 (
    .axi_clk(axi_clk), .axi_reset(axi_reset), .wr_frame(wr_frame),
    .bus_grant(grant1), .axi_awready(axi_awready), .axi_wready(axi_wready),
    .pix_clk(cam_pclk[1]), .pix_vsync(cam_vsync[1]), .pix_de(cam_de[1]),
    .pix_data(cam_data[31:16]),
    .bus_req(bus_req1), .burst_busy(busy1), .awaddr(aw1), .awvalid(av1), .wdata(wd1),
    .wstrb(), .wvalid(wv1), .wlast(wl1), .done_pulse(dp1)
);

cam_wr_chan #(
    .C_ADDR_W(C_ADDR_W), .C_BURST(C_BURST), .C_WDATA(C_WDATA), .C_WSTRB(C_WSTRB),
    .C_ADDR_INC(C_ADDR_INC), .QUAD_W(QUAD_W), .QUAD_H(QUAD_H),
    .STRIDE(STRIDE), .QUAD_WB(QUAD_WB), .FRAME_SHIFT(FRAME_SHIFT), .FB_W(FB_W),
    .QOFF(QOFF_BL)
) u_chan2 (
    .axi_clk(axi_clk), .axi_reset(axi_reset), .wr_frame(wr_frame),
    .bus_grant(grant2), .axi_awready(axi_awready), .axi_wready(axi_wready),
    .pix_clk(cam_pclk[2]), .pix_vsync(cam_vsync[2]), .pix_de(cam_de[2]),
    .pix_data(cam_data[47:32]),
    .bus_req(bus_req2), .burst_busy(busy2), .awaddr(aw2), .awvalid(av2), .wdata(wd2),
    .wstrb(), .wvalid(wv2), .wlast(wl2), .done_pulse(dp2)
);

cam_wr_chan #(
    .C_ADDR_W(C_ADDR_W), .C_BURST(C_BURST), .C_WDATA(C_WDATA), .C_WSTRB(C_WSTRB),
    .C_ADDR_INC(C_ADDR_INC), .QUAD_W(QUAD_W), .QUAD_H(QUAD_H),
    .STRIDE(STRIDE), .QUAD_WB(QUAD_WB), .FRAME_SHIFT(FRAME_SHIFT), .FB_W(FB_W),
    .QOFF(QOFF_BR)
) u_chan3 (
    .axi_clk(axi_clk), .axi_reset(axi_reset), .wr_frame(wr_frame),
    .bus_grant(grant3), .axi_awready(axi_awready), .axi_wready(axi_wready),
    .pix_clk(cam_pclk[3]), .pix_vsync(cam_vsync[3]), .pix_de(cam_de[3]),
    .pix_data(cam_data[63:48]),
    .bus_req(bus_req3), .burst_busy(busy3), .awaddr(aw3), .awvalid(av3), .wdata(wd3),
    .wstrb(), .wvalid(wv3), .wlast(wl3), .done_pulse(dp3)
);

//--------------------------------------------------------------------------
// 辅助第 5 路(可选): 全幅镜像写到帧内 AUX_QOFF 处
//--------------------------------------------------------------------------
wire         aux_req;
wire         aux_busy;
wire [C_ADDR_W-1:0] aux_aw;
wire         aux_av;
wire [C_WDATA-1:0]  aux_wd;
wire         aux_wv;
wire         aux_wl;
wire         aux_dp;

wire        aux_pclk_s    = AUX_EN ? aux_pclk  : 1'b0;
wire        aux_vsync_s   = AUX_EN ? aux_vsync : 1'b0;
wire        aux_de_s      = AUX_EN ? aux_de    : 1'b0;
wire [15:0] aux_data_s    = AUX_EN ? aux_data  : 16'd0;
wire        aux_present_s = AUX_EN ? aux_present : 1'b1;

generate
if (AUX_EN) begin: g_aux
    cam_wr_chan #(
        .C_ADDR_W(C_ADDR_W), .C_BURST(C_BURST), .C_WDATA(C_WDATA), .C_WSTRB(C_WSTRB),
        .C_ADDR_INC(C_ADDR_INC), .QUAD_W(AUX_QUAD_W), .QUAD_H(AUX_QUAD_H),
        .STRIDE(AUX_STRIDE), .QUAD_WB(AUX_WB), .FRAME_SHIFT(FRAME_SHIFT), .FB_W(FB_W),
        .QOFF(AUX_QOFF)
    ) u_aux (
        .axi_clk(axi_clk), .axi_reset(axi_reset), .wr_frame(wr_frame),
        .bus_grant(grant4), .axi_awready(axi_awready), .axi_wready(axi_wready),
        .pix_clk(aux_pclk_s), .pix_vsync(aux_vsync_s), .pix_de(aux_de_s),
        .pix_data(aux_data_s),
        .bus_req(aux_req), .burst_busy(aux_busy), .awaddr(aux_aw), .awvalid(aux_av), .wdata(aux_wd),
        .wstrb(), .wvalid(aux_wv), .wlast(aux_wl), .done_pulse(aux_dp)
    );
end else begin: g_noaux
    assign aux_req = 1'b0;
    assign aux_busy = 1'b0;
    assign aux_aw = {C_ADDR_W{1'b0}};
    assign aux_av = 1'b0;
    assign aux_wd = {C_WDATA{1'b0}};
    assign aux_wv = 1'b0;
    assign aux_wl = 1'b0;
    assign aux_dp = 1'b0;
end
endgenerate

//--------------------------------------------------------------------------
// 辅助第 6 路(可选): 前视全幅镜像
//--------------------------------------------------------------------------
wire         aux2_req;
wire         aux2_busy;
wire [C_ADDR_W-1:0] aux2_aw;
wire         aux2_av;
wire [C_WDATA-1:0]  aux2_wd;
wire         aux2_wv;
wire         aux2_wl;
wire         aux2_dp;
wire        aux2_pclk_s    = AUX2_EN ? aux2_pclk  : 1'b0;
wire        aux2_vsync_s   = AUX2_EN ? aux2_vsync : 1'b0;
wire        aux2_de_s      = AUX2_EN ? aux2_de    : 1'b0;
wire [15:0] aux2_data_s    = AUX2_EN ? aux2_data  : 16'd0;
wire        aux2_present_s = AUX2_EN ? aux2_present : 1'b1;

generate
if (AUX2_EN) begin: g_aux2
    cam_wr_chan #(
        .C_ADDR_W(C_ADDR_W), .C_BURST(C_BURST), .C_WDATA(C_WDATA), .C_WSTRB(C_WSTRB),
        .C_ADDR_INC(C_ADDR_INC), .QUAD_W(AUX2_QUAD_W), .QUAD_H(AUX2_QUAD_H),
        .STRIDE(AUX2_STRIDE), .QUAD_WB(AUX2_WB), .FRAME_SHIFT(FRAME_SHIFT), .FB_W(FB_W),
        .QOFF(AUX2_QOFF)
    ) u_aux2 (
        .axi_clk(axi_clk), .axi_reset(axi_reset), .wr_frame(wr_frame),
        .bus_grant(grant5), .axi_awready(axi_awready), .axi_wready(axi_wready),
        .pix_clk(aux2_pclk_s), .pix_vsync(aux2_vsync_s), .pix_de(aux2_de_s),
        .pix_data(aux2_data_s),
        .bus_req(aux2_req), .burst_busy(aux2_busy), .awaddr(aux2_aw), .awvalid(aux2_av), .wdata(aux2_wd),
        .wstrb(), .wvalid(aux2_wv), .wlast(aux2_wl), .done_pulse(aux2_dp)
    );
end else begin: g_noaux2
    assign aux2_req = 1'b0;
    assign aux2_busy = 1'b0;
    assign aux2_aw = {C_ADDR_W{1'b0}};
    assign aux2_av = 1'b0;
    assign aux2_wd = {C_WDATA{1'b0}};
    assign aux2_wv = 1'b0;
    assign aux2_wl = 1'b0;
    assign aux2_dp = 1'b0;
end
endgenerate

//--------------------------------------------------------------------------
// 辅助第 7 路(可选): 后视小图镜像
//--------------------------------------------------------------------------
wire         aux3_req;
wire         aux3_busy;
wire [C_ADDR_W-1:0] aux3_aw;
wire         aux3_av;
wire [C_WDATA-1:0]  aux3_wd;
wire         aux3_wv;
wire         aux3_wl;
wire         aux3_dp;
wire        aux3_pclk_s    = AUX3_EN ? aux3_pclk  : 1'b0;
wire        aux3_vsync_s   = AUX3_EN ? aux3_vsync : 1'b0;
wire        aux3_de_s      = AUX3_EN ? aux3_de    : 1'b0;
wire [15:0] aux3_data_s    = AUX3_EN ? aux3_data  : 16'd0;
wire        aux3_present_s = AUX3_EN ? aux3_present : 1'b1;

generate
if (AUX3_EN) begin: g_aux3
    cam_wr_chan #(
        .C_ADDR_W(C_ADDR_W), .C_BURST(C_BURST), .C_WDATA(C_WDATA), .C_WSTRB(C_WSTRB),
        .C_ADDR_INC(C_ADDR_INC), .QUAD_W(AUX3_QUAD_W), .QUAD_H(AUX3_QUAD_H),
        .STRIDE(AUX3_STRIDE), .QUAD_WB(AUX3_WB), .FRAME_SHIFT(FRAME_SHIFT), .FB_W(FB_W),
        .QOFF(AUX3_QOFF)
    ) u_aux3 (
        .axi_clk(axi_clk), .axi_reset(axi_reset), .wr_frame(wr_frame),
        .bus_grant(grant6), .axi_awready(axi_awready), .axi_wready(axi_wready),
        .pix_clk(aux3_pclk_s), .pix_vsync(aux3_vsync_s), .pix_de(aux3_de_s),
        .pix_data(aux3_data_s),
        .bus_req(aux3_req), .burst_busy(aux3_busy), .awaddr(aux3_aw), .awvalid(aux3_av), .wdata(aux3_wd),
        .wstrb(), .wvalid(aux3_wv), .wlast(aux3_wl), .done_pulse(aux3_dp)
    );
end else begin: g_noaux3
    assign aux3_req = 1'b0;
    assign aux3_busy = 1'b0;
    assign aux3_aw = {C_ADDR_W{1'b0}};
    assign aux3_av = 1'b0;
    assign aux3_wd = {C_WDATA{1'b0}};
    assign aux3_wv = 1'b0;
    assign aux3_wl = 1'b0;
    assign aux3_dp = 1'b0;
end
endgenerate

//--------------------------------------------------------------------------
// 轮询仲裁: 授权一旦给出, 保持到占有者没有数据要发(bus_req 拉低)才轮转。
//   注意: 不能用 burst_busy 做释放条件——通道"开始突发"是在 ST_IDLE 这一拍
//   决定、下一拍才进入 ST_DATA, 若此时按 burst_busy(=0) 释放, 会把刚启动的
//   突发抢走(awvalid/wdata 已不在总线上), 该通道随后会误吃别的通道的
//   axi_wready 并弹空自己的 FIFO → 丢失 128 像素/次 → 画面撕裂。
//--------------------------------------------------------------------------
// 注意: AUX*_EN 是无位宽 parameter(32bit), 拼接前必须显式取 1bit,
//       否则拼接表达式被扩成 100bit, 赋值到 [6:0] 截断后高位掩码全丢
wire aux_en_w  = AUX_EN;
wire aux2_en_w = AUX2_EN;
wire aux3_en_w = AUX3_EN;

wire [6:0] breq = { aux3_req & aux3_en_w, aux2_req & aux2_en_w, aux_req & aux_en_w,
                    bus_req3 & CH_EN[3], bus_req2 & CH_EN[2],
                    bus_req1 & CH_EN[1], bus_req0 & CH_EN[0] };
reg  [2:0] gsel;
wire       owner_req = (gsel==3'd0) ? breq[0] : (gsel==3'd1) ? breq[1] :
                       (gsel==3'd2) ? breq[2] : (gsel==3'd3) ? breq[3] :
                       (gsel==3'd4) ? breq[4] : (gsel==3'd5) ? breq[5] : breq[6];

always @(posedge axi_clk or posedge axi_reset) begin
    if (axi_reset) begin
        gsel <= 3'd0;
    end else if (!owner_req && (breq != 7'b0)) begin
        case (gsel)
        3'd0: gsel <= breq[1] ? 3'd1 : breq[2] ? 3'd2 : breq[3] ? 3'd3 : breq[4] ? 3'd4 : breq[5] ? 3'd5 : breq[6] ? 3'd6 : 3'd0;
        3'd1: gsel <= breq[2] ? 3'd2 : breq[3] ? 3'd3 : breq[4] ? 3'd4 : breq[5] ? 3'd5 : breq[6] ? 3'd6 : breq[0] ? 3'd0 : 3'd1;
        3'd2: gsel <= breq[3] ? 3'd3 : breq[4] ? 3'd4 : breq[5] ? 3'd5 : breq[6] ? 3'd6 : breq[0] ? 3'd0 : breq[1] ? 3'd1 : 3'd2;
        3'd3: gsel <= breq[4] ? 3'd4 : breq[5] ? 3'd5 : breq[6] ? 3'd6 : breq[0] ? 3'd0 : breq[1] ? 3'd1 : breq[2] ? 3'd2 : 3'd3;
        3'd4: gsel <= breq[5] ? 3'd5 : breq[6] ? 3'd6 : breq[0] ? 3'd0 : breq[1] ? 3'd1 : breq[2] ? 3'd2 : breq[3] ? 3'd3 : 3'd4;
        3'd5: gsel <= breq[6] ? 3'd6 : breq[0] ? 3'd0 : breq[1] ? 3'd1 : breq[2] ? 3'd2 : breq[3] ? 3'd3 : breq[4] ? 3'd4 : 3'd5;
        3'd6: gsel <= breq[0] ? 3'd0 : breq[1] ? 3'd1 : breq[2] ? 3'd2 : breq[3] ? 3'd3 : breq[4] ? 3'd4 : breq[5] ? 3'd5 : 3'd6;
        default: gsel <= 3'd0;
        endcase
    end
end

always @(*) begin
    grant0 = (gsel == 3'd0) ? breq[0] : 1'b0;
    grant1 = (gsel == 3'd1) ? breq[1] : 1'b0;
    grant2 = (gsel == 3'd2) ? breq[2] : 1'b0;
    grant3 = (gsel == 3'd3) ? breq[3] : 1'b0;
    grant4 = (gsel == 3'd4) ? breq[4] : 1'b0;
    grant5 = (gsel == 3'd5) ? breq[5] : 1'b0;
    grant6 = (gsel == 3'd6) ? breq[6] : 1'b0;
end

//--------------------------------------------------------------------------
// AXI 写总线复用(仅被授权通道驱动)
//--------------------------------------------------------------------------
assign axi_awaddr  = grant0 ? aw0 : grant1 ? aw1 : grant2 ? aw2 : grant3 ? aw3 : grant4 ? aux_aw : grant5 ? aux2_aw : aux3_aw;
assign axi_awvalid = grant0 ? av0 : grant1 ? av1 : grant2 ? av2 : grant3 ? av3 : grant4 ? aux_av : grant5 ? aux2_av : aux3_av;
assign axi_wdata   = grant0 ? wd0 : grant1 ? wd1 : grant2 ? wd2 : grant3 ? wd3 : grant4 ? aux_wd : grant5 ? aux2_wd : aux3_wd;
assign axi_wvalid  = grant0 ? wv0 : grant1 ? wv1 : grant2 ? wv2 : grant3 ? wv3 : grant4 ? aux_wv : grant5 ? aux2_wv : aux3_wv;
assign axi_wlast   = grant0 ? wl0 : grant1 ? wl1 : grant2 ? wl2 : grant3 ? wl3 : grant4 ? aux_wl : grant5 ? aux2_wl : aux3_wl;
assign axi_wstrb   = {C_WSTRB{1'b1}};
assign axi_awlen   = C_BURST - 1;
assign axi_bready  = 1'b1;

//--------------------------------------------------------------------------
// 帧控制器(与参考工程语义一致: 每个源写完整帧到一只缓冲)
//   - 每路通道在自己的 EOF 锁存 frame_base, 本帧数据只写进该缓冲
//   - 本世代"第一个 done": 记下正在写的缓冲 cur_gen_buf, 并推进 wr_frame 到
//     下一只缓冲(避让读帧), 供各通道下一帧锁存
//   - "全部 done"(或看门狗): 把 cur_gen_buf 标记为完成帧(frame_index)
//   ch_present: 某路相机未初始化完成时该位为0, 不参与帧完成判断
//--------------------------------------------------------------------------
reg [FB_W-1:0] cur_gen_buf;   // 本世代正在写的缓冲(完成时标记)
reg            gen_adv;       // 本世代是否已分配下一帧缓冲
reg [6:0]      done;
reg            frame_ready_r;
reg [FB_W-1:0] frame_index_r;
reg [23:0]     wd_cnt;

wire [6:0] done_all = done
    | {~aux3_present_s, ~aux2_present_s, ~aux_present_s, ~ch_present}
    | {~aux3_en_w, ~aux2_en_w, ~aux_en_w, ~CH_EN};   // 未使能/未就绪的通道不参与帧完成判断
wire       wd_fire  = (wd_cnt == 24'hFFFFFF);
wire       any_done = dp0 | dp1 | dp2 | dp3 | aux_dp | aux2_dp | aux3_dp;

always @(posedge axi_clk or posedge axi_reset) begin
    if (axi_reset) begin
        wd_cnt <= 24'd0;
    end else if (frame_ready_r) begin
        wd_cnt <= 24'd0;
    end else if (!wd_fire) begin
        wd_cnt <= wd_cnt + 1'b1;
    end
end

always @(posedge axi_clk or posedge axi_reset) begin
    if (axi_reset) begin
        wr_frame      <= {FB_W{1'b0}};
        cur_gen_buf   <= {FB_W{1'b0}};
        gen_adv       <= 1'b0;
        done          <= 7'b0000000;
        frame_ready_r <= 1'b0;
        frame_index_r <= {FB_W{1'b0}};
    end else begin
        frame_ready_r <= 1'b0;

        // 本世代第一个 done: 记住刚写完的缓冲, 并推进全局帧号(避让读帧)
        if (any_done && !gen_adv) begin
            cur_gen_buf <= wr_frame;
            if ((wr_frame + 1'b1) == rd_frame_index)
                wr_frame <= wr_frame + 2'd2;     // 避让读帧
            else
                wr_frame <= wr_frame + 2'd1;
            gen_adv <= 1'b1;
        end

        if (dp0) done[0] <= 1'b1;
        if (dp1) done[1] <= 1'b1;
        if (dp2) done[2] <= 1'b1;
        if (dp3) done[3] <= 1'b1;
        if (aux_dp) done[4] <= 1'b1;
        if (aux2_dp) done[5] <= 1'b1;
        if (aux3_dp) done[6] <= 1'b1;

        if ((&done_all) || wd_fire) begin
            done          <= 7'b0000000;
            frame_index_r <= gen_adv ? cur_gen_buf : wr_frame;
            frame_ready_r <= 1'b1;
            gen_adv       <= 1'b0;
            // 看门狗且本世代无任何 done: 也要推进, 防止卡死
            if (!gen_adv && !any_done) begin
                if ((wr_frame + 1'b1) == rd_frame_index)
                    wr_frame <= wr_frame + 2'd2;
                else
                    wr_frame <= wr_frame + 2'd1;
            end
        end
    end
end

assign frame_ready = frame_ready_r;
assign frame_index = frame_index_r;

endmodule