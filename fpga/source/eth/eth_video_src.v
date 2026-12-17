//==============================================================================
// eth_video_src : 以太网视频源 (自包含封装, 供主工程集成)
//------------------------------------------------------------------------------
// 把整条以太网接收链路封成一个"相机式"视频源:
//   PC(eth_video_sender.py) -> RGMII -> UDP/IP/ARP -> 帧重建 -> 整形/可选降采样
// 输出接口与实际相机一致: pix_clk / pix_vs / pix_de / pix_data[15:0]
//
// 主工程集成方法(以拼接第 4 路为例):
//   1) 把本文件 + eth_frame_rx.v + eth_frame_gen.v + eth/*.v 加入工程,
//      并在 ipcore 里加入 ref_clock / udp_shift_register / icmp_rx_ram_8_256
//   2) 例化:
//        eth_video_src #(
//            .DECIM_EN (1),            // 1 = 输出 640x360 象限(与另 3 路一致)
//            .IN_W(1280), .IN_H(720)
//        ) u_eth_video_src (
//            .board_rst_n(board_rst_n), .sfp_disable(sfp_disable), ... ,
//            .pix_clk(eth_pix_clk), .pix_vs(eth_vs), .pix_de(eth_de),
//            .pix_data(eth_data), ...
//        );
//   3) 把 {eth_vs, eth_de, eth_data} 接到对应通道的 cam_vsync/cam_de/cam_data,
//      cam_pclk 接 eth_pix_clk, ch_present/CH_EN 使能该路
//   4) fdc 里加入以太网引脚(RGMII 17 根 + PHY 控制), 见工程 project.fdc 的
//      "BEGIN Ethernet" 段
//   5) PC 端: 网卡静态 IP 192.168.0.3/24, arp -s 192.168.0.2 <MAC>, 跑发送脚本
//
// 调不通时的排查顺序:
//   1) 看 link_up 是否为 1 (不为 1 = PHY 没出 125MHz 时钟)
//   2) ILA 抓 gmii_ctl/gmii_rxd (在 rgmii_interface 内) / udp_rec_data_valid
//   3) 仍无数据 -> 扫 RX_DATA_DELAY(0~247, 10ps/step), 必要时再动 TX_CLK_DELAY
//==============================================================================
`timescale 1ns / 1ps
module eth_video_src #(
    // 网络参数(须与 PC 端发送脚本一致)
    parameter       LOCAL_MAC   = 48'ha0_b1_c2_d3_e1_e1,
    parameter [31:0] LOCAL_IP   = 32'hC0_A8_00_02,   // 192.168.0.2
    parameter [15:0] LOCAL_PORT = 16'h1F90,          // 8080
    parameter [31:0] DEST_IP    = 32'hC0_A8_00_03,   // 192.168.0.3
    parameter [15:0] DEST_PORT  = 16'h1F90,          // 8080

    // 视频几何
    parameter IN_W      = 1280,      // 以太网帧宽
    parameter IN_H      = 720,       // 以太网帧高
    parameter DECIM_EN  = 0,         // 0=全幅输出; 1=2x降采样(输出 IN_W/2 x IN_H/2)

    // RGMII 延时旋钮(0~247, 10ps/step; 默认 = 本板 demo 调好的值)
    parameter [7:0] RX_DATA_DELAY = 8'd247,
    parameter [7:0] RX_CTL_DELAY  = 8'd247,
    parameter [7:0] TX_CLK_DELAY  = 8'd100
)(
    input  wire        board_rst_n,     // 板级复位(PHY 复位用)
    input  wire        eth_rstn,        // 以太网域复位(GPLL 锁定), 由顶层 ref_clock 提供
    input  wire        rgmii_clk_90p,   // GPLL 相移时钟, 由顶层 ref_clock 提供
    //---- RGMII / PHY ----
    output wire        sfp_disable,
    output wire        sfp_mod_abs,
    output wire        phy_rst_n,
    output wire        e_mdc,
    inout  wire        e_mdio,
    output wire [3:0]  rgmii_txd,
    output wire        rgmii_txctl,
    output wire        rgmii_txc,
    input  wire [3:0]  rgmii_rxd,
    input  wire        rgmii_rxctl,
    input  wire        rgmii_rxc,
    //---- 相机式视频输出 ----
    output wire        pix_clk,         // 像素时钟(rgmii_clk, 125MHz 域)
    output wire        pix_vs,          // 整帧 vsync
    output wire        pix_de,          // 像素有效
    output wire [15:0] pix_data,        // RGB565
    output wire [15:0] frame_id,        // 调试: 当前帧号
    output wire        link_up,         // 1 = 以太网时钟就绪(GPLL 锁定)
    //---- 全幅镜像输出(1280x720, 主工程 M2 全清晰用法; 与 pix 同域) ----
    output wire        full_clk,
    output wire        full_vs,
    output wire        full_de,
    output wire [15:0] full_data,
    //---- 诊断: 以太网接收误码(RGMII RX 数据/控制异或解码错误, 高有效) ----
    output wire        o_rx_err
);

assign sfp_disable = 1'b0;
assign sfp_mod_abs = 1'b1;
assign phy_rst_n   = board_rst_n;

//---- 时钟/复位由顶层 ref_clock 提供(顶层网名 rgmii_clk_90p 供 create_clock 约束用) ----
assign link_up = eth_rstn;

//---- 诊断: 引出 RGMII 接收误码 ----
wire mac_rx_error_w;
assign o_rx_err = mac_rx_error_w;

//---- RX 延时自动标定输出 ----
wire [7:0] cal_tap;
wire       cal_en;
wire       cal_locked;

//---- UDP/IP/ARP 栈 ----
wire        rgmii_clk;
wire        mac_rx_data_valid;
wire [7:0]  mac_rx_data;
wire        mac_data_valid;
wire [7:0]  mac_tx_data;
wire        udp_rec_data_valid;
wire [7:0]  udp_rec_rdata;
wire [15:0] udp_rec_data_length;

eth_udp_test #(
    .LOCAL_MAC  (LOCAL_MAC  ),
    .LOCAL_IP   (LOCAL_IP   ),
    .LOCL_PORT  (LOCAL_PORT ),
    .DEST_IP    (DEST_IP    ),
    .DEST_PORT  (DEST_PORT  )
) u_eth_udp_test (
    .rgmii_clk           (rgmii_clk          ),
    .rstn                (eth_rstn           ),
    .gmii_rx_dv          (mac_rx_data_valid  ),
    .gmii_rxd            (mac_rx_data        ),
    .gmii_tx_en          (mac_data_valid     ),
    .gmii_txd            (mac_tx_data        ),
    .udp_rec_data_valid  (udp_rec_data_valid ),
    .udp_rec_rdata       (udp_rec_rdata      ),
    .udp_rec_data_length (udp_rec_data_length)
);

//---- RGMII 物理接口 ----
rgmii_interface #(
    .RX_DATA_DELAY (RX_DATA_DELAY),
    .RX_CTL_DELAY  (RX_CTL_DELAY ),
    .TX_CLK_DELAY  (TX_CLK_DELAY )
) u_rgmii_interface (
    .rst               (~eth_rstn          ),
    .rgmii_clk         (rgmii_clk          ),
    .rgmii_clk_90p     (                  ),
    .rx_delay_dyn      (cal_tap           ),
    .rx_delay_en       (cal_en            ),
    .mac_tx_data_valid (mac_data_valid     ),
    .mac_tx_data       (mac_tx_data        ),
    .mac_rx_error      (mac_rx_error_w     ),
    .mac_rx_data_valid (mac_rx_data_valid  ),
    .mac_rx_data       (mac_rx_data        ),
    .rgmii_rxc         (rgmii_clk_90p      ),
    .rgmii_rx_ctl      (rgmii_rxctl        ),
    .rgmii_rxd         (rgmii_rxd          ),
    .rgmii_txc         (rgmii_txc          ),
    .rgmii_tx_ctl      (rgmii_txctl        ),
    .rgmii_txd         (rgmii_txd          )
);

//---- RGMII RX 延时自动标定: 开机扫 tap 找采样窗口中心, 之后监控误码自动重标 ----
rgmii_rx_cal #(
    .TAP_MAX (8'd248),
    .DEF_TAP (RX_DATA_DELAY)
) u_rx_cal (
    .clk        (rgmii_clk         ),
    .rst_n      (eth_rstn          ),
    .i_byte_vld (udp_rec_data_valid),
    .i_rx_err   (mac_rx_error_w    ),
    .o_delay    (cal_tap           ),
    .o_delay_en (cal_en            ),
    .o_locked   (cal_locked        )
);

//---- UDP 字节流 -> 像素流 ----
wire        frame_vs_w;
wire        frame_de_w;
wire [15:0] frame_data_w;

eth_frame_rx u_eth_frame_rx (
    .clk          (rgmii_clk         ),
    .rst_n        (eth_rstn          ),
    .udp_valid    (udp_rec_data_valid),
    .udp_data     (udp_rec_rdata     ),
    .udp_length   (udp_rec_data_length),
    .frame_vs     (frame_vs_w        ),
    .frame_de     (frame_de_w        ),
    .frame_data   (frame_data_w      ),
    .frame_id_out (frame_id          )
);

//---- 帧起始脉冲 -> 整帧 vsync (+可选 2x 降采样) ----
eth_frame_gen #(
    .IN_W        (IN_W      ),
    .IN_H        (IN_H      ),
    .DECIM_EN    (DECIM_EN  ),
    .STALL_LIMIT (26'h7_FFFF),
    .RESTART_GAP (4'd4      )
) u_eth_frame_gen (
    .clk    (rgmii_clk   ),
    .rst_n  (eth_rstn    ),
    .i_vs   (frame_vs_w  ),
    .i_de   (frame_de_w  ),
    .i_data (frame_data_w),
    .o_vs   (pix_vs      ),
    .o_de   (pix_de      ),
    .o_data (pix_data    )
);

assign pix_clk = rgmii_clk;

//---- 第二路: 全幅(1280x720)镜像输出, 供主工程写拼图帧下方(帧 1280x1440) ----
eth_frame_gen #(
    .IN_W        (IN_W      ),
    .IN_H        (IN_H      ),
    .DECIM_EN    (0         ),          // 全幅, 不降采样
    .STALL_LIMIT (26'h7_FFFF),
    .RESTART_GAP (4'd4      )
) u_eth_frame_gen_full (
    .clk    (rgmii_clk   ),
    .rst_n  (eth_rstn    ),
    .i_vs   (frame_vs_w  ),
    .i_de   (frame_de_w  ),
    .i_data (frame_data_w),
    .o_vs   (full_vs     ),
    .o_de   (full_de     ),
    .o_data (full_data   )
);
assign full_clk = rgmii_clk;

endmodule
