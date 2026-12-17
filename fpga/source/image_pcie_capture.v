//==============================================================================
// 顶层: 3 路 OV5640 + 1 路彩条 → 2x2 拼接(2560x1440 RGB565) → DDR3 帧缓存 → PCIe DMA
//------------------------------------------------------------------------------
//   CAM0 = cmos1 (板载 40pin 左目)
//   CAM1 = cmos2 (板载 40pin 右目)
//   CAM2 = cmos4 (FMC 子卡 模块B 右目)
//   CAM3 = 彩条发生器(占位, 静态竖彩条)
//   各视频源独立时钟域, 经 W_FIFO(16→128) 与 AXI 写仲裁写入 DDR 拼接帧
//   读端整帧 2560x1440 RGB565 读出 → PCIe DMA(bar2 流) → RK3568
//==============================================================================
`timescale 1ns / 1ps
`define UD #1

module image_pcie_capture #(

    //DDR3 接口参数(行/列/Bank/数据位宽,决定地址与引脚数量)
   parameter MEM_ROW_WIDTH        = 15         ,
   parameter MEM_COLUMN_WIDTH     = 10         ,
   parameter MEM_BANK_WIDTH       = 3          ,
   parameter MEM_DQ_WIDTH         = 16         ,
   parameter MEM_DQS_WIDTH        = 2

)(
    input                                free_clk                  ,    //25MHz 外部晶振

    //DDR3 接口
    output                               mem_cs_n                  ,
    output                               mem_rst_n                 ,
    output                               mem_ck                    ,
    output                               mem_ck_n                  ,
    output                               mem_cke                   ,
    output                               mem_ras_n                 ,
    output                               mem_cas_n                 ,
    output                               mem_we_n                  ,
    output                               mem_odt                   ,
    output      [MEM_ROW_WIDTH-1:0]      mem_a                     ,
    output      [MEM_BANK_WIDTH-1:0]     mem_ba                    ,
    inout       [MEM_DQ_WIDTH/8-1:0]     mem_dqs                   ,
    inout       [MEM_DQ_WIDTH/8-1:0]     mem_dqs_n                 ,
    inout       [MEM_DQ_WIDTH-1:0]       mem_dq                    ,
    output      [MEM_DQ_WIDTH/8-1:0]     mem_dm                    ,

    // PCIe 接口
    input					             ref_clk_p                 ,
	input					             ref_clk_n                 ,
	input					             perst_n                   ,
	input		[1:0]		             rxn                       ,
	input		[1:0]		             rxp                       ,
	output wire	[1:0]		             txn                       ,
	output wire	[1:0]		             txp                       ,

    //LED 信号
    output reg                           heart_beat_led            ,    //DDR 心跳
    output reg                           pclk_led                  ,    //PCIe pclk 域指示
	output reg                           ref_led                   ,    //PCIe 链路指示

    //============================ OV5640 摄像头接口(3 路) ============================
    output  [1:0]                        cmos_init_done            ,    //LED0=板载左目初始化; LED1=模块B(FMC)初始化

    inout                                cmos1_scl                 ,    //CAM0 SCCB
    inout                                cmos1_sda                 ,
    input                                cmos1_vsync               ,
    input                                cmos1_href                ,
    input                                cmos1_pclk                ,
    input   [7:0]                        cmos1_data                ,
    output                               cmos1_reset               ,

    inout                                cmos2_scl                 ,    //CAM1 SCCB
    inout                                cmos2_sda                 ,
    input                                cmos2_vsync               ,
    input                                cmos2_href                ,
    input                                cmos2_pclk                ,
    input   [7:0]                        cmos2_data                ,
    output                               cmos2_reset               ,

    inout                                cmos4_scl                 ,    //CAM2(FMC 模块B右目) SCCB
    inout                                cmos4_sda                 ,
    input                                cmos4_vsync               ,
    input                                cmos4_href                ,
    input                                cmos4_pclk                ,
    input   [7:0]                        cmos4_data                ,
    output                               cmos4_reset               ,

    input                                KEY0                      ,//保留按键(当前未用)

    //============================ 以太网 (RGMII, YT8521 PHY / SFP2 光电口) ============================
    output                               sfp_disable               ,//SFP 发送关断(0=使能)
    output                               sfp_mod_abs               ,//光口控制模式
    output                               phy_rst_n                 ,//PHY 复位(高=释放)
    output                               e_mdc                     ,//MDIO 时钟(未用, PHY 走硬件 strap)
    inout                                e_mdio                    ,//MDIO 数据
    output      [3:0]                    rgmii_txd                 ,
    output                               rgmii_txctl               ,
    output                               rgmii_txc                 ,
    input       [3:0]                    rgmii_rxd                 ,
    input                                rgmii_rxctl               ,
    input                                rgmii_rxc
);

//地址与计数参数
parameter CTRL_ADDR_WIDTH = MEM_ROW_WIDTH + MEM_BANK_WIDTH + MEM_COLUMN_WIDTH;
parameter TH_1S = 27'd33000000;
parameter REM_DQS_WIDTH = 9 - MEM_DQS_WIDTH;

//拼接参数
parameter SRC_W   = 1280;                      //单路原始宽(行对齐用)
parameter SRC_H   = 720;                       //单路原始高
parameter COMP_W  = 1280;                      //拼接帧宽(每象限 640x360, 四路各缩一半)
parameter COMP_H  = 720;                       //拼接帧高
parameter QUAD_W  = 640;                       //象限宽
parameter QUAD_H  = 360;                       //象限高

//===========================================================
// DDR3/AXI 信号
//===========================================================
wire                        ddrphy_cpd_lock            ;
wire                        ddr_init_done /*synthesis PAP_MARK_DEBUG="true"*/;
wire                        pll_lock                   ;
wire                        phy_pll_lock               ;
wire                        gpll_lock                  ;
wire                        rst_gpll_lock              ;
wire                        core_clk                   ;
wire [CTRL_ADDR_WIDTH-1:0]  axi_awaddr                 ;
wire                        axi_awuser_ap              ;
wire [3:0]                  axi_awuser_id              ;
wire [3:0]                  axi_awlen                  ;
wire                        axi_awready                ;
wire                        axi_awvalid                ;
wire [MEM_DQ_WIDTH*8-1:0]   axi_wdata                  ;
wire [MEM_DQ_WIDTH*8/8-1:0] axi_wstrb                  ;
wire                        axi_wready                 ;
wire [CTRL_ADDR_WIDTH-1:0]  axi_araddr                 ;
wire                        axi_aruser_ap              ;
wire [3:0]                  axi_aruser_id              ;
wire [3:0]                  axi_arlen                  ;
wire                        axi_arready                ;
wire                        axi_arvalid                ;
wire [MEM_DQ_WIDTH*8-1:0]   axi_rdata                  ;
wire                        axi_rvalid                 ;
wire [3:0]                  axi_rid                    ;
wire                        axi_rlast                  ;
// DMA 读主口 (直连 DDR 读口)
wire [CTRL_ADDR_WIDTH-1:0]  rd_araddr                  ;
wire [3:0]                  rd_arlen                   ;
wire                        rd_arvalid                 ;
wire                        rd_arready                 ;
wire [MEM_DQ_WIDTH*8-1:0]   rd_rdata                   ;
wire                        rd_rvalid                  ;
wire                        rd_rlast                   ;
reg  [26:0]                 cnt                        ;

assign axi_awuser_ap = 1'b0;
assign axi_awuser_id = 4'd0;
assign axi_aruser_ap = 1'b0;
assign axi_aruser_id = 4'd0;

//===========================================================
// PLL 时钟
//===========================================================
wire                        lock                       ;
wire                        clk_10m                    ;
wire                        clk_25m                    ;
wire                        clk_50m                    ;

//===========================================================
// 相机侧信号(3 路: k=0→cmos1, k=1→cmos2, k=2→cmos4)
//===========================================================
wire [2:0] cam_pclk_raw  = {cmos4_pclk, cmos2_pclk, cmos1_pclk};
wire [2:0] cam_href_raw  = {cmos4_href, cmos2_href, cmos1_href};
wire [2:0] cam_vsync_raw = {cmos4_vsync, cmos2_vsync, cmos1_vsync};
wire [23:0] cam_data_raw = {cmos4_data, cmos2_data, cmos1_data};

wire [2:0]  cam_init_done;                     //3 路初始化完成(内部)
wire [2:0]  cam_pclk16;                        //16bit 像素时钟(÷2)
wire [2:0]  cam_vs_d0;
wire [2:0]  cam_href_d0;
wire [23:0] cam_data_d0;
wire [47:0] cam_d16;
wire [2:0]  cam_href16;
wire [2:0]  cam_vs_r4;
wire [2:0]  cam_de_r4;
wire [47:0] cam_pix_r4;
wire [2:0]  cam_ade;
wire [2:0]  cam_avs;
wire [47:0] cam_adat;
wire [2:0]  cam_dde;     // 降采样后 de (640x360)
wire [47:0] cam_ddat;    // 降采样后像素

//===========================================================
// PLL:25M 晶振 → 10M(复位计数)/ 25M(备用)/ 50M(OV5640 I2C 初始化)
//===========================================================
pll pll_inst (
  .clkout0(clk_10m),
  .clkout1(clk_25m),
  .clkout2(clk_50m),
  .lock(lock),
  .clkin1(free_clk)
);

wire board_rst_n;
reg [15:0] board_rstn_cnt;
always @(posedge clk_10m) begin
    if (!lock)
        board_rstn_cnt <= 16'd0;
    else if (board_rstn_cnt != 16'h2710)
        board_rstn_cnt <= board_rstn_cnt + 1'b1;
end
assign board_rst_n = (board_rstn_cnt == 16'h2710);

//==========================================================================
// 相机上电时序 & SCCB 初始化(每个模块一个 power_on_delay, 4 路独立 SCCB)
//==========================================================================
wire init_enA, init_enB;

power_on_delay power_on_delay_A(
    .clk_50M        (clk_50m        ),
    .reset_n        (ddr_init_done  ),
    .camera1_rstn   (cmos1_reset    ),   //CAM0
    .camera2_rstn   (cmos2_reset    ),   //CAM1
    .camera_pwnd    (               ),
    .initial_en     (init_enA       )
);

power_on_delay power_on_delay_B(
    .clk_50M        (clk_50m        ),
    .reset_n        (ddr_init_done  ),
    .camera1_rstn   (               ),   //模块B左目不使用
    .camera2_rstn   (cmos4_reset    ),   //CAM2 模块B右目
    .camera_pwnd    (               ),
    .initial_en     (init_enB       )
);

reg_config cam0_reg_config(
    .clk_25M        (clk_50m        ),
    .camera_rstn    (cmos1_reset    ),
    .initial_en     (init_enA       ),
    .i2c_sclk       (cmos1_scl      ),
    .i2c_sdat       (cmos1_sda      ),
    .reg_conf_done  (cam_init_done[0]),
    .reg_index      (               ),
    .clock_20k      (               )
);
reg_config cam1_reg_config(
    .clk_25M        (clk_50m        ),
    .camera_rstn    (cmos2_reset    ),
    .initial_en     (init_enA       ),
    .i2c_sclk       (cmos2_scl      ),
    .i2c_sdat       (cmos2_sda      ),
    .reg_conf_done  (cam_init_done[1]),
    .reg_index      (               ),
    .clock_20k      (               )
);
reg_config cam2_reg_config(
    .clk_25M        (clk_50m        ),
    .camera_rstn    (cmos4_reset    ),
    .initial_en     (init_enB       ),
    .i2c_sclk       (cmos4_scl      ),
    .i2c_sdat       (cmos4_sda      ),
    .reg_conf_done  (cam_init_done[2]),
    .reg_index      (               ),
    .clock_20k      (               )
);

assign cmos_init_done[1] = cam_init_done[2] ? (cmos4_stream_alive ? 1'b1 : led1_blink) : 1'b0;   // LED1(J16): 模块B(FMC cmos4)初始化+出流诊断
reg [26:0] rxerr_stretch;   // 诊断(临时): 以太网接收误码展宽计数
assign cmos_init_done[0] = (rxerr_stretch != 27'd0);   // 诊断(临时): M17 = 以太网接收误码灯 (原: cam_init_done[0])

//==========================================================================
// 3 路相机前端: 输入打拍 → 8→16bit → RGB565 重组 → 行对齐 → 象限写
//==========================================================================
genvar k;
generate
for (k = 0; k < 3; k = k + 1) begin: cam_frontend
    wire [15:0] cam_d16_k = cam_d16[k*16 +: 16];

    // 流水线复位同步(初始化完成后释放)
    reg [1:0] prst_sync;
    always @(posedge cam_pclk16[k])
        prst_sync <= {prst_sync[0], cam_init_done[k]};
    wire pipe_rst_n = prst_sync[1];

    // 原始 PCLK 域打拍
    reg [7:0]  d_d0;
    reg        href_d0, vs_d0;
    always @(posedge cam_pclk_raw[k]) begin
        d_d0    <= cam_data_raw[k*8 +: 8];
        href_d0 <= cam_href_raw[k];
        vs_d0   <= cam_vsync_raw[k];
    end
    assign cam_data_d0[k*8 +: 8] = d_d0;
    assign cam_href_d0[k]        = href_d0;
    assign cam_vs_d0[k]          = vs_d0;

    // 8bit → 16bit RGB565 (÷2 PCLK)
    cmos_8_16bit cam_8_16bit(
        .pclk      (cam_pclk_raw[k]   ),
        .rst_n     (cam_init_done[k]  ),
        .pdata_i   (d_d0              ),
        .de_i      (href_d0           ),
        .vs_i      (vs_d0             ),
        .pixel_clk (cam_pclk16[k]     ),
        .pdata_o   (cam_d16[k*16 +: 16]),
        .de_o      (cam_href16[k]     )
    );

    // RAW 4 级打拍 + 高低字节交换(照原有 cmos2 分支)
    reg [15:0] pr1, pr2, pr3, pr4;
    reg        vs1, vs2, vs3, vs4;
    reg        de1, de2, de3, de4;
    always @(posedge cam_pclk16[k]) begin
        pr1 <= {cam_d16_k[4:0], cam_d16_k[10:5], cam_d16_k[15:11]};
        pr2 <= pr1;
        pr3 <= pr2;
        pr4 <= pr3;

        vs1 <= vs_d0 && pipe_rst_n;
        vs2 <= vs1;
        vs3 <= vs2;
        vs4 <= vs3;

        de1 <= cam_href16[k] && pipe_rst_n;
        de2 <= de1;
        de3 <= de2;
        de4 <= de3;
    end
    assign cam_vs_r4[k]   = vs4;
    assign cam_de_r4[k]   = de4;
    assign cam_pix_r4[k*16 +: 16] = pr4;

    // 行对齐: 保证每行 SRC_W 像素(丢弃多余/补零), 防拼接错位
    cam_row_align #(
        .H_ACTIVE(SRC_W),
        .V_ACTIVE(SRC_H)
    ) u_row_align (
        .clk    (cam_pclk16[k]      ),
        .rst_n  (pipe_rst_n         ),
        .vs     (vs4                ),
        .de     (de4                ),
        .data   (pr4                ),
        .de_o   (cam_ade[k]         ),
        .data_o (cam_adat[k*16 +: 16])
    );

    // 四路统一: 2x 降采样到象限 640x360 (含后方单目 cmos4, 不做裁剪)
    cam_decimate #(
        .IN_W(SRC_W), .IN_H(SRC_H), .OUT_W(QUAD_W), .OUT_H(QUAD_H),
        .H_OFF(0), .H_STEP(2), .V_OFF(0), .V_STEP(2)
    ) u_decim (
        .clk    (cam_pclk16[k]       ),
        .rst_n  (pipe_rst_n          ),
        .de     (cam_ade[k]          ),
        .data   (cam_adat[k*16 +: 16]),
        .de_o   (cam_dde[k]          ),
        .data_o (cam_ddat[k*16 +: 16])
    );
    assign cam_avs[k] = vs4;
end
endgenerate

//==========================================================================
// 模块B(cmos4) 出流诊断: LED1(J16) = 初始化完成 ? (出流 ? 常亮 : 1Hz 闪烁) : 灭
//   - vsync 边沿(同步到 clk_50m 后检测), 1s 内无新边沿 → 判定未出流
//   - 只依赖 cmos4_vsync 输入, 不依赖像素时钟(相机没出流时像素时钟可能不存在)
//==========================================================================
reg [1:0]  cmos4_vs50_sync;
reg        cmos4_vs50_d;
reg [25:0] cmos4_alive_to_cnt;
reg        cmos4_stream_alive;
reg [24:0] led1_blink_cnt;
wire       led1_blink = led1_blink_cnt[24];   // 2^25 @50MHz ≈ 0.67s 周期

always @(posedge clk_50m) begin
    if (!cam_init_done[2]) begin
        cmos4_vs50_sync    <= 2'b00;
        cmos4_vs50_d       <= 1'b0;
        cmos4_alive_to_cnt <= 26'd0;
        cmos4_stream_alive <= 1'b0;
        led1_blink_cnt     <= 25'd0;
    end else begin
        led1_blink_cnt     <= led1_blink_cnt + 25'd1;
        cmos4_vs50_sync    <= {cmos4_vs50_sync[0], cmos4_vsync};
        if (cmos4_vs50_sync[1] && !cmos4_vs50_d) begin
            cmos4_vs50_d       <= 1'b1;
            cmos4_alive_to_cnt <= 26'd0;
            cmos4_stream_alive <= 1'b1;
        end else if (!cmos4_vs50_sync[1] && cmos4_vs50_d) begin
            cmos4_vs50_d <= 1'b0;
        end else if (cmos4_alive_to_cnt >= 26'd49_000_000) begin
            cmos4_stream_alive <= 1'b0;
        end else begin
            cmos4_alive_to_cnt <= cmos4_alive_to_cnt + 26'd1;
        end
    end
end

//==========================================================================
// 第 4 路: 以太网视频源 (替换原彩条占位)
//   输出1: 右下角象限 640x360 (2x降采样, 与另三路一致)
//   输出2: 全幅镜像 1280x720 (写到拼图区下方, 供 RK3568 M2 全清晰显示)
//==========================================================================
wire        eth_pix_clk, eth_vs, eth_de;
wire [15:0] eth_data, eth_fid;
wire        eth_link_up;    // 调试用: 1=以太网时钟就绪
wire        eth_rx_err;     // 诊断: 以太网接收误码(RGMII RX 解码错误), 高有效
wire        eth_full_clk, eth_full_vs, eth_full_de;
wire [15:0] eth_full_data;

wire        eth_rstn_glb;    // 以太网域复位(GPLL 锁定)
wire        rgmii_clk_90p/*synthesis PAP_MARK_DEBUG="1"*/;   // GPLL 相移时钟(顶层网名, fdc 约束用)

ref_clock u_eth_ref_clock (
    .clkout0 (rgmii_clk_90p),
    .lock    (eth_rstn_glb ),
    .clkin1  (rgmii_rxc    )
);

eth_video_src #(
    .IN_W       (1280),          // 以太网帧宽
    .IN_H       (720),           // 以太网帧高
    .DECIM_EN   (1)              // 象限输出: 1280x720 -> 640x360
) u_eth_video_src (
    .board_rst_n (board_rst_n    ),
    .eth_rstn    (eth_rstn_glb   ),
    .rgmii_clk_90p(rgmii_clk_90p ),
    .sfp_disable (sfp_disable    ),
    .sfp_mod_abs (sfp_mod_abs    ),
    .phy_rst_n   (phy_rst_n      ),
    .e_mdc       (e_mdc          ),
    .e_mdio      (e_mdio         ),
    .rgmii_txd   (rgmii_txd      ),
    .rgmii_txctl (rgmii_txctl    ),
    .rgmii_txc   (rgmii_txc      ),
    .rgmii_rxd   (rgmii_rxd      ),
    .rgmii_rxctl (rgmii_rxctl    ),
    .rgmii_rxc   (rgmii_rxc      ),
    .pix_clk     (eth_pix_clk    ),
    .pix_vs      (eth_vs         ),
    .pix_de      (eth_de         ),
    .pix_data    (eth_data       ),
    .frame_id    (eth_fid        ),
    .link_up     (eth_link_up    ),
    .full_clk    (eth_full_clk   ),
    .full_vs     (eth_full_vs    ),
    .full_de     (eth_full_de    ),
    .full_data   (eth_full_data  ),
    .o_rx_err    (eth_rx_err     )
);

//==========================================================================
// 7 路写 DDR3(整帧 2340 块 = 5,990,400B) + 读通道
//   ch0=cmos1(左上) ch1=cmos2(右上) ch2=cmos4(左下) ch3=以太网(右下)
//   aux =以太网全幅镜像(0x1C2000, 供 M2 全清晰显示)
//   aux2=前视(cmos2)降采样镜像(0x384000, 640x360, 供 M3 前视)
//   aux3=后视(cmos4)降采样镜像(0x3F4800, 640x360, 紧跟前视保证 M3 窗口连续)
//==========================================================================
wire       wr_frame_ready;
wire [1:0] wr_frame_index;
wire [1:0] rd_frame_index;
wire       o_dma_write_data_req;
wire [11:0] o_dma_write_addr;
wire [127:0] i_dma_write_data;

// CH_EN[3:0]={以太网, cmos4, cmos2, cmos1}
localparam [3:0] CAM_CH_EN = 4'b1111;

cam4_quad_wr #(
    .C_ADDR_W   (CTRL_ADDR_WIDTH),
    .QUAD_W     (QUAD_W),
    .QUAD_H     (QUAD_H),
    .STRIDE     (COMP_W*2),
    .QUAD_WB    (QUAD_W*2),
    .CH_EN      (CAM_CH_EN),
    // 辅助第 5 路: 以太网全幅 1280x720 写到拼图区之后(帧内偏移 720*2560)
    .AUX_EN     (1),
    .AUX_QUAD_W (1280),
    .AUX_QUAD_H (720),
    .AUX_STRIDE (2560),
    .AUX_WB     (2560),
    .AUX_QOFF   (32'd1843200),
    // 第 6 路: 前视(cmos2)降采样镜像 640x360 (与后视一致; M3 窗口=前视180+后视180)
    .AUX2_EN    (1),
    .AUX2_QUAD_W(640),
    .AUX2_QUAD_H(360),
    .AUX2_STRIDE(1280),
    .AUX2_WB    (1280),
    .AUX2_QOFF  (32'd3686400),
    // 第 7 路: 后视(cmos4)降采样镜像 640x360 (紧跟前视, 保证 M3 窗口连续)
    .AUX3_EN    (1),
    .AUX3_QUAD_W(640),
    .AUX3_QUAD_H(360),
    .AUX3_STRIDE(1280),
    .AUX3_WB    (1280),
    .AUX3_QOFF  (32'd4147200)
) u_cam4_quad_wr (
    .axi_clk        (core_clk           ),
    .axi_reset      (~ddr_init_done     ),

    .axi_awaddr     (axi_awaddr         ),
    .axi_awlen      (axi_awlen          ),
    .axi_awvalid    (axi_awvalid        ),
    .axi_awready    (axi_awready        ),
    .axi_wdata      (axi_wdata          ),
    .axi_wstrb      (axi_wstrb          ),
    .axi_wvalid     (                   ),
    .axi_wlast      (                   ),
    .axi_wready     (axi_wready         ),
    .axi_bready     (                   ),

    .cam_pclk       ({eth_pix_clk, cam_pclk16}),
    .cam_vsync      ({eth_vs,      enh4_vs, enh2_vs, cam_avs[0]}),
    .cam_de         ({eth_de,      enh4_de, enh2_de, cam_dde[0]}),
    .cam_data       ({eth_data,    enh4_data, enh2_data, cam_ddat[15:0]}),

    .ch_present     ({1'b1, cam_init_done[2], cam_init_done[1], cam_init_done[0]}),

    .aux_pclk       (eth_full_clk       ),
    .aux_vsync      (enh_eth_vs         ),
    .aux_de         (enh_eth_de         ),
    .aux_data       (enh_eth_data       ),
    .aux_present    (1'b1               ),

    .aux2_pclk      (cam_pclk16[1]      ),
    .aux2_vsync     (enh2_vs            ),
    .aux2_de        (enh2_de            ),
    .aux2_data      (enh2_data          ),
    .aux2_present   (cam_init_done[1]   ),

    .aux3_pclk      (cam_pclk16[2]      ),
    .aux3_vsync     (enh4_vs            ),
    .aux3_de        (enh4_de            ),
    .aux3_data      (enh4_data          ),
    .aux3_present   (cam_init_done[2]   ),

    .rd_frame_index (rd_frame_index     ),
    .frame_ready    (wr_frame_ready     ),
    .frame_index    (wr_frame_index     )
);

ddr_frame_rd #(
    .C_ADDR_W   (CTRL_ADDR_WIDTH),
    .FRAME_SIZE (32'd5990400),                // 4 区: 拼图720 + 以太网720 + 前视720 + 后视180 (块)
    .FRAME_CHUNKS(2340)                       // 主机每块 2560B, 每帧 2340 块 = 5,990,400B
) u_ddr_frame_rd (
    .axi_clk        (core_clk           ),
    .axi_reset      (~ddr_init_done     ),

    .axi_araddr     (rd_araddr          ),
    .axi_arlen      (rd_arlen           ),
    .axi_arvalid    (rd_arvalid         ),
    .axi_arready    (rd_arready         ),

    .axi_rdata      (rd_rdata           ),
    .axi_rvalid     (rd_rvalid          ),
    .axi_rlast      (rd_rlast           ),

    .rd_clk         (pclk_div2          ),
    .rd_rst         (~ddr_init_done     ),
    .rd_en          (o_dma_write_data_req),
    .dma_wr_addr    (o_dma_write_addr   ),
    .rd_data        (i_dma_write_data   ),
    .rd_empty       (                   ),

    .cur_frame_index(wr_frame_index     ),
    .win_base       (win_base           ),
    .win_chunks     (win_chunks         ),
    .cur_read_frame (rd_frame_index     )
);

//--------------------------------------------------------------------------
// DMA/取图读主口 直连 DDR 读口 (原读仲裁+融合取数已隔离, 见 source/fusion/)
//--------------------------------------------------------------------------
assign axi_araddr  = rd_araddr  ;
assign axi_arlen   = rd_arlen   ;
assign axi_arvalid = rd_arvalid ;
assign rd_arready  = axi_arready;
assign rd_rdata    = axi_rdata  ;
assign rd_rvalid   = axi_rvalid ;
assign rd_rlast    = axi_rlast  ;

//==========================================================================
// 心跳 LED
//==========================================================================
always@(posedge core_clk or negedge ddr_init_done)
begin
   if (!ddr_init_done)
      cnt <= 27'd0;
   else if ( cnt >= TH_1S )
      cnt <= 27'd0;
   else
      cnt <= cnt + 27'd1;
end

always @(posedge core_clk or negedge ddr_init_done)
begin
   if (!ddr_init_done)
      heart_beat_led <= 1'd1;
   else if ( cnt >= TH_1S )
      heart_beat_led <= ~heart_beat_led;
end

//==========================================================================
// 诊断(临时): M17(cmos_init_done[0]) 改作"以太网接收误码"指示
//   每检测到一次 RGMII RX 误码, LED 亮约 0.33s; 平时灭。
//   验证完成后删除本段并把 cmos_init_done[0] 恢复为 cam_init_done[0]。
//==========================================================================
always @(posedge core_clk or negedge ddr_init_done)
begin
   if (!ddr_init_done)
      rxerr_stretch <= 27'd0;
   else if (eth_rx_err)
      rxerr_stretch <= TH_1S / 3;
   else if (rxerr_stretch != 27'd0)
      rxerr_stretch <= rxerr_stretch - 1'b1;
end

//==========================================================================
// DDR3 帧缓存 IP
//==========================================================================
ddr3 #(
    .MEM_ROW_WIDTH              (MEM_ROW_WIDTH                ),
    .MEM_COLUMN_WIDTH           (MEM_COLUMN_WIDTH             ),
    .MEM_BANK_WIDTH             (MEM_BANK_WIDTH               ),
    .MEM_DQ_WIDTH               (MEM_DQ_WIDTH                 ),
    .MEM_DM_WIDTH               (MEM_DQS_WIDTH                ),
    .MEM_DQS_WIDTH              (MEM_DQS_WIDTH                ),
    .CTRL_ADDR_WIDTH            (CTRL_ADDR_WIDTH              )
  )I_ips_ddr_top(
    .ref_clk                    (free_clk                     ),
    .resetn                     (board_rst_n                  ),
    .core_clk                   (core_clk                     ),
    .pll_lock                   (pll_lock                     ),
    .phy_pll_lock               (phy_pll_lock                 ),
    .gpll_lock                  (gpll_lock                    ),
    .rst_gpll_lock              (rst_gpll_lock                ),
    .ddrphy_cpd_lock            (ddrphy_cpd_lock              ),
    .ddr_init_done              (ddr_init_done                ),

    .axi_awaddr                 (axi_awaddr                   ),
    .axi_awuser_ap              (axi_awuser_ap                ),
    .axi_awuser_id              (axi_awuser_id                ),
    .axi_awlen                  (axi_awlen                    ),
    .axi_awready                (axi_awready                  ),
    .axi_awvalid                (axi_awvalid                  ),

    .axi_wdata                  (axi_wdata                    ),
    .axi_wstrb                  (axi_wstrb                    ),
    .axi_wready                 (axi_wready                   ),

    .axi_araddr                 (axi_araddr                   ),
    .axi_aruser_ap              (axi_aruser_ap                ),
    .axi_aruser_id              (axi_aruser_id                ),
    .axi_arlen                  (axi_arlen                    ),
    .axi_arready                (axi_arready                  ),
    .axi_arvalid                (axi_arvalid                  ),

    .axi_rdata                  (axi_rdata                    ),
    .axi_rid                    (axi_rid                      ),
    .axi_rlast                  (axi_rlast                    ),
    .axi_rvalid                 (axi_rvalid                   ),

    .apb_clk                    (1'b0                         ),
    .apb_rst_n                  (1'b0                         ),
    .apb_sel                    (1'b0                         ),
    .apb_enable                 (1'b0                         ),
    .apb_addr                   (8'd0                         ),
    .apb_write                  (1'b0                         ),
    .apb_ready                  (                             ),
    .apb_wdata                  (16'd0                        ),
    .apb_rdata                  (                             ),

    .mem_cs_n                   (mem_cs_n                     ),
    .mem_rst_n                  (mem_rst_n                    ),
    .mem_ck                     (mem_ck                       ),
    .mem_ck_n                   (mem_ck_n                     ),
    .mem_cke                    (mem_cke                      ),
    .mem_ras_n                  (mem_ras_n                    ),
    .mem_cas_n                  (mem_cas_n                    ),
    .mem_we_n                   (mem_we_n                     ),
    .mem_odt                    (mem_odt                      ),
    .mem_a                      (mem_a                        ),
    .mem_ba                     (mem_ba                       ),
    .mem_dqs                    (mem_dqs                      ),
    .mem_dqs_n                  (mem_dqs_n                    ),
    .mem_dq                     (mem_dq                       ),
    .mem_dm                     (mem_dm                       ),

    .dbg_gate_start             (1'b0                         ),
    .dbg_cpd_start              (1'b0                         ),
    .dbg_ddrphy_rst_n           (1'b1                         ),
    .dbg_gpll_scan_rst          (1'b0                         ),

    .samp_position_dyn_adj      (1'b0                         ),
    .init_samp_position_even    (16'd0                        ),
    .init_samp_position_odd     (16'd0                        ),

    .wrcal_position_dyn_adj     (1'b0                         ),
    .init_wrcal_position        (16'd0                        ),

    .force_read_clk_ctrl        (1'b0                         ),
    .init_slip_step             (8'd0                         ),
    .init_read_clk_ctrl         (6'd0                         ),

    .debug_calib_ctrl           (                             ),
    .dbg_dll_upd_state          (                             ),
    .dbg_slice_status           (                             ),
    .dbg_slice_state            (                             ),
    .debug_data                 (                             ),
    .debug_gpll_dps_phase       (                             ),

    .dbg_rst_dps_state          (                             ),
    .dbg_tran_err_rst_cnt       (                             ),
    .dbg_ddrphy_init_fail       (                             ),

    .debug_cpd_offset_adj       (1'b0                         ),
    .debug_cpd_offset_dir       (1'b0                         ),
    .debug_cpd_offset           (10'd0                        ),
    .debug_dps_cnt_dir0         (                             ),
    .debug_dps_cnt_dir1         (                             ),

    .ck_dly_en                  (1'b0                         ),
    .init_ck_dly_step           (8'd0                         ),
    .ck_dly_set_bin             (                             ),

    .align_error                (                             ),
    .debug_rst_state            (                             ),
    .debug_cpd_state            (                             )
  );

//==========================================================================
// APB 复用器(PCIe 主机寄存器访问)
//==========================================================================
localparam DEVICE_TYPE    = 3'b000;
localparam AXIS_SLAVE_NUM = 3;

wire         pcie_cfg_ctrl_en;
wire         axis_master_tready_cfg;
wire         cfg_axis_slave0_tvalid;
wire  [127:0] cfg_axis_slave0_tdata;
wire         cfg_axis_slave0_tlast;
wire         cfg_axis_slave0_tuser;
wire         axis_master_tready_mem;
wire         axis_master_tvalid_mem;
wire  [127:0] axis_master_tdata_mem;
wire  [3:0]  axis_master_tkeep_mem;
wire         axis_master_tlast_mem;
wire  [7:0]  axis_master_tuser_mem;
wire         cross_4kb_boundary;
wire         dma_axis_slave0_tvalid;
wire  [127:0] dma_axis_slave0_tdata;
wire         dma_axis_slave0_tlast;
wire         dma_axis_slave0_tuser;
wire         sync_button_rst_n;
wire         ref_core_rst_n;
wire         sync_perst_n;
wire         s_pclk_rstn;
wire         pclk_div2;
wire         pclk;
wire         ref_clk;
wire         core_rst_n;
wire         axis_master_tvalid;
wire         axis_master_tready;
wire  [127:0] axis_master_tdata;
wire  [3:0]  axis_master_tkeep;
wire         axis_master_tlast;
wire  [7:0]  axis_master_tuser;
wire         axis_slave0_tready;
wire         axis_slave0_tvalid;
wire  [127:0] axis_slave0_tdata;
wire         axis_slave0_tlast;
wire         axis_slave0_tuser;
wire         axis_slave1_tready;
wire         axis_slave1_tvalid;
wire  [127:0] axis_slave1_tdata;
wire         axis_slave1_tlast;
wire         axis_slave1_tuser;
wire         axis_slave2_tready;
wire         axis_slave2_tvalid;
wire  [127:0] axis_slave2_tdata;
wire         axis_slave2_tlast;
wire         axis_slave2_tuser;
wire  [7:0]  cfg_pbus_num;
wire  [4:0]  cfg_pbus_dev_num;
wire  [2:0]  cfg_max_rd_req_size;
wire  [2:0]  cfg_max_payload_size;
wire         cfg_rcb;
wire         cfg_ido_req_en;
wire         cfg_ido_cpl_en;
wire  [7:0]  xadm_ph_cdts;
wire  [11:0] xadm_pd_cdts;
wire  [7:0]  xadm_nph_cdts;
wire  [11:0] xadm_npd_cdts;
wire  [7:0]  xadm_cplh_cdts;
wire  [11:0] xadm_cpld_cdts;
wire  [4:0]  smlh_ltssm_state;
reg   [22:0] ref_led_cnt;
reg   [26:0] pclk_led_cnt;
wire         smlh_link_up;
wire         rdlh_link_up;
wire         uart_p_sel;
wire  [3:0]  uart_p_strb;
wire  [15:0] uart_p_addr;
wire  [31:0] uart_p_wdata;
wire         uart_p_ce;
wire         uart_p_we;
wire         uart_p_rdy;
wire  [31:0] uart_p_rdata;
wire  [3:0]  p_strb;
wire  [15:0] p_addr;
wire  [31:0] p_wdata;
wire         p_ce;
wire         p_we;
wire         p_sel_pcie;
wire         p_sel_cfg;
wire         p_sel_dma;
wire  [31:0] p_rdata_pcie;
wire  [31:0] p_rdata_cfg;
wire  [31:0] p_rdata_dma;
wire         p_rdy_pcie;
wire         p_rdy_cfg;
wire         p_rdy_dma;

assign cfg_ido_req_en  = 1'b0;
assign cfg_ido_cpl_en  = 1'b0;
assign xadm_ph_cdts    = 8'b0;
assign xadm_pd_cdts    = 12'b0;
assign xadm_nph_cdts   = 8'b0;
assign xadm_npd_cdts   = 12'b0;
assign xadm_cplh_cdts  = 8'b0;
assign xadm_cpld_cdts  = 12'b0;
assign uart_p_sel  = 1'b0;
assign uart_p_strb = 4'b0;
assign uart_p_addr = 16'b0;
assign uart_p_wdata = 32'b0;
assign uart_p_ce = 1'b0;
assign uart_p_we = 1'b0;

ips2l_expd_apb_mux u_ips2l_pcie_expd_apb_mux (
    .i_uart_clk             (ref_clk            ),
    .i_uart_rst_n           (core_rst_n         ),
    .i_uart_p_sel           (uart_p_sel         ),
    .i_uart_p_strb          (uart_p_strb        ),
    .i_uart_p_addr          (uart_p_addr        ),
    .i_uart_p_wdata         (uart_p_wdata       ),
    .i_uart_p_ce            (uart_p_ce          ),
    .i_uart_p_we            (uart_p_we          ),
    .o_uart_p_rdy           (                   ),
    .o_uart_p_rdata         (                   ),
    .i_pclk_div2_clk        (pclk_div2          ),
    .i_pclk_div2_rst_n      (core_rst_n         ),
    .o_pclk_div2_p_strb     (p_strb             ),
    .o_pclk_div2_p_addr     (p_addr             ),
    .o_pclk_div2_p_wdata    (p_wdata            ),
    .o_pclk_div2_p_ce       (p_ce               ),
    .o_pclk_div2_p_we       (p_we               ),
    .o_pcie_p_sel           (p_sel_pcie         ),
    .i_pcie_p_rdy           (p_rdy_pcie         ),
    .i_pcie_p_rdata         (p_rdata_pcie       ),
    .o_dma_p_sel            (p_sel_dma          ),
    .i_dma_p_rdy            (p_rdy_dma          ),
    .i_dma_p_rdata          (p_rdata_dma        ),
    .o_cfg_p_sel            (p_sel_cfg          ),
    .i_cfg_p_rdy            (p_rdy_cfg          ),
    .i_cfg_p_rdata          (p_rdata_cfg        )
);

//==========================================================================
// PCIe 复位同步
//==========================================================================
hsst_rst_cross_sync_v1_0 #(
    `ifdef IPS2L_PCIE_SPEEDUP_SIM
    .RST_CNTR_VALUE     (16'h10             )
    `else
    .RST_CNTR_VALUE     (16'hC000           )
    `endif
)
u_refclk_buttonrstn_debounce(
    .clk                (ref_clk            ),
    .rstn_in            (board_rst_n        ),
    .rstn_out           (sync_button_rst_n  )
);

hsst_rst_cross_sync_v1_0 #(
    `ifdef IPS2L_PCIE_SPEEDUP_SIM
    .RST_CNTR_VALUE     (16'h10             )
    `else
    .RST_CNTR_VALUE     (16'hC000           )
    `endif
)
u_refclk_perstn_debounce(
    .clk                (ref_clk            ),
    .rstn_in            (perst_n            ),
    .rstn_out           (sync_perst_n       )
);

hsst_rst_sync_v1_0  u_ref_core_rstn_sync    (
    .clk                (ref_clk            ),
    .rst_n              (core_rst_n         ),
    .sig_async          (1'b1               ),
    .sig_synced         (ref_core_rst_n     )
);

hsst_rst_sync_v1_0  u_pclk_core_rstn_sync   (
    .clk                (pclk               ),
    .rst_n              (core_rst_n         ),
    .sig_async          (1'b1               ),
    .sig_synced         (s_pclk_rstn        )
);

// LED:PCIe 链路指示
always @(posedge ref_clk or negedge sync_perst_n) begin
	if (!sync_perst_n) begin
		ref_led_cnt <= 23'd0;
		ref_led <= 1'b1;
	end else if (smlh_link_up & rdlh_link_up) begin
		ref_led_cnt <= ref_led_cnt + 23'd1;
		if(&ref_led_cnt)
			ref_led <= ~ref_led;
	end
end

always @(posedge pclk or negedge s_pclk_rstn) begin
	if (!s_pclk_rstn) begin
		pclk_led_cnt <= 27'd0;
		pclk_led <= 1'b1;
	end else if (smlh_link_up & rdlh_link_up) begin
		pclk_led_cnt <= pclk_led_cnt + 27'd1;
		if(&pclk_led_cnt)
			pclk_led <= ~pclk_led;
	end
end

//==========================================================================
// PCIe DMA 引擎
//==========================================================================
ips2l_pcie_dma #(
	.DEVICE_TYPE			(DEVICE_TYPE),
	.AXIS_SLAVE_NUM			(AXIS_SLAVE_NUM)
) u_ips2l_pcie_dma (
	.clk					(pclk_div2),
	.rst_n					(core_rst_n),

	.i_cfg_pbus_num			(cfg_pbus_num),
	.i_cfg_pbus_dev_num		(cfg_pbus_dev_num),
	.i_cfg_max_rd_req_size	(cfg_max_rd_req_size),
	.i_cfg_max_payload_size	(cfg_max_payload_size),

	.i_axis_master_tvld		(axis_master_tvalid_mem),
	.o_axis_master_trdy		(axis_master_tready_mem),
	.i_axis_master_tdata	(axis_master_tdata_mem),
	.i_axis_master_tkeep	(axis_master_tkeep_mem),
	.i_axis_master_tlast	(axis_master_tlast_mem),
	.i_axis_master_tuser	(axis_master_tuser_mem),

	.i_axis_slave0_trdy		(axis_slave0_tready),
	.o_axis_slave0_tvld		(dma_axis_slave0_tvalid),
	.o_axis_slave0_tdata	(dma_axis_slave0_tdata),
	.o_axis_slave0_tlast	(dma_axis_slave0_tlast),
	.o_axis_slave0_tuser	(dma_axis_slave0_tuser),

	.i_axis_slave1_trdy		(axis_slave1_tready),
	.o_axis_slave1_tvld		(axis_slave1_tvalid),
	.o_axis_slave1_tdata	(axis_slave1_tdata),
	.o_axis_slave1_tlast	(axis_slave1_tlast),
	.o_axis_slave1_tuser	(axis_slave1_tuser),

	.i_axis_slave2_trdy		(axis_slave2_tready),
	.o_axis_slave2_tvld		(axis_slave2_tvalid),
	.o_axis_slave2_tdata	(axis_slave2_tdata),
	.o_axis_slave2_tlast	(axis_slave2_tlast),
	.o_axis_slave2_tuser	(axis_slave2_tuser),

	.i_cfg_ido_req_en		(cfg_ido_req_en),
	.i_cfg_ido_cpl_en		(cfg_ido_cpl_en),
	.i_xadm_ph_cdts			(xadm_ph_cdts),
	.i_xadm_pd_cdts			(xadm_pd_cdts),
	.i_xadm_nph_cdts		(xadm_nph_cdts),
	.i_xadm_npd_cdts		(xadm_npd_cdts),
	.i_xadm_cplh_cdts		(xadm_cplh_cdts),
	.i_xadm_cpld_cdts		(xadm_cpld_cdts),

	.i_apb_psel				(p_sel_dma),
	.i_apb_paddr			(p_addr[8:0]),
	.i_apb_pwdata			(p_wdata),
	.i_apb_pstrb			(p_strb),
	.i_apb_pwrite			(p_we),
	.i_apb_penable			(p_ce),
	.o_apb_prdy				(p_rdy_dma),
	.o_apb_prdata			(p_rdata_dma),
	.o_cross_4kb_boundary	(cross_4kb_boundary),

	.o_win_chunks			(win_chunks),
	.o_win_base				(win_base),
	.o_enh_en				(enh_en),
	.o_enh_we				(enh_we),
	.o_enh_wc				(enh_wc),
	.o_enh_wa				(enh_wa),
	.o_enh_wd				(enh_wd),

    .o_dma_write_data_req   (o_dma_write_data_req  ),
    .o_dma_write_addr       (o_dma_write_addr      ),
    .i_dma_write_data       (i_dma_write_data      )
);

//--------------------------------------------------------------------------
// 运行时读窗口寄存器: 在 DMA IP 的 BAR1 写总线旁路解码 (主机可达)
//   主机(BAR1) 写: 0x190=win_chunks(2560B 块; 0=整帧), 0x1A0=win_base(256B 对齐)
//   输出接 u_ddr_frame_rd, 在换帧点锁存; 见 source/pcie/pcie_dma_ctrl/bar1_win_regs.v
//--------------------------------------------------------------------------
wire [27:0] win_base;
wire [13:0] win_chunks;

//--------------------------------------------------------------------------
// 画面增强(运行时 LUT): bar1 0x1C0=使能(b0=eth全幅/b1=cmos2/b2=cmos4), 0x1C4=LUT写
//   三路: eth全幅(M2) / cmos2(M1右上+M3前视) / cmos4(M1左下+M3后视)
//--------------------------------------------------------------------------
wire [2:0]  enh_en;
wire [2:0]  enh_we;
wire [1:0]  enh_wc;
wire [7:0]  enh_wa;
wire [7:0]  enh_wd;
wire        enh_eth_vs, enh_eth_de;
wire [15:0] enh_eth_data;
wire        enh2_vs, enh2_de;
wire [15:0] enh2_data;
wire        enh4_vs, enh4_de;
wire [15:0] enh4_data;

img_enhance_565 u_enh_eth (
    .pix_clk(eth_full_clk), .rst_n(ddr_init_done), .i_en(enh_en[0]),
    .i_vs(eth_full_vs), .i_de(eth_full_de), .i_data(eth_full_data),
    .o_vs(enh_eth_vs), .o_de(enh_eth_de), .o_data(enh_eth_data),
    .wr_clk(pclk_div2), .i_we(enh_we[0]), .i_wc(enh_wc), .i_wa(enh_wa), .i_wd(enh_wd)
);

img_enhance_565 u_enh_c2 (
    .pix_clk(cam_pclk16[1]), .rst_n(ddr_init_done), .i_en(enh_en[1]),
    .i_vs(cam_avs[1]), .i_de(cam_dde[1]), .i_data(cam_ddat[31:16]),
    .o_vs(enh2_vs), .o_de(enh2_de), .o_data(enh2_data),
    .wr_clk(pclk_div2), .i_we(enh_we[1]), .i_wc(enh_wc), .i_wa(enh_wa), .i_wd(enh_wd)
);

img_enhance_565 u_enh_c4 (
    .pix_clk(cam_pclk16[2]), .rst_n(ddr_init_done), .i_en(enh_en[2]),
    .i_vs(cam_avs[2]), .i_de(cam_dde[2]), .i_data(cam_ddat[47:32]),
    .o_vs(enh4_vs), .o_de(enh4_de), .o_data(enh4_data),
    .wr_clk(pclk_div2), .i_we(enh_we[2]), .i_wc(enh_wc), .i_wa(enh_wa), .i_wd(enh_wd)
);

assign axis_slave0_tvalid      = dma_axis_slave0_tvalid;
assign axis_slave0_tlast       = dma_axis_slave0_tlast;
assign axis_slave0_tuser       = dma_axis_slave0_tuser;
assign axis_slave0_tdata       = dma_axis_slave0_tdata;

assign axis_master_tvalid_mem  = axis_master_tvalid;
assign axis_master_tdata_mem   = axis_master_tdata;
assign axis_master_tkeep_mem   = axis_master_tkeep;
assign axis_master_tlast_mem   = axis_master_tlast;
assign axis_master_tuser_mem   = axis_master_tuser;
assign axis_master_tready      = axis_master_tready_mem;

//==========================================================================
// PCIe 硬核 (Gen2 x2)
//==========================================================================
pcie_test u_ips2l_pcie_wrap (
	.button_rst_n				(sync_button_rst_n),
	.power_up_rst_n				(sync_perst_n),
	.perst_n					(sync_perst_n),

	.pclk						(pclk),
	.pclk_div2					(pclk_div2),
	.ref_clk					(ref_clk),
	.ref_clk_n					(ref_clk_n),
	.ref_clk_p					(ref_clk_p),
	.core_rst_n					(core_rst_n),

	.p_sel						(p_sel_pcie),
	.p_strb						(uart_p_strb),
	.p_addr						(uart_p_addr),
	.p_wdata					(uart_p_wdata),
	.p_ce						(uart_p_ce),
	.p_we						(uart_p_we),
	.p_rdy						(p_rdy_pcie),
	.p_rdata					(p_rdata_pcie),

	.rxn						(rxn),
	.rxp						(rxp),
	.txn						(txn),
	.txp						(txp),
	.pcs_nearend_loop			({4{1'b0}}),
	.pma_nearend_ploop			({4{1'b0}}),
	.pma_nearend_sloop			({4{1'b0}}),

	.axis_master_tvalid			(axis_master_tvalid),
	.axis_master_tready			(axis_master_tready),
	.axis_master_tdata			(axis_master_tdata),
	.axis_master_tkeep			(axis_master_tkeep),
	.axis_master_tlast			(axis_master_tlast),
	.axis_master_tuser			(axis_master_tuser),

	.axis_slave0_tready			(axis_slave0_tready),
	.axis_slave0_tvalid			(axis_slave0_tvalid),
	.axis_slave0_tdata			(axis_slave0_tdata),
	.axis_slave0_tlast			(axis_slave0_tlast),
	.axis_slave0_tuser			(axis_slave0_tuser),

	.axis_slave1_tready			(axis_slave1_tready),
	.axis_slave1_tvalid			(axis_slave1_tvalid),
	.axis_slave1_tdata			(axis_slave1_tdata),
	.axis_slave1_tlast			(axis_slave1_tlast),
	.axis_slave1_tuser			(axis_slave1_tuser),

	.axis_slave2_tready			(axis_slave2_tready),
	.axis_slave2_tvalid			(axis_slave2_tvalid),
	.axis_slave2_tdata			(axis_slave2_tdata),
	.axis_slave2_tlast			(axis_slave2_tlast),
	.axis_slave2_tuser			(axis_slave2_tuser),

	.pm_xtlh_block_tlp			(),
	.cfg_send_cor_err_mux		(),
	.cfg_send_nf_err_mux		(),
	.cfg_send_f_err_mux			(),
	.cfg_sys_err_rc				(),
	.cfg_aer_rc_err_mux			(),
	.radm_cpl_timeout			(),

	.cfg_max_rd_req_size		(cfg_max_rd_req_size),
	.cfg_bus_master_en			(),
	.cfg_max_payload_size		(cfg_max_payload_size),
	.cfg_ext_tag_en				(),
	.cfg_rcb					(cfg_rcb),
	.cfg_mem_space_en			(),
	.cfg_pm_no_soft_rst			(),
	.cfg_crs_sw_vis_en			(),
	.cfg_no_snoop_en			(),
	.cfg_relax_order_en			(),
	.cfg_tph_req_en				(),
	.cfg_pf_tph_st_mode			(),
	.rbar_ctrl_update			(),
	.cfg_atomic_req_en			(),

	.cfg_pbus_num				(cfg_pbus_num),
	.cfg_pbus_dev_num			(cfg_pbus_dev_num),

	.radm_idle					(),
	.radm_q_not_empty			(),
	.radm_qoverflow				(),
	.diag_ctrl_bus				(2'b0),
	.cfg_link_auto_bw_mux		(),
	.cfg_bw_mgt_mux				(),
	.cfg_pme_mux				(),
	.app_ras_des_sd_hold_ltssm	(1'b0),
	.app_ras_des_tba_ctrl		(2'b0),

	.dyn_debug_info_sel			(4'b0),
	.debug_info_mux				(),

	.smlh_link_up				(smlh_link_up),
	.rdlh_link_up				(rdlh_link_up),
	.smlh_ltssm_state			(smlh_ltssm_state)
);

endmodule