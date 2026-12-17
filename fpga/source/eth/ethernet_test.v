`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2022/03/18 00:51:04
// Design Name: 
// Module Name: eth_test_top
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////


module ethernet_test#(
    parameter       LOCAL_MAC = 48'ha0_b1_c2_d3_e1_e1,
    parameter       LOCAL_IP  = 32'hC0_A8_00_02,//192.168.0.2
    parameter       LOCL_PORT = 16'h1F90,
    parameter       DEST_IP   = 32'hC0_A8_00_03,//192.168.0.3
    parameter       DEST_PORT = 16'h1F90 
)(
    input       sys_clk,
    input       rst_n,

	// Optical port control
	output 			sfp_disable,		// Off transmission, high or hanging effective
    output 			sfp_mod_abs,		// Optical port control mode selection


    output      phy_rst_n,
	output      e_mdc,
	inout       e_mdio,
	output[3:0] rgmii_txd/*synthesis PAP_MARK_DEBUG = "ture"*/,
	output      rgmii_txctl/*synthesis PAP_MARK_DEBUG = "ture"*/,
	output      rgmii_txc/*synthesis PAP_MARK_DEBUG = "ture"*/,
	input[3:0]  rgmii_rxd/*synthesis PAP_MARK_DEBUG = "ture"*/,
	input       rgmii_rxctl/*synthesis PAP_MARK_DEBUG = "ture"*/,
	input       rgmii_rxc/*synthesis PAP_MARK_DEBUG = "ture"*/,
    output reg      led
);
    

assign sfp_disable = 1'b0;
assign sfp_mod_abs = 1'b1;


wire         rst;              
wire         rgmii_clk/*synthesis PAP_MARK_DEBUG = "ture"*/;        
wire         rgmii_clk_90p;       
             
wire         mac_rx_data_valid/*synthesis PAP_MARK_DEBUG = "ture"*/;
wire [7:0]   mac_rx_data/*synthesis PAP_MARK_DEBUG = "ture"*/;    
             
wire         mac_data_valid;  
wire  [7:0]  mac_tx_data;  

reg          arp_req;

wire clk_125m;
wire clk_200m;

wire idelayctrl_rdy;
reg  idelay_ctl_rst;
reg  [3:0] setup_cnt=4'hF;
    
ref_clock ref_clock (
  .clkout0(rgmii_clk_90p),    // output
  .lock(rstn),          // output
  .clkin1(rgmii_rxc)       // input
);

    
    eth_udp_test #(
        .LOCAL_MAC                (LOCAL_MAC               ),// 
        .LOCAL_IP                 (LOCAL_IP                ),// 
        .LOCL_PORT                (LOCL_PORT               ),// 
                                                           
        .DEST_IP                  (DEST_IP                 ),// 
        .DEST_PORT                (DEST_PORT               ) // 
)eth_udp_test(
        .rgmii_clk              (  rgmii_clk            ),//input                rgmii_clk,
        .rstn                   (  rstn                 ),//input                rstn,
        .gmii_rx_dv             (  mac_rx_data_valid    ),//input                gmii_rx_dv,
        .gmii_rxd               (  mac_rx_data          ),//input  [7:0]         gmii_rxd,
        .gmii_tx_en             (  mac_data_valid       ),//output reg           gmii_tx_en,
        .gmii_txd               (  mac_tx_data          ),//output reg [7:0]     gmii_txd,
                                                      
        .udp_rec_data_valid     (  udp_rec_data_valid   ),//output               udp_rec_data_valid,         
        .udp_rec_rdata          (  udp_rec_rdata        ),//output [7:0]         udp_rec_rdata ,             
        .udp_rec_data_length    (  udp_rec_data_length  ) //output [15:0]        udp_rec_data_length         
    );
    
    wire        arp_found;
    wire        mac_not_exist;
    wire [7:0]  state;
    
    rgmii_interface rgmii_interface(
        .rst                       (  ~rstn              ),//input        rst,
        .rgmii_clk                 (  rgmii_clk          ),//output       rgmii_clk,
        .rgmii_clk_90p             (        ),//input        rgmii_clk_90p,
  
        .mac_tx_data_valid         (  mac_data_valid     ),//input        mac_tx_data_valid,
        .mac_tx_data               (  mac_tx_data        ),//input [7:0]  mac_tx_data,
    
        .mac_rx_error              (                     ),//output       mac_rx_error,
        .mac_rx_data_valid         (  mac_rx_data_valid  ),//output       mac_rx_data_valid,
        .mac_rx_data               (  mac_rx_data        ),//output [7:0] mac_rx_data,
                                                         
        .rgmii_rxc                 (  rgmii_clk_90p          ),//input        rgmii_rxc,
        .rgmii_rx_ctl              (  rgmii_rxctl       ),//input        rgmii_rx_ctl,
        .rgmii_rxd                 (  rgmii_rxd          ),//input [3:0]  rgmii_rxd,
                                                         
        .rgmii_txc                 (  rgmii_txc          ),//output       rgmii_txc,
        .rgmii_tx_ctl              (  rgmii_txctl       ),//output       rgmii_tx_ctl,
        .rgmii_txd                 (  rgmii_txd          ) //output [3:0] rgmii_txd 
    );
assign led_test =  (udp_rec_data_valid== 1'b1 ? (|udp_rec_rdata) : (&udp_rec_data_length));
//test led
reg[31:0] cnt_timer;
  always @(posedge rgmii_clk)begin
  cnt_timer<=cnt_timer+1'b1;
if( cnt_timer==32'h1_fff_fff)
begin
   led=~led;
    cnt_timer<=32'h0;
end
  end

assign phy_rst_n = rst_n;
    

endmodule
