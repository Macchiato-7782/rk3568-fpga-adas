//==============
// 模块:axi4_ctrl  AXI4 帧缓冲控制器
//   写:像素域 16bit → W_FIFO(16→128)→ 突发写 DDR3;读:突发读 DDR3 → R_FIFO → 128bit 输出
//   4 帧乒乓:写/读指针 0-1-2-3 循环错开,防读写撞帧
//   写状态机:IDLE/WDATA/WINC/EOF;读状态机:IDLE/ADDR/DATA
//==============
module axi4_ctrl #(
	parameter 	C_ID_LEN      = 4, 
			C_DATA_LEN    = 128, 
			C_DATA_SIZE   = 3'b100, 	//	C_DATA_LEN=8:0, 16:1, 32:2, 64:3, 128:4, 256:5, 512:6, 1024:7
			
			C_BURST_LEN   = 16,
			
			C_STRB_LEN    = C_DATA_LEN / 8, 
			C_ADDR_INC    = C_BURST_LEN * C_STRB_LEN,
			
			C_BASE_ADDR   = 32'h00000000, 	//	默认起始地址 0x00000000
			C_BUF_SIZE    = 22, 			//	每帧 2^22 字节(4MB),共 4*4MB
			C_RD_END_ADDR = 1920*1080*2,
			
			C_W_WIDTH     = 16, 
			C_R_WIDTH     = 128
)(
    input  wire                 axi_clk         ,
    input  wire                 axi_reset       ,
    
    output       [C_ID_LEN-1:0]      axi_awid        ,
    output       [27:0]      axi_awaddr      ,
    output       [ 3:0]      axi_awlen       ,
    output       [ 2:0]      axi_awsize      ,
    output       [ 1:0]      axi_awburst     ,
    output                   axi_awlock      ,
    output       [ 3:0]      axi_awcache     ,
    output       [ 2:0]      axi_awprot      ,
    output       [ 3:0]      axi_awqos       ,
    output reg                  axi_awvalid     ,
    input  wire                 axi_awready     ,
    
    output       [C_DATA_LEN-1:0]      axi_wdata       ,
    output       [C_STRB_LEN-1:0]      axi_wstrb       ,
    output                   axi_wlast       ,
    output reg                  axi_wvalid      ,
    input  wire                 axi_wready      ,
    
    input  wire     [C_ID_LEN-1:0]      axi_bid         ,
    input  wire     [ 1:0]      axi_bresp       ,
    input  wire                 axi_bvalid      ,
    output                   axi_bready      ,
    
    output       [C_ID_LEN-1:0]      axi_arid        ,
    output       [31:0]      axi_araddr      ,
    output       [ 3:0]      axi_arlen       ,
    output       [ 2:0]      axi_arsize      ,
    output       [ 1:0]      axi_arburst     ,
    output                   axi_arlock      ,
    output       [ 3:0]      axi_arcache     ,
    output       [ 2:0]      axi_arprot      ,
    output       [ 3:0]      axi_arqos       ,
    output reg                  axi_arvalid     ,
    input  wire                 axi_arready     ,
    
    input  wire     [C_ID_LEN-1:0]      axi_rid         ,
    input  wire     [C_DATA_LEN-1:0]      axi_rdata       ,
    input  wire     [ 1:0]      axi_rresp       ,
    input  wire                 axi_rlast       ,
    input  wire                 axi_rvalid      ,
    output                   axi_rready      ,
    
    input  wire                 wframe_pclk     ,
    input  wire                 wframe_vsync    ,		//	写帧同步:下降沿触发帧刷新(EOF)
    input  wire                 wframe_data_en  ,
    input  wire     [C_W_WIDTH-1:0]      wframe_data     ,
    
    input  wire                 rframe_pclk     ,
    input  wire                 rframe_vsync    ,		//	读帧同步:下降沿触发帧刷新(~EOF)
    input  wire                 rframe_data_en  ,
	output reg                  rframe_data_valid,
    output wire     [C_R_WIDTH-1:0]      rframe_data     ,
    
    output 		[31:0] 	tp_o
);
	
	initial begin
		axi_awvalid <= 0; 
		axi_wvalid <= 0; 
		axi_arvalid <= 0; 
	end

	assign axi_awid    = {C_ID_LEN{1'b0}};
	assign axi_awlen   = C_BURST_LEN - 1'b1;
	assign axi_awsize  = C_DATA_SIZE;
	assign axi_awburst = 2'b01;	//	突发类型:INCR 递增
	assign axi_awlock  = 1'b0;
	assign axi_awcache = 0;
	assign axi_awprot  = 3'b0;
	assign axi_awqos   = 4'b0;
	assign axi_wstrb   = 32'hFFFFFFFF;
	assign axi_bready  = 1; 
	    
	assign axi_arid    = {C_ID_LEN{1'b0}};
	assign axi_arlen   = C_BURST_LEN - 1'b1;
	assign axi_arsize  = C_DATA_SIZE;
	assign axi_arburst = 2'b01;	//	突发类型:INCR 递增
	assign axi_arlock  = 1'b0;
	assign axi_arcache = 0;
	assign axi_arprot  = 3'b0;
	assign axi_arqos   = 4'b0;
	assign axi_rready  = 1; 
	
	////////////////////////////////////////////////////////////////
	//	帧指针调度(4 帧乒乓)
	reg	[1:0] 	rc_wframe_index;
	reg	[1:0] 	rc_rframe_index;

	//	4 缓冲简化控制;写指针 +1 会撞读指针时跳 +2,读指针跟随最后写完帧
	wire 	[1:0] 	w_wframe_index_p1 = rc_wframe_index + 1; 
	wire 	[1:0] 	w_wframe_index_next = (w_wframe_index_p1 == rc_rframe_index) ? rc_wframe_index + 2 : rc_wframe_index + 1; 

	reg 	[1:0] 	r_wframe_index_last = 0; 
	
	reg 			r_wframe_inc = 0, r_rframe_inc = 0; 

	always @(posedge axi_clk) begin
		if(axi_reset) begin
			rc_wframe_index <= 2'b0;
			rc_rframe_index <= 2'd2;
			r_wframe_index_last <= 0; 
			
		end else begin
			rc_wframe_index <= rc_wframe_index; 
			rc_rframe_index <= rc_rframe_index; 
			
			//	W_FIFO 复位释放(wfifo_rd_rst_busy_neg)时写指针 +1;R_FIFO 复位释放(rfifo_wr_rst_busy_neg)时读指针 +1
			case ({r_rframe_inc, r_wframe_inc})
				2'b01: begin
						//	仅写指针递增(跳 +2 防撞读指针)
						rc_wframe_index <= w_wframe_index_next; 	//	写指针 +1 会撞读指针时跳 +2
						r_wframe_index_last <= rc_wframe_index; 
					end
				2'b10: begin
						//	读指针跟随最后写完帧
						rc_rframe_index <= r_wframe_index_last; 
					end
				2'b11: begin
						//	写/读指针同时更新
						rc_wframe_index <= w_wframe_index_next; 	//	写指针 +1 会撞读指针时跳 +2
						rc_rframe_index <= rc_wframe_index; 		
					end
			endcase
			
		end
	end
	
	////////////////////////////////////////////////////////////////
	//	AXI 写通道

	wire 				w_wfifo_pempty /*synthesis PAP_MARK_DEBUG="true"*/, w_wfifo_empty; 
	wire 				w_wfifo_ren; 
	wire 	[C_DATA_LEN-1:0] 	w_wfifo_rdata; 

	//	EOF 时若 FIFO 非空,先写完最后数据再复位 FIFO
	reg 	[3:0] 	rs_w = 0; 
	wire 	[3:0] 	ws_w_idle = 0; 	//	空闲:有数发 burst,EOF 清空时翻转指针
	wire 	[3:0] 	ws_w_wdata = 1; 	//	写数据:连发 C_BURST_LEN 拍
	wire 	[3:0] 	ws_w_winc = 2; 		//	地址累加
	wire 	[3:0] 	ws_w_eof = 3; 		//	等 FIFO 复位释放

	//	写指针:每次突发地址增量固定为 C_ADDR_INC
	reg 	[C_BUF_SIZE-1:0] 	rc_w_ptr = 0; 
	reg 	[0:0] 		rc_w_eof = 0; 
	reg 				r_w_rst /*synthesis PAP_MARK_DEBUG="true"*/ = 1; 
	
	//	突发控制
	reg 	[7:0] 	rc_burst = 0; 	//	与 C_BURST_LEN-1 比较判 wlast
	
	//	EOF 监测:VSYNC 下降沿置标志
	reg 	[1:0] 	r_wframe_sync = 0; 	
	reg 			r_weof_pending = 0; 

	always @(posedge axi_clk or posedge axi_reset) begin
		if(axi_reset) begin
			rs_w <= 0; 
			rc_w_ptr <= 0; 
			rc_w_eof <= 0; 
			r_w_rst <= 1; 
			axi_awvalid <= 0; 
			axi_wvalid <= 0; 
			r_wframe_sync <= 0; 
			r_weof_pending <= 0; 
			r_wframe_inc <= 0; 
			
		end else begin
			rc_w_eof <= 0; 
			r_wframe_inc <= 0; 
			
			//	VSYNC 下降沿触发 EOF
			r_wframe_sync <= {r_wframe_sync, wframe_vsync}; 
			if(r_wframe_sync == 2'b10) begin
				r_weof_pending <= 1; 
			end else begin
			end
			
			if(axi_awready) begin
				axi_awvalid <= 0; 
			end else begin
			end
			
			case (rs_w)
				ws_w_idle: begin
						rc_burst <= 0; 
						r_w_rst <= 0; 
						
						if(~w_wfifo_pempty) begin
							axi_awvalid <= 1; 
							axi_wvalid <= 1; 
							rs_w <= ws_w_wdata; 
						
						end else if(r_weof_pending && (~w_wfifo_empty)) begin
							//	FIFO 仍有数据,先写完最后一帧数据
							axi_awvalid <= 1; 
							axi_wvalid <= 1; 
							rs_w <= ws_w_wdata; 
							
						end else if(r_weof_pending) begin
							//	EOF:复位 FIFO,翻转写指针
							r_w_rst <= 1; 
							r_wframe_inc <= 1; 
							rs_w <= ws_w_eof; 
							
						end else begin
						end
					end
					
				ws_w_eof: begin
						//	等若干周期释放 FIFO 复位
						r_weof_pending <= 0; 
						rc_w_ptr <= 0; 
						
						rc_w_eof <= rc_w_eof + 1; 
						if(&rc_w_eof)
							rs_w <= ws_w_idle; 
						else begin
						end
					end
					
				ws_w_wdata: begin
						rc_burst <= rc_burst + axi_wready; 
						
						//	最后一拍结束写传输
						if(axi_wlast && axi_wready) begin
							axi_wvalid <= 0; 
							rs_w <= ws_w_winc; 
						end else begin
						end
					end
					
				ws_w_winc: begin
						rc_w_ptr <= rc_w_ptr + C_ADDR_INC; 
						rs_w <= ws_w_idle; 
					end
			endcase
		end
	end
	assign axi_awaddr = C_BASE_ADDR + {rc_wframe_index, rc_w_ptr}; 
	assign axi_wdata = w_wfifo_rdata; 
	assign axi_wlast = (rc_burst >= C_BURST_LEN - 1); 
	
	assign w_wfifo_ren = axi_wvalid && axi_wready; 
	
	//	调试观测口:bit0-1 写状态,bit2 wvalid,bit3 帧数据使能,bit4 FIFO 复位,bit5 近空
	assign tp_o[1:0] = {rs_w[1:0]}; 
	assign tp_o[2] = axi_wvalid; 
	assign tp_o[3] = wframe_data_en; 
	assign tp_o[4] = r_w_rst; 
	assign tp_o[5] = w_wfifo_pempty; 
	
	//	像素域写/AXI 域读,位宽 16→128,帧末复位对齐
	W_FIFO_16i_128o u_W_FIFO_16i_128o (
	.wr_clk(wframe_pclk),
	.wr_rst(r_w_rst),
	.wr_en(wframe_data_en),
	.wr_data(wframe_data),                  // [15:0]
	// .wr_full(wr_full),
	// .almost_full(almost_full),
	.rd_clk(axi_clk),
	.rd_rst(r_w_rst),
	.rd_en(w_wfifo_ren),
	.rd_data(w_wfifo_rdata),                  // [255:0]
	.rd_empty(w_wfifo_empty),
	// .rd_water_level(rd_water_level),    // [7:0]
	.almost_empty(w_wfifo_pempty)
	);

	////////////////////////////////////////////////////////////////
	//	AXI 读通道
	//	帧请求结束后保持 R_FIFO 复位(rfifo_cnt 31 拍复位窗),保证每帧从空 FIFO 开始
reg                             rframe_vsync_dly;

always @(posedge rframe_pclk)
begin
    if(axi_reset == 1'b1)
        rframe_vsync_dly <= 1'b0;
    else
        rframe_vsync_dly <= rframe_vsync;
end

//	读帧同步下降沿检测
wire                            rframe_vsync_neg;
assign rframe_vsync_neg =  rframe_vsync_dly & ~rframe_vsync;

//	复位窗计数:下降沿重载 31 拍,期间保持 R_FIFO 复位
reg             [4:0]           rfifo_cnt;

always @(posedge rframe_pclk)
begin
    if(axi_reset == 1'b1)
        rfifo_cnt <= 5'h1f;
    else
    begin
        if(rframe_vsync_neg == 1'b1)
            rfifo_cnt <= 5'h1f;
        else if(rfifo_cnt > 5'd0)
            rfifo_cnt <= rfifo_cnt - 1'b1;
        else
            rfifo_cnt <= 5'b0;
    end
end

//	帧间 R_FIFO 复位
reg                             rfifo_rst;

always @(posedge rframe_pclk)
begin
    if(axi_reset == 1'b1)
        rfifo_rst <= 1'b1;
    else
    begin
        if(rfifo_cnt == 5'b0)
            rfifo_rst <= 1'b0;
        else
            rfifo_rst <= 1'b1;
    end
end

//	R_FIFO 复位(系统复位或帧间复位)
wire 			w_rfifo_rst = axi_reset || rfifo_rst; 

reg                             rfifo_wenb;
reg             [C_DATA_LEN-1:0]          rfifo_wdata;
wire            [ 9:0]          rfifo_wcnt;
wire 					  rfifo_wfull; 
wire                            rfifo_wr_rst_busy;
wire 					w_rfifo_aempty; 
wire 					w_rfifo_empty; 

//	AXI 域写/像素域读,位宽 128→128,帧末复位对齐
	R_FIFO_128i_128o u_R_FIFO_128i_128o (
	.wr_clk(axi_clk),
	.wr_rst(w_rfifo_rst),
	.wr_en(rfifo_wenb),
	.wr_data(rfifo_wdata),                  // [255:0]
	// .wr_full(wr_full),
	// .wr_water_level(wr_water_level),    // [7:0]
	.almost_full(rfifo_wfull),
	.rd_clk(rframe_pclk),
	.rd_rst(w_rfifo_rst),
	.rd_en(rframe_data_en),
	.rd_data(rframe_data)
	// .rd_empty(rd_empty),
	// .almost_empty(almost_empty)
	);

always @(posedge rframe_pclk)begin
	if (w_rfifo_rst)begin
		rframe_data_valid <= 0;
	end
	else begin
		rframe_data_valid <= rframe_data_en;
	end
end

reg r_rfifo_rst = 0; 
always @(posedge axi_clk)
begin
	r_rfifo_rst <= w_rfifo_rst; 
end

reg             [15:0]               rfifo_wr_rst_busy_dly = 2'b0;

always @(posedge axi_clk or posedge r_rfifo_rst)
begin
    if(r_rfifo_rst == 1'b1)
        rfifo_wr_rst_busy_dly <= 0;
    else
        rfifo_wr_rst_busy_dly <= {rfifo_wr_rst_busy_dly,1'b1};
end

//	FIFO 复位释放脉冲,触发读指针翻转+读延迟
wire                                rfifo_wr_rst_busy_neg;
assign rfifo_wr_rst_busy_neg = (rfifo_wr_rst_busy_dly[1:0] == 2'b01) ? 1'b1 : 1'b0;

//	读延迟计数:复位释放后延时 31 拍再开始读,避开新帧写入
reg             [4:0]               read_ddr_delay_cnt;

always @(posedge axi_clk or posedge r_rfifo_rst)
begin
    if(r_rfifo_rst == 1'b1)
        read_ddr_delay_cnt <= 5'b0;
    else
    begin
        if(rfifo_wr_rst_busy_neg == 1'b1)
            read_ddr_delay_cnt <= 5'd31;
        else if(read_ddr_delay_cnt > 5'b0)
            read_ddr_delay_cnt <= read_ddr_delay_cnt - 1'b1;
        else
            read_ddr_delay_cnt <= 5'b0;
    end
end

always @(posedge axi_clk or posedge axi_reset) begin
	if(axi_reset)
		r_rframe_inc <= 0; 
	else
		r_rframe_inc <= rfifo_wr_rst_busy_neg; 
end

//	延迟结束标志,可作读启动条件
wire                                read_ddr_init_flag;
assign read_ddr_init_flag = (read_ddr_delay_cnt == 5'd1) ? 1'b1 : 1'b0;

localparam S_READ_IDLE = 2'd0;	//	空闲:等待 R_FIFO 非满且地址未读完
localparam S_READ_ADDR = 2'd1;	//	发读地址:置 axi_arvalid
localparam S_READ_DATA = 2'd2;	//	读数据:等待突发读完成

reg             [ 1:0]          rd_state;
reg             [ 8:0]          rdata_cnt;	//	读数据拍数计数
reg             [C_BUF_SIZE-1:0]          araddr;	//	突发地址累加 256B/拍
reg 					r_rd_pend = 0; 

always @(posedge axi_clk or posedge r_rfifo_rst)
begin
    if(r_rfifo_rst) begin
        rd_state <= S_READ_IDLE;
	  axi_arvalid <= 0; 
	  r_rd_pend <= 0; 
    end else
    begin
	if(axi_arready) begin
		axi_arvalid <= 0; 
	end else begin
	end
	if(axi_rvalid && axi_rlast) begin
		 r_rd_pend <= 0; 
	end else begin
	end
	
        case(rd_state)
            S_READ_IDLE : 
            begin
			//	R_FIFO 非满且未读完时启动读
                if(rfifo_wr_rst_busy_dly[15] && (araddr < C_RD_END_ADDR)&&(~rfifo_wfull)) begin
                    rd_state <= S_READ_ADDR;
                end else
                    rd_state <= S_READ_IDLE;
            end
		
            S_READ_ADDR : 
            begin
			//	发读地址,置读挂起标志
				axi_arvalid <= 1; 
				r_rd_pend <= 1; 
                rd_state <= S_READ_DATA;
            end
            S_READ_DATA : 
            begin
			//	读请求已发出且读完成则返回 IDLE
			if((~axi_arvalid) && (~r_rd_pend))
                    rd_state <= S_READ_IDLE;
                else
                    rd_state <= S_READ_DATA;
            end
            default : 
            begin
                rd_state <= S_READ_IDLE;
            end
        endcase
    end
end

always @(posedge axi_clk or posedge r_rfifo_rst)
begin
    if(r_rfifo_rst == 1'b1)
        araddr <= 0;
    else
    begin
        if((axi_arvalid == 1'b1)&&(axi_arready == 1'b1))
            araddr <= araddr + C_ADDR_INC;
        else
            araddr <= araddr;
    end
end

//	帧基址(读指针)+ 帧内地址
assign axi_araddr = C_BASE_ADDR + {rc_rframe_index, araddr};

reg             [8:0]           rdata_cnt_dly;

always @(posedge axi_clk)
begin
    rdata_cnt_dly <= rdata_cnt;
end

//	rdata_cnt 组合更新:仅 S_READ_DATA 态且读写握手时 +1
always @(*)
begin
    if(rd_state == S_READ_DATA)
        begin
        if((axi_rvalid == 1'b1)&&(axi_rready == 1'b1))
            rdata_cnt = rdata_cnt_dly + 1'b1;
        else
            rdata_cnt = rdata_cnt_dly;
        end
    else
        rdata_cnt = 9'b0;
end

assign axi_rready = 1; 

//	握手时将 AXI 读数据写入 R_FIFO
always @(posedge axi_clk)
begin
    if(axi_reset == 1'b1)
        rfifo_wenb <= 1'b0;
    else
    begin
        if((axi_rvalid == 1'b1)&&(axi_rready == 1'b1))
            rfifo_wenb <= 1'b1;
        else
            rfifo_wenb <= 1'b0;
    end
end

always @(posedge axi_clk)
begin
    rfifo_wdata <= axi_rdata;
end

endmodule
