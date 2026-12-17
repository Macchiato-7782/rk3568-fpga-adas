//======================
// 模块:matrix_3x3  行缓存生成 3x3 矩阵(两条 FIFO 缓存两行+当前行构成)
//======================
module	matrix_3x3
#(
	parameter	IMG_WIDTH	=	11'd1920	,
	parameter	IMG_HEIGHT	=	11'd1080	
)
(
	input	wire			video_clk		,
	input	wire			rst_n			,
		
	input	wire			video_vs		,
	input	wire			video_de		,
	input	wire	[7:0]	video_data		,

	//3x3矩阵输出
	output	wire			matrix_de		,			
	output  reg 	[7:0]	matrix11		,	
	output  reg 	[7:0]   matrix12		,
	output  reg 	[7:0]   matrix13		,
						
	output  reg 	[7:0]	matrix21		,
	output  reg 	[7:0]   matrix22		,
	output  reg 	[7:0]   matrix23		,
						
	output  reg 	[7:0]	matrix31		,
	output  reg 	[7:0]   matrix32		,
	output  reg 	[7:0]   matrix33		


);

wire	[7:0]	line3_data;	//第三行数据
wire	[7:0]	line2_data;	//第二行数据
wire	[7:0]	line1_data;	//第一行数据

wire			wr_fifo_en;	//写FIFO使能	
wire			rd_fifo_en;	//读FIFO使能
reg	[10:0]	x_cnt;
reg	[10:0]	y_cnt;

//列计数
always@(posedge video_clk or negedge rst_n)	begin
	if(!rst_n)
		x_cnt	<=	11'd0;
	else	if(x_cnt == IMG_WIDTH - 1)//一行计数完成
		x_cnt	<=	11'd0;
	else	if(video_de)	//数据有效
		x_cnt	<=	x_cnt + 1'b1;
	else
		x_cnt	<=	x_cnt;
end

//行计数
always@(posedge video_clk or negedge rst_n)	begin
	if(!rst_n)
		y_cnt	<=	11'd0;
	else	if(y_cnt == IMG_HEIGHT - 1 && x_cnt == IMG_WIDTH - 1)//一帧计数完成
		y_cnt	<=	11'd0;
	else	if(x_cnt == IMG_WIDTH - 1)	//一行结束,行号加 1
		y_cnt	<=	y_cnt + 1'b1;
	else
		y_cnt	<=	y_cnt;
end

//首行/末行无法构成 3x3 矩阵,不写入/读出 FIFO
assign wr_fifo_en = video_de && (y_cnt < IMG_HEIGHT-1);
assign rd_fifo_en = video_de && (y_cnt > 0);

reg    rd_en;
always@(posedge video_clk or negedge rst_n)	begin
	if(!rst_n)
		rd_en	<=    1'd0;
    else
        rd_en   <=    rd_fifo_en;
end

//两条 FIFO + 当前输入构成 3x3 矩阵:当前行为第三行,
//FIFO1 缓存一行为第二行,FIFO2 再缓存一行为第一行
assign line3_data = video_data;

//当前行(第三行)寄存器链延迟 2clk,与行缓存数据对齐
reg    [7:0]    line3_data_d0;
reg    [7:0]    line3_data_d1;
always@(posedge video_clk or negedge rst_n)	begin
	if(!rst_n)
    begin
        line3_data_d0    <=    8'd0;
        line3_data_d1    <=    8'd0;
    end
    else
    begin
        line3_data_d0    <=    line3_data;
        line3_data_d1    <=    line3_data_d0;
    end
end


//第二行延迟两个时钟周期
reg    [7:0]    line2_data_d0;
always@(posedge video_clk or negedge rst_n)	begin
	if(!rst_n)
        line2_data_d0    <=    8'd0;
    else
        line2_data_d0    <=    line2_data;
end


//fifo1:当前行写入,读出延迟一行的第二行数据
fifo_matrix_buf fifo_matrix_buf1 (
  .wr_clk(video_clk),
  .wr_rst(~rst_n),
  .wr_en(wr_fifo_en),
  .wr_data(line3_data),
  .wr_full(),
  .almost_full(),
  
  .rd_clk(video_clk),
  .rd_rst(~rst_n),
  .rd_en(rd_fifo_en),
  .rd_data(line2_data),
  .rd_empty(u1_empty),
  .almost_empty()
);
//fifo2:第二行写入,读出延迟两行的第一行数据
fifo_matrix_buf fifo_matrix_buf2 (
  .wr_clk(video_clk),
  .wr_rst(~rst_n),
  .wr_en(wr_fifo_en),
  .wr_data(line2_data),
  .wr_full(),
  .almost_full(),
  
  .rd_clk(video_clk),
  .rd_rst(~rst_n),
  .rd_en(rd_fifo_en),
  .rd_data(line1_data),
  .rd_empty(),
  .almost_empty()
);

//三行各自向右移位,组成 3x3 矩阵
always@(posedge video_clk or negedge rst_n)	begin
	if(!rst_n)
	begin
		{matrix11, matrix12, matrix13} <= 24'd0;
		{matrix21, matrix22, matrix23} <= 24'd0;
		{matrix31, matrix32, matrix33} <= 24'd0;
	end
	else	if(video_de)
	begin
		{matrix11, matrix12, matrix13} <= {matrix12, matrix13, line1_data};
		{matrix21, matrix22, matrix23} <= {matrix22, matrix23, line2_data_d0};
		{matrix31, matrix32, matrix33} <= {matrix32, matrix33, line3_data_d1};
	end
	else
	begin
		{matrix11, matrix12, matrix13} <= 24'd0;
		{matrix21, matrix22, matrix23} <= 24'd0;
		{matrix31, matrix32, matrix33} <= 24'd0;
	end
end
	

//数据有效信号延迟 2clk,与矩阵数据对齐
reg	video_de_d0;
reg	video_de_d1;
always@(posedge video_clk or negedge rst_n)	begin
	if(!rst_n)
	begin
		video_de_d0	<=	1'd0;
		video_de_d1	<=	1'd0;
	end
	else
	begin
		video_de_d0	<=	video_de;
		video_de_d1	<=	video_de_d0;
	end
end

//矩阵数据有效输出
assign matrix_de = video_de_d1;

endmodule