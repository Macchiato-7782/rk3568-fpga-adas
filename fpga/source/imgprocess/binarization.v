//======================
// 模块:binarization  灰度图像二值化(大于阈值输出 1,同步信号延迟 1clk)
//======================
module binarization(

    input               clk             ,   
    input               rst_n           ,   

    input               vsync_in     ,   
    input               hsync_in     ,   
    input               de_in        ,   
    input   [7:0]       y_in       ,

    output              vsync_out      ,   
    output              hsync_out      ,   
    output              de_out         ,   
    output   reg        pix            
);

reg    vsync_in_d;
reg    hsync_in_d;
reg    de_in_d   ;

parameter Binar_THRESHOLD = 128;

assign  vsync_out = vsync_in_d  ;
assign  hsync_out = hsync_in_d  ;
assign  de_out    = de_in_d     ;

//阈值比较
always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        pix <= 1'b0;
    else if(y_in > Binar_THRESHOLD)  //大于阈值输出 1
        pix <= 1'b1;
    else
        pix <= 1'b0;
end

//延迟 1clk,同步时序信号
always@(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        vsync_in_d <= 1'd0;
        hsync_in_d <= 1'd0;
        de_in_d    <= 1'd0;
    end
    else begin
        vsync_in_d <= vsync_in;
        hsync_in_d <= hsync_in;
        de_in_d    <= de_in   ;
    end
end

endmodule 