//======================
// 模块:RGB2YCbCr  RGB565 转 YCbCr 色彩空间转换,三级流水线,3clk 延迟
//======================
module RGB2YCbCr
(
    input               clk             ,  
    input               rst_n           ,  

    //vsync/hsync/de 同步信号
    input               vsync_in ,   // vsync 信号
    input               hsync_in ,   // hsync 信号
    input               de_in    ,   // 数据有效信号
    input       [4:0]   red         ,   
    input       [5:0]   green       ,   
    input       [4:0]   blue        ,   

    //输出同步信号与 YCbCr 数据
    output              vsync_out,   // vsync 信号
    output              hsync_out,   // hsync 信号
    output              de_out   ,   // 数据有效信号
    output      [7:0]   y           ,  
    output      [7:0]   cb          ,  
    output      [7:0]   cr             
);

reg  [15:0]   rgb_r_m0, rgb_r_m1, rgb_r_m2;
reg  [15:0]   rgb_g_m0, rgb_g_m1, rgb_g_m2;
reg  [15:0]   rgb_b_m0, rgb_b_m1, rgb_b_m2;
reg  [15:0]   y0 ;
reg  [15:0]   cb0;
reg  [15:0]   cr0;
reg  [ 7:0]   y1 ;
reg  [ 7:0]   cb1;
reg  [ 7:0]   cr1;
reg  [ 2:0]   vsync_in_d;
reg  [ 2:0]   hsync_in_d;
reg  [ 2:0]   de_in_d   ;

wire [ 7:0]   rgb888_r;
wire [ 7:0]   rgb888_g;
wire [ 7:0]   rgb888_b;

//RGB565 扩展为 RGB888
assign rgb888_r         = {red  , red[4:2]  };
assign rgb888_g         = {green, green[5:4]};
assign rgb888_b         = {blue , blue[4:2] };


assign vsync_out = vsync_in_d[2]      ;
assign hsync_out = hsync_in_d[2]      ;
assign de_out    = de_in_d[2]         ;
assign y            = hsync_out ? y1 : 8'd0;
assign cb           = hsync_out ? cb1: 8'd0;
assign cr           = hsync_out ? cr1: 8'd0;

//--------------------------------------------
//RGB 888 to YCbCr

/********************************************************
            RGB888 to YCbCr
 Y  = (77 *R    +    150*G    +    29 *B        )>>8
 Cb = (-43*R    -    85 *G    +    128*B + 32768)>>8
 Cr = (128*R    -    107*G    -    21 *B + 32768)>>8
 *********************************************************/

//step1 乘法运算
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        rgb_r_m0 <= 16'd0;
        rgb_r_m1 <= 16'd0;
        rgb_r_m2 <= 16'd0;
        rgb_g_m0 <= 16'd0;
        rgb_g_m1 <= 16'd0;
        rgb_g_m2 <= 16'd0;
        rgb_b_m0 <= 16'd0;
        rgb_b_m1 <= 16'd0;
        rgb_b_m2 <= 16'd0;
    end
    else begin
        rgb_r_m0 <= rgb888_r * 8'd77 ;
        rgb_r_m1 <= rgb888_r * 8'd43 ;
        rgb_r_m2 <= rgb888_r << 3'd7 ;
        rgb_g_m0 <= rgb888_g * 8'd150;
        rgb_g_m1 <= rgb888_g * 8'd85 ;
        rgb_g_m2 <= rgb888_g * 8'd107;
        rgb_b_m0 <= rgb888_b * 8'd29 ;
        rgb_b_m1 <= rgb888_b << 3'd7 ;
        rgb_b_m2 <= rgb888_b * 8'd21 ;
    end
end

//step2 加法运算
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        y0  <= 16'd0;
        cb0 <= 16'd0;
        cr0 <= 16'd0;
    end
    else begin
        y0  <= rgb_r_m0 + rgb_g_m0 + rgb_b_m0;
        cb0 <= rgb_b_m1 - rgb_r_m1 - rgb_g_m1 + 16'd32768;
        cr0 <= rgb_r_m2 - rgb_g_m2 - rgb_b_m2 + 16'd32768;
    end

end

//step3 右移 8 位取高 8 位
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        y1  <= 8'd0;
        cb1 <= 8'd0;
        cr1 <= 8'd0;
    end
    else begin
        y1  <= y0 [15:8];
        cb1 <= cb0[15:8];
        cr1 <= cr0[15:8];
    end
end

//同步信号延迟 3clk,与数据输出对齐
always@(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        vsync_in_d <= 3'd0;
        hsync_in_d <= 3'd0;
        de_in_d    <= 3'd0;
    end
    else begin
        vsync_in_d <= {vsync_in_d[1:0], vsync_in};
        hsync_in_d <= {hsync_in_d[1:0], hsync_in};
        de_in_d    <= {de_in_d[1:0]   , de_in   };
    end
end

endmodule
