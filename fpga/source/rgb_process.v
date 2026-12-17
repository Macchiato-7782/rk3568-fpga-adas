//==============================================================================
// rgb_process : 单路 RGB 图像处理链(输出保持 RGB565, 供 RK3568 YOLO 直接使用)
//   链: RGB565 拆 R/G/B -> 3x gamma 查表增强 -> 3x 3x3 高斯去噪 -> 合 RGB565
// 时序对齐:
//   gamma: data 组合(0 拍) / de 寄存(1 拍)  -> 数据再打 1 拍与 de 对齐
//   matrix_3x3: matrix_de = 输入 de + 2 拍, 窗口数据同拍
//   gauss_filter: 数据 3 拍流水, vs/de 同拍延迟, 输出三者对齐
//   de 总延迟 1+2+3=6 拍, data 总延迟 1+2+3=6 拍(严格同拍)
//==============================================================================
`timescale 1ns / 1ps
module rgb_process(
    input            clk,
    input            rst_n,

    input            vs_in,
    input            de_in,
    input  [15:0]    rgb565_in,

    output           vs_out,
    output           de_out,
    output [15:0]    rgb565_out
);

//--------------------------------------------------------------
// 拆 RGB565 -> 3x 8bit
//--------------------------------------------------------------
wire [7:0] r8 = {rgb565_in[15:11], 3'd0};
wire [7:0] g8 = {rgb565_in[10:5],  2'd0};
wire [7:0] b8 = {rgb565_in[4:0],   3'd0};

//--------------------------------------------------------------
// 3x gamma 查表增强
//--------------------------------------------------------------
wire [7:0] gamma_r, gamma_g, gamma_b;
wire       gamma_de;

gamma_lookuptable u_gamma_r(
    .video_clk (clk   ),
    .video_data(r8    ),
    .video_de  (de_in ),
    .gamma_de  (gamma_de),
    .gamma_data(gamma_r)
);
gamma_lookuptable u_gamma_g(
    .video_clk (clk   ),
    .video_data(g8    ),
    .video_de  (de_in ),
    .gamma_de  (      ),
    .gamma_data(gamma_g)
);
gamma_lookuptable u_gamma_b(
    .video_clk (clk   ),
    .video_data(b8    ),
    .video_de  (de_in ),
    .gamma_de  (      ),
    .gamma_data(gamma_b)
);

//--------------------------------------------------------------
// gamma 数据(组合)打 1 拍, 与 gamma_de(1 拍)对齐
//--------------------------------------------------------------
reg [7:0] d_r, d_g, d_b;
reg       vs_1d;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        d_r   <= 8'd0;
        d_g   <= 8'd0;
        d_b   <= 8'd0;
        vs_1d <= 1'b0;
    end else begin
        d_r   <= gamma_r;
        d_g   <= gamma_g;
        d_b   <= gamma_b;
        vs_1d <= vs_in;
    end
end

//--------------------------------------------------------------
// 3x matrix_3x3 (行缓存 1280x720)
//--------------------------------------------------------------
wire [7:0] m_r11, m_r12, m_r13, m_r21, m_r22, m_r23, m_r31, m_r32, m_r33;
wire       m_r_de;
wire [7:0] m_g11, m_g12, m_g13, m_g21, m_g22, m_g23, m_g31, m_g32, m_g33;
wire       m_g_de;
wire [7:0] m_b11, m_b12, m_b13, m_b21, m_b22, m_b23, m_b31, m_b32, m_b33;
wire       m_b_de;

matrix_3x3 #(.IMG_WIDTH(1280), .IMG_HEIGHT(720)) u_m_r (
    .video_clk (clk    ), .rst_n(rst_n),
    .video_vs  (vs_1d  ), .video_de(gamma_de), .video_data(d_r),
    .matrix_de (m_r_de ),
    .matrix11(m_r11), .matrix12(m_r12), .matrix13(m_r13),
    .matrix21(m_r21), .matrix22(m_r22), .matrix23(m_r23),
    .matrix31(m_r31), .matrix32(m_r32), .matrix33(m_r33)
);
matrix_3x3 #(.IMG_WIDTH(1280), .IMG_HEIGHT(720)) u_m_g (
    .video_clk (clk    ), .rst_n(rst_n),
    .video_vs  (vs_1d  ), .video_de(gamma_de), .video_data(d_g),
    .matrix_de (m_g_de ),
    .matrix11(m_g11), .matrix12(m_g12), .matrix13(m_g13),
    .matrix21(m_g21), .matrix22(m_g22), .matrix23(m_g23),
    .matrix31(m_g31), .matrix32(m_g32), .matrix33(m_g33)
);
matrix_3x3 #(.IMG_WIDTH(1280), .IMG_HEIGHT(720)) u_m_b (
    .video_clk (clk    ), .rst_n(rst_n),
    .video_vs  (vs_1d  ), .video_de(gamma_de), .video_data(d_b),
    .matrix_de (m_b_de ),
    .matrix11(m_b11), .matrix12(m_b12), .matrix13(m_b13),
    .matrix21(m_b21), .matrix22(m_b22), .matrix23(m_b23),
    .matrix31(m_b31), .matrix32(m_b32), .matrix33(m_b33)
);

//--------------------------------------------------------------
// 3x gauss_filter (3x3 高斯平滑)
//--------------------------------------------------------------
wire [7:0] gs_r, gs_g, gs_b;
wire       gs_de, gs_vs;

gauss_filter u_gauss_r (
    .video_clk  (clk   ), .rst_n(rst_n),
    .matrix_de  (m_r_de), .matrix_vs(vs_1d),
    .matrix11(m_r11), .matrix12(m_r12), .matrix13(m_r13),
    .matrix21(m_r21), .matrix22(m_r22), .matrix23(m_r23),
    .matrix31(m_r31), .matrix32(m_r32), .matrix33(m_r33),
    .gauss_filter_vs (gs_vs ),
    .gauss_filter_de (gs_de ),
    .gauss_filter_data(gs_r  )
);
gauss_filter u_gauss_g (
    .video_clk  (clk   ), .rst_n(rst_n),
    .matrix_de  (m_g_de), .matrix_vs(vs_1d),
    .matrix11(m_g11), .matrix12(m_g12), .matrix13(m_g13),
    .matrix21(m_g21), .matrix22(m_g22), .matrix23(m_g23),
    .matrix31(m_g31), .matrix32(m_g32), .matrix33(m_g33),
    .gauss_filter_vs (      ),
    .gauss_filter_de (      ),
    .gauss_filter_data(gs_g  )
);
gauss_filter u_gauss_b (
    .video_clk  (clk   ), .rst_n(rst_n),
    .matrix_de  (m_b_de), .matrix_vs(vs_1d),
    .matrix11(m_b11), .matrix12(m_b12), .matrix13(m_b13),
    .matrix21(m_b21), .matrix22(m_b22), .matrix23(m_b23),
    .matrix31(m_b31), .matrix32(m_b32), .matrix33(m_b33),
    .gauss_filter_vs (      ),
    .gauss_filter_de (      ),
    .gauss_filter_data(gs_b  )
);

//--------------------------------------------------------------
// 合回 RGB565 (三通道同拍, 取高 5/6/5 位)
//--------------------------------------------------------------
assign vs_out     = gs_vs;
assign de_out     = gs_de;
assign rgb565_out = {gs_r[7:3], gs_g[7:2], gs_b[7:3]};

endmodule
