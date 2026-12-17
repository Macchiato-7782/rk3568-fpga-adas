`timescale 1ns/1ps
//==============================================================================
// tb_enh : 画面增强闭环仿真 (v2: 双路实例, 覆盖"流独立性")
//   验证:
//     1) bar1寄存器(0x1C0使能/0x1C4 LUT写, stream字段解码) -> 双路LUT -> 逐像素比对
//     2) 流独立性: 两路写不同曲线, 互不串扰(抓 stream 未解码的BUG)
//     3) 使能独立性: 关一路, 该路旁路/另一路不受影响
//     4) 通道独立性(R/G/B各不同表), 旁路, vs/de 对齐
//     5) 恒等表 = 旁路 逐像素一致 (回归: R 通道展宽被压死导致开启增强全图偏绿)
//==============================================================================
module tb_enh;

reg clk = 0;
always #4 clk = ~clk;
reg rst_n = 0;
initial begin rst_n = 0; repeat (10) @(posedge clk); rst_n = 1; end

// ---- bar1 写总线激励 ----
reg         wr_en = 0;
reg  [11:0] wr_addr = 0;
reg  [127:0] wr_data = 0;
reg  [15:0] wr_be = 0;

wire [2:0] o_en;
wire [2:0] o_we;
wire [1:0] o_wc;
wire [7:0] o_wa, o_wd;

bar1_enh_regs u_regs (
    .clk(clk), .rst_n(rst_n),
    .i_wr_en(wr_en), .i_wr_addr(wr_addr), .i_wr_data(wr_data), .i_wr_byte_en(wr_be),
    .o_en(o_en), .o_we(o_we), .o_wc(o_wc), .o_wa(o_wa), .o_wd(o_wd)
);

// ---- 两路被测增强器 ----
reg         i_vs = 0, i_de = 0;
reg  [15:0] i_data = 0;
wire        o_vs0, o_de0, o_vs1, o_de1;
wire [15:0] o_data0, o_data1;

img_enhance_565 u_enh0 (
    .pix_clk(clk), .rst_n(rst_n), .i_en(o_en[0]),
    .i_vs(i_vs), .i_de(i_de), .i_data(i_data),
    .o_vs(o_vs0), .o_de(o_de0), .o_data(o_data0),
    .wr_clk(clk), .i_we(o_we[0]), .i_wc(o_wc), .i_wa(o_wa), .i_wd(o_wd)
);

img_enhance_565 u_enh1 (
    .pix_clk(clk), .rst_n(rst_n), .i_en(o_en[1]),
    .i_vs(i_vs), .i_de(i_de), .i_data(i_data),
    .o_vs(o_vs1), .o_de(o_de1), .o_data(o_data1),
    .wr_clk(clk), .i_we(o_we[1]), .i_wc(o_wc), .i_wa(o_wa), .i_wd(o_wd)
);

// ---- 参考表 ----
reg [7:0] ref0 [0:2][0:255];
reg [7:0] ref1 [0:2][0:255];
integer errs = 0;
integer chk = 0;
integer vs_chk = 0;

task wr32(input [11:0] a, input [31:0] d);
begin
    @(posedge clk);
    wr_en <= 1; wr_addr <= a; wr_data <= {96'd0, d}; wr_be <= 16'hFFFF;
    @(posedge clk);
    wr_en <= 0; wr_be <= 16'd0;
    @(posedge clk);
end
endtask

function [7:0] wid5; input [4:0] x; begin wid5 = {x, x[4:2]}; end endfunction
function [7:0] wid6; input [5:0] x; begin wid6 = {x, x[5:4]}; end endfunction

// 单像素双路检查
task feed_check2(input [15:0] v, input en0, input en1);
reg [7:0] er, eg, eb;
reg [15:0] exp0, exp1;
begin
    @(posedge clk);
    i_data <= v; i_de <= 1'b1;
    @(posedge clk); #1;
    // 路0
    if (en0) begin
        er = ref0[0][wid5(v[15:11])]; eg = ref0[1][wid6(v[10:5])]; eb = ref0[2][wid5(v[4:0])];
        exp0 = {er[7:3], eg[7:2], eb[7:3]};
    end else exp0 = v;
    // 路1
    if (en1) begin
        er = ref1[0][wid5(v[15:11])]; eg = ref1[1][wid6(v[10:5])]; eb = ref1[2][wid5(v[4:0])];
        exp1 = {er[7:3], eg[7:2], eb[7:3]};
    end else exp1 = v;
    chk = chk + 1;
    if (o_data0 !== exp0) begin
        if (errs < 10) $display("[FAIL] 路0: in=%04x out=%04x exp=%04x (en=%b)", v, o_data0, exp0, en0);
        errs = errs + 1;
    end
    if (o_data1 !== exp1) begin
        if (errs < 10) $display("[FAIL] 路1: in=%04x out=%04x exp=%04x (en=%b)", v, o_data1, exp1, en1);
        errs = errs + 1;
    end
end
endtask

// 造两路不同曲线: 路0: R=255-i G=i B=~i ; 路1: R=i G=255-i B=(2i)&255
integer i;
task load_luts;
begin
    for (i = 0; i < 256; i = i + 1) begin
        // ---- 路0 (stream=0) ----
        wr32(12'h1C4, {8'd0, 8'(255 - i), i[7:0], 2'd0, 2'd0});  ref0[0][i[7:0]] = 255 - i;
        wr32(12'h1C4, {8'd0, i[7:0],      i[7:0], 2'd1, 2'd0});  ref0[1][i[7:0]] = i[7:0];
        wr32(12'h1C4, {8'd0, 8'(~i),      i[7:0], 2'd2, 2'd0});  ref0[2][i[7:0]] = ~i[7:0];
        // ---- 路1 (stream=1) 完全不同的曲线 ----
        wr32(12'h1C4, {8'd0, i[7:0],      i[7:0], 2'd0, 2'd1});  ref1[0][i[7:0]] = i[7:0];
        wr32(12'h1C4, {8'd0, 8'(255 - i), i[7:0], 2'd1, 2'd1});  ref1[1][i[7:0]] = 255 - i;
        wr32(12'h1C4, {8'd0, 8'((i*2)&255), i[7:0], 2'd2, 2'd1}); ref1[2][i[7:0]] = (i*2) & 255;
    end
    $display("[TB] 双路 LUT 已装载(两路曲线不同)");
end
endtask

task vsde_check;
begin
    @(posedge clk); i_vs <= 1'b1; i_de <= 1'b0;
    @(posedge clk); i_vs <= 1'b0; #1;
    if (o_vs0 !== 1'b1 || o_vs1 !== 1'b1) begin
        $display("[FAIL] vs 延迟错误: o_vs0=%b o_vs1=%b", o_vs0, o_vs1);
        errs = errs + 1;
    end
    vs_chk = vs_chk + 1;
    @(posedge clk);
end
endtask

integer k;
reg [15:0] rv;
initial begin
    wait (rst_n === 1'b1);
    repeat (10) @(posedge clk);

    // ---------- 1) 双路装载, 双路使能, 逐像素比对(流独立性) ----------
    $display("\n== 1) 双路 LUT + 双路使能 ==");
    load_luts;
    wr32(12'h1C0, 32'h3);              // 使能 路0+路1
    repeat (4) @(posedge clk);
    rv = 16'h0000;
    for (k = 0; k < 64; k = k + 1) begin
        rv = rv + 16'h0971;
        feed_check2(rv, 1'b1, 1'b1);
    end
    i_de <= 0;
    repeat (4) @(posedge clk);

    // ---------- 2) 只关路1 -> 路1旁路, 路0不受影响 ----------
    $display("\n== 2) 使能独立性(关路1) ==");
    wr32(12'h1C0, 32'h1);
    repeat (4) @(posedge clk);
    for (k = 0; k < 24; k = k + 1) begin
        rv = rv + 16'h1235;
        feed_check2(rv, 1'b1, 1'b0);
    end
    i_de <= 0;
    repeat (4) @(posedge clk);

    // ---------- 3) 重新开两路(路1表应完好) ----------
    $display("\n== 3) 重开两路 ==");
    wr32(12'h1C0, 32'h3);
    repeat (4) @(posedge clk);
    for (k = 0; k < 24; k = k + 1) begin
        rv = rv + 16'h0ACE;
        feed_check2(rv, 1'b1, 1'b1);
    end
    i_de <= 0;
    repeat (4) @(posedge clk);

    // ---------- 4) 全关 -> 双路旁路 ----------
    $display("\n== 4) 全关旁路 ==");
    wr32(12'h1C0, 32'h0);
    repeat (4) @(posedge clk);
    for (k = 0; k < 16; k = k + 1) begin
        rv = rv + 16'h00FD;
        feed_check2(rv, 1'b0, 1'b0);
    end
    i_de <= 0;

    // ---------- 5) vs/de 对齐(双路) ----------
    $display("\n== 5) vs/de 对齐 ==");
    vsde_check;
    vsde_check;

    // ---------- 6) 恒等表 = 旁路 (逐像素一致; 回归"R展宽被压死->开启增强全图偏绿") ----------
    $display("\n== 6) 恒等表 vs 旁路 逐像素一致 ==");
    for (i = 0; i < 256; i = i + 1) begin
        wr32(12'h1C4, {8'd0, i[7:0], i[7:0], 2'd0, 2'd0});   // 路0 R=恒等
        wr32(12'h1C4, {8'd0, i[7:0], i[7:0], 2'd1, 2'd0});   // 路0 G=恒等
        wr32(12'h1C4, {8'd0, i[7:0], i[7:0], 2'd2, 2'd0});   // 路0 B=恒等
    end
    wr32(12'h1C0, 32'h1);              // 只开路0(恒等), 路1保持旁路
    repeat (4) @(posedge clk);
    for (k = 0; k < 200; k = k + 1) begin
        rv = rv + 16'h1B7F;
        @(posedge clk); i_data <= rv; i_de <= 1'b1;
        @(posedge clk); #1;
        chk = chk + 1;
        if (o_data0 !== rv) begin
            if (errs < 10) $display("[FAIL] 恒等路0: in=%04x out=%04x", rv, o_data0);
            errs = errs + 1;
        end
        if (o_data1 !== rv) begin
            if (errs < 10) $display("[FAIL] 旁路路1: in=%04x out=%04x", rv, o_data1);
            errs = errs + 1;
        end
    end
    i_de <= 0;
    repeat (4) @(posedge clk);

    repeat (20) @(posedge clk);
    $display("\n---- 结果 ----");
    $display("检查项 = %0d, 错误 = %0d, vs检查 = %0d", chk, errs, vs_chk);
    if (errs == 0 && vs_chk == 2)
        $display("\n==== TB_ENH : ALL PASS ====");
    else
        $display("\n==== TB_ENH : FAIL err=%0d ====", errs);
    $finish;
end

endmodule
