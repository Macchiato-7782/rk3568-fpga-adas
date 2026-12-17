`timescale 1ns / 1ps
//==============================================================================
// tb_eng128 : stitch_engine 用"真实参数" DXR=128 FW=64 dx=128 跑一行
//   L[x]=x, R[x]=0x800+x
//   期望 wout=768; F[x<128]=L[x]=x; 128..191 羽化; x>=192: R[x-128]=0x800+(x-128)
//==============================================================================
module tb_eng128;
    localparam W = 640;
    reg clk = 0; always #5 clk = ~clk;
    reg rst_n = 0;
    reg signed [9:0] dx = 10'sd128;
    reg we_l = 0, we_r = 0;
    reg [9:0] wa_l = 0, wa_r = 0;
    reg [15:0] wd_l = 0, wd_r = 0;
    reg start = 0;
    wire busy, ov, olast;
    wire [15:0] od;

    stitch_engine #(.W(W), .DXR(128), .FW(64)) dut (
        .clk(clk), .rst_n(rst_n), .dx(dx),
        .we_l(we_l), .wa_l(wa_l), .wd_l(wd_l),
        .we_r(we_r), .wa_r(wa_r), .wd_r(wd_r),
        .start(start), .busy(busy), .ov(ov), .od(od), .olast(olast)
    );

    integer n = 0;
    integer xx;
    reg [15:0] f [0:1023];
    always @(posedge clk) if (ov) begin if (n < 1024) f[n] <= od; n = n + 1; end

    initial begin
        rst_n = 0;
        repeat (4) @(negedge clk); rst_n = 1;
        // 填行缓冲
        @(negedge clk);
        for (xx = 0; xx < W; xx = xx + 1) begin
            we_l <= 1; wa_l <= xx[9:0]; wd_l <= xx[15:0];
            we_r <= 1; wa_r <= xx[9:0]; wd_r <= 16'h0800 + xx[15:0];
            @(negedge clk);
        end
        we_l <= 0; we_r <= 0;
        @(negedge clk); start <= 1;
        @(negedge clk); start <= 0;
        repeat (2000) @(negedge clk);
        $display("输出像素数 n=%0d (期望 wout=768)", n);
        $display("F[10]=%0d(exp10) F[127]=%0d(exp127)", f[10], f[127]);
        $display("F[200]=%0d(exp%0d) F[400]=%0d(exp%0d) F[767]=%0d(exp%0d)",
                 f[200], 16'h0800+200-128, f[400], 16'h0800+400-128, f[767], 16'h0800+767-128);
        if (n==768 && f[10]===16'd10 && f[127]===16'd127 &&
            f[200]===(16'h0800+72) && f[400]===(16'h0800+272) && f[767]===(16'h0800+639))
            $display("PASS: 真实参数(DXR=128,FW=64,dx=128)下引擎正确");
        else
            $display("FAIL: 真实参数下引擎有问题");
        $finish;
    end
endmodule
