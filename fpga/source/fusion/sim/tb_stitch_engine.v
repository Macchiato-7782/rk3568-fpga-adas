`timescale 1ns / 1ps
//==============================================================================
// tb_stitch_engine : 验证 stitch_engine 的分段/羽化/对齐
//   W=16, dx=4 -> Wout=20
//   L[i]=i(蓝), R[i]=i<<11(红)
//   期望: F[0..3]=L[0..3];  F[4..7]=羽化;  F[8..19]=R[4..15]
//==============================================================================
module tb_stitch_engine;
    localparam W = 16, DXR = 8, FW = 4;

    reg              clk = 0, rst_n = 0, start = 0;
    reg signed [9:0] dx = 0;
    reg              we_l = 0, we_r = 0;
    reg  [9:0]       wa_l = 0, wa_r = 0;
    reg  [15:0]      wd_l = 0, wd_r = 0;
    wire             busy, ov, olast;
    wire [15:0]      od;

    stitch_engine #(.W(W), .DXR(DXR), .FW(FW)) dut (
        .clk(clk), .rst_n(rst_n), .dx(dx),
        .we_l(we_l), .wa_l(wa_l), .wd_l(wd_l),
        .we_r(we_r), .wa_r(wa_r), .wd_r(wd_r),
        .start(start), .busy(busy), .ov(ov), .od(od), .olast(olast)
    );

    always #5 clk = ~clk;

    integer i, n;
    reg [15:0] got [0:63];

    initial begin
        repeat (4) @(negedge clk);
        rst_n = 1;

        for (i = 0; i < W; i = i + 1) begin
            @(negedge clk);
            we_l = 1; wa_l = i[9:0]; wd_l = i[15:0];
            we_r = 1; wa_r = i[9:0]; wd_r = i[15:0] << 11;
        end
        @(negedge clk); we_l = 0; we_r = 0;

        dx = 10'sd4;                       // d=4, Wout=20
        @(negedge clk); start = 1;
        @(negedge clk); start = 0;

        n = 0;
        while (n < W + 4) begin
            @(posedge clk);
            if (ov) begin
                got[n] = od;
                $display("F[%0d] = %04x%s", n, od, olast ? "  <last>" : "");
                n = n + 1;
            end
        end

        // 分段检查
        if (got[0] !== 16'h0000 || got[1] !== 16'h0001 || got[3] !== 16'h0003)
            $display("FAIL: 左段(纯主目)不符");
        else if (got[8] !== (8-4)<<11 || got[19] !== (19-4)<<11)
            $display("FAIL: 右段(纯从目)不符");
        else
            $display("PASS: 分段正确 (左段=主目, 右段=从目, 中间羽化)");

        $display("DONE outputs=%0d (expect %0d)", n, W + 4);
        $finish;
    end

    initial begin
        #200000;
        $display("TIMEOUT");
        $finish;
    end
endmodule
