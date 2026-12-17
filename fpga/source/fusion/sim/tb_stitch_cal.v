`timescale 1ns / 1ps
//==============================================================================
// tb_stitch_cal : 验证 SAD 标定
//   L[i]=i; R[i]=i+4  ->  SAD(dx)=Σ|x-(x-dx+4)|=|dx-4|*N -> 最小在 dx=4
//   期望 dx_out = 4
//==============================================================================
module tb_stitch_cal;
    localparam W = 32, DXR = 8, X0 = 8, X1 = 24;

    reg              clk = 0, rst_n = 0, start = 0;
    reg              we_l = 0, we_r = 0;
    reg  [9:0]       wa_l = 0, wa_r = 0;
    reg  [15:0]      wd_l = 0, wd_r = 0;
    wire             busy, done;
    wire signed [9:0] dx_out;

    stitch_cal #(.W(W), .DXR(DXR), .X0(X0), .X1(X1)) dut (
        .clk(clk), .rst_n(rst_n),
        .we_l(we_l), .wa_l(wa_l), .wd_l(wd_l),
        .we_r(we_r), .wa_r(wa_r), .wd_r(wd_r),
        .start(start), .busy(busy), .dx_out(dx_out), .done(done)
    );

    always #5 clk = ~clk;

    integer i;
    initial begin
        repeat (4) @(negedge clk);
        rst_n = 1;
        for (i = 0; i < W; i = i + 1) begin
            @(negedge clk);
            we_l = 1; wa_l = i[9:0]; wd_l = i[15:0];
            we_r = 1; wa_r = i[9:0]; wd_r = ((i + 4) < W) ? (i + 4) : 0;
        end
        @(negedge clk); we_l = 0; we_r = 0;

        @(negedge clk); start = 1;
        @(negedge clk); start = 0;

        wait (done);
        $display("dx_out = %0d (expect 4)", dx_out);
        if (dx_out === 10'sd4) $display("PASS");
        else                   $display("FAIL");
        $finish;
    end

    initial begin
        #5000000;
        $display("TIMEOUT");
        $finish;
    end
endmodule
