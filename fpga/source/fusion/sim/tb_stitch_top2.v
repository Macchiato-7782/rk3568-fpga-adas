`timescale 1ns / 1ps
//==============================================================================
// tb_stitch_top2 : 验证 标定(cal)->dx->engine 端到端
//   R[x]=L[x]+4  -> cal 应得 dx=4  -> 第1行(y=CAL_ROW=1)输出宽=644
//   检查: 第2行 F[768+10]=10(R[6]), F[768+643]=643(R[639]), F[768+644]=0(补白)
//==============================================================================
module tb_stitch_top2;
    localparam W = 640, H = 2, OUTW = 768, AW = 28;

    reg  clk = 0, rst_n = 0, en = 1, frame_tick = 0;
    reg  [1:0] frame_index = 0;
    wire [AW-1:0] araddr;
    wire [3:0]    arlen;
    wire          arvalid;
    reg           arready = 0;
    reg  [127:0]  rdata = 0;
    reg           rvalid = 0, rlast = 0;
    wire          pix_vs, pix_de;
    wire [15:0]   pix_data;
    wire          busy;
    wire signed [9:0] dx_out;

    stitch_top #(
        .C_ADDR_W(AW), .W(W), .H(H), .DXR(4), .FW(2),
        .STRIDE(2560), .OUTW(OUTW), .CAL_DIV(1), .CAL_ROW(1)   // 第1帧的第1行就跑标定
    ) dut (
        .clk(clk), .rst_n(rst_n), .en(en), .frame_tick(frame_tick), .frame_index(frame_index),
        .m_araddr(araddr), .m_arlen(arlen), .m_arvalid(arvalid), .m_arready(arready),
        .m_rdata(rdata), .m_rvalid(rvalid), .m_rlast(rlast),
        .pix_vs(pix_vs), .pix_de(pix_de), .pix_data(pix_data),
        .busy(busy), .dx_out(dx_out)
    );

    always #5 clk = ~clk;

    // 假 DDR: R[x] = x + 4
    reg [127:0] mem [0:1023];
    integer w, i, x;
    initial begin
        for (w = 0; w < 1024; w = w + 1) mem[w] = 128'd0;
        for (w = 0; w < 80; w = w + 1)
            for (i = 0; i < 8; i = i + 1) begin
                x = w*8 + i;
                mem[w][i*16 +: 16]       = x[15:0];          // L[x]=x
                mem[80 + w][i*16 +: 16]  = (x + 4);          // R[x]=x+4
                mem[160 + w][i*16 +: 16] = x[15:0];
                mem[240 + w][i*16 +: 16] = (x + 4);
            end
    end

    reg [1:0] sst;
    reg [AW-1:0] la;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin arready<=0; rvalid<=0; rlast<=0; sst<=0; end
        else case (sst)
        0: begin arready <= 1'b1; rvalid <= 1'b0; rlast <= 1'b0;
                 if (arvalid && arready) begin la <= araddr; arready <= 1'b0; sst <= 1; end end
        1: begin rdata <= mem[la[AW-1:4]]; rvalid <= 1'b1; rlast <= 1'b1; sst <= 2; end
        2: begin rvalid <= 1'b0; rlast <= 1'b0; arready <= 1'b1; sst <= 0; end
        endcase
    end

    reg [15:0] row [0:4095];
    integer pc = 0;
    always @(posedge clk) if (pix_de) begin if (pc < 4096) row[pc] <= pix_data; pc = pc + 1; end

    initial begin
        repeat (5) @(negedge clk);
        rst_n = 1;
        repeat (5) @(negedge clk);
        @(negedge clk); frame_tick = 1;
        @(negedge clk); frame_tick = 0;
        repeat (500000) @(negedge clk);
        $display("pc=%0d  dx_out=%0d", pc, dx_out);
        $display("row1 F[778]=%0d(exp10) F[1411]=%0d(exp643) F[1412]=%0d(exp0)",
                 row[768+10], row[768+643], row[768+644]);
        if (row[768+10]===16'd10 && row[768+643]===16'd643 && row[768+644]===16'd0)
            $display("PASS: cal->dx->engine 端到端正确");
        else
            $display("FAIL");
        $finish;
    end
endmodule
