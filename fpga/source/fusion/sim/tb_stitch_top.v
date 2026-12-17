`timescale 1ns / 1ps
//==============================================================================
// tb_stitch_top : stitch_top 整链仿真 (假 DDR)
//   合成图 2 行, 每行 [L(1280B) | R(1280B)]
//   L[x]=x, R[x]=0x800+x  (dx 未标定 -> 0)
//   期望(dx=0, W=640): F[2..639]=R[2..639]=0x800+x; F[640..767]=0(补白)
//==============================================================================
module tb_stitch_top;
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
        .STRIDE(2560), .OUTW(OUTW), .CAL_DIV(8), .CAL_ROW(180)
    ) dut (
        .clk(clk), .rst_n(rst_n), .en(en), .frame_tick(frame_tick), .frame_index(frame_index),
        .m_araddr(araddr), .m_arlen(arlen), .m_arvalid(arvalid), .m_arready(arready),
        .m_rdata(rdata), .m_rvalid(rvalid), .m_rlast(rlast),
        .pix_vs(pix_vs), .pix_de(pix_de), .pix_data(pix_data),
        .busy(busy), .dx_out(dx_out)
    );

    always #5 clk = ~clk;

    // ---- 假 DDR: 每帧 2 行, 每行 160 字(80 L + 80 R) ----
    reg [127:0] mem [0:1023];
    integer w, i, x;
    initial begin
        for (w = 0; w < 1024; w = w + 1) mem[w] = 128'd0;
        // row0: L 字 0..79, R 字 80..159 ; row1: L 160..239, R 240..319
        for (w = 0; w < 80; w = w + 1) begin
            for (i = 0; i < 8; i = i + 1) begin
                x = w*8 + i;
                mem[w][i*16 +: 16]       = x[15:0];        // L[x]
                mem[80 + w][i*16 +: 16]  = 16'h0800 + x[15:0]; // R[x]
                mem[160 + w][i*16 +: 16] = x[15:0];
                mem[240 + w][i*16 +: 16] = 16'h0800 + x[15:0];
            end
        end
    end

    // ---- 假 DDR 从口: 1 beat/次 ----
    reg [1:0] sst;
    reg [AW-1:0] la;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin arready<=0; rvalid<=0; rlast<=0; sst<=0; end
        else case (sst)
        0: begin arready <= 1'b1; rvalid <= 1'b0; rlast <= 1'b0;
                 if (arvalid && arready) begin la <= araddr; arready <= 1'b0; sst <= 1; end
           end
        1: begin rdata <= mem[la[AW-1:4]]; rvalid <= 1'b1; rlast <= 1'b1; sst <= 2; end
        2: begin rvalid <= 1'b0; rlast <= 1'b0; arready <= 1'b1; sst <= 0; end
        endcase
    end

    // ---- 采集输出行 ----
    reg [15:0] row [0:4095];
    integer pc = 0, rn = 0;
    always @(posedge clk) begin
        if (pix_de) begin
            if (pc < 4096) row[pc] <= pix_data;
            pc = pc + 1;
        end
    end

    initial begin
        repeat (5) @(negedge clk);
        rst_n = 1;
        repeat (5) @(negedge clk);
        @(negedge clk); frame_tick = 1;
        @(negedge clk); frame_tick = 0;

        // 等两行输出 (2*768 = 1536) 或超时
        repeat (400000) @(negedge clk);
        $display("输出像素数 pc=%0d (期望 %0d)", pc, 2*OUTW);
        $display("row0: F[0]=%04x F[1]=%04x F[2]=%04x F[3]=%04x", row[0], row[1], row[2], row[3]);
        $display("      F[100]=%04x F[639]=%04x F[640]=%04x F[767]=%04x", row[100], row[639], row[640], row[767]);
        $display("      F[900]=%04x F[1000]=%04x F[1200]=%04x F[1400]=%04x", row[900], row[1000], row[1200], row[1400]);
        if (row[100]  === 16'h0864) $display("  F[100] 对(0x864)");
        else                        $display("  F[100] 错(应 0x864)");
        if (row[639]  === 16'h0A7F) $display("  F[639] 对(0xA7F)");
        else                        $display("  F[639] 错(应 0xA7F)");
        if (row[640]  === 16'd0)    $display("  F[640] 对(补白0)");
        else                        $display("  F[640] 错(应 0)");
        $finish;
    end
endmodule
