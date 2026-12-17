`timescale 1ns / 1ps
//==============================================================================
// tb_stitch_arb : stitch_top + axi_rd_arb + 假DDR  (决定性: m1通路是否被仲裁器搞坏)
//   m0: 持续单拍读(模拟 DMA 读端, 制造并发)
//   m1: stitch_top 的融合取数
//   检查: stitch 输出行是否出现 "内容64/零64" 周期纹
//==============================================================================
module tb_stitch_arb;
    localparam W = 640, H = 2, OUTW = 768, AW = 28;

    reg clk = 0; always #5 clk = ~clk;
    reg rst_n = 0, en = 1, frame_tick = 0;
    reg [1:0] frame_index = 0;

    // stitch 读口 (m1)
    wire [AW-1:0] st_araddr; wire [3:0] st_arlen; wire st_arvalid; wire st_arready;
    wire [127:0]  st_rdata;  wire st_rvalid, st_rlast;

    // m0 读口
    reg  [AW-1:0] m0_araddr = 0; reg m0_arvalid = 0; wire m0_arready;
    wire [127:0]  m0_rdata; wire m0_rvalid, m0_rlast;

    // 从口(DDR)
    wire [AW-1:0] s_araddr; wire [3:0] s_arlen; wire s_arvalid; reg s_arready = 0;
    reg  [127:0]  s_rdata = 0; reg s_rvalid = 0, s_rlast = 0;

    wire pix_vs, pix_de; wire [15:0] pix_data; wire busy; wire signed [9:0] dx_out;

    stitch_top #(
        .C_ADDR_W(AW), .W(W), .H(H), .DXR(4), .FW(2),
        .STRIDE(2560), .OUTW(OUTW), .CAL_DIV(8), .CAL_ROW(180)
    ) u_stitch (
        .clk(clk), .rst_n(rst_n), .en(en), .frame_tick(frame_tick), .frame_index(frame_index),
        .m_araddr(st_araddr), .m_arlen(st_arlen), .m_arvalid(st_arvalid), .m_arready(st_arready),
        .m_rdata(st_rdata), .m_rvalid(st_rvalid), .m_rlast(st_rlast),
        .pix_vs(pix_vs), .pix_de(pix_de), .pix_data(pix_data),
        .busy(busy), .dx_out(dx_out)
    );

    axi_rd_arb #(.C_ADDR_W(AW)) u_arb (
        .clk(clk), .rst_n(rst_n),
        .m0_araddr(m0_araddr), .m0_arlen(4'd0), .m0_arvalid(m0_arvalid), .m0_arready(m0_arready),
        .m0_rdata(m0_rdata), .m0_rvalid(m0_rvalid), .m0_rlast(m0_rlast),
        .m1_araddr(st_araddr), .m1_arlen(st_arlen), .m1_arvalid(st_arvalid), .m1_arready(st_arready),
        .m1_rdata(st_rdata), .m1_rvalid(st_rvalid), .m1_rlast(st_rlast),
        .s_araddr(s_araddr), .s_arlen(s_arlen), .s_arvalid(s_arvalid), .s_arready(s_arready),
        .s_rdata(s_rdata), .s_rvalid(s_rvalid), .s_rlast(s_rlast)
    );

    // ---- 假 DDR: 内容 = L[x]=x, R[x]=x (行0/1) ----
    reg [127:0] mem [0:1023];
    integer w, i, x;
    initial begin
        for (w = 0; w < 1024; w = w + 1) mem[w] = 128'd0;
        for (w = 0; w < 80; w = w + 1)
            for (i = 0; i < 8; i = i + 1) begin
                x = w*8 + i;
                mem[w][i*16 +: 16]       = x[15:0];      // L row0
                mem[80 + w][i*16 +: 16]  = x[15:0];      // R row0
                mem[160 + w][i*16 +: 16] = x[15:0];      // L row1
                mem[240 + w][i*16 +: 16] = x[15:0];      // R row1
            end
    end

    reg [1:0] sst; reg [AW-1:0] la;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin s_arready<=0; s_rvalid<=0; s_rlast<=0; sst<=0; end
        else case (sst)
        0: begin s_arready<=1; s_rvalid<=0; s_rlast<=0;
                 if (s_arvalid && s_arready) begin la<=s_araddr; s_arready<=0; sst<=1; end end
        1: begin s_rdata<=mem[la[AW-1:4]]; s_rvalid<=1; s_rlast<=1; sst<=2; end
        2: begin s_rvalid<=0; s_rlast<=0; s_arready<=1; sst<=0; end
        endcase
    end

    // ---- m0: 持续单拍读 (制造并发) ----
    reg m0_busy = 0;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin m0_arvalid<=0; m0_busy<=0; m0_araddr<=0; end
        else begin
            if (!m0_busy && !m0_arvalid) begin m0_arvalid<=1; m0_araddr<=28'h0000_0100; end
            if (m0_arvalid && m0_arready) begin m0_arvalid<=0; m0_busy<=1; end
            if (m0_busy && m0_rvalid && m0_rlast) m0_busy<=0;
        end
    end

    // ---- 采集 stitch 输出行 ----
    reg [15:0] row [0:4095];
    integer pc = 0;
    always @(posedge clk) if (pix_de) begin if (pc < 4096) row[pc] <= pix_data; pc = pc + 1; end

    integer s0, s1, s2, s3;
    initial begin
        repeat (6) @(negedge clk); rst_n = 1;
        repeat (6) @(negedge clk); @(negedge clk); frame_tick = 1; @(negedge clk); frame_tick = 0;
        repeat (400000) @(negedge clk);
        $display("pc=%0d (期望 1536)", pc);
        // 统计第0行里"连续16个采样(=128px)中有多少非零"
        s0 = 0; s1 = 0; s2 = 0; s3 = 0;
        for (i = 0; i < 40; i = i + 1) begin
            if (row[i*16+0] !== 16'd0) s0 = s0 + 1;
            if (row[i*16+4] !== 16'd0) s1 = s1 + 1;
            if (row[i*16+8] !== 16'd0) s2 = s2 + 1;
            if (row[i*16+12]!== 16'd0) s3 = s3 + 1;
        end
        $display("row0 采样: F0非零=%0d F4=%0d F8=%0d F12=%0d (应各≈40)", s0, s1, s2, s3);
        $display("row0: %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x",
                 row[0],row[16],row[32],row[48],row[64],row[80],row[96],row[112],row[128],row[144],row[160],row[176]);
        if (row[64]===16'd0 && row[80]===16'd0 && row[16]!==16'd0)
            $display("  => 复现了 内容64/零64 周期纹: 仲裁器(m1)通路有问题");
        else if (s0>=38 && s1>=38 && s2>=38 && s3>=38)
            $display("  => 无周期纹: 仲裁器 m1 通路正常");
        else
            $display("  => 其它: 需人工看");
        $finish;
    end
    initial begin #20000000; $display("TIMEOUT pc=%0d", pc); $finish; end
endmodule
