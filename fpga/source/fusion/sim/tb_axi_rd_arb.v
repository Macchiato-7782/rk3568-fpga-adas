`timescale 1ns / 1ps
//==============================================================================
// tb_axi_rd_arb : 验证 2:1 读仲裁 (轮转 + 数据回送)
//==============================================================================
module tb_axi_rd_arb;
    localparam AW = 16;

    reg  clk = 0, rst_n = 0;
    reg  [AW-1:0] m0_a = 0, m1_a = 0;
    reg  [3:0]    m0_l = 4'd0, m1_l = 4'd0;
    reg           m0_v = 0, m1_v = 0;
    wire          m0_rdy, m1_rdy, m0_rv, m1_rv, m0_rl, m1_rl;
    wire [127:0]  m0_d, m1_d;

    wire [AW-1:0] s_a; wire [3:0] s_l; wire s_v; reg s_rdy = 0;
    reg  [127:0]  s_d = 0; reg s_rv = 0, s_rl = 0;

    axi_rd_arb #(.C_ADDR_W(AW)) dut (
        .clk(clk), .rst_n(rst_n),
        .m0_araddr(m0_a), .m0_arlen(m0_l), .m0_arvalid(m0_v), .m0_arready(m0_rdy),
        .m0_rdata(m0_d), .m0_rvalid(m0_rv), .m0_rlast(m0_rl),
        .m1_araddr(m1_a), .m1_arlen(m1_l), .m1_arvalid(m1_v), .m1_arready(m1_rdy),
        .m1_rdata(m1_d), .m1_rvalid(m1_rv), .m1_rlast(m1_rl),
        .s_araddr(s_a), .s_arlen(s_l), .s_arvalid(s_v), .s_arready(s_rdy),
        .s_rdata(s_d), .s_rvalid(s_rv), .s_rlast(s_rl)
    );

    always #5 clk = ~clk;

    // 假从口: 接受 ar 后回 1 拍数据(值=地址低8位)
    reg [1:0] st;
    reg [AW-1:0] lat;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin st <= 0; s_rdy <= 0; s_rv <= 0; s_rl <= 0; s_d <= 0; end
        else case (st)
            0: if (s_v) begin s_rdy <= 1; lat <= s_a; st <= 1; end
            1: begin s_rdy <= 0; s_d <= {112'd0, lat[7:0], 8'd0}; s_rv <= 1; s_rl <= 1; st <= 2; end
            2: begin s_rv <= 0; s_rl <= 0; st <= 0; end
        endcase
    end

    integer n = 0;
    always @(posedge clk) begin
        if (s_v && s_rdy && m0_rdy) begin $display("AR->m0 addr=%h", s_a); n = n + 1; end
        if (s_v && s_rdy && m1_rdy) begin $display("AR->m1 addr=%h", s_a); n = n + 1; end
        if (m0_rv) begin $display("  m0 rv data=%h last=%b", m0_d, m0_rl); m0_v <= 1'b0; end
        if (m1_rv) begin $display("  m1 rv data=%h last=%b", m1_d, m1_rl); m1_v <= 1'b0; end
    end

    initial begin
        repeat (4) @(negedge clk);
        rst_n = 1;
        m0_a = 16'h0100; m0_v = 1;
        m1_a = 16'h0200; m1_v = 1;
        repeat (40) @(negedge clk);
        if (n == 2) $display("PASS: 两个主口都得到服务(轮转)");
        else        $display("FAIL: 只服务了 %0d 个", n);
        $finish;
    end

    initial begin #20000; $display("TIMEOUT"); $finish; end
endmodule
