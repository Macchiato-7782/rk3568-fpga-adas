`timescale 1ns / 1ps
//==============================================================================
// tb_arb2 : m0(16æçªå? æ¨¡æ reader) ä¸?m1(åæ, æ¨¡æ stitch) åæ¶è¯·æ±
//   ä»å£æ?å°å+æå·"åå¸¦æ è®°æ°æ®; æ£æ¥ä¸¤ä¸»å£åèªæ¶å°çæ°æ?ææ°æ¯å¦æ­£ç¡®
//   ç®ç: æ?m0/m1 å¹¶åæ¶è¯»æ°æ®è¢«ä¸²/ä¸¢æ (èåå¾æ¡çº¹çå¯çæ¥æº)
//==============================================================================
module tb_arb2;
    localparam AW = 28;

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

    // ---- ä»å£: æ¥å ar åå (len+1) æ? æ¯ææ°æ® = {addr[27:8], 8'hAA, beat[7:0]} ----
    reg [1:0] sst; reg [AW-1:0] la; reg [3:0] ll, lb;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin sst<=0; s_rdy<=0; s_rv<=0; s_rl<=0; end
        else case (sst)
        0: begin s_rdy<=1; s_rv<=0; s_rl<=0;
                 if (s_v && s_rdy) begin la<=s_a; ll<=s_l; lb<=0; s_rdy<=0; sst<=1; end end
        1: begin s_d <= {la[AW-1:8], 8'hAA, lb}; s_rv<=1; s_rl<=(lb==ll);
                 if (lb==ll) sst<=2; else begin lb<=lb+1; end end
        2: begin s_rv<=0; s_rl<=0; sst<=0; end
        endcase
    end

    // ---- m0: è¿ç»­ 16 æçªå?----
    integer m0seq = 0, m0beat = 0, m0ok = 0, m0bad = 0;
    reg [AW-1:0] m0_cur = 0;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin m0_v<=0; m0_a<=0; m0_l<=0; end
        else begin
            if (m0_rdy) m0_v <= 0;
            if (!m0_v) begin m0_a <= 28'h0010_0000 + m0seq*256; m0_l <= 4'd15; m0_v <= 1; m0seq <= m0seq+1; end
        end
    end
    always @(posedge clk) if (m0_rv) begin
        if (m0ok+m0bad < 6) $display("  m0 rv: cur=%h got=%h exp=%h last=%b", m0_cur, m0_d, {m0_cur[AW-1:8], 8'hAA, m0beat[3:0]}, m0_rl);
        if (m0_d !== {m0_cur[AW-1:8], 8'hAA, m0beat[3:0]}) m0bad = m0bad + 1;
        else m0ok = m0ok + 1;
        if (m0_rl) begin m0beat = 0; end else m0beat = m0beat + 1;
    end
    // è®°å½ m0 å½åè¯·æ±å°å(æé¦)
    always @(posedge clk) if (m0_v && m0_rdy) m0_cur <= m0_a;

    // ---- m1: è¿ç»­åæ ----
    integer m1seq = 0, m1ok = 0, m1bad = 0;
    reg [AW-1:0] m1_cur = 0;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin m1_v<=0; m1_a<=0; m1_l<=0; end
        else begin
            if (m1_rdy) m1_v <= 0;
            if (!m1_v) begin m1_a <= 28'h0020_0000 + m1seq*16; m1_l <= 4'd0; m1_v <= 1; m1seq <= m1seq+1; end
        end
    end
    always @(posedge clk) if (m1_rv) begin
        if (m1ok+m1bad < 6) $display("  m1 rv: cur=%h got=%h exp=%h last=%b", m1_cur, m1_d, {m1_cur[AW-1:8], 8'hAA, 4'd0}, m1_rl);
        if (!m1_rl) m1bad = m1bad + 1;
        else if (m1_d !== {m1_cur[AW-1:8], 8'hAA, 4'd0}) m1bad = m1bad + 1;
        else m1ok = m1ok + 1;
    end
    always @(posedge clk) if (m1_v && m1_rdy) m1_cur <= m1_a;

    initial begin
        repeat (4) @(negedge clk); rst_n = 1;
        repeat (3000) @(negedge clk);
        $display("== m0: ok=%0d bad=%0d | m1: ok=%0d bad=%0d ==", m0ok, m0bad, m1ok, m1bad);
        if (m0bad==0 && m1bad==0) $display(" RESULT: PASS (m0/m1 å¹¶ååèªæ°æ®æ­£ç¡®)");
        else                      $display(" RESULT: FAIL (å¹¶åæ¶æ°æ®ä¸²äº?ä¸¢æ)");
        $finish;
    end
    initial begin #200000; $display("TIMEOUT m0 ok=%0d bad=%0d m1 ok=%0d bad=%0d", m0ok,m0bad,m1ok,m1bad); $finish; end
endmodule
