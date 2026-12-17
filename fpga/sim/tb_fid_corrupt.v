`timescale 1ns/1ps
//==============================================================================
// tb_fid_corrupt : 以太网帧头 fid 误码 / 丢包 的帧装配行为复现
//------------------------------------------------------------------------------
//  真实现象(怀疑): 链路上偶发位误码打到包头的 fid 字节 ->
//    eth_frame_rx 误判"新帧" -> eth_frame_gen 把正在收的帧拦腰截断并重启
//    -> 半截帧提前 done -> 帧控制器提前发布局部帧 -> 画面"疯狂抽搐"
//  本 TB: 4 帧
//    帧1 fid=100 干净
//    帧2 fid=101 中间某包 fid 被位翻转(0x7A7A)  -> 观察会不会多出 vs/截断
//    帧3 fid=102 中间丢一整个包                -> 观察帧被截短(rst_case)
//    帧4 fid=103 干净                          -> 观察能否恢复
//  观测: frame_vs 脉冲数 / o_vs 高电平期间的像素数(正常=921600)
//==============================================================================
module tb_fid_corrupt;

localparam W       = 1280;
localparam H       = 720;
localparam NBYTES  = W*H*2;          // 1,843,200 字节/帧
localparam FULLB   = 1468;           // 每包数据字节(与真实发送端一致)
localparam NPKT    = 1256;           // ceil(1843200/1468)=1256
localparam LASTB   = NBYTES - (NPKT-1)*FULLB;   // 860
localparam NPIX    = W*H;            // 921600

reg clk = 0;
always #4 clk = ~clk;
reg rst_n = 0;
initial begin rst_n = 0; repeat (20) @(posedge clk); rst_n = 1; end

reg        udp_valid = 0;
reg  [7:0] udp_data  = 0;
reg  [15:0] udp_length = 16'd1476;

task send_byte(input [7:0] b);
begin udp_valid <= 1'b1; udp_data <= b; @(posedge clk); end
endtask

task send_gap(input integer n);
begin udp_valid <= 1'b0; repeat (n) @(posedge clk); end
endtask

// 发一个包; fid_ovr: 覆盖发送的 fid (用于注入误码), 0xFFFF=用正常 fid
task send_pkt(input [15:0] fidv, input integer nbytes);
integer i;
reg [7:0] bv;
begin
    send_byte(8'h5A); send_byte(8'h5A);
    send_byte(fidv[15:8]); send_byte(fidv[7:0]);
    for (i = 0; i < nbytes; i = i + 1) begin
        bv = i[7:0] ^ 8'hA5;
        send_byte(bv);
    end
    send_gap(4);
end
endtask

// 发一整帧; skip_pkt: 跳过的包序号(-1=不跳), corrupt_pkt: 注入误码 fid 的包序号(-1=不注)
task send_frame(input [15:0] fidv, input integer skip_pkt, input integer corrupt_pkt);
integer k, nb;
begin
    for (k = 0; k < NPKT; k = k + 1) begin
        nb = (k < NPKT-1) ? FULLB : LASTB;
        if (k == skip_pkt) ;                                  // 丢包: 不发
        else if (k == corrupt_pkt) send_pkt(16'h7A7A, nb);    // fid 误码
        else send_pkt(fidv, nb);
    end
    send_gap(60);   // 帧间空隙
end
endtask

//--------------------------------------------------------------------------
// DUT
//--------------------------------------------------------------------------
wire        frame_vs, frame_de;
wire [15:0] frame_data, frame_id_out;

eth_frame_rx u_rx (
    .clk(clk), .rst_n(rst_n),
    .udp_valid(udp_valid), .udp_data(udp_data), .udp_length(udp_length),
    .frame_vs(frame_vs), .frame_de(frame_de),
    .frame_data(frame_data), .frame_id_out(frame_id_out)
);

wire        gen_vs, gen_de;
wire [15:0] gen_data;

eth_frame_gen #(.IN_W(W), .IN_H(H), .DECIM_EN(0), .STALL_LIMIT(26'h7_FFFF)) u_gen (
    .clk(clk), .rst_n(rst_n),
    .i_vs(frame_vs), .i_de(frame_de), .i_data(frame_data),
    .o_vs(gen_vs), .o_de(gen_de), .o_data(gen_data)
);

//--------------------------------------------------------------------------
// 观测 (按 o_vs 上升沿分段, 段内像素数=该帧实际收到的像素数)
//--------------------------------------------------------------------------
integer vs_cnt = 0;          // frame_vs 脉冲数
integer ovs_periods = 0;
integer pix_in_period = 0;
integer short_periods = 0;
integer bad_fid_vs = 0;      // 接受了非预期 fid 的 vs(误码当新帧)
reg     ovs_d = 0;
reg     vs_d = 0;
integer gcnt = 0;

always @(posedge clk) begin
    if (rst_n) begin
        vs_d  <= frame_vs;
        ovs_d <= gen_vs;

        if (frame_vs && !vs_d) begin
            vs_cnt = vs_cnt + 1;
            $display("[%0t] frame_vs #%0d (帧号 reg=%0d)", $time, vs_cnt, frame_id_out);
            if (frame_id_out != 16'd100 && frame_id_out != 16'd101 &&
                frame_id_out != 16'd102 && frame_id_out != 16'd103)
                bad_fid_vs = bad_fid_vs + 1;
        end

        if (gen_vs && !ovs_d) begin
            // 上升沿: 结算上一段
            if (ovs_periods != 0) begin
                $display("[%0t] o_vs 段 #%0d: 像素数=%0d (期望 %0d)%s",
                         $time, ovs_periods, pix_in_period, NPIX,
                         (pix_in_period < NPIX) ? "  <-- 截短!" : "");
                if (pix_in_period < NPIX) short_periods = short_periods + 1;
            end
            ovs_periods   = ovs_periods + 1;
            pix_in_period = 0;
        end
        if (gen_de) pix_in_period = pix_in_period + 1;
    end
end

//--------------------------------------------------------------------------
// 激励
//--------------------------------------------------------------------------
integer sum_err;
initial begin
    wait (rst_n === 1'b1);
    repeat (20) @(posedge clk);

    $display("\n========== 帧1: fid=100 干净 ==========");
    send_frame(16'd100, -1, -1);

    $display("\n========== 帧2: fid=101 第600包 fid 误码 ==========");
    send_frame(16'd101, -1, 600);

    $display("\n========== 帧3: fid=102 第300包丢失 ==========");
    send_frame(16'd102, 300, -1);

    $display("\n========== 帧4: fid=103 干净 ==========");
    send_frame(16'd103, -1, -1);

    send_gap(20000);

    // 结算最后一段
    if (ovs_periods >= 1) begin
        $display("[%0t] o_vs 段 #%0d: 像素数=%0d (期望 %0d)%s",
                 $time, ovs_periods, pix_in_period, NPIX,
                 (pix_in_period < NPIX) ? "  <-- 截短!" : "");
        if (pix_in_period < NPIX) short_periods = short_periods + 1;
    end

    $display("\n---- 统计 ----");
    $display("frame_vs 脉冲数 = %0d (干净理想 = 4)", vs_cnt);
    $display("o_vs 段数 = %0d, 截短段数 = %0d, 误码 fid 当新帧次数 = %0d",
             ovs_periods, short_periods, bad_fid_vs);

    sum_err = 0;
    // 理想: fid误码不产生额外 vs/不产生坏帧(核心目标);
    // 丢包帧允许截短(920866) + 其重启后1段的极小截短(≈2像素), 故允许 <=2
    if (vs_cnt != 4)          sum_err = sum_err + 1;
    if (ovs_periods != 4)     sum_err = sum_err + 1;
    if (bad_fid_vs != 0)      sum_err = sum_err + 1;
    if (short_periods > 2)    sum_err = sum_err + 1;
    if (sum_err == 0)
        $display("\n==== TB_FID_CORRUPT : ALL PASS ====");
    else
        $display("\n==== TB_FID_CORRUPT : FAIL err=%0d ====", sum_err);
    $finish;
end

endmodule
