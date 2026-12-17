`timescale 1ns/1ps
//==============================================================================
// tb_rgmii_cal: RGMII 接收延时自动标定 闭环仿真
//  行为眼图模型: 当前 tap 落在"眼"(good_c ± good_w) 内 -> 产生接收字节,
//  越靠中心字节概率越高; 眼外 -> 不产生字节 + 产生误码(越远越多)。
//  场景:
//    A) 开机标定: 眼 [96,160]      -> 应锁定且 tap 落窗内、近中心
//    B) 漂移    : 眼移到 [200,248] -> 误码触发监控 -> 自动重标定到新眼
//    C) 无流量+误码 -> 重标定找不到 -> 回退默认 tap(247) 且 unlocked
//    D) 恢复流量 -> 重试后重新锁定
//==============================================================================
module tb_rgmii_cal;

// ---- 时钟/复位 ----
reg clk = 0;
always #4 clk = ~clk;          // 125MHz
reg rst_n = 0;

// ---- 眼图模型控制 ----
reg [7:0] good_c = 8'd128;
reg [7:0] good_w = 8'd32;
reg       traffic = 1'b0;
reg       force_err = 1'b0;

// ---- 模型信号(须在 DUT 前声明, 避免隐式网重复声明) ----
reg        byte_vld = 0;
reg        rx_err   = 0;
integer    rnd;
integer    pe;

// ---- DUT ----
wire [7:0] tap;
wire       en, locked;
rgmii_rx_cal #(
    .TAP_MAX   (8'd248),
    .DWELL     (24'd200),
    .MONITOR   (24'd400),
    .RETRY     (24'd600),
    .MIN_BYTES (32'd50),
    .MAX_ERR   (16'd0),
    .MON_ERR   (16'd4),
    .DEF_TAP   (8'd247)
) dut (
    .clk(clk), .rst_n(rst_n),
    .i_byte_vld(byte_vld), .i_rx_err(rx_err),
    .o_delay(tap), .o_delay_en(en), .o_locked(locked)
);

// ---- 行为眼图模型 ----
wire [7:0] tapdist = (tap > good_c) ? (tap - good_c) : (good_c - tap);

always @(posedge clk) begin
    byte_vld <= 1'b0;
    rx_err   <= 1'b0;
    rnd = $urandom % 1000;
    if (force_err) begin
        // 测试强制: 只出误码、不出字节(模拟"无流量且链路有干扰")
        if (rnd < 500) rx_err <= 1'b1;
    end else if (traffic && (tapdist <= good_w)) begin
        // 眼内: 产生字节, 越靠中心概率越高 (中心≈1000‰)
        if (rnd < (1000 * (good_w + 1 - tapdist)) / (good_w + 1))
            byte_vld <= 1'b1;
    end else if (tapdist > good_w) begin
        // 眼外: 误码, 越远越多 (上限 500‰)
        if (traffic) begin
            pe = (tapdist - good_w) * 32;
            if (pe > 500) pe = 500;
            if (rnd < pe) rx_err <= 1'b1;
        end
    end
end

// ---- 锁定事件打印 ----
reg locked_d = 0;
always @(posedge clk) begin
    locked_d <= locked;
    if (locked && !locked_d) $display("  [LOCK]   tap=%0d", tap);
    if (!locked && locked_d) $display("  [UNLOCK] tap=%0d", tap);
end

// ---- 结果统计 ----
integer err_cnt = 0;
integer ok_cnt  = 0;

task wait_locked;
    input integer timeout;
    integer t;
    begin
        t = 0;
        while (t < timeout && !locked) begin
            @(posedge clk); t = t + 1;
        end
    end
endtask

task wait_unlocked_and_def;
    input integer timeout;
    integer t;
    begin
        t = 0;
        while (t < timeout && locked) begin @(posedge clk); t = t + 1; end
        t = 0;
        while (t < timeout && !((tap == 8'd247) && !locked)) begin
            @(posedge clk); t = t + 1;
        end
    end
endtask

// 等"已锁定且 tap 落在 [lo, hi]"
task wait_lock_in;
    input integer timeout;
    input [7:0]   lo, hi;
    integer t;
    begin
        t = 0;
        while (t < timeout && !(locked && (tap >= lo) && (tap <= hi))) begin
            @(posedge clk); t = t + 1;
        end
    end
endtask

initial begin
    rst_n = 0;
    repeat (20) @(posedge clk);
    rst_n = 1;

    // ---------- A) 开机标定: 眼 [96,160] ----------
    good_c = 8'd128; good_w = 8'd32; traffic = 1; force_err = 0;
    wait_locked(500_000);
    if (locked && (tap >= 8'd96) && (tap <= 8'd160)) begin
        $display("[A-OK]   开机标定锁定 tap=%0d (眼 [96,160])", tap);
        ok_cnt = ok_cnt + 1;
    end else begin
        $display("[A-FAIL] 开机标定: locked=%b tap=%0d", locked, tap);
        err_cnt = err_cnt + 1;
    end

    // ---------- B) 漂移: 眼移到 [200,248] -> 自动重标定 ----------
    good_c = 8'd224; good_w = 8'd24;
    wait_lock_in(2_000_000, 8'd200, 8'd248);   // 等重标定后锁定在新眼内
    if (locked && (tap >= 8'd200) && (tap <= 8'd248)) begin
        $display("[B-OK]   漂移重标定 tap=%0d (新眼 [200,248])", tap);
        ok_cnt = ok_cnt + 1;
    end else begin
        $display("[B-FAIL] 漂移重标定: locked=%b tap=%0d", locked, tap);
        err_cnt = err_cnt + 1;
    end

    // ---------- C) 无流量 + 误码 -> 回退默认 ----------
    traffic = 0; force_err = 1;
    wait_unlocked_and_def(3_000_000);
    if (!locked && (tap == 8'd247)) begin
        $display("[C-OK]   无流量标定失败 -> 回退默认 tap=247 (unlocked)");
        ok_cnt = ok_cnt + 1;
    end else begin
        $display("[C-FAIL] 无流量处理: locked=%b tap=%0d (期望 247/unlocked)", locked, tap);
        err_cnt = err_cnt + 1;
    end

    // ---------- D) 恢复流量 -> 重试后重新锁定 ----------
    good_c = 8'd128; good_w = 8'd32; traffic = 1; force_err = 0;
    wait_locked(3_000_000);
    if (locked && (tap >= 8'd96) && (tap <= 8'd160)) begin
        $display("[D-OK]   恢复后重新锁定 tap=%0d", tap);
        ok_cnt = ok_cnt + 1;
    end else begin
        $display("[D-FAIL] 恢复后重试: locked=%b tap=%0d", locked, tap);
        err_cnt = err_cnt + 1;
    end

    $display("\n---- 结果: OK=%0d FAIL=%0d ----", ok_cnt, err_cnt);
    if (err_cnt == 0) $display("\n==== TB_RGMII_CAL : ALL PASS ====");
    else              $display("\n==== TB_RGMII_CAL : FAIL ====");
    $finish;
end

endmodule
