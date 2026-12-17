`timescale 1ns / 1ps
//==============================================================================
// rgmii_rx_cal : RGMII 接收延时自动标定 (在线扫 IDELAY tap, 自动找眼图中心)
//------------------------------------------------------------------------------
//  背景: RGMII RX 采样点 = IDELAY tap + 布局布线共同决定; 不同比特流/上电状态
//        最优 tap 不同, 手动逐个重编扫描费时。本模块开机自动标定:
//    S_WAIT  : 默认 tap 预热 (链路/PHY 稳定)
//    S_COARSE: tap 0→TAP_MAX 步长8, 每档停 DWELL 拍, 统计(收到字节/误码)
//              合格 = 字节 >= MIN_BYTES 且 误码 <= MAX_ERR; 记录首/末合格 tap
//    S_FINE  : [first-8, last+8] 内步长1 细扫, 取"零误码且字节最多"的 tap
//              并列时取靠近区间中心的 -> 即眼图中心
//    S_LOCK  : 锁存最优 tap, 每 MONITOR 窗查误码; 超 MON_ERR 则自动重标定
//    S_RETRY : 整轮扫描全无合格点(通常=PC 没推流) -> 回退默认 tap, 每 RETRY 重试
//  判据说明:
//    - 只有"采样正确"才会有 udp_rec_data_valid 字节; 采样错=收不到字节
//    - mac_rx_error 在数据/控制异或解码错时脉冲; 眼图边缘误码多
//    - 因此"字节够多 + 零误码"的连续区间就是有效采样窗口
//  输出 o_delay 为二进制 tap, 由 rgmii_interface 转灰度码后送 IDELAY(在线无毛刺)
//==============================================================================
module rgmii_rx_cal #(
    parameter [7:0]  TAP_MAX   = 8'd248,
    parameter [31:0] DWELL     = 32'd6_250_000,    // ~50ms @125MHz
    parameter [31:0] MONITOR   = 32'd125_000_000,  // ~1s @125MHz
    parameter [31:0] RETRY     = 32'd500_000_000,  // ~4s @125MHz
    parameter [31:0] MIN_BYTES = 32'd200_000,      // 单档最少收到的字节数(判有流量且采样对)
    parameter [15:0] MAX_ERR   = 16'd3,            // 粗扫单档允许误码上限(抗偶发毛刺)
    parameter [15:0] FINE_MAX_ERR = 16'd2,         // 细扫合格误码上限
    parameter [15:0] MON_ERR   = 16'd8,            // 监控窗误码超限 -> 重标定
    parameter [7:0]  LOCK_CD   = 8'd3,             // 锁定后冷却窗数(防重标定风暴)
    parameter [7:0]  DEF_TAP   = 8'd247            // 兜底默认 tap
)(
    input  wire        clk,          // rgmii_clk 125MHz
    input  wire        rst_n,        // eth_rstn (GPLL 锁定)
    input  wire        i_byte_vld,   // udp_rec_data_valid (每字节 1 拍)
    input  wire        i_rx_err,     // mac_rx_error
    output reg  [7:0]  o_delay,      // 当前 tap (二进制)
    output reg         o_delay_en,   // 1 = 动态值生效
    output reg         o_locked      // 1 = 已锁定最优 tap
);

localparam S_WAIT   = 3'd0,
           S_COARSE = 3'd1,
           S_FINE   = 3'd2,
           S_LOCK   = 3'd3,
           S_RETRY  = 3'd4;

reg [2:0]  st;
reg [31:0] tcnt;
reg [31:0] byte_cnt;
reg [15:0] err_cnt;         // 饱和计数, 防溢出误判
reg [7:0]  sweep_tap;
reg [7:0]  first_good, last_good;
reg        found_good;
reg [7:0]  fine_lo, fine_hi;
reg [7:0]  best_tap;
reg [31:0] best_bytes;
reg [15:0] best_err;
reg [7:0]  lock_cd;         // 锁定后已过的监控窗数

wire [8:0] tap_next = {1'b0, sweep_tap} + 9'd8;
wire [7:0] fine_center = (fine_lo + fine_hi) >> 1;

// 与中心距离(|a-b|)
function [7:0] adist;
    input [7:0] a, b;
    begin
        adist = (a > b) ? (a - b) : (b - a);
    end
endfunction

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        st         <= S_WAIT;
        tcnt       <= 32'd0;
        byte_cnt   <= 32'd0;
        err_cnt    <= 16'd0;
        sweep_tap  <= 8'd0;
        first_good <= 8'd0;
        last_good  <= 8'd0;
        found_good <= 1'b0;
        fine_lo    <= 8'd0;
        fine_hi    <= 8'd0;
        best_tap   <= DEF_TAP;
        best_bytes <= 32'd0;
        best_err   <= 16'hFFFF;
        lock_cd    <= 8'd0;
        o_delay    <= DEF_TAP;
        o_delay_en <= 1'b1;
        o_locked   <= 1'b0;
    end else begin
        // ---- 统计 ----
        if (i_byte_vld) byte_cnt <= byte_cnt + 1'b1;
        if (i_rx_err && (err_cnt != 16'hFFFF)) err_cnt <= err_cnt + 1'b1;
        tcnt <= tcnt + 1'b1;

        case (st)
        //------------------------------------------------------------------
        S_WAIT: begin
            o_delay <= DEF_TAP;
            if (tcnt >= DWELL) begin
                tcnt       <= 32'd0;
                byte_cnt   <= 32'd0;
                err_cnt    <= 16'd0;
                sweep_tap  <= 8'd0;
                found_good <= 1'b0;
                best_tap   <= 8'd0;
                best_bytes <= 32'd0;
                best_err   <= 16'hFFFF;
                o_delay    <= 8'd0;
                st         <= S_COARSE;
            end
        end
        //------------------------------------------------------------------
        S_COARSE: begin
            if (tcnt >= DWELL) begin
                tcnt <= 32'd0;
                if ((byte_cnt >= MIN_BYTES) && (err_cnt <= MAX_ERR)) begin
                    if (!found_good) first_good <= sweep_tap;
                    last_good  <= sweep_tap;
                    found_good <= 1'b1;
                end
                byte_cnt <= 32'd0;
                err_cnt  <= 16'd0;

                if (tap_next > {1'b0, TAP_MAX}) begin
                    // 粗扫结束
                    if (found_good) begin
                        fine_lo   <= (first_good > 8'd8) ? (first_good - 8'd8) : 8'd0;
                        fine_hi   <= (last_good + 8'd8 < TAP_MAX) ? (last_good + 8'd8) : TAP_MAX;
                        sweep_tap <= (first_good > 8'd8) ? (first_good - 8'd8) : 8'd0;
                        o_delay   <= (first_good > 8'd8) ? (first_good - 8'd8) : 8'd0;
                        st        <= S_FINE;
                    end else begin
                        o_delay <= DEF_TAP;   // 无流量/全不合格: 回退默认
                        st      <= S_RETRY;
                    end
                end else begin
                    sweep_tap <= tap_next[7:0];
                    o_delay   <= tap_next[7:0];
                end
            end
        end
        //------------------------------------------------------------------
        S_FINE: begin
            if (tcnt >= DWELL) begin
                tcnt <= 32'd0;
                if ((err_cnt <= FINE_MAX_ERR) && (byte_cnt >= MIN_BYTES)) begin
                    if ((err_cnt < best_err) ||
                        ((err_cnt == best_err) && (byte_cnt > best_bytes)) ||
                        ((err_cnt == best_err) && (byte_cnt == best_bytes) &&
                         (adist(sweep_tap, fine_center) < adist(best_tap, fine_center)))) begin
                        best_err   <= err_cnt;
                        best_bytes <= byte_cnt;
                        best_tap   <= sweep_tap;
                    end
                end
                byte_cnt <= 32'd0;
                err_cnt  <= 16'd0;

                if (sweep_tap >= fine_hi) begin
                    if (best_bytes != 32'd0) begin
                        o_delay  <= best_tap;
                        o_locked <= 1'b1;
                        lock_cd  <= 8'd0;            // 冷却期从锁定时刻起算
                    end else begin
                        o_delay  <= fine_center;     // 细扫也没找到: 兜个中心值
                        o_locked <= 1'b0;
                        lock_cd  <= LOCK_CD;         // 未锁上: 允许尽快重标
                    end
                    st <= S_LOCK;
                end else begin
                    sweep_tap <= sweep_tap + 8'd1;
                    o_delay   <= sweep_tap + 8'd1;
                end
            end
        end
        //------------------------------------------------------------------
        S_LOCK: begin
            if (tcnt >= MONITOR) begin
                tcnt <= 32'd0;
                byte_cnt <= 32'd0;
                if (lock_cd < LOCK_CD) lock_cd <= lock_cd + 1'b1;
                if ((err_cnt > MON_ERR) && (lock_cd >= LOCK_CD)) begin
                    // 误码超限且过了冷却期(温漂/干扰/上电变化) -> 重新标定
                    o_locked   <= 1'b0;
                    err_cnt    <= 16'd0;
                    sweep_tap  <= 8'd0;
                    found_good <= 1'b0;
                    best_bytes <= 32'd0;
                    best_err   <= 16'hFFFF;
                    best_tap   <= 8'd0;
                    o_delay    <= 8'd0;
                    st         <= S_COARSE;
                end else begin
                    err_cnt <= 16'd0;
                end
            end
        end
        //------------------------------------------------------------------
        S_RETRY: begin
            if (tcnt >= RETRY) begin
                tcnt       <= 32'd0;
                byte_cnt   <= 32'd0;
                err_cnt    <= 16'd0;
                sweep_tap  <= 8'd0;
                found_good <= 1'b0;
                best_bytes <= 32'd0;
                best_err   <= 16'hFFFF;
                best_tap   <= 8'd0;
                o_delay    <= 8'd0;
                st         <= S_COARSE;
            end
        end
        //------------------------------------------------------------------
        default: st <= S_WAIT;
        endcase
    end
end

endmodule
