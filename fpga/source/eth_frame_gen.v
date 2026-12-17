//==============================================================================
// eth_frame_gen : 帧起始脉冲 -> 整帧 vsync (相机式接口), 可选 2x 降采样
//------------------------------------------------------------------------------
// 为什么需要它:
//   eth_frame_rx 输出的是"帧起始脉冲"(高 8 拍), 而 cam_wr_chan 需要"整帧高电平
//   的 vsync"(它在 axi 时钟域采样下降沿判 EOF)。本模块把脉冲拉成整帧 vsync。
// 行为:
//   1) i_vs 上升沿 = 新帧开始 -> o_vs 拉高, 行列清零
//      注意: i_vs 脉冲与帧首像素同拍到, 因此"新帧那一拍的像素"必须同时处理,
//      否则会少 1 像素(整幅左移 1 列)。本版用组合"当前坐标"解决。
//   2) 输入像素按 i_de 计数: 每 IN_W 个换行, 共 IN_H 行
//   3) 输出:  DECIM_EN=0 -> 全幅输出
//             DECIM_EN=1 -> 2x 降采样(取偶行偶列)
//   4) 整帧计满 -> o_vs 拉低(帧尾下降沿, 供 cam_wr_chan 判 EOF)
//   5) 帧中途断流超过 STALL_LIMIT 拍 -> 强制收尾(vs 拉低), 防卡死
//      ★ 阈值必须远大于发送端(PC/软件)的中途抖动, 否则会把帧"腰斩":
//        真机实测发送端中途卡顿可达 ~1.3ms, 旧值 524us 导致几乎每帧被腰斩
//        (前半帧写进缓冲, 下半屏残留旧帧 -> "上一帧/下一帧混帧")
//   6) 上一帧未收尾就来新帧 -> 空档 RESTART_GAP 拍收尾后重启
// 说明: o_de/o_data 相对 i_de/i_data 延迟 1 拍, 两者同拍对齐
//==============================================================================
`timescale 1ns / 1ps
module eth_frame_gen #(
    parameter IN_W        = 1280,
    parameter IN_H        = 720,
    parameter DECIM_EN    = 0,              // 0=全幅, 1=2x降采样
    parameter STALL_LIMIT = 26'h7_FFFF,     // 帧中途断流阈值(~4.2ms @125MHz; 介于发送抖动1.3ms与帧间空隙40ms之间)
    parameter RESTART_GAP = 4'd4            // 强制收尾后的空档拍数
)(
    input  wire        clk/*synthesis PAP_MARK_DEBUG="1"*/,
    input  wire        rst_n,

    input  wire        i_vs/*synthesis PAP_MARK_DEBUG="1"*/,    // 新帧脉冲(来自 eth_frame_rx)
    input  wire        i_de/*synthesis PAP_MARK_DEBUG="1"*/,
    input  wire [15:0] i_data/*synthesis PAP_MARK_DEBUG="1"*/,

    output reg         o_vs/*synthesis PAP_MARK_DEBUG="1"*/,    // 整帧 vsync
    output reg         o_de/*synthesis PAP_MARK_DEBUG="1"*/,    // 输出像素有效
    output reg  [15:0] o_data/*synthesis PAP_MARK_DEBUG="1"*/   // 输出像素
);

reg        i_vs_d;
reg [11:0] col;         // 输入列 0..IN_W-1
reg [11:0] row;         // 输入行 0..IN_H-1
reg [25:0] stall_cnt;
reg [3:0]  restart_cnt;

wire new_frame  = i_vs & ~i_vs_d;
wire rst_case   = new_frame & o_vs;         // 上一帧未收尾就来新帧
wire gap_case   = (restart_cnt != 4'd0);    // 强制收尾后的空档期

// 本拍像素在帧内的坐标: new_frame 那一拍视为 (0,0)
wire        pix_now = (o_vs | new_frame) & i_de & ~gap_case & ~rst_case;
wire [11:0] col_now = new_frame ? 12'd0 : col;
wire [11:0] row_now = new_frame ? 12'd0 : row;

wire        sel_now  = (DECIM_EN == 0) ? 1'b1 : (~col_now[0] & ~row_now[0]);
wire        out_now  = pix_now & sel_now;
wire        last_now = pix_now & (col_now == IN_W-1) & (row_now == IN_H-1);

wire [11:0] col_nxt = pix_now ? ((col_now == IN_W-1) ? 12'd0 : col_now + 1'b1) : col_now;
wire [11:0] row_nxt = pix_now ? ((col_now == IN_W-1) ? ((row_now == IN_H-1) ? 12'd0 : row_now + 1'b1) : row_now) : row_now;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        i_vs_d      <= 1'b0;
        col         <= 12'd0;
        row         <= 12'd0;
        stall_cnt   <= 26'd0;
        restart_cnt <= 4'd0;
        o_vs        <= 1'b0;
        o_de        <= 1'b0;
        o_data      <= 16'd0;
    end else begin
        i_vs_d <= i_vs;
        o_de   <= out_now;
        if (out_now)
            o_data <= i_data;

        // 帧中途断流计数(仅在帧运行且无空档时计)
        if (i_de || !o_vs || gap_case || rst_case)
            stall_cnt <= 16'd0;
        else if (stall_cnt != 26'h3FF_FFFF)
            stall_cnt <= stall_cnt + 1'b1;

        if (new_frame) begin
            if (o_vs) begin
                // 上一帧没收尾: 拉低收尾, 空档后重启
                o_vs        <= 1'b0;
                col         <= 12'd0;
                row         <= 12'd0;
                restart_cnt <= RESTART_GAP;
            end else begin
                o_vs  <= 1'b1;
                col   <= col_nxt;
                row   <= row_nxt;
            end
        end else if (gap_case) begin
            restart_cnt <= restart_cnt - 1'b1;
            if (restart_cnt == 4'd1)
                o_vs <= 1'b1;
        end else if (o_vs) begin
            col <= col_nxt;
            row <= row_nxt;
            if (last_now) begin
                o_vs <= 1'b0;                   // 整帧结束
            end else if (!i_de && (stall_cnt >= STALL_LIMIT)) begin
                o_vs <= 1'b0;                   // 中途断流 -> 强制收尾
                col  <= 12'd0;
                row  <= 12'd0;
            end
        end
    end
end

endmodule
