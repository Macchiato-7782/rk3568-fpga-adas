//==============================================================================
// eth_frame_rx : UDP 字节流 -> 图像帧流 (vs 脉冲 / de / 16bit RGB565)
//------------------------------------------------------------------------------
// 包格式(每 UDP 包): [5A][5A][frame_id 高][frame_id 低] + 载荷
//   载荷 = RGB565 小端字节对; 同一帧的所有包重复同一个 frame_id
// 行为:
//   1) 包边界重同步: 每个包都以 [5A 5A fid_hi fid_lo] 开头, udp_valid 每出现
//      间隔即视为一个包结束, 回同步态逐包重新对齐(不会把包头当像素)
//   2) frame_id 与上一包不同(或首个包) = 新帧 -> frame_vs 脉冲(高 8 拍)
//   3) 载荷按 16bit 小端输出, de 与数据同拍
//   4) 断流看门狗: 帧中途长时间无数据 -> 回同步态, 防脏帧
//------------------------------------------------------------------------------
// 修订说明:
//   旧版只在空闲态识别 5A5A, 进入载荷后就不再识别包头。一帧 1253 个 UDP 包,
//   从第 2 个包开始包头会被当成像素数据(仿真已复现 pix736=0x5A5A)。
//   本版改为"每包都重同步", 并用 frame_id 变化判定新帧。
//   注意: eth_frame_rx 输出的是帧起始脉冲, 不能直接喂 cam_wr_chan(它按整帧高
//   电平 vsync 判 EOF), 需经 eth_frame_gen 整形为整帧 vsync。
//==============================================================================
`timescale 1ns / 1ps
module eth_frame_rx(
    input            clk/*synthesis PAP_MARK_DEBUG="1"*/,          // 125MHz (rgmii_clk 域)
    input            rst_n,        // 以太网域复位(PLL lock)

    input            udp_valid,    // UDP 载荷字节有效
    input  [7:0]     udp_data,     // UDP 载荷字节
    input  [15:0]    udp_length,   // 本包 UDP 载荷长度(含 4B 帧头)

    output reg       frame_vs/*synthesis PAP_MARK_DEBUG="1"*/,     // 新帧脉冲: 高 8 拍
    output reg       frame_de/*synthesis PAP_MARK_DEBUG="1"*/,     // 像素有效(与 frame_data 同拍)
    output reg [15:0] frame_data/*synthesis PAP_MARK_DEBUG="1"*/,  // RGB565(小端组合)
    output reg [15:0] frame_id_out/*synthesis PAP_MARK_DEBUG="1"*/ // 调试: 当前帧号
);

localparam ST_SYNC = 3'd0;  // 等本包第 1 个 5A
localparam ST_S1   = 3'd1;  // 等本包第 2 个 5A
localparam ST_IDH  = 3'd2;  // 帧号高字节
localparam ST_IDL  = 3'd3;  // 帧号低字节 -> 新帧判定
localparam ST_LO   = 3'd4;  // 载荷低字节
localparam ST_HI   = 3'd5;  // 载荷高字节 -> 输出像素

localparam VS_HOLD   = 8'd8;            // vs 保持拍数
localparam WD_LIMIT  = 28'h4B0_0000;    // 断流看门狗 ~0.63s @125MHz
localparam RESYNC_N  = 8'd8;            // 连续 N 个包同值异常 fid -> 判漏帧重同步

reg [2:0]  state;
reg [7:0]  fid_hi_r;        // 本包 frame_id 高字节
reg [15:0] last_fid;        // 当前已确认帧的 frame_id
reg        fid_valid;       // last_fid 是否已初始化
reg [15:0] unexp_fid;       // 连续出现的非预期 fid
reg [7:0]  unexp_cnt;       // 非预期 fid 连续包数
reg [7:0]  lo_byte;
reg [7:0]  vs_cnt;
reg [27:0] wd_cnt;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state        <= ST_SYNC;
        fid_hi_r     <= 8'd0;
        last_fid     <= 16'd0;
        fid_valid    <= 1'b0;
        unexp_fid    <= 16'd0;
        unexp_cnt    <= 8'd0;
        lo_byte      <= 8'd0;
        vs_cnt       <= 8'd0;
        wd_cnt       <= 28'd0;
        frame_vs     <= 1'b0;
        frame_de     <= 1'b0;
        frame_data   <= 16'd0;
        frame_id_out <= 16'd0;
    end else begin
        frame_vs <= 1'b0;
        frame_de <= 1'b0;

        // 断流看门狗: 非同步态长时间无数据 -> 回同步态(防倒了一半的脏帧)
        if (!udp_valid && state != ST_SYNC) begin
            if (wd_cnt >= WD_LIMIT) begin
                state  <= ST_SYNC;
                wd_cnt <= 28'd0;
            end else begin
                wd_cnt <= wd_cnt + 1'b1;
            end
        end else begin
            wd_cnt <= 28'd0;
        end

        // vs 保持窗口
        if (vs_cnt != 8'd0) begin
            frame_vs <= 1'b1;
            vs_cnt   <= vs_cnt - 1'b1;
        end

        case (state)
        ST_SYNC: begin
            if (udp_valid && udp_data == 8'h5A)
                state <= ST_S1;
        end
        ST_S1: begin
            if (!udp_valid)
                state <= ST_SYNC;                       // 包(头)结束
            else if (udp_data == 8'h5A)
                state <= ST_IDH;
            else
                state <= ST_SYNC;
        end
        ST_IDH: begin
            if (!udp_valid)
                state <= ST_SYNC;
            else begin
                fid_hi_r <= udp_data;
                state    <= ST_IDL;
            end
        end
        ST_IDL: begin
            if (!udp_valid)
                state <= ST_SYNC;
            else begin
                // 新帧判定(抗误码): 只认 "fid = 当前帧号+1"(16bit 回绕) 的严格递增;
                // 乱值 fid 一律当链路误码忽略(不当新帧), 漏帧时连续 RESYNC_N 个包
                // 同值才强制重同步, 避免单包误码把整帧"腰斩"
                if (!fid_valid) begin
                    last_fid     <= {fid_hi_r, udp_data};
                    fid_valid    <= 1'b1;
                    frame_id_out <= {fid_hi_r, udp_data};
                    vs_cnt       <= VS_HOLD;
                    unexp_cnt    <= 8'd0;
                end else if ({fid_hi_r, udp_data} == last_fid) begin
                    unexp_cnt <= 8'd0;
                end else if ({fid_hi_r, udp_data} == last_fid + 16'd1) begin
                    last_fid     <= {fid_hi_r, udp_data};
                    frame_id_out <= {fid_hi_r, udp_data};
                    vs_cnt       <= VS_HOLD;
                    unexp_cnt    <= 8'd0;
                end else begin
                    if ((unexp_cnt != 8'd0) && ({fid_hi_r, udp_data} == unexp_fid)) begin
                        if (unexp_cnt >= RESYNC_N - 8'd1) begin
                            last_fid     <= {fid_hi_r, udp_data};
                            frame_id_out <= {fid_hi_r, udp_data};
                            vs_cnt       <= VS_HOLD;
                            unexp_cnt    <= 8'd0;
                        end else begin
                            unexp_cnt <= unexp_cnt + 1'b1;
                        end
                    end else begin
                        unexp_fid <= {fid_hi_r, udp_data};
                        unexp_cnt <= 8'd1;
                    end
                end
                state <= ST_LO;
            end
        end
        ST_LO: begin
            if (!udp_valid)
                state <= ST_SYNC;                       // 包结束 -> 下一个包头
            else begin
                lo_byte <= udp_data;
                state   <= ST_HI;
            end
        end
        ST_HI: begin
            if (!udp_valid)
                state <= ST_SYNC;                       // 包在半个像素处结束(容错)
            else begin
                frame_data <= {udp_data, lo_byte};
                frame_de   <= 1'b1;
                state      <= ST_LO;
            end
        end
        default: state <= ST_SYNC;
        endcase
    end
end

endmodule
