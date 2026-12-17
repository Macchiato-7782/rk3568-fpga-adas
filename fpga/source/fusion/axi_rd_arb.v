`timescale 1ns / 1ps
//==============================================================================
// axi_rd_arb : 2 主 1 从的简单 AXI 读仲裁 (一次一个突发, round-robin)
//   授权后把主口 ar* 透传到从口; 从口 r* 回送给被授权主口; rlast 后释放
//   前提: 两个主口都"一次只发一个突发、等 rlast"(与 ddr_frame_rd 的 r_pend 一致)
//==============================================================================
module axi_rd_arb #(
    parameter C_ADDR_W = 28
)(
    input  wire                clk,
    input  wire                rst_n,

    // master 0 (DMA 读)
    input  wire [C_ADDR_W-1:0] m0_araddr,
    input  wire [3:0]          m0_arlen,
    input  wire                m0_arvalid,
    output wire                m0_arready,
    output wire [127:0]        m0_rdata,
    output wire                m0_rvalid,
    output wire                m0_rlast,

    // master 1 (融合取数)
    input  wire [C_ADDR_W-1:0] m1_araddr,
    input  wire [3:0]          m1_arlen,
    input  wire                m1_arvalid,
    output wire                m1_arready,
    output wire [127:0]        m1_rdata,
    output wire                m1_rvalid,
    output wire                m1_rlast,

    // slave (DDR)
    output wire [C_ADDR_W-1:0] s_araddr,
    output wire [3:0]          s_arlen,
    output wire                s_arvalid,
    input  wire                s_arready,
    input  wire [127:0]        s_rdata,
    input  wire                s_rvalid,
    input  wire                s_rlast
);

reg owner;   // 0=m0, 1=m1 (当前突发归属)
reg busy;    // 突发在途(授权 到 rlast)
reg rr;      // round-robin 记忆 (下次优先另一个)

wire pick0 = !busy && m0_arvalid && (!m1_arvalid || rr == 1'b0);
wire pick1 = !busy && m1_arvalid && (!m0_arvalid || rr == 1'b1);

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        owner <= 1'b0; busy <= 1'b0; rr <= 1'b0;
    end else if (!busy) begin
        if (pick0)      begin owner <= 1'b0; busy <= 1'b1; rr <= 1'b1; end
        else if (pick1) begin owner <= 1'b1; busy <= 1'b1; rr <= 1'b0; end
    end else if (s_rvalid && s_rlast) begin
        busy <= 1'b0;
    end
end

// ar 透传 (仅被授权主口)
assign s_araddr  = owner ? m1_araddr : m0_araddr;
assign s_arlen   = owner ? m1_arlen  : m0_arlen;
assign s_arvalid = busy && (owner ? m1_arvalid : m0_arvalid);

// 主口 arready: 从口接受时回给被授权主口
assign m0_arready = busy && !owner && s_arready;
assign m1_arready = busy &&  owner && s_arready;

// r 回送
assign m0_rdata  = s_rdata;
assign m0_rvalid = s_rvalid && !owner;
assign m0_rlast  = s_rlast  && !owner;
assign m1_rdata  = s_rdata;
assign m1_rvalid = s_rvalid &&  owner;
assign m1_rlast  = s_rlast  &&  owner;

endmodule
