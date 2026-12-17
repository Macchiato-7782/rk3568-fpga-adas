module btn_ctrl #(
    parameter CLK_DIV    = 42000,
    parameter DEB_CNT    = 20,
    parameter DIR_CNT    = 2000,
    parameter FRM_CNT    = 4000
) (
    input  wire clk,
    input  wire rst_n,
    input  wire key0,
    output wire key0_step,
    output reg  key0_dir,
    output reg  [1:0] frame_mode
);

reg [15:0] tick_cnt;
wire       tick_1ms;
reg [15:0] hold_cnt;
reg        step_r;
reg        dir_changed_r;

assign tick_1ms  = (tick_cnt == CLK_DIV - 1);
assign key0_step = step_r;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        tick_cnt      <= 16'd0;
        hold_cnt      <= 16'd0;
        step_r        <= 1'b0;
        key0_dir      <= 1'b0;
        dir_changed_r <= 1'b0;
        frame_mode    <= 2'd2;
    end else begin
        step_r <= 1'b0;

        if (tick_cnt == CLK_DIV - 1) begin
            tick_cnt <= 16'd0;

            if (key0 == 1'b0) begin
                if (hold_cnt < 16'hFFFF)
                    hold_cnt <= hold_cnt + 1'b1;
            end else begin
                if (hold_cnt >= DEB_CNT && hold_cnt < DIR_CNT && !dir_changed_r)
                    step_r <= 1'b1;
                hold_cnt      <= 16'd0;
                dir_changed_r <= 1'b0;
            end

            if (key0 == 1'b0 && hold_cnt == DIR_CNT - 1) begin
                key0_dir      <= ~key0_dir;
                dir_changed_r <= 1'b1;
            end

            if (key0 == 1'b0 && hold_cnt == FRM_CNT - 1) begin
                frame_mode <= frame_mode + 1'b1;
            end

        end else begin
            tick_cnt <= tick_cnt + 1'b1;
        end
    end
end

endmodule
