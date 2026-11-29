module ik_out(
    input wire clk, // clock
    input wire rst_n, // active low reset (async)
    input wire post, // signal to process packet
    input wire clear_hist, // forget the previous output (so as to not rate limit next post)
    input wire [95:0] q_left_raw, // raw joint angles for left leg
    input wire [95:0] q_right_raw, // raw joint angles for right leg (in left leg frame)
    input wire [383:0] jlim, // joint limits (12x 32-bit), upper 16 bits are upper limit, lower 16 bits are lower limit
    input wire [15:0] dq_max, // maximum rate of change for joint angles
    output reg [191:0] q_out, // output joint angles
    output reg limit_hit, // signal if we hit joint limit
    output reg rate_hit // signal if we hit joint rate of change limit
);
    reg prev_valid; // signal if q_out is valid
    wire [11:0] clamped_j; // joint angle was clamped (1 bit per joint)
    wire [11:0] rated_up_j; // joint angle increase was rate limited (1 bit per joint)
    wire [11:0] rated_down_j; // joint angle decrease was rate limited (1 bit per joint)
    wire [191:0] q_next; // next set of angles

    genvar j;
    generate
        for (j = 0; j < 12; j = j + 1) begin : g_j
            wire signed [15:0] r16; // raw angle
            wire neg; // signal to negate current joint
            wire signed [16:0] raw; // raw angle, negated if needed
            wire signed [15:0] low; // min angle
            wire signed [15:0] high; // max angle
            wire signed [16:0] t1; // angle with low clamp
            wire signed [16:0] c; // angle with high clamp
            wire signed [15:0] pv; // previous angle
            wire signed [17:0] d; // requested change
            wire signed [16:0] dq; // maximum change
            wire up; // rate limit up
            wire down; // rate limit down
            wire signed [17:0] v; // final joint angle
            if (j < 6) begin : g_left
                assign r16 = q_left_raw[16 * j +: 16];
            end
            else begin : g_right
                assign r16 = q_right_raw[16 * (j - 6) +: 16];
            end
            assign neg = (j == 6 || j == 7 || j == 10);
            assign raw = neg ? -{r16[15], r16} : {r16[15], r16};
            assign low = jlim[32 * j +: 16];
            assign high = jlim[32 * j + 16 +: 16];
            assign t1 = (raw < low) ? low : raw;
            assign c = (t1 > high) ? high : t1;
            assign pv = q_out[16 * j +: 16];
            assign d = c - pv;
            assign dq = {1'b0, dq_max};
            assign up = prev_valid && d > dq;
            assign down = prev_valid && d < -dq;
            assign v = up ? pv + dq :
                       down ? pv - dq :
                       c;
            assign q_next[16 * j +: 16] = v[15:0];
            assign clamped_j[j] = c != raw;
            assign rated_up_j[j] = up;
            assign rated_down_j[j] = down;
        end
    endgenerate

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q_out <= 192'd0;
            prev_valid <= 1'b0;
            limit_hit <= 1'b0;
            rate_hit <= 1'b0;
        end
        else begin
            limit_hit <= 1'b0;
            rate_hit <= 1'b0;
            if (clear_hist) begin
                prev_valid <= 1'b0;
            end
            if (post) begin
                q_out <= q_next;
                prev_valid <= 1'b1;
                limit_hit <= |clamped_j;
                rate_hit <= |(rated_up_j | rated_down_j);
            end
        end
    end
endmodule