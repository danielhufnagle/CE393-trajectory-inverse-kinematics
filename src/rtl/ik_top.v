`define I_IDLE 3'd0
`define I_CAP 3'd1
`define I_GEOM 3'd2
`define I_NNL 3'd3
`define I_NNR 3'd4
`define I_POST 3'd5
`define I_EMIT 3'd6

module ik_top(
    input wire clk, // clock
    input wire rst_n, // active low reset (async)
    input wire wr_en, // write enable for APB registers
    input wire [7:0] addr, // address for APB registers
    input wire [31:0] wdata, // write data for APB registers
    input wire [143:0] traj_data, // trajectory data payload from zmp gait scheduling
    input wire [23:0] traj_user, // trajectory packet header from zmp gait scheduling
    input wire traj_valid, // trajectory is valid
    input wire traj_stale, // trajectory packet is stale
    input wire q_ready, // motor interface ready to receive new joint angles
    output wire [31:0] rdata, // register read data
    output wire pslverr, // memory data write rejected
    output wire traj_ready, // ready to take in trajectory
    output wire [191:0] joint_q, // output joint angles
    output reg q_valid, // joint angles are valid
    output wire irq // interrupt
);
    reg [2:0] st; // FSM state
    reg [143:0] pkt; // current packet payload
    reg [23:0] user; // current packet header
    reg [95:0] q_left_raw; // raw joint angles for left leg
    reg [95:0] q_right_raw; // raw joint angles for right leg
    reg [31:0] cycles; // current number of cycles passed for current packet
    reg [31:0] max_cycles; // highest value of cycles seen when hitting POST
    reg [31:0] packet_count; // packets processed and sent out
    reg [31:0] stale_count; // stale packets dropped
    reg deadline_miss; // signal that deadline was missed
    wire busy; // system not idle
    wire clear_hist_reg; // signal to clear history register
    wire mem_we_w; // write enable for weight memory
    wire mem_we_b; // write enable for bias memory
    wire mem_we_s; // write enable for shift memory
    wire [10:0] mem_addr_w; // address for weight memory
    wire [6:0] mem_addr_bs; // address for bias and shift memory
    wire [31:0] mem_wdata; // data to write to memory
    wire [31:0] deadline; // maximum allowed cycles per packet
    wire [239:0] geom; // geometry constants
    wire [383:0] jlim; // joint limits
    wire [15:0] dq_max; // joint rate limits
    wire limit_hit; // signal if we hit joint angle limits
    wire rate_hit; // signal if we hit joint rate limits
    wire stale_drop; // signal if we drop a stale packet
    wire in_empty; // FIFO empty
    wire [143:0] head_data; // oldest trajectory packet payload
    wire [23:0] head_user; // oldest trajectory packet header
    wire in_pop; // consume head entry from FIFO
    wire geom_start; // start a run
    wire geom_done; // signal when all pelvis entries are updated and x_left and x_right are valid
    wire [23:0] x_left; // left foot offset from robot pelvis
    wire [23:0] x_right; // right foot offset from robot pelvis
    wire nn_done; // signal if neural net inference finished
    wire nn_busy; // signal if inference in progress
    wire [95:0] nn_q; // joint angles from neural net
    wire [10:0] nn_w_addr; // weight address
    wire [6:0] nn_bs_addr; // bias + shift address
    wire [7:0] w_rdata; // weight
    wire [31:0] b_rdata; // bias
    wire [3:0] s_rdata; // shift
    wire nn_start; // signal if starting neural net inference
    wire [23:0] nn_x; // neural network input (either position for left or right leg)
    wire first_of_run; // signal if first step of the run
    
    assign busy = (st != `I_IDLE);
    assign in_pop = (st == `I_IDLE && !in_empty);
    assign geom_start = (st == `I_CAP);
    assign nn_start = (st == `I_GEOM && geom_done) || (st == `I_NNL && nn_done);
    assign nn_x = (st == `I_NNL) ? x_right : x_left;
    assign first_of_run = (st == `I_CAP && user[15:0] == 16'd0 && user[17]);

    ik_regs u_regs(
        .clk(clk),
        .rst_n(rst_n),
        .wr_en(wr_en),
        .addr(addr),
        .wr_data(wdata),
        .rd_data(rdata),
        .pslverr(pslverr),
        .busy(busy),
        .state(st),
        .clear_hist(clear_hist_reg),
        .deadline(deadline),
        .geom(geom),
        .jlim(jlim),
        .dq_max(dq_max),
        .mem_we_w(mem_we_w),
        .mem_we_b(mem_we_b),
        .mem_we_s(mem_we_s),
        .mem_addr_w(mem_addr_w),
        .mem_addr_bs(mem_addr_bs),
        .mem_wr_data(mem_wdata),
        .set_deadline(deadline_miss),
        .set_limit(limit_hit),
        .set_rate(rate_hit),
        .set_stale(stale_drop),
        .packet_count(packet_count),
        .stale_count(stale_count),
        .max_cycles(max_cycles),
        .irq(irq)
    );

    ik_in u_in(
        .clk(clk),
        .rst_n(rst_n),
        .trajectory_data(traj_data),
        .trajectory_user(traj_user),
        .trajectory_valid(traj_valid),
        .trajectory_stale(traj_stale),
        .trajectory_ready(traj_ready),
        .pop(in_pop),
        .empty(in_empty),
        .head_data(head_data),
        .head_user(head_user),
        .stale_drop(stale_drop)
    );

    ik_geom u_geom(
        .clk(clk),
        .rst_n(rst_n),
        .start(geom_start),
        .done(geom_done),
        .packet(pkt),
        .geometry(geom),
        .x_left(x_left),
        .x_right(x_right)
    );

    ik_nn u_nn(
        .clk(clk),
        .rst_n(rst_n),
        .start(nn_start),
        .x8(nn_x),
        .done(nn_done),
        .busy(nn_busy),
        .q_flat(nn_q),
        .w_addr(nn_w_addr),
        .w_rdata(w_rdata),
        .bs_addr(nn_bs_addr),
        .b_rdata(b_rdata),
        .s_rdata(s_rdata)
    );

    asti_mem #(.DW(8), .AW(11), .DEPTH(1312)) u_wmem(
        .clk(clk),
        .we(mem_we_w),
        .addr(busy ? nn_w_addr : mem_addr_w),
        .wr_data(mem_wdata[7:0]),
        .rd_data(w_rdata)
    );
    asti_mem #(.DW(32), .AW(7), .DEPTH(70)) u_bmem(
        .clk(clk),
        .we(mem_we_b),
        .addr(busy ? nn_bs_addr : mem_addr_bs),
        .wr_data(mem_wdata),
        .rd_data(b_rdata)
    );
    asti_mem #(.DW(4), .AW(7), .DEPTH(70)) u_smem(
        .clk(clk),
        .we(mem_we_s),
        .addr(busy ? nn_bs_addr : mem_addr_bs),
        .wr_data(mem_wdata[3:0]),
        .rd_data(s_rdata)
    );
    
    ik_out u_out(
        .clk(clk),
        .rst_n(rst_n),
        .post(st == `I_POST),
        .clear_hist(clear_hist_reg || first_of_run),
        .q_left_raw(q_left_raw),
        .q_right_raw(q_right_raw),
        .jlim(jlim),
        .dq_max(dq_max),
        .q_out(joint_q),
        .limit_hit(limit_hit),
        .rate_hit(rate_hit)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= `I_IDLE;
            pkt <= 144'd0;
            user <= 24'd0;
            q_left_raw <= 96'd0;
            q_right_raw <= 96'd0;
            q_valid <= 1'b0;
            cycles <= 32'd0;
            max_cycles <= 32'd0;
            packet_count <= 32'd0;
            stale_count <= 32'd0;
            deadline_miss <= 1'b0;
        end
        else begin
            deadline_miss <= 1'b0;
            if (stale_drop) begin
                stale_count <= stale_count + 32'd1;
            end
            if (st != `I_IDLE && st != `I_EMIT) begin
                cycles <= cycles + 32'd1;
            end
            case (st)
                `I_IDLE: begin
                    if (!in_empty) begin
                        pkt <= head_data;
                        user <= head_user;
                        cycles <= 32'd0;
                        st <= `I_CAP;
                    end
                end
                `I_CAP: begin
                    st <= `I_GEOM;
                end
                `I_GEOM: begin
                    if (geom_done) begin
                        st <= `I_NNL;
                    end
                end
                `I_NNL: begin
                    if (nn_done) begin
                        q_left_raw <= nn_q;
                        st <= `I_NNR;
                    end
                end
                `I_NNR: begin
                    if (nn_done) begin
                        q_right_raw <= nn_q;
                        st <= `I_POST;
                    end
                end
                `I_POST: begin
                    q_valid <= 1'b1;
                    if (cycles > max_cycles) begin
                        max_cycles <= cycles;
                    end 
                    if (cycles > deadline) begin
                        deadline_miss <= 1'b1;
                    end
                    st <= `I_EMIT;
                end
                `I_EMIT: begin
                    if (q_ready) begin
                        q_valid <= 1'b0;
                        packet_count <= packet_count + 32'b1;
                        st <= `I_IDLE;
                    end
                end
                default: begin
                    st <= `I_IDLE;
                end
            endcase
        end
    end
endmodule