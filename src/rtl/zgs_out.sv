// ZGS output stage: one-packet register with valid/ready (ZT-01, ZT-02) and the presented-packet counter.
module zgs_out (
  input  logic         clk,
  input  logic         rst_n,

  input  logic         start,          // clears SAMPLE_COUNT
  input  logic         pub,            // load a packet (the register is free by construction, ZT-06)
  input  logic [143:0] pkt_data,
  input  logic [7:0]   pkt_flags,

  output logic         traj_valid,
  input  logic         traj_ready,
  output logic [143:0] traj_data,
  output logic [23:0]  traj_user,

  output logic [31:0]  sample_count
);
  logic         valid_q;
  logic [143:0] data_q;
  logic [23:0]  user_q;
  logic [31:0]  count_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      valid_q <= 1'b0;
      data_q  <= '0;
      user_q  <= '0;
      count_q <= '0;
    end else begin
      if (pub) begin
        valid_q <= 1'b1;
        data_q  <= pkt_data;
        user_q  <= {pkt_flags, count_q[15:0]};     // SEQ = SAMPLE_COUNT before this packet
      end else if (traj_ready) begin
        valid_q <= 1'b0;
      end

      if (start)    count_q <= '0;
      else if (pub) count_q <= count_q + 32'd1;
    end
  end

  assign traj_valid   = valid_q;
  assign traj_data    = data_q;
  assign traj_user    = user_q;
  assign sample_count = count_q;
endmodule
