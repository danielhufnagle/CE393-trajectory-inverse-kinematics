// ZGS trajectory engine: step sequencer (ZS-03), swing/step phase DDS, nine multiply slots on one shared
// 17x17 signed multiplier (ZN-04), packet assembly (ZN-05), ZMP check (ZN-06).
//
// Cycle schedule of one sample (launch asserted in cycle 0, ph_q = 0):
//   edge 0      : step-start processing (if wrap_q)                      ph 0 -> 1
//   cycle 1     : swing phase update (ZN-01)
//   cycle 2..10 : multiply slot 0..8 (operands + sine lookup -> product register)
//   cycle 3..11 : post stage of slot 0..8 (addend, round, clamp -> result register)
//   cycle 12    : ZMP flags registered, phase advance (ZN-07)
//   cycle 13    : eval_done (packet fields stable); zgs_out loads on this edge -> traj_valid in cycle 14
module zgs_engine
  import zgs_pkg::*;
(
  input  logic               clk,
  input  logic               rst_n,

  input  logic               start,        // run initialisation (START accepted on this edge)
  input  logic               launch,       // launch of a sample (zgs_ctrl)
  input  logic               cancel,       // abort: drop the evaluation in flight

  input  cfg_t               cfg,          // active bank
  input  logic [15:0]        rs_eff,       // RAMP_STEP that is active after a pending commit
  input  logic               stop_pend,
  input  logic               fifo_empty,
  input  logic [16:0]        fifo_head,    // {LAST, LEN}

  output logic               step_wrap,    // this launch starts a new step (commit point)
  output logic               fifo_pop,

  output logic               eval_done,    // one cycle, packet fields valid
  output logic [143:0]       pkt_data,
  output logic [7:0]         pkt_flags,    // {k[1:0], RUN_END, DRAIN, ZMP_WARN, DS, STEP_START, STANCE}
  output logic               zmp_fault,    // valid with eval_done

  output logic               ev_underrun,  // with launch
  output logic               ev_swing_inc, // with launch
  output logic               ev_sat,       // with eval_done
  output logic               ev_zmp_warn,  // with eval_done
  output logic               ev_zmp_fault, // with eval_done

  output logic               busy,
  output logic               final_o,      // the sample launched last is the terminal sample
  output logic               draining,     // mode is CLOSE or RAMP_DN
  output mode_e              mode,
  output logic               stance,
  output logic               ds,
  output logic [15:0]        step_count,
  output logic signed [31:0] odom_x,
  output logic [31:0]        zmp_last      // {zmp_y, zmp_x} of the last completed evaluation
);

  // ------------------------------------------------------------------ sequencer state
  mode_e              mode_q, mode_n;
  logic [15:0]        g_q, g_n;                  // ramp gain, Q1.15, 0..0x8000
  logic signed [15:0] s_prev_q, s_prev_n;
  logic signed [15:0] s_next_q, s_next_n;
  logic               swing_en_q, swing_en_n;
  logic               last_seen_q, last_seen_n;
  logic               final_q, final_n;
  logic               stance_q;
  logic [15:0]        step_count_q;
  logic signed [31:0] odom_q;
  logic               step_start_q;              // the sample in flight started a step

  // ------------------------------------------------------------------ phase state
  logic [31:0]        u_q;
  logic               wrap_q;
  logic [32:0]        sigma_q;                   // 0 .. 2^32

  // ------------------------------------------------------------------ evaluation state
  logic [3:0]         ph_q;                      // 0 idle, 1..13 as in the header
  logic signed [35:0] prod_q;
  logic [3:0]         slot_d_q;                  // slot whose product is in prod_q
  logic               post_v_q;
  logic [15:0]        ak_q;
  logic signed [15:0] comx_q, comy_q, comz_q, swx_q, swz_q, zmpx_q, zmpy_q;
  logic signed [16:0] kd_q;
  logic               sat_q, warn_q, fault_q;
  logic [31:0]        zmp_last_q;

  assign step_wrap = launch & wrap_q;

  // ------------------------------------------------------------------ ZS-03 step-start decisions
  logic [16:0] g_up;
  logic [15:0] g_base, g_dn;
  logic        try_walk, ramp_dn, stop_now;

  always_comb begin
    mode_n       = mode_q;
    g_n          = g_q;
    s_prev_n     = s_prev_q;
    s_next_n     = s_next_q;
    swing_en_n   = swing_en_q;
    last_seen_n  = last_seen_q;
    final_n      = final_q;
    fifo_pop     = 1'b0;
    ev_underrun  = 1'b0;
    try_walk     = 1'b0;
    ramp_dn      = 1'b0;
    g_up         = {1'b0, g_q} + {1'b0, rs_eff};
    g_base       = g_q;
    stop_now     = stop_pend | last_seen_q | fifo_empty;

    if (step_wrap) begin
      unique case (mode_q)
        MD_RAMP_UP: begin
          if (stop_pend) begin
            ramp_dn = 1'b1;
          end else if (g_up >= 17'h0_8000) begin
            g_n      = 16'h8000;
            g_base   = 16'h8000;
            try_walk = 1'b1;
          end else begin
            g_n        = g_up[15:0];
            swing_en_n = 1'b0;
            s_prev_n   = '0;
            s_next_n   = '0;
          end
        end
        MD_WALK:  try_walk = 1'b1;
        default:  ramp_dn  = 1'b1;               // CLOSE, RAMP_DN
      endcase

      if (try_walk) begin
        if (!stop_now) begin
          fifo_pop    = 1'b1;
          s_prev_n    = s_next_q;
          s_next_n    = fifo_head[15:0];
          last_seen_n = fifo_head[16];
          swing_en_n  = 1'b1;
          mode_n      = MD_WALK;
        end else begin
          ev_underrun = fifo_empty & ~stop_pend & ~last_seen_q;
          if (s_next_q != 16'sd0) begin          // closing step: bring the feet together
            s_prev_n   = s_next_q;
            s_next_n   = '0;
            swing_en_n = 1'b1;
            mode_n     = MD_CLOSE;
          end else begin
            ramp_dn = 1'b1;
          end
        end
      end

      if (ramp_dn) begin
        g_dn       = (g_base > rs_eff) ? (g_base - rs_eff) : 16'd0;
        g_n        = g_dn;
        swing_en_n = 1'b0;
        s_prev_n   = '0;
        s_next_n   = '0;
        mode_n     = MD_RAMP_DN;
        final_n    = (g_dn == 16'd0);
      end else begin
        g_dn = 16'd0;
      end
    end else begin
      g_dn = 16'd0;
    end
  end

  assign ev_swing_inc = step_wrap & swing_en_q & ~sigma_q[32];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      mode_q       <= MD_RAMP_UP;
      g_q          <= '0;
      s_prev_q     <= '0;
      s_next_q     <= '0;
      swing_en_q   <= 1'b0;
      last_seen_q  <= 1'b0;
      final_q      <= 1'b0;
      stance_q     <= 1'b0;
      step_count_q <= '0;
      odom_q       <= '0;
      step_start_q <= 1'b0;
    end else if (start) begin
      mode_q       <= MD_RAMP_UP;
      g_q          <= '0;
      s_prev_q     <= '0;
      s_next_q     <= '0;
      swing_en_q   <= 1'b0;
      last_seen_q  <= 1'b0;
      final_q      <= 1'b0;
      stance_q     <= 1'b1;                      // first step toggles to 0 = left stance
      step_count_q <= '0;
      odom_q       <= '0;
      step_start_q <= 1'b0;
    end else if (launch) begin
      step_start_q <= wrap_q;
      if (wrap_q) begin
        mode_q       <= mode_n;
        g_q          <= g_n;
        s_prev_q     <= s_prev_n;
        s_next_q     <= s_next_n;
        swing_en_q   <= swing_en_n;
        last_seen_q  <= last_seen_n;
        final_q      <= final_n;
        stance_q     <= ~stance_q;
        step_count_q <= step_count_q + 16'd1;
        odom_q       <= odom_q + 32'(s_next_q);
      end
    end
  end

  // ------------------------------------------------------------------ evaluation sequencing
  logic       slot_v;
  logic [3:0] slot;
  assign slot_v = (ph_q >= 4'd2) && (ph_q <= 4'd10);
  assign slot   = ph_q - 4'd2;

  assign busy      = (ph_q != 4'd0);
  assign eval_done = (ph_q == 4'd13) & ~cancel;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)                 ph_q <= 4'd0;
    else if (start || cancel)   ph_q <= 4'd0;
    else if (launch)            ph_q <= 4'd1;
    else if (ph_q == 4'd13)     ph_q <= 4'd0;
    else if (ph_q != 4'd0)      ph_q <= ph_q + 4'd1;
  end

  // ------------------------------------------------------------------ phase registers (ZN-01, ZN-07)
  logic [33:0] sigma_sum;
  logic [32:0] u_sum;
  assign sigma_sum = {1'b0, sigma_q} + {2'b00, cfg.sig_inc};
  assign u_sum     = {1'b0, u_q} + {1'b0, cfg.phase_inc};

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      u_q     <= '0;
      wrap_q  <= 1'b0;
      sigma_q <= '0;
    end else if (start) begin
      u_q     <= '0;
      wrap_q  <= 1'b1;
      sigma_q <= '0;
    end else if (launch) begin
      if (wrap_q) sigma_q <= '0;
    end else if (ph_q == 4'd1) begin
      if (swing_en_q && (u_q >= cfg.ds_start))
        sigma_q <= (sigma_sum >= 34'h1_0000_0000) ? 33'h1_0000_0000 : sigma_sum[32:0];
    end else if (ph_q == 4'd12) begin
      {wrap_q, u_q} <= u_sum;
    end
  end

  assign ds = ~(swing_en_q && (sigma_q != 33'd0) && !sigma_q[32]);

  // ------------------------------------------------------------------ sine lookup (one ROM, five uses)
  logic [31:0]        psi;
  logic signed [15:0] rom_s;
  logic signed [16:0] rom_w, ease_w;

  always_comb begin
    unique case (slot)
      4'd1, 4'd5: psi = {1'b0, u_q[31:1]} + 32'h4000_0000;       // c1  = cos(pi u)
      4'd2:       psi = {1'b0, u_q[31:1]};                         // s1  = sin(pi u)
      4'd6:       psi = u_q + 32'h4000_0000;                       // c2  = cos(2 pi u)
      4'd7:       psi = sigma_q[32:1] + 32'h4000_0000;             // cs1 = cos(pi sigma)
      4'd8:       psi = sigma_q[31:0] + 32'h4000_0000;             // cs2 = cos(2 pi sigma)
      default:    psi = 32'd0;
    endcase
  end

  zgs_sin_rom u_rom (.psi(psi), .s(rom_s));

  assign rom_w  = 17'(rom_s);
  assign ease_w = 17'sd16384 - rom_w;                               // (1 - cos)/2 in Q15, 0..32768

  // ------------------------------------------------------------------ shared multiplier
  logic signed [16:0] d_sum;                                        // D = s_prev + s_next
  logic signed [16:0] op_a, op_b;
  logic signed [33:0] prod;

  assign d_sum = 17'(s_prev_q) + 17'(s_next_q);

  always_comb begin
    unique case (slot)
      4'd0:    begin op_a = {1'b0, cfg.sway_amp}; op_b = {1'b0, g_q};       end
      4'd1:    begin op_a = d_sum;                op_b = ease_w;            end
      4'd2:    begin op_a = {1'b0, ak_q};         op_b = rom_w;             end
      4'd3:    begin op_a = {1'b0, cfg.k_zmp};    op_b = d_sum;             end
      4'd4:    begin op_a = {1'b0, cfg.k_zmp};    op_b = 17'(comy_q);       end
      4'd5:    begin op_a = kd_q;                 op_b = -rom_w;            end
      4'd6:    begin op_a = 17'(cfg.z_amp);       op_b = -rom_w;            end
      4'd7:    begin op_a = d_sum;                op_b = ease_w;            end
      4'd8:    begin op_a = {1'b0, cfg.swing_h};  op_b = ease_w;            end
      default: begin op_a = '0;                   op_b = '0;                end
    endcase
  end

  assign prod = op_a * op_b;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      prod_q   <= '0;
      slot_d_q <= '0;
      post_v_q <= 1'b0;
    end else begin
      post_v_q <= slot_v & ~cancel & ~start;
      if (slot_v) begin
        prod_q   <= 36'(prod);
        slot_d_q <= slot;
      end
    end
  end

  // ------------------------------------------------------------------ post stage: addend, round, clamp
  logic signed [35:0] addend, acc, rsum, rres;
  logic signed [35:0] sp15, d14, zc14;
  logic [4:0]         rk;
  logic               clip16, clip17;
  logic signed [15:0] res16;
  logic signed [16:0] res17;

  assign sp15 = 36'(s_prev_q) <<< 15;
  assign d14  = 36'(d_sum)    <<< 14;
  assign zc14 = 36'(cfg.z_c)  <<< 14;

  always_comb begin
    unique case (slot_d_q)
      4'd0:    begin addend = '0;          rk = 5'd15; end
      4'd1:    begin addend = -sp15;       rk = 5'd16; end
      4'd2:    begin addend = '0;          rk = 5'd14; end
      4'd3:    begin addend = '0;          rk = 5'd12; end
      4'd4:    begin addend = '0;          rk = 5'd12; end
      4'd5:    begin addend = d14 - sp15;  rk = 5'd16; end
      4'd6:    begin addend = zc14;        rk = 5'd14; end
      4'd7:    begin addend = -sp15;       rk = 5'd15; end
      4'd8:    begin addend = '0;          rk = 5'd15; end
      default: begin addend = '0;          rk = 5'd12; end
    endcase
    acc    = addend + prod_q;
    rsum   = acc + (36'sd1 <<< (rk - 5'd1));
    rres   = rsum >>> rk;
    clip16 = (rres > 36'sd32767) || (rres < -36'sd32768);
    clip17 = (rres > 36'sd65535) || (rres < -36'sd65536);
    res16  = (rres > 36'sd32767) ? 16'sh7FFF : (rres < -36'sd32768) ? 16'sh8000 : rres[15:0];
    res17  = (rres > 36'sd65535) ? 17'sh0FFFF : (rres < -36'sd65536) ? 17'sh10000 : rres[16:0];
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ak_q   <= '0;
      comx_q <= '0;
      comy_q <= '0;
      comz_q <= '0;
      swx_q  <= '0;
      swz_q  <= '0;
      zmpx_q <= '0;
      zmpy_q <= '0;
      kd_q   <= '0;
      sat_q  <= 1'b0;
    end else begin
      if (launch) sat_q <= 1'b0;
      if (post_v_q) begin
        unique case (slot_d_q)
          4'd0:    ak_q <= rres[15:0];
          4'd1:    begin comx_q <= res16; sat_q <= sat_q | clip16; end
          4'd2:    comy_q <= stance_q ? -rres[15:0] : rres[15:0];
          4'd3:    begin kd_q   <= res17; sat_q <= sat_q | clip17; end
          4'd4:    begin zmpy_q <= res16; sat_q <= sat_q | clip16; end
          4'd5:    begin zmpx_q <= res16; sat_q <= sat_q | clip16; end
          4'd6:    begin comz_q <= res16; sat_q <= sat_q | clip16; end
          4'd7:    begin swx_q  <= res16; sat_q <= sat_q | clip16; end
          4'd8:    begin swz_q  <= res16; sat_q <= sat_q | clip16; end
          default: ;
        endcase
      end
    end
  end

  // ------------------------------------------------------------------ ZMP check (ZN-06)
  logic warn_c, fault_c;

  zgs_zmp_mon u_zmp (
    .zmp_x  (zmpx_q),
    .zmp_y  (zmpy_q),
    .stance (stance_q),
    .ds     (ds),
    .other_x(swx_q),
    .toe    (cfg.zmp_toe),
    .heel   (cfg.zmp_heel),
    .y_in   (cfg.zmp_y_in),
    .y_out  (cfg.zmp_y_out),
    .margin (cfg.zmp_margin),
    .warn   (warn_c),
    .fault  (fault_c)
  );

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      warn_q     <= 1'b0;
      fault_q    <= 1'b0;
      zmp_last_q <= '0;
    end else begin
      if (ph_q == 4'd12) begin
        warn_q  <= warn_c;
        fault_q <= fault_c;
      end
      if (eval_done) zmp_last_q <= {zmpy_q, zmpx_q};
    end
  end

  // ------------------------------------------------------------------ packet assembly (ZN-05)
  logic [15:0] fy, nfy;
  logic [47:0] com_w, stance_w_l, stance_w_r, swing_w_l, swing_w_r;
  logic [1:0]  k_lo;

  assign fy    = cfg.foot_y;
  assign nfy   = -cfg.foot_y;
  assign com_w = {comz_q, comy_q, comx_q};
  assign stance_w_l = {16'd0, fy,  16'd0};
  assign stance_w_r = {16'd0, nfy, 16'd0};
  assign swing_w_l  = {swz_q, fy,  swx_q};
  assign swing_w_r  = {swz_q, nfy, swx_q};
  assign k_lo       = step_count_q[1:0] - 2'd1;

  // stance_q = 0: left foot on the ground, right foot swings.
  assign pkt_data  = stance_q ? {stance_w_r, swing_w_l, com_w} : {swing_w_r, stance_w_l, com_w};
  assign draining  = (mode_q == MD_CLOSE) || (mode_q == MD_RAMP_DN);
  assign pkt_flags = {k_lo, final_q, draining, warn_q, ds, step_start_q, stance_q};

  assign zmp_fault    = fault_q;
  assign ev_sat       = eval_done & sat_q;
  assign ev_zmp_warn  = eval_done & warn_q;
  assign ev_zmp_fault = eval_done & fault_q;

  assign final_o    = final_q;
  assign mode       = mode_q;
  assign stance     = stance_q;
  assign step_count = step_count_q;
  assign odom_x     = odom_q;
  assign zmp_last   = zmp_last_q;

endmodule
