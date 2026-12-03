// ZGS APB3 slave: register decode, shadow/active bank, command legality, validation, IRQ, footstep FIFO.
// Spec sections 2, 3.1, 3.2, 3.3. PREADY is constant 1 (zero wait states).
module zgs_apb_regs
  import zgs_pkg::*;
(
  input  logic               PCLK,
  input  logic               PRESETn,
  input  logic               PSEL,
  input  logic               PENABLE,
  input  logic               PWRITE,
  input  logic [11:0]        PADDR,
  input  logic [31:0]        PWDATA,
  output logic [31:0]        PRDATA,
  output logic               PREADY,
  output logic               PSLVERR,
  output logic               irq,

  // footstep-planner port
  input  logic               step_valid,
  output logic               step_ready,
  input  logic [15:0]        step_len,
  input  logic               step_last,

  // configuration
  output cfg_t               cfg,            // active bank
  output logic [15:0]        rs_eff,         // RAMP_STEP after a pending commit (ZS-03 step 1)

  // accepted commands
  output logic               cmd_start,
  output logic               cmd_stop,
  output logic               cmd_abort,

  // FIFO to the sequencer
  input  logic               fifo_pop,
  output logic               fifo_empty,
  output logic [16:0]        fifo_head,

  // status
  input  state_e             state,
  input  logic               ctrl_idle,
  input  logic               ctrl_active,
  input  logic               run_end,
  input  logic               step_wrap,
  input  logic               stop_pend,
  input  logic               traj_valid,
  input  logic               traj_stale,
  input  mode_e              mode,
  input  logic               eng_final,
  input  logic               stance,
  input  logic               ds,
  input  logic [31:0]        sample_count,
  input  logic [15:0]        step_count,
  input  logic signed [31:0] odom_x,
  input  logic [31:0]        zmp_last,

  // events
  input  logic               ev_done,
  input  logic               ev_aborted,
  input  logic               ev_overrun,
  input  logic               ev_underrun,
  input  logic               ev_zmp_warn,
  input  logic               ev_zmp_fault,
  input  logic               ev_sat,
  input  logic               ev_swing_inc
);

  // ------------------------------------------------------------------ APB phases
  logic acc, wr, rd;
  // PREADY = 1: the access cycle is the completion cycle. No access while PRESETn = 0 (G-02: PSLVERR = 0, and no
  // command, push or bank write can be decoded during reset; PRESETn is de-asserted synchronously in hgc_top_sync).
  assign acc    = PSEL & PENABLE & PRESETn;
  assign wr     = acc &  PWRITE;
  assign rd     = acc & ~PWRITE;
  assign PREADY = 1'b1;

  // ------------------------------------------------------------------ address decode
  logic [9:0] widx;
  logic       aligned;
  logic       a_id, a_ctrl, a_status, a_irqs, a_irqe, a_err, a_push, a_scnt, a_stcnt, a_odom, a_zmp;
  logic       a_shadow, a_active, a_ro, a_wo, a_mapped;
  logic [4:0] bank_idx;

  assign widx     = PADDR[11:2];
  assign aligned  = (PADDR[1:0] == 2'b00);
  assign a_id     = aligned && (widx == 10'h000);
  assign a_ctrl   = aligned && (widx == 10'h001);
  assign a_status = aligned && (widx == 10'h002);
  assign a_irqs   = aligned && (widx == 10'h003);
  assign a_irqe   = aligned && (widx == 10'h004);
  assign a_err    = aligned && (widx == 10'h005);
  assign a_push   = aligned && (widx == 10'h006);
  assign a_scnt   = aligned && (widx == 10'h007);
  assign a_stcnt  = aligned && (widx == 10'h008);
  assign a_odom   = aligned && (widx == 10'h009);
  assign a_zmp    = aligned && (widx == 10'h00A);
  assign a_shadow = aligned && (widx >= 10'h010) && (widx <= 10'h020);     // 0x040..0x080
  assign a_active = aligned && (widx >= 10'h030) && (widx <= 10'h040);     // 0x0C0..0x100
  assign bank_idx = a_shadow ? 5'(widx - 10'h010) : 5'(widx - 10'h030);

  assign a_ro     = a_id | a_status | a_err | a_scnt | a_stcnt | a_odom | a_zmp | a_active;
  assign a_wo     = a_ctrl | a_push;
  assign a_mapped = a_ro | a_wo | a_irqs | a_irqe | a_shadow;

  // ------------------------------------------------------------------ state
  cfg_t        shadow_q, active_q;
  logic        cfg_valid_q, commit_pend_q;
  logic [3:0]  err_code_q;
  logic [IRQ_N-1:0] irq_status_q, irq_enable_q;
  logic        irq_q;

  logic [4:0]  fifo_level;
  logic        fifo_full;

  // ------------------------------------------------------------------ CTRL command decode (ZR-01..07)
  logic [4:0] cbits;
  logic       c_onehot0, c_start, c_stop, c_abort, c_commit, c_flush;
  logic [3:0] chk_code;
  logic       commit_ok, commit_bad_cfg;
  logic       ctrl_err;

  assign cbits     = PWDATA[4:0];
  assign c_onehot0 = $onehot0(cbits);
  assign c_start   = wr & a_ctrl & c_onehot0 & cbits[0];
  assign c_stop    = wr & a_ctrl & c_onehot0 & cbits[1];
  assign c_abort   = wr & a_ctrl & c_onehot0 & cbits[2];
  assign c_commit  = wr & a_ctrl & c_onehot0 & cbits[3];
  assign c_flush   = wr & a_ctrl & c_onehot0 & cbits[4];

  assign chk_code       = cfg_check(shadow_q);
  assign commit_ok      = c_commit & ~commit_pend_q & (chk_code == ERR_NONE);
  assign commit_bad_cfg = c_commit & ~commit_pend_q & (chk_code != ERR_NONE);

  logic start_ok, stop_ok, flush_ok;
  assign start_ok = c_start & ctrl_idle & cfg_valid_q & ~traj_valid;
  assign stop_ok  = c_stop  & ctrl_active;
  assign flush_ok = c_flush & ctrl_idle;

  assign cmd_start = start_ok;
  assign cmd_stop  = stop_ok;
  assign cmd_abort = c_abort;

  assign ctrl_err = wr & a_ctrl & (~c_onehot0 |
                                   (c_start  & ~start_ok) |
                                   (c_stop   & ~stop_ok)  |
                                   (c_commit & ~commit_ok)|
                                   (c_flush  & ~flush_ok));

  // ------------------------------------------------------------------ STEP_PUSH and the planner port (ZR-08, ZS-02)
  logic push_apb_ok, push_err, ev_fifo_ovf, fifo_push;
  logic [16:0] fifo_din;

  assign push_apb_ok = wr & a_push & ~active_q.planner_sel & ~fifo_full;
  assign push_err    = wr & a_push & (active_q.planner_sel | fifo_full);
  assign ev_fifo_ovf = wr & a_push & ~active_q.planner_sel & fifo_full;        // CL-02
  assign step_ready  = active_q.planner_sel & ~fifo_full & ~flush_ok;
  assign fifo_push   = active_q.planner_sel ? (step_valid & step_ready) : push_apb_ok;
  assign fifo_din    = active_q.planner_sel ? {step_last, step_len} : PWDATA[16:0];

  zgs_step_fifo #(.WIDTH(17), .DEPTH(FIFO_DEPTH)) u_fifo (
    .clk  (PCLK),
    .rst_n(PRESETn),
    .flush(flush_ok),
    .push (fifo_push),
    .din  (fifo_din),
    .pop  (fifo_pop),
    .head (fifo_head),
    .level(fifo_level),
    .full (fifo_full),
    .empty(fifo_empty)
  );

  // ------------------------------------------------------------------ error response (APB-03, APB-04)
  logic shadow_wr_ok, shadow_err, err;
  assign shadow_wr_ok = wr & a_shadow & ~commit_pend_q;
  assign shadow_err   = wr & a_shadow &  commit_pend_q;                        // ZR-03

  assign err = acc & (~a_mapped | (PWRITE & a_ro) | ctrl_err | push_err | shadow_err);
  assign PSLVERR = err;

  // ------------------------------------------------------------------ bank, commit, validity
  logic commit_now, commit_at_wrap, ev_commit_done, ev_cfg_err;
  assign commit_now     = commit_ok & ctrl_idle;
  assign commit_at_wrap = commit_pend_q & step_wrap;
  assign ev_commit_done = commit_now | commit_at_wrap;
  assign ev_cfg_err     = commit_bad_cfg;

  assign rs_eff = commit_pend_q ? shadow_q.ramp_step : active_q.ramp_step;
  assign cfg    = active_q;

  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) begin
      shadow_q      <= '0;
      active_q      <= '0;
      cfg_valid_q   <= 1'b0;
      commit_pend_q <= 1'b0;
      err_code_q    <= ERR_NONE;
    end else begin
      if (shadow_wr_ok) shadow_q <= cfg_write(shadow_q, bank_idx, PWDATA);

      if (commit_now || commit_at_wrap) active_q <= shadow_q;
      if (commit_now)                   cfg_valid_q <= 1'b1;

      // pending commit: set by an accepted COMMIT outside IDLE, applied at the next step start,
      // cancelled by ABORT or when the run ends (ZR-10)
      if (c_abort || run_end || commit_at_wrap) commit_pend_q <= 1'b0;
      else if (commit_ok && !ctrl_idle)         commit_pend_q <= 1'b1;

      if (commit_ok)           err_code_q <= ERR_NONE;
      else if (commit_bad_cfg) err_code_q <= chk_code;
    end
  end

  // ------------------------------------------------------------------ interrupts (ZR-09)
  logic [IRQ_N-1:0] ev_vec, irq_clr;

  always_comb begin
    ev_vec = '0;
    ev_vec[IRQ_DONE]        = ev_done;
    ev_vec[IRQ_ABORTED]     = ev_aborted;
    ev_vec[IRQ_OVERRUN]     = ev_overrun;
    ev_vec[IRQ_UNDERRUN]    = ev_underrun;
    ev_vec[IRQ_ZMP_WARN]    = ev_zmp_warn;
    ev_vec[IRQ_ZMP_FAULT]   = ev_zmp_fault;
    ev_vec[IRQ_CFG_ERR]     = ev_cfg_err;
    ev_vec[IRQ_SAT]         = ev_sat;
    ev_vec[IRQ_SWING_INC]   = ev_swing_inc;
    ev_vec[IRQ_FIFO_OVF]    = ev_fifo_ovf;
    ev_vec[IRQ_COMMIT_DONE] = ev_commit_done;
  end

  assign irq_clr = (wr & a_irqs) ? PWDATA[IRQ_N-1:0] : '0;

  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) begin
      irq_status_q <= '0;
      irq_enable_q <= '0;
      irq_q        <= 1'b0;
    end else begin
      irq_status_q <= (irq_status_q & ~irq_clr) | ev_vec;
      if (wr & a_irqe) irq_enable_q <= PWDATA[IRQ_N-1:0];
      irq_q        <= |(irq_status_q & irq_enable_q);
    end
  end

  assign irq = irq_q;

  // ------------------------------------------------------------------ read data
  logic [31:0] status_w, rdata;

  assign status_w = {13'd0, eng_final, mode, stop_pend, fifo_empty, fifo_full, fifo_level,
                     ds, stance, traj_stale, traj_valid, commit_pend_q, cfg_valid_q, state};

  always_comb begin
    rdata = 32'd0;
    unique case (1'b1)
      a_id:     rdata = ZGS_ID;
      a_status: rdata = status_w;
      a_irqs:   rdata = 32'(irq_status_q);
      a_irqe:   rdata = 32'(irq_enable_q);
      a_err:    rdata = {28'd0, err_code_q};
      a_scnt:   rdata = sample_count;
      a_stcnt:  rdata = {16'd0, step_count};
      a_odom:   rdata = odom_x;
      a_zmp:    rdata = zmp_last;
      a_shadow: rdata = cfg_read(shadow_q, bank_idx);
      a_active: rdata = cfg_read(active_q, bank_idx);
      default:  rdata = 32'd0;
    endcase
  end

  assign PRDATA = (rd & ~err) ? rdata : 32'd0;

endmodule
