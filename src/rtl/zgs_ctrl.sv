// ZGS run control: IDLE / RUN / DRAIN / FAULT, sample timer, overrun, abort, end of run (spec 3.6).
// The reported STATE distinguishes RUN and DRAIN by the sequencer mode; internally there is one ACTIVE state.
module zgs_ctrl
  import zgs_pkg::*;
(
  input  logic        clk,
  input  logic        rst_n,

  // accepted commands (asserted in the APB completion cycle, already checked for legality)
  input  logic        cmd_start,
  input  logic        cmd_stop,
  input  logic        cmd_abort,

  input  logic [31:0] sample_div,     // active bank
  input  logic        zmp_fault_en,   // active bank

  // engine
  input  logic        eval_done,
  input  logic        eng_final,
  input  logic        eng_draining,
  input  logic        eng_zmp_fault,
  output logic        launch,
  output logic        eng_cancel,

  // output stage
  input  logic        traj_valid,
  input  logic        traj_ready,
  output logic        pub,            // load the packet register
  output logic        traj_stale,

  output state_e      state,
  output logic        idle,
  output logic        active,
  output logic        stop_pend,
  output logic        run_end,        // the run left the active/fault states on this edge (to IDLE)

  output logic        ev_done,
  output logic        ev_aborted,
  output logic        ev_overrun
);

  typedef enum logic [1:0] {C_IDLE, C_ACTIVE, C_FAULT} cst_e;
  cst_e        st_q, st_n;
  logic        abort_pend_q, abort_pend_n;
  logic        final_pend_q, final_pend_n;
  logic        stop_pend_q;
  logic [31:0] tcnt_q;

  logic xfer, blocked, due, overrun, do_abort, zf;

  assign xfer    = traj_valid & traj_ready;
  assign blocked = traj_valid & ~traj_ready;

  // ZT-04: a launch is due when the timer is at 0; none after the terminal sample.
  assign due      = (st_q == C_ACTIVE) && (tcnt_q == 32'd0) && !eng_final;
  assign do_abort = cmd_abort && (st_q != C_IDLE);
  // An ABORT completing on this edge has priority over the launch / overrun due on it (CL-01).
  assign launch   = due & ~blocked & ~do_abort;
  assign overrun  = due &  blocked & ~do_abort;

  assign eng_cancel = do_abort;
  assign zf  = eval_done & eng_zmp_fault & zmp_fault_en;            // ZT-08: suppress and fault
  assign pub = eval_done & (st_q == C_ACTIVE) & ~zf & ~do_abort;

  always_comb begin
    st_n         = st_q;
    abort_pend_n = abort_pend_q;
    final_pend_n = final_pend_q;
    ev_done      = 1'b0;
    ev_aborted   = 1'b0;
    ev_overrun   = 1'b0;

    unique case (st_q)
      C_IDLE: begin
        if (cmd_start) st_n = C_ACTIVE;
      end
      C_ACTIVE: begin
        if (pub && eng_final) final_pend_n = 1'b1;
        if (final_pend_q && xfer) begin                              // ZT-09
          st_n         = C_IDLE;
          final_pend_n = 1'b0;
          ev_done      = 1'b1;
        end
        if (overrun) begin                                           // ZT-06
          st_n       = C_FAULT;
          ev_overrun = 1'b1;
        end
        if (zf) st_n = C_FAULT;
      end
      C_FAULT: begin
        if (abort_pend_q && (xfer || !traj_valid)) begin             // ZT-07, second half
          st_n         = C_IDLE;
          abort_pend_n = 1'b0;
          ev_aborted   = 1'b1;
        end
      end
      default: st_n = C_IDLE;
    endcase

    if (do_abort) begin                                              // ZT-07, priority over everything else
      final_pend_n = 1'b0;
      ev_done      = 1'b0;
      ev_overrun   = 1'b0;
      if (!traj_valid || xfer) begin
        st_n         = C_IDLE;
        abort_pend_n = 1'b0;
        ev_aborted   = 1'b1;
      end else begin
        st_n         = C_FAULT;
        abort_pend_n = 1'b1;
        ev_aborted   = 1'b0;
      end
    end
  end

  assign run_end = (st_q != C_IDLE) && (st_n == C_IDLE);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st_q         <= C_IDLE;
      abort_pend_q <= 1'b0;
      final_pend_q <= 1'b0;
      stop_pend_q  <= 1'b0;
      tcnt_q       <= '0;
    end else begin
      st_q         <= st_n;
      abort_pend_q <= abort_pend_n;
      final_pend_q <= final_pend_n;

      if (cmd_start || do_abort || (st_n == C_IDLE)) stop_pend_q <= 1'b0;
      else if (cmd_stop)                             stop_pend_q <= 1'b1;

      if (cmd_start)                         tcnt_q <= '0;
      else if (st_q == C_ACTIVE) begin
        if (tcnt_q >= sample_div - 32'd1)    tcnt_q <= '0;
        else                                 tcnt_q <= tcnt_q + 32'd1;
      end
    end
  end

  assign idle       = (st_q == C_IDLE);
  assign active     = (st_q == C_ACTIVE);
  assign stop_pend  = stop_pend_q;
  assign traj_stale = (st_q == C_FAULT);

  always_comb begin
    unique case (st_q)
      C_IDLE:   state = ST_IDLE;
      C_ACTIVE: if (eng_draining) state = ST_DRAIN; else state = ST_RUN;
      default:  state = ST_FAULT;
    endcase
  end

endmodule
