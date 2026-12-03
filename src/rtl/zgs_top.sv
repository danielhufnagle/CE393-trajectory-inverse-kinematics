// ZGS top: APB-controlled ZMP gait scheduler. Spec section 3.
module zgs_top
  import zgs_pkg::*;
(
  input  logic         PCLK,
  input  logic         PRESETn,
  input  logic         PSEL,
  input  logic         PENABLE,
  input  logic         PWRITE,
  input  logic [11:0]  PADDR,
  input  logic [31:0]  PWDATA,
  output logic [31:0]  PRDATA,
  output logic         PREADY,
  output logic         PSLVERR,
  output logic         irq,

  input  logic         step_valid,
  output logic         step_ready,
  input  logic [15:0]  step_len,
  input  logic         step_last,

  output logic         traj_valid,
  input  logic         traj_ready,
  output logic [143:0] traj_data,
  output logic [23:0]  traj_user,
  output logic         traj_stale
);

  cfg_t               cfg;
  logic [15:0]        rs_eff;
  logic               cmd_start, cmd_stop, cmd_abort;
  logic               fifo_pop, fifo_empty;
  logic [16:0]        fifo_head;
  state_e             state;
  mode_e              mode;
  logic               ctrl_idle, ctrl_active, run_end, stop_pend;
  logic               launch, eng_cancel, step_wrap, eval_done, eng_final, eng_draining, eng_zmp_fault, eng_busy;
  logic               pub, stance, ds;
  logic [143:0]       pkt_data;
  logic [7:0]         pkt_flags;
  logic [31:0]        sample_count, zmp_last;
  logic [15:0]        step_count;
  logic signed [31:0] odom_x;
  logic               ev_done, ev_aborted, ev_overrun, ev_underrun, ev_zmp_warn, ev_zmp_fault, ev_sat, ev_swing_inc;

  zgs_apb_regs u_regs (
    .PCLK, .PRESETn, .PSEL, .PENABLE, .PWRITE, .PADDR, .PWDATA, .PRDATA, .PREADY, .PSLVERR, .irq,
    .step_valid, .step_ready, .step_len, .step_last,
    .cfg, .rs_eff,
    .cmd_start, .cmd_stop, .cmd_abort,
    .fifo_pop, .fifo_empty, .fifo_head,
    .state, .ctrl_idle, .ctrl_active, .run_end, .step_wrap, .stop_pend,
    .traj_valid, .traj_stale, .mode, .eng_final, .stance, .ds,
    .sample_count, .step_count, .odom_x, .zmp_last,
    .ev_done, .ev_aborted, .ev_overrun, .ev_underrun, .ev_zmp_warn, .ev_zmp_fault, .ev_sat, .ev_swing_inc
  );

  zgs_ctrl u_ctrl (
    .clk          (PCLK),
    .rst_n        (PRESETn),
    .cmd_start, .cmd_stop, .cmd_abort,
    .sample_div   (cfg.sample_div),
    .zmp_fault_en (cfg.zmp_fault_en),
    .eval_done,
    .eng_final,
    .eng_draining,
    .eng_zmp_fault,
    .launch,
    .eng_cancel,
    .traj_valid, .traj_ready,
    .pub,
    .traj_stale,
    .state,
    .idle         (ctrl_idle),
    .active       (ctrl_active),
    .stop_pend,
    .run_end,
    .ev_done, .ev_aborted, .ev_overrun
  );

  zgs_engine u_engine (
    .clk          (PCLK),
    .rst_n        (PRESETn),
    .start        (cmd_start),
    .launch,
    .cancel       (eng_cancel),
    .cfg,
    .rs_eff,
    .stop_pend,
    .fifo_empty,
    .fifo_head,
    .step_wrap,
    .fifo_pop,
    .eval_done,
    .pkt_data,
    .pkt_flags,
    .zmp_fault    (eng_zmp_fault),
    .ev_underrun, .ev_swing_inc, .ev_sat, .ev_zmp_warn, .ev_zmp_fault,
    .busy         (eng_busy),
    .final_o      (eng_final),
    .draining     (eng_draining),
    .mode,
    .stance,
    .ds,
    .step_count,
    .odom_x,
    .zmp_last
  );

  zgs_out u_out (
    .clk   (PCLK),
    .rst_n (PRESETn),
    .start (cmd_start),
    .pub,
    .pkt_data,
    .pkt_flags,
    .traj_valid, .traj_ready, .traj_data, .traj_user,
    .sample_count
  );

endmodule
