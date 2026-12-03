module hgc_top (
  input logic PCLK, PRESETn, PSEL, PENABLE, PWRITE,
  input logic [12:0] PADDR,
  input logic [31:0] PWDATA,
  output logic [31:0] PRDATA,
  output logic PREADY, PSLVERR, irq_zgs, irq_ik, irq,
  input logic step_valid,
  output logic step_ready,
  input logic [15:0] step_len,
  input logic step_last,
  output logic joint_valid,
  input logic joint_ready,
  output logic [191:0] joint_q
);
  logic zgs_sel, zgs_error, ik_wr_en, ik_error;
  logic [31:0] zgs_rdata, ik_rdata, ik_wdata;
  logic [7:0] ik_addr;
  logic traj_valid, traj_ready, traj_stale;
  logic [143:0] traj_data;
  logic [23:0] traj_user;

  hgc_apb_bridge u_bridge (
    .PCLK, .PRESETn, .PSEL, .PENABLE, .PWRITE, .PADDR, .PWDATA,
    .zgs_rdata, .ik_rdata, .zgs_error, .ik_error, .zgs_sel,
    .ik_wr_en, .ik_addr, .ik_wdata, .PRDATA, .PREADY, .PSLVERR
  );
  zgs_top u_zgs (
    .PCLK, .PRESETn, .PSEL(zgs_sel), .PENABLE, .PWRITE,
    .PADDR(PADDR[11:0]), .PWDATA, .PRDATA(zgs_rdata), .PREADY(),
    .PSLVERR(zgs_error), .irq(irq_zgs), .step_valid, .step_ready,
    .step_len, .step_last, .traj_valid, .traj_ready, .traj_stale, .traj_user, .traj_data
  );
  ik_top u_ik (
    .clk(PCLK), .rst_n(PRESETn), .wr_en(ik_wr_en), .addr(ik_addr),
    .wdata(ik_wdata), .rdata(ik_rdata), .pslverr(ik_error),
    .traj_valid, .traj_ready, .traj_data, .traj_user, .traj_stale,
    .q_ready(joint_ready), .q_valid(joint_valid), .joint_q, .irq(irq_ik)
  );
  assign irq = irq_zgs | irq_ik;
endmodule
