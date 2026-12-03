// ZGS (ZMP gait scheduler) shared definitions. Spec: docs/02_architecture_spec.md section 3.
package zgs_pkg;

  localparam logic [31:0] ZGS_ID   = 32'h5A47_5332;  // "ZGS2"
  localparam int unsigned ZGS_LAT  = 14;             // launch cycle -> first traj_valid cycle (ZT-05)
  localparam int unsigned DIV_MIN  = 32;             // minimum SAMPLE_DIV
  localparam int unsigned FIFO_DEPTH = 16;

  // Shadow / active configuration bank (register offsets 0x040..0x080, same order).
  typedef struct packed {
    logic [31:0]        sample_div;
    logic [31:0]        phase_inc;
    logic [31:0]        sig_inc;
    logic [31:0]        ds_start;
    logic [15:0]        sway_amp;
    logic signed [15:0] z_c;
    logic signed [15:0] z_amp;
    logic [15:0]        swing_h;
    logic [15:0]        foot_y;
    logic [15:0]        k_zmp;
    logic [15:0]        ramp_step;
    logic [15:0]        zmp_toe;
    logic [15:0]        zmp_heel;
    logic signed [15:0] zmp_y_in;
    logic [15:0]        zmp_y_out;
    logic [15:0]        zmp_margin;
    logic               planner_sel;
    logic               zmp_fault_en;
  } cfg_t;

  localparam int unsigned CFG_NREG = 17;             // registers per bank

  typedef enum logic [1:0] {ST_IDLE = 2'd0, ST_RUN = 2'd1, ST_DRAIN = 2'd2, ST_FAULT = 2'd3} state_e;
  typedef enum logic [1:0] {MD_RAMP_UP = 2'd0, MD_WALK = 2'd1, MD_CLOSE = 2'd2, MD_RAMP_DN = 2'd3} mode_e;

  // IRQ_STATUS bit positions
  localparam int unsigned IRQ_DONE        = 0;
  localparam int unsigned IRQ_ABORTED     = 1;
  localparam int unsigned IRQ_OVERRUN     = 2;
  localparam int unsigned IRQ_UNDERRUN    = 3;
  localparam int unsigned IRQ_ZMP_WARN    = 4;
  localparam int unsigned IRQ_ZMP_FAULT   = 5;
  localparam int unsigned IRQ_CFG_ERR     = 6;
  localparam int unsigned IRQ_SAT         = 7;
  localparam int unsigned IRQ_SWING_INC   = 8;
  localparam int unsigned IRQ_FIFO_OVF    = 9;
  localparam int unsigned IRQ_COMMIT_DONE = 10;
  localparam int unsigned IRQ_N           = 11;

  // COMMIT validation codes (section 3.2)
  localparam logic [3:0] ERR_NONE       = 4'd0;
  localparam logic [3:0] ERR_DIV_LOW    = 4'd1;
  localparam logic [3:0] ERR_INC_RANGE  = 4'd2;
  localparam logic [3:0] ERR_SIG_LOW    = 4'd3;
  localparam logic [3:0] ERR_DS_RANGE   = 4'd4;
  localparam logic [3:0] ERR_AMP_NEG    = 4'd5;
  localparam logic [3:0] ERR_Z_RANGE    = 4'd6;
  localparam logic [3:0] ERR_RAMP_RANGE = 4'd7;
  localparam logic [3:0] ERR_ZMP_RANGE  = 4'd8;

  // Read one register of a bank; idx = 0 (SAMPLE_DIV) .. 16 (CFG).
  function automatic logic [31:0] cfg_read(input cfg_t c, input logic [4:0] idx);
    unique case (idx)
      5'd0:    return c.sample_div;
      5'd1:    return c.phase_inc;
      5'd2:    return c.sig_inc;
      5'd3:    return c.ds_start;
      5'd4:    return {16'd0, c.sway_amp};
      5'd5:    return {16'd0, c.z_c};
      5'd6:    return {16'd0, c.z_amp};
      5'd7:    return {16'd0, c.swing_h};
      5'd8:    return {16'd0, c.foot_y};
      5'd9:    return {16'd0, c.k_zmp};
      5'd10:   return {16'd0, c.ramp_step};
      5'd11:   return {16'd0, c.zmp_toe};
      5'd12:   return {16'd0, c.zmp_heel};
      5'd13:   return {16'd0, c.zmp_y_in};
      5'd14:   return {16'd0, c.zmp_y_out};
      5'd15:   return {16'd0, c.zmp_margin};
      5'd16:   return {30'd0, c.planner_sel, c.zmp_fault_en};
      default: return 32'd0;
    endcase
  endfunction

  // Return bank c with register idx replaced by d.
  function automatic cfg_t cfg_write(input cfg_t c, input logic [4:0] idx, input logic [31:0] d);
    cfg_t r;
    r = c;
    unique case (idx)
      5'd0:    r.sample_div = d;
      5'd1:    r.phase_inc  = d;
      5'd2:    r.sig_inc    = d;
      5'd3:    r.ds_start   = d;
      5'd4:    r.sway_amp   = d[15:0];
      5'd5:    r.z_c        = d[15:0];
      5'd6:    r.z_amp      = d[15:0];
      5'd7:    r.swing_h    = d[15:0];
      5'd8:    r.foot_y     = d[15:0];
      5'd9:    r.k_zmp      = d[15:0];
      5'd10:   r.ramp_step  = d[15:0];
      5'd11:   r.zmp_toe    = d[15:0];
      5'd12:   r.zmp_heel   = d[15:0];
      5'd13:   r.zmp_y_in   = d[15:0];
      5'd14:   r.zmp_y_out  = d[15:0];
      5'd15:   r.zmp_margin = d[15:0];
      5'd16:   begin r.zmp_fault_en = d[0]; r.planner_sel = d[1]; end
      default: ;
    endcase
    return r;
  endfunction

  // Section 3.2: first failing rule, 0 if the bank is acceptable.
  function automatic logic [3:0] cfg_check(input cfg_t c);
    logic signed [17:0] zabs, zhi, zlo;
    zabs = c.z_amp[15] ? -$signed({{2{c.z_amp[15]}}, c.z_amp}) : $signed({2'b00, c.z_amp});
    zhi  = $signed({{2{c.z_c[15]}}, c.z_c}) + zabs;
    zlo  = $signed({{2{c.z_c[15]}}, c.z_c}) - zabs;
    if (c.sample_div < DIV_MIN)                                        return ERR_DIV_LOW;
    if (c.phase_inc == 32'd0 || c.phase_inc > 32'h2000_0000)           return ERR_INC_RANGE;
    if (c.sig_inc < c.phase_inc)                                       return ERR_SIG_LOW;
    if (c.ds_start > 32'h8000_0000)                                    return ERR_DS_RANGE;
    if (c.sway_amp[15] || c.swing_h[15] || c.foot_y[15])               return ERR_AMP_NEG;
    if (zhi > 18'sd32767 || zlo < -18'sd32768)                         return ERR_Z_RANGE;
    if (c.ramp_step == 16'd0 || c.ramp_step > 16'h8000)                return ERR_RAMP_RANGE;
    if (c.zmp_toe[15] || c.zmp_heel[15] || c.zmp_y_out[15] || c.zmp_margin[15] ||
        (c.zmp_y_in > $signed(c.zmp_y_out)))                           return ERR_ZMP_RANGE;
    return ERR_NONE;
  endfunction

endpackage
