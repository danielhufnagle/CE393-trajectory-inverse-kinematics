// APB3 front end for the ZGS and the native IK word port.
module hgc_apb_bridge (
  input logic PCLK, PRESETn, PSEL, PENABLE, PWRITE,
  input logic [12:0] PADDR,
  input logic [31:0] PWDATA, zgs_rdata, ik_rdata,
  input logic zgs_error, ik_error,
  output logic zgs_sel, ik_wr_en,
  output logic [7:0] ik_addr,
  output logic [31:0] ik_wdata, PRDATA,
  output logic PREADY, PSLVERR
);
  logic arm, blocked, access, arm_word, native_rw, native_ro;
  assign access = PRESETn && PSEL && PENABLE;
  assign blocked = !arm && PWRITE && PADDR == 13'h0004 && PWDATA[0];
  assign zgs_sel = PSEL && !PADDR[12] && !blocked;
  assign arm_word = PADDR == 13'h10b4;

  // Decode full aligned byte addresses before enabling the eight-bit port.
  always_comb begin
    native_rw = 1'b0;
    native_ro = 1'b0;
    case (PADDR)
      13'h1000, 13'h1008, 13'h100c, 13'h1010, 13'h1014,
      13'h1018, 13'h10b0: native_rw = 1'b1;
      13'h1004, 13'h101c, 13'h1020, 13'h1024: native_ro = 1'b1;
      default: native_rw = PADDR[1:0] == 0 &&
                 ((PADDR >= 13'h1040 && PADDR <= 13'h1078) ||
                  (PADDR >= 13'h1080 && PADDR <= 13'h10ac));
    endcase
  end
  assign ik_addr = PADDR[7:0];
  assign ik_wdata = PWDATA;
  assign ik_wr_en = access && PWRITE && native_rw;

  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) arm <= 1'b0;
    else if (access && PWRITE && arm_word) arm <= PWDATA[0];
  end

  assign PREADY = 1'b1;
  always_comb begin
    PRDATA = '0;
    PSLVERR = 1'b0;
    if (access) begin
      if (!PADDR[12]) begin
        PSLVERR = blocked || zgs_error;
        if (!PWRITE && !PSLVERR) PRDATA = zgs_rdata;
      end else if (arm_word) begin
        if (!PWRITE) PRDATA = {31'd0, arm};
      end else if (native_rw || (native_ro && !PWRITE)) begin
        if (PWRITE) PSLVERR = ik_error;
        else PRDATA = ik_rdata;
      end else PSLVERR = 1'b1;
    end
  end
endmodule
