// Support-aware ZMP bounds check (spec ZN-06). Purely combinational.
//   single support: stance-foot rectangle; double support: bounding box of both feet.
//   fault = point outside the box; warn = point outside the box shrunk by the margin (fault implies warn).
module zgs_zmp_mon (
  input  logic signed [15:0] zmp_x,
  input  logic signed [15:0] zmp_y,
  input  logic               stance,     // 0 = left foot is the stance foot
  input  logic               ds,         // double support
  input  logic signed [15:0] other_x,    // x of the non-stance foot (swing_x)
  input  logic [15:0]        toe,
  input  logic [15:0]        heel,
  input  logic signed [15:0] y_in,
  input  logic [15:0]        y_out,
  input  logic [15:0]        margin,
  output logic               warn,
  output logic               fault
);
  // 19-bit signed arithmetic: |operands| <= 2^16, sums of three terms fit.
  logic signed [18:0] zx, zy, o, xlo, xhi, ylo, yhi, m, tw, hw, yiw, yow;

  always_comb begin
    zx  = 19'(zmp_x);
    zy  = stance ? -19'(zmp_y) : 19'(zmp_y);       // reflect so the stance foot is on the +y side
    o   = 19'(other_x);
    tw  = $signed({3'b000, toe});
    hw  = $signed({3'b000, heel});
    yiw = 19'(y_in);
    yow = $signed({3'b000, y_out});
    m   = $signed({3'b000, margin});

    if (ds) begin
      xlo = ((o < 19'sd0) ? o : 19'sd0) - hw;
      xhi = ((o > 19'sd0) ? o : 19'sd0) + tw;
      ylo = -yow;
      yhi = yow;
    end else begin
      xlo = -hw;
      xhi = tw;
      ylo = yiw;
      yhi = yow;
    end

    fault = (zx < xlo)     || (zx > xhi)     || (zy < ylo)     || (zy > yhi);
    warn  = (zx < xlo + m) || (zx > xhi - m) || (zy < ylo + m) || (zy > yhi - m);
  end
endmodule
