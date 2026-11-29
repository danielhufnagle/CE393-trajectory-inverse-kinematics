module ik_geom(
    input wire clk, // clock signal
    input wire rst_n, // active low reset (async)
    input wire start, // start a calculation if high for 1 cycle
    input wire [143:0] packet, // trajectory packet payload
    input wire [239:0] geometry, // robot geometry constants (15 signed 16-bit fields -> 5x (x, y, z) triples)
    output reg done, // signal when all pelvis entries are updated and x_left and x_right are valid
    output wire [23:0] x_left, // left foot offset from robot pelvis (int 8 triple)
    output wire [23:0] x_right // right foot offset from robot pelvis (int 8 triple)
);
    // internal signals
    reg [1:0] ax; // counter for axis (0->x, 1->y, 2->z)
    reg busy; // signal for when axis processing cycles are running
    reg signed [31:0] pel [0:2]; // pelvis position
    wire signed [15:0] com_a; // center of mass coordinate for the current axis
    wire signed [15:0] lf_a; // left foot coordinate
    wire signed [15:0] rf_a; // right foot coordinate
    wire signed [16:0] sum_a; // left foot + right foot
    wire signed [16:0] mid_a; // midpoint between feet
    wire signed [17:0] diff; // how far the center of mass is from where it would be with no pelvis shift
    wire signed [15:0] inv_a; // gain for the axis (Q4.12 fixed point)
    wire signed [33:0] prod; // product of diff * inv_a
    wire signed [31:0] pel_a; // the pelvis coordinate for this axis
    

    // internal functions
    function signed [15:0] f16(input [143:0] v, input integer idx);
        f16 = v[16 * idx +: 16];
    endfunction
    function signed [15:0] g16(input [239:0] v, input integer idx);
        g16 = v[16 * idx +: 16];
    endfunction
    function [7:0] sat8(input signed[31:0] d);
        reg signed [31:0] s;
        begin
            s = d >>> 2;
            sat8 = (s > 127) ? 8'h7F :
                   (s < -128) ? 8'h80 :
                    s[7:0];
        end
    endfunction

    assign com_a = f16(packet, ax);
    assign lf_a = f16(packet, ax + 3);
    assign rf_a = f16(packet, ax + 6);
    assign sum_a = lf_a + rf_a;
    assign mid_a = sum_a >>> 1;
    assign diff = com_a - mid_a - g16(geometry, ax + 3);
    assign inv_a = g16(geometry, ax + 6);
    assign prod = diff * inv_a;
    assign pel_a = mid_a + g16(geometry, ax) + (prod >>> 12);

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ax <= 2'd0;
            busy <= 1'b0;
            done <= 1'b0;
            for (i = 0; i < 3; i = i + 1) begin
                pel[i] <= 32'sd0;
            end
        end
        else begin
            done <= 1'b0;
            if (start) begin
                ax <= 2'd0;
                busy <= 1'b1;
            end
            else if (busy) begin
                pel[ax] <= pel_a;
                if (ax == 2'd2) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end
                ax <= ax + 2'd1;
            end
        end
    end

    genvar a;
    generate
        for (a = 0; a < 3; a = a + 1) begin
            wire signed [31:0] dl; // left foot offset from pelvis (before scaling)
            wire signed [31:0] dr; // right foot offset from pelvis (before scaling)
            assign dl = f16(packet, a + 3) - pel[a] - g16(geometry, a + 9);
            assign dr = f16(packet, a + 6) - pel[a] - g16(geometry, a + 12);
            assign x_left[8 * a +: 8] = sat8(dl);
            assign x_right[8 * a +: 8] = sat8(a == 1 ? -dr : dr);
        end
    endgenerate

endmodule