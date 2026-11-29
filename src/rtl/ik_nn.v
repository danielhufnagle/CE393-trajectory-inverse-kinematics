`define S_IDLE 3'd0
`define S_BIAS 3'd1
`define S_LOAD 3'd2
`define S_MAC 3'd3
`define S_WRITE 3'd4

module ik_nn(
    input wire clk, // clock
    input wire rst_n, // active low reset (async)
    input wire start, // signal to start
    input wire [23:0] x8, // (x, y, z) triple (each int8)
    input wire [7:0] w_rdata, // weight data
    input wire [31:0] b_rdata, // bias data
    input wire [3:0] s_rdata, // shift data
    output reg done, // signal that inference finished
    output wire busy, // inference in progress
    output reg [95:0] q_flat, // joint angles
    output reg [10:0] w_addr, // weight address
    output wire [6:0] bs_addr // bias and shift address
);
    reg [2:0] st; // FSM state
    reg [1:0] layer; // current neural net layer
    reg [5:0] n; // neuron index inside current layer
    reg [5:0] i; // input index inside current neuron
    reg [10:0] w_ptr; // base weight address for current neuron
    reg [6:0] g; // global neuron number
    reg signed [31:0] acc; // accumulator
    reg [3:0] sh; // shift amount for current neuron
    reg signed [7:0] xin [0:2]; // x, y, z block
    reg [7:0] h1 [0:31]; // layer 1 output (32 neuron results)
    reg [7:0] h2 [0:31]; // layer 2 output (32 neuron results)
    wire [5:0] fan_in; // number inputs per neuron
    wire [5:0] fan_out; // outputs per neuron
    wire [7:0] h1_i; // activation for current weight
    wire [7:0] h2_i; // activation for current weight
    reg signed [8:0] a_op; // multiplier's activation input
    wire signed [7:0] w_s; // signed weight data
    wire signed [16:0] prod; // product
    wire signed [31:0] shifted; // right shifted accumulated value
    wire [7:0] hval; // hidden layer output
    wire [15:0] qval; // output layer value

    assign busy = (st != `S_IDLE);
    assign bs_addr = g;
    assign fan_in = (layer == 2'd1) ? 6'd3 : 6'd32;
    assign fan_out = (layer == 2'd3) ? 6'd6 : 6'd32;
    assign h1_i = h1[i[4:0]];
    assign h2_i = h2[i[4:0]];
    assign w_s = w_rdata;
    assign prod = w_s * a_op;
    assign shifted = acc >>> sh;
    assign hval = acc[31] ? 8'd0 :
                  (shifted > 255) ? 8'd255 :
                  shifted[7:0];
    assign qval = (shifted > 32767) ? 16'h7FFF :
                  (shifted < -32767) ? 16'h8000 :
                  shifted[15:0];

    always @* begin
        case (st)
            `S_MAC:
                w_addr = w_ptr + {5'd0, i} + 11'd1;
            default:
                w_addr = w_ptr;
        endcase 
    end

    always @* begin
        case (layer)
            2'd1:
                a_op = {xin[i[1:0]][7], xin[i[1:0]]};
            2'd2:
                a_op = {1'b0, h1_i};
            default:
                a_op = {1'b0, h2_i};
        endcase
    end

    integer k;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= `S_IDLE;
            done <= 1'b0;
            layer <= 2'd1;
            n <= 6'd0;
            i <= 6'd0;
            w_ptr <= 11'd0;
            g <= 7'd0;
            acc <= 32'sd0;
            sh <= 4'd0;
            q_flat <= 96'd0;
            for (k = 0; k < 3; k = k + 1) begin
                xin[k] <= 8'sd0;
            end
            for (k = 0; k < 32; k = k + 1) begin
                h1[k] <= 8'd0;
                h2[k] <= 8'd0;
            end
        end
        else begin
            done <= 1'b0;
            case (st)
                `S_IDLE: begin
                    if (start) begin
                        xin[0] <= x8[7:0];
                        xin[1] <= x8[15:8];
                        xin[2] <= x8[23:16];
                        layer <= 2'd1;
                        n <= 6'd0;
                        i <= 6'd0;
                        w_ptr <= 11'd0;
                        g <= 7'd0;
                        st <= `S_BIAS;
                    end
                end
                `S_BIAS: begin
                    st <= `S_LOAD;
                end
                `S_LOAD: begin
                    acc <= b_rdata;
                    sh <= s_rdata;
                    i <= 6'd0;
                    st <= `S_MAC;
                end
                `S_MAC: begin
                    acc <= acc + prod;
                    if (i == fan_in - 6'd1) begin
                        st <= `S_WRITE;
                    end
                    else begin
                        i <= i + 6'd1;
                    end
                end
                `S_WRITE: begin
                    case (layer)
                        2'd1: begin
                            h1[n[4:0]] <= hval;
                        end
                        2'd2: begin
                            h2[n[4:0]] <= hval;
                        end
                        default: begin
                            q_flat[16 * n[2:0] +: 16] <= qval;
                        end
                    endcase
                    w_ptr <= w_ptr + {5'd0, fan_in};
                    g <= g + 7'd1;
                    if (n == fan_out - 6'd1) begin
                        n <= 6'd0;
                        if (layer == 2'd3) begin
                            st <= `S_IDLE;
                            done <= 1'b1;
                        end
                        else begin
                            layer <= layer + 2'd1;
                            st <= `S_BIAS;
                        end
                    end
                    else begin
                        n <= n + 6'd1;
                        st <= `S_BIAS;
                    end
                end
                default: begin
                    st <= `S_IDLE;
                end
            endcase
        end
    end
endmodule