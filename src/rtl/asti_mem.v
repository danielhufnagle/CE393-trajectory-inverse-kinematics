module asti_mem #(
    parameter DW = 8, // data width
    parameter AW = 11, // address width
    parameter DEPTH = 1312 // total addresses
) (
    input wire clk, // clock signal
    input wire we, // write enable signal
    input wire [AW-1:0] addr, // address width signal
    input wire [DW-1:0] wr_data, // write data
    output reg [DW-1:0] rd_data // read data
);
    reg [DW-1:0] mem [0:DEPTH-1]; // simulate memory using registers (backup in case of no SRAM)

    always @(posedge clk) begin
        if (we) begin
            mem[addr] <= wr_data;
        end
        rd_data <= mem[addr];
    end
endmodule