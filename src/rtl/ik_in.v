module ik_in(
    input wire clk, // clock signal
    input wire rst_n, // active low reset (async)
    input wire [143:0] trajectory_data, // payload of trajectory packet
    input wire [23:0] trajectory_user, // header bits of trajectory packet
    input wire trajectory_valid, // scheduler signal that goes high when valid packet is in
    input wire trajectory_stale, // scheduler signal that goes high when the trajectory packet is stale
    input wire pop, // signal to consume head entry from FIFO buffers
    output wire trajectory_ready, // signal to let scheduler know there is space open in the FIFO
    output wire empty, // signal to say FIFO is empty (no trajectory data)
    output wire [143:0] head_data, // oldest trajectory packet payload
    output wire [23:0] head_user, // oldest trajectory packet header
    output wire stale_drop // signal for when a stale packet is taken and then dropped
);
    // internal signals
    reg [167:0] buf0; // FIFO slot (stores header + payload)
    reg [167:0] buf1; // FIFO slot (stores header + payload)
    reg write_ptr; // slot to write to (0 -> buf0, 1 -> buf1)
    reg read_ptr; // slot to read from (0 -> buf0, 1 -> buf1)
    reg[1:0] count; // number of entries in FIFO
    wire accept; // signal to accept packet
    wire push; // signal to push packet to FIFO
    wire do_pop; // signal to actually do a pop from the FIFO
    wire [167:0] head; // head signal

    assign trajectory_ready = (count != 2'd2);
    assign accept = (trajectory_valid && trajectory_ready);
    assign stale_drop = (accept && trajectory_stale);
    assign push = (accept && !trajectory_stale);
    assign do_pop = (pop && count != 2'd0);
    assign empty = (count == 2'd0);
    assign head = read_ptr ? buf1 : buf0;
    assign head_data = head[143:0];
    assign head_user = head[167:144];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            buf0 <= 168'd0;
            buf1 <= 168'd0;
            write_ptr <= 1'b0;
            read_ptr <= 1'b0;
            count <= 2'd0;
        end
        else begin
            if (push) begin
                if (write_ptr) begin
                    buf1 <= {trajectory_user, trajectory_data};
                end
                else begin
                    buf0 <= {trajectory_user, trajectory_data};
                end
                write_ptr <= ~write_ptr;
            end
            if (do_pop) begin
                read_ptr <= ~read_ptr;
            end
            count <= count + {1'b0, push} - {1'b0, do_pop};
        end
    end
endmodule