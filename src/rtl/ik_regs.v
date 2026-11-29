`define A_CTRL 8'h00
`define A_STATUS 8'h04
`define A_FLAGS 8'h08
`define A_IRQ_EN 8'h0C
`define A_DEADLINE 8'h10
`define A_MADDR 8'h14
`define A_MDATA 8'h18
`define A_PCNT 8'h1C
`define A_SCNT 8'h20
`define A_MAXC 8'h24
`define A_DQ 8'hB0

module ik_regs(
    input wire clk, // clock signal
    input wire rst_n, // active low reset (async)
    input wire wr_en, // write enable
    input wire [7:0] addr, // address
    input wire [31:0] wr_data, // data to be written
    input wire busy, // signal when the inverse kinematics controller is busy
    input wire [2:0] state, // inverse kinematics controller state
    input wire set_deadline, // signal for when a packet took longer than deadline
    input wire set_limit, // signal for when a joint angle was clamped
    input wire set_rate, // signal for when a joint change was clamped
    input wire set_stale, // signal for when the input module drops a stale packet
    input wire [31:0] packet_count, // number of packets completed
    input wire [31:0] stale_count, // number of stale packets dropped
    input wire [31:0] max_cycles, // largest number of cycles for a packet to go from capture to output
    output reg [31:0] rd_data, // data that was read
    output wire pslverr, // APB error response 
    output wire clear_hist, // signal to forget previous joint angles
    output reg [31:0] deadline, // maximum allowed cycles per packet
    output wire [239:0] geom, // geometry constants
    output wire [383:0] jlim, // joint limits
    output reg [15:0] dq_max, // maximum change per packet for any joint
    output wire mem_we_w, // write enable for weights
    output wire mem_we_b, // write enable for biases
    output wire mem_we_s, // write enable for shifts
    output wire [10:0] mem_addr_w, // weight memory address
    output wire [6:0] mem_addr_bs, // bias and shift memory address
    output wire [31:0] mem_wr_data, // data to be written to memory
    output wire irq // interrupt
);

    // internal signals
    reg [15:0] geom_r [0:14]; // storage for geomety registers
    reg [31:0] jlim_r [0:11]; // storage for joint limits
    reg [10:0] maddr; // memory address
    reg [4:0] flags; // error flags
    reg [4:0] irq_en; // interrupt enable mask
    wire mdata_wr; // signal that current cycle is a write to memory
    wire in_range; // address is in range
    wire mem_ok; // memory write accepted
    wire mem_bad; // memory write rejected
    wire [10:0] boff; // offset into bias memory
    wire [10:0] soff; // offset into shift memory
    wire geom_wr; // writing to geometry regsiter
    wire jlim_wr; // writing to joint limit register
    wire [3:0] jidx; // register index within the jlim register block

    assign clear_hist = wr_en && addr == `A_CTRL && wr_data[0];
    assign mdata_wr = wr_en && addr == `A_MDATA;
    assign in_range = maddr < 11'd1452;
    assign mem_ok = mdata_wr && !busy && in_range;
    assign mem_bad = mdata_wr && (busy || !in_range);
    assign pslverr = mem_bad;
    assign boff = maddr - 11'd1312;
    assign soff = maddr - 11'd1382;
    assign mem_we_w = mem_ok && maddr < 11'd1312;
    assign mem_we_b = mem_ok && maddr >= 11'd1312 && maddr < 11'd1382;
    assign mem_we_s = mem_ok && maddr >= 11'd1382;
    assign mem_addr_w = maddr;
    assign mem_addr_bs = mem_we_b ? boff[6:0] : soff[6:0];
    assign mem_wr_data = wr_data;
    assign geom_wr = wr_en && addr[7:6] == 2'b01 && addr[5:2] != 4'hF;
    assign jlim_wr = wr_en && addr >= 8'h80 && addr <= 8'hAC;
    assign jidx = addr[5:2];
    assign irq = |(flags & irq_en);

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 15; i = i + 1) begin
                geom_r[i] <= 16'd0;
            end
            for (i = 0; i < 12; i = i + 1) begin
                jlim_r[i] <= 32'h7FFF8000;
            end
            dq_max <= 16'h7FFF;
            deadline <= 32'd5000;
            maddr <= 11'd0;
            flags <= 5'd0;
            irq_en <= 5'd0;
        end
        else begin
            if (geom_wr) begin
                geom_r[addr[5:2]] <= wr_data[15:0];
            end
            if (jlim_wr) begin
                jlim_r[jidx] <= wr_data;
            end
            if (wr_en && addr == `A_DQ) begin
                dq_max <= wr_data[15:0];
            end
            if (wr_en && addr == `A_DEADLINE) begin
                deadline <= wr_data;
            end
            if (wr_en && addr == `A_IRQ_EN) begin
                irq_en <= wr_data[4:0];
            end
            if (wr_en && addr == `A_MADDR) begin
                maddr <= wr_data[10:0];
            end
            else if (mdata_wr) begin
                maddr <= maddr + 11'd1;
            end
            flags <= (flags & 
                      ~((wr_en && addr == `A_FLAGS) ? wr_data[4:0] : 5'd0)) |
                      {mem_bad, set_stale, set_rate, set_limit, set_deadline};
        end
    end

    genvar g;
    generate
        for (g = 0; g < 15; g = g + 1) begin : g_geom
            assign geom[16 * g +: 16] = geom_r[g];
        end
        for (g = 0; g < 12; g = g + 1) begin : g_jlim
            assign jlim[32 * g +: 32] = jlim_r[g];
        end
    endgenerate

    always @* begin
        case (addr)
            `A_STATUS: begin
                rd_data = {28'd0, busy, state};
            end
            `A_FLAGS: begin
                rd_data = {27'd0, flags};
            end
            `A_IRQ_EN: begin
                rd_data = {27'd0, irq_en};
            end
            `A_DEADLINE: begin
                rd_data = deadline;
            end
            `A_MADDR: begin
                rd_data = {21'd0, maddr};
            end
            `A_PCNT: begin
                rd_data = packet_count;
            end
            `A_SCNT: begin
                rd_data = stale_count;
            end
            `A_MAXC: begin
                rd_data = max_cycles;
            end
            `A_DQ: begin
                rd_data = {16'd0, dq_max};
            end
            default: begin
                if (addr[7:6] == 2'b01 && addr[5:2] != 4'hF) begin
                    rd_data = {16'd0, geom_r[addr[5:2]]};
                end
                else if (addr >= 8'h80 && addr <= 8'hAC) begin
                    rd_data = jlim_r[jidx];
                end
                else begin
                    rd_data = 32'd0;
                end
            end
        endcase 
    end
endmodule