// Testbench for ik_top (the neural IK, no zmp gait scheduler yet)
//
// There are two phases for testing
// 1 (All data is good)
// the IK registers and network memories are loaded from the 0x1xx lines
// of apb_init.txt, the packets in traj.txt are fed into the trajectory port with random gaps, and
// every joint packet is compared with joints.txt (the software reference). The motor side
// (q_ready) stalls at random. Then the IK registers in final.txt are read back, and MAX_CYCLES
// must be below the sample period.
//
// 2 (Checking for potential errors when processing bad data)
// Test register read-back of every configuration register written in phase 1
// Test memory write out of range: PSLVERR, FLAGS[4], FLAGS write-1-to-clear
// Test stale packet: dropped, no joint packet, STALE_COUNT and FLAGS[3], irq gated by IRQ_EN
// Test memory write while busy: PSLVERR, FLAGS[4], and the memory is left intact
// Test deadline setting (DEADLINE below the packet's cycles sets FLAGS[0])
// Memory write while busy and deadline testing resend packet 0. It starts a run, so the rate-limit history is cleared and the
// result must equal joint packet 0 again.
//
// Checked throughout: joint_q and q_valid hold while q_valid && !q_ready, and no joint packet
// comes out that was not asked for.
//
//   iverilog -g2012 -o tb_ik rtl/*.v tb/tb_ik_top.v
//   vvp tb_ik +dir=tb/normal       (also tb/stress, tb/fault; +seed=N changes the random timing)

`timescale 1ns/1ps

// register addresses (same as ik_regs.v)
`ifndef A_CTRL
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
`endif

`define MAXP 4096 // maximum number of packets in a vector set
`define TIMEOUT 20000 // cycles to wait for a requested joint packet

module tb_ik_top;
    // DUT signals
    reg clk; // clock
    reg rst_n; // active low reset (async)
    reg wr_en; // write enable for APB registers
    reg [7:0] addr; // address for APB registers
    reg [31:0] wdata; // write data for APB registers
    wire [31:0] rdata; // register read data
    wire pslverr; // memory data write rejected
    reg [143:0] traj_data; // trajectory data payload
    reg [23:0] traj_user; // trajectory packet header
    reg traj_valid; // trajectory is valid
    reg traj_stale; // trajectory packet is stale
    wire traj_ready; // DUT ready to take in trajectory
    wire [191:0] joint_q; // output joint angles
    wire q_valid; // joint angles are valid
    reg q_ready; // motor interface ready to receive joint angles
    wire irq; // interrupt

    // vectors
    reg [143:0] v_data [0:`MAXP-1]; // trajectory payloads from traj.txt
    reg [23:0] v_user [0:`MAXP-1]; // trajectory headers from traj.txt
    reg [191:0] v_q [0:`MAXP-1]; // expected joint angles from joints.txt
    reg [31:0] cfg_val [0:255]; // configuration register values written in phase 1
    reg cfg_set [0:255]; // configuration register was written in phase 1
    reg [8*256-1:0] dir; // vector directory
    integer fd; // file descriptor
    integer r; // $fscanf return value
    integer i; // loop index
    integer n_expected; // number of packets in the vector set
    integer div; // sample period in cycles
    integer stall; // stall setting from info.txt (unused)
    integer seed; // random seed

    // checker state
    integer errors; // register / directed test errors
    integer joint_n; // joint packets received
    integer joint_err; // joint packet mismatches
    integer proto_err; // handshake protocol errors
    integer expect_n; // joint packets requested so far
    integer idle_cycles; // cycles spent waiting for a requested joint packet
    reg phase2; // running the directed tests
    reg [191:0] exp_q; // expected joint packet in phase 2
    reg held; // joint packet was stalled last cycle
    reg [191:0] held_q; // joint packet that was stalled last cycle
    reg stall_on; // enable random backpressure on q_ready
    reg last_pslverr; // pslverr seen during the last register write

    // main sequence
    reg [11:0] a; // address from a vector file
    reg [31:0] d; // data from a vector file
    reg [31:0] m; // mask from a vector file
    reg [31:0] got; // register read value
    reg [31:0] max_cycles; // MAX_CYCLES read back after phase 1
    reg [31:0] pcnt; // PACKET_COUNT before a directed test
    reg [31:0] scnt; // STALE_COUNT before a directed test
    integer gap; // idle cycles before the next packet
    integer phase1_err; // total errors at the end of phase 1

    ik_top u_dut(
        .clk(clk),
        .rst_n(rst_n),
        .wr_en(wr_en),
        .addr(addr),
        .wdata(wdata),
        .rdata(rdata),
        .pslverr(pslverr),
        .traj_data(traj_data),
        .traj_user(traj_user),
        .traj_valid(traj_valid),
        .traj_stale(traj_stale),
        .traj_ready(traj_ready),
        .joint_q(joint_q),
        .q_valid(q_valid),
        .q_ready(q_ready),
        .irq(irq)
    );

    initial begin
        clk = 1'b0;
        rst_n = 1'b0;
        wr_en = 1'b0;
        addr = 8'd0;
        wdata = 32'd0;
        traj_data = 144'd0;
        traj_user = 24'd0;
        traj_valid = 1'b0;
        traj_stale = 1'b0;
        q_ready = 1'b1;
        errors = 0;
        joint_n = 0;
        joint_err = 0;
        proto_err = 0;
        expect_n = 0;
        idle_cycles = 0;
        phase2 = 1'b0;
        held = 1'b0;
        stall_on = 1'b0;
    end

    always #500 clk = ~clk;

    task fail(input [8*80-1:0] msg);
        begin
            errors = errors + 1;
            $display("  FAIL: %0s", msg);
        end
    endtask

    // register access (the chip's APB decode, reduced to one write strobe)
    task reg_write(input [7:0] wa, input [31:0] wd);
        begin
            @(negedge clk);
            addr = wa;
            wdata = wd;
            wr_en = 1'b1;
            #1 last_pslverr = pslverr;
            @(negedge clk);
            wr_en = 1'b0;
        end
    endtask

    task reg_read(input [7:0] ra, output [31:0] rd);
        begin
            @(negedge clk);
            addr = ra;
            #1 rd = rdata;
        end
    endtask

    task expect_reg(input [7:0] ea, input [31:0] exp, input [31:0] mask);
        reg [31:0] rv; // value read back
        begin
            reg_read(ea, rv);
            if ((rv & mask) !== (exp & mask)) begin
                $display("  register %h: got %h, expected %h", ea, rv & mask, exp & mask);
                errors = errors + 1;
            end
        end
    endtask

    // trajectory driver
    task send(input [143:0] sd, input [23:0] su, input ss);
        begin
            @(negedge clk);
            traj_data = sd;
            traj_user = su;
            traj_stale = ss;
            traj_valid = 1'b1;
            while (!traj_ready) begin
                @(negedge clk); // ready only changes on posedge
            end
            @(negedge clk);
            traj_valid = 1'b0;
            traj_stale = 1'b0;
            traj_data = {144{1'bx}}; // must not be sampled again
            traj_user = {24{1'bx}};
        end
    endtask

    task wait_drained;
        begin
            while (joint_n < expect_n) begin
                @(posedge clk);
            end
            repeat (5) @(posedge clk);
        end
    endtask

    // joint checker and protocol checks
    always @(posedge clk) begin
        if (rst_n) begin
            if (held && (!q_valid || joint_q !== held_q)) begin
                if (proto_err < 5) begin
                    $display("  protocol: joint packet changed while stalled");
                end
                proto_err = proto_err + 1;
            end
            held = q_valid && !q_ready;
            held_q = joint_q;
            if (q_valid && q_ready) begin
                if (joint_n >= expect_n) begin
                    if (proto_err < 5) begin
                        $display("  protocol: unexpected joint packet %0d", joint_n);
                    end
                    proto_err = proto_err + 1;
                end
                else if (joint_q !== (phase2 ? exp_q : v_q[joint_n])) begin
                    if (joint_err < 10) begin
                        $display("  joint packet %0d mismatch:\n    got %h\n    exp %h", joint_n,
                                 joint_q, phase2 ? exp_q : v_q[joint_n]);
                    end
                    joint_err = joint_err + 1;
                end
                joint_n = joint_n + 1;
            end
        end
    end

    // random backpressure from the motor side
    always @(negedge clk) begin
        q_ready = stall_on ? ($random(seed) % 4) != 0 : 1'b1;
    end

    // watchdog: fails if a requested joint packet does not arrive in time
    always @(posedge clk) begin
        if (joint_n < expect_n && !(q_valid && q_ready)) begin
            idle_cycles = idle_cycles + 1;
        end
        else begin
            idle_cycles = 0;
        end
        if (idle_cycles > `TIMEOUT) begin
            $display("TIMEOUT waiting for joint packet %0d of %0d", joint_n, expect_n);
            $display("FAIL");
            $finish;
        end
    end

    initial begin
        if (!$value$plusargs("dir=%s", dir)) begin
            dir = "tb/normal";
        end
        if (!$value$plusargs("seed=%d", seed)) begin
            seed = 7;
        end

        // load vectors
        fd = $fopen({dir, "/info.txt"}, "r");
        if (fd == 0) begin
            $display("cannot open %0s/info.txt", dir);
            $finish;
        end
        r = $fscanf(fd, "%d %d %d\n", n_expected, div, stall);
        $fclose(fd);
        if (n_expected > `MAXP) begin
            $display("too many packets for MAXP");
            $finish;
        end
        fd = $fopen({dir, "/traj.txt"}, "r");
        for (i = 0; i < n_expected; i = i + 1) begin
            r = $fscanf(fd, "%h %h\n", v_data[i], v_user[i]);
        end
        $fclose(fd);
        fd = $fopen({dir, "/joints.txt"}, "r");
        for (i = 0; i < n_expected; i = i + 1) begin
            r = $fscanf(fd, "%h\n", v_q[i]);
        end
        $fclose(fd);
        for (i = 0; i < 256; i = i + 1) begin
            cfg_set[i] = 1'b0;
        end

        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        // phase 1: golden stream
        $display("phase 1: %0s, %0d packets", dir, n_expected);
        fd = $fopen({dir, "/apb_init.txt"}, "r");
        while ($fscanf(fd, "%h %h\n", a, d) == 2) begin
            if (a[11:8] == 4'h1) begin
                reg_write(a[7:0], d);
                if (last_pslverr) begin
                    fail("PSLVERR during configuration");
                end
                cfg_val[a[7:0]] = d;
                cfg_set[a[7:0]] = 1'b1;
            end
        end
        $fclose(fd);

        stall_on = 1'b1;
        expect_n = n_expected;
        for (i = 0; i < n_expected; i = i + 1) begin
            gap = $random(seed) % 8; // 0..7 idle cycles, sometimes a long pause
            if (gap < 0) begin
                gap = -gap;
            end
            if (gap == 7) begin
                gap = 4000;
            end
            repeat (gap) @(negedge clk);
            send(v_data[i], v_user[i], 1'b0);
        end
        wait_drained;
        stall_on = 1'b0;

        fd = $fopen({dir, "/final.txt"}, "r");
        while ($fscanf(fd, "%h %h %h\n", a, d, m) == 3) begin
            if (a[11:8] == 4'h1) begin
                expect_reg(a[7:0], d, m);
            end
        end
        $fclose(fd);
        reg_read(`A_MAXC, max_cycles);
        if (max_cycles >= div) begin
            fail("MAX_CYCLES not below the sample period");
        end
        $display("  %0d/%0d joint packets, %0d mismatches, max %0d IK cycles per packet",
                 joint_n, n_expected, joint_err, max_cycles);
        phase1_err = errors + joint_err + proto_err;

        // phase 2: directed tests
        phase2 = 1'b1;
        exp_q = v_q[0];

        $display("T1 register read-back");
        for (i = `A_IRQ_EN; i <= `A_DQ; i = i + 4) begin
            if (cfg_set[i] && i != `A_MADDR && i != `A_MDATA) begin
                expect_reg(i, cfg_val[i],
                           (i >= 8'h40 && i <= 8'h78) || i == `A_DQ ? 32'h0000FFFF :
                           i == `A_IRQ_EN ? 32'h1F : 32'hFFFFFFFF);
            end
        end

        $display("T2 memory write out of range");
        reg_write(`A_FLAGS, 32'h1F);
        expect_reg(`A_FLAGS, 32'h0, 32'h1F);
        reg_write(`A_MADDR, 32'd1452);
        reg_write(`A_MDATA, 32'h0000_00AA);
        if (!last_pslverr) begin
            fail("no PSLVERR for MEM_ADDR 1452");
        end
        expect_reg(`A_FLAGS, 32'h10, 32'h1F);
        reg_write(`A_FLAGS, 32'h10);
        expect_reg(`A_FLAGS, 32'h0, 32'h1F);

        $display("T3 stale packet");
        reg_read(`A_PCNT, pcnt);
        reg_read(`A_SCNT, scnt);
        reg_write(`A_IRQ_EN, 32'h08);
        if (irq) begin
            fail("irq set with no flag");
        end
        send(v_data[1], v_user[1], 1'b1);
        repeat (6000) @(posedge clk); // longer than one packet: nothing may come out
        expect_reg(`A_SCNT, scnt + 32'd1, 32'hFFFFFFFF);
        expect_reg(`A_PCNT, pcnt, 32'hFFFFFFFF);
        expect_reg(`A_FLAGS, 32'h08, 32'h1F);
        expect_reg(`A_STATUS, 32'h0, 32'hF);
        if (!irq) begin
            fail("irq not set for stale flag with IRQ_EN[3]");
        end
        reg_write(`A_IRQ_EN, 32'h00);
        #1;
        if (irq) begin
            fail("irq still set with IRQ_EN cleared");
        end
        reg_write(`A_FLAGS, 32'h08);
        expect_reg(`A_FLAGS, 32'h0, 32'h1F);
        reg_write(`A_IRQ_EN, cfg_set[`A_IRQ_EN] ? cfg_val[`A_IRQ_EN] : 32'h0);

        $display("T4 memory write while busy");
        expect_n = expect_n + 1;
        send(v_data[0], v_user[0], 1'b0);
        got = 32'd0;
        while (!got[3]) begin
            reg_read(`A_STATUS, got);
        end
        reg_write(`A_MADDR, 32'd0);
        reg_write(`A_MDATA, 32'h0000_007F); // would corrupt weight 0 if accepted
        if (!last_pslverr) begin
            fail("no PSLVERR for MEM_DATA while busy");
        end
        wait_drained;
        expect_reg(`A_FLAGS, 32'h10, 32'h10);
        expect_reg(`A_PCNT, pcnt + 32'd1, 32'hFFFFFFFF);
        reg_write(`A_FLAGS, 32'h1F);

        $display("T5 deadline miss");
        reg_write(`A_DEADLINE, 32'd100);
        expect_n = expect_n + 1;
        send(v_data[0], v_user[0], 1'b0);
        wait_drained;
        expect_reg(`A_FLAGS, 32'h01, 32'h01);
        reg_write(`A_DEADLINE, cfg_set[`A_DEADLINE] ? cfg_val[`A_DEADLINE] : 32'd5000);
        reg_write(`A_FLAGS, 32'h1F);

        // summary
        $display("----------------------------------------------------------------");
        $display("%0s: phase 1 %0s, %0d joint packets total, joint mismatches %0d,",
                 dir, phase1_err == 0 ? "ok" : "errors", joint_n, joint_err);
        $display("protocol errors %0d, register / directed errors %0d", proto_err, errors);
        if (errors == 0 && joint_err == 0 && proto_err == 0 && joint_n == expect_n) begin
            $display("PASS");
        end
        else begin
            $display("FAIL");
        end
        $finish;
    end
endmodule
