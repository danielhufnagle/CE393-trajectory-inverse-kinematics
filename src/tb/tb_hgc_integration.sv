// Group testbench for hgc_top with Daniel's real IK at 9c33187.
//
// I-03 checks that START waits for ARM and compares 601 joint packets.
// Setup and expected joints are in src/tb/hgc/single/.
//
//   bash src/tb/run_hgc.sh integration

`timescale 1ns/1ps

module tb_hgc_integration;
  `include "hgc_common.svh"

  int motors, expected_fd;
  bit motor_held, prev_motor_ready;
  logic [191:0] held_q;
  logic [31:0] nominal_bank[0:16];
  logic [191:0] expected_q;  // module scope: Icarus cannot $fscanf into an automatic variable
  task automatic observe_endpoint();
    if (!PRESETn) begin motors=0; motor_held=0; prev_motor_ready=1; end
    else begin
      ck(((^({joint_ready,joint_valid})) !== 1'bx),"unknown motor control");
      if (joint_ready!=prev_motor_ready) $fdisplay(trace_fd,"K %0d %b",cycle,joint_ready);
      prev_motor_ready=joint_ready;
      if (motor_held) ck(joint_valid && joint_q===held_q,"stalled motor changed");
      if (joint_valid) begin
        ck(((^(joint_q)) !== 1'bx),"unknown joint payload");
        if (!motor_held) $fdisplay(trace_fd,"J %0d %048h",cycle,joint_q);
        if (joint_ready) begin
          ck($fscanf(expected_fd,"%h",expected_q)==1,"missing expected joint packet");
          ck(joint_q===expected_q,$sformatf("joint %0d: got %048h expected %048h",
                                          motors,joint_q,expected_q));
          $fdisplay(trace_fd,"M %0d %048h",cycle,joint_q);
          motors++;
        end
        held_q=joint_q;
      end
      motor_held=joint_valid && !joint_ready;
    end
  endtask

  function automatic logic [191:0] hexword(input string s, input int digits);
    logic [191:0] value;
    byte c;
    if (s.len()!=digits) fail($sformatf("expected %0d hex digits, got '%s'",digits,s));
    for (int i=0;i<s.len();i++) begin
      c=s[i];
      if (!((c>="0" && c<="9") || (c>="A" && c<="F") || (c>="a" && c<="f"))) fail({"bad hex: ",s});
    end
    if ($sscanf(s,"%h",value)!=1) fail({"invalid hex: ",s});
    return value;
  endfunction

  task automatic setup_profile(input string plan);
    int fd, n, mem;
    string line, sa, sd, extra;
    logic [12:0] a;
    logic [31:0] d;
    logic [191:0] address_field;
    fd=$fopen({dir,plan,"/setup.hex"},"r");
    if (!fd) fail({"missing setup for ",plan});
    n=0; mem=0;
    while ($fgets(line,fd)) begin
      if ($sscanf(line,"%s %s %s",sa,sd,extra)!=2) fail("bad setup row");
      address_field=hexword(sa,4);
      if (address_field>8191) fail("setup address exceeds aperture");
      a=address_field[12:0]; d=hexword(sd,8);
      if (a=='h10b4 && d==1) begin
        ck(n==1506 && mem==1452,"setup image count");
        rd('h1014,1452); rd('h1008,0); rd('h14,0); rd(8,4,4);
        for (int j=0;j<17;j++) rd('hc0+4*j,nominal_bank[j]);
        $fdisplay(trace_fd,"Q %0d %0d",cycle,int'(plan=="wrap"));
        wr(a,d); rd(a,1);
      end else begin
        wr(a,d);
        case (a)
          'h1018: begin
            mem++;
            if (mem==1452) rd('h1008,0,'h10);
            if (mem==1 || mem==1312 || mem==1313 || mem==1382 || mem==1383 || mem==1452) begin
              rd('h1014,mem); rd('h1018,0); rd('h1014,mem);
            end
          end
          'h0004,'h1000: rd(a,0);
          'h000c,'h1008: rd(a,0);
          default: rd(a,d);
        endcase
        if (a>='h40 && a<='h80) nominal_bank[(a-'h40)/4]=d;
      end
      n++;
    end
    $fclose(fd);
    ck(n==1507 && a=='h10b4 && d==1,"truncated setup or misplaced ARM");
  endtask

  logic [31:0] packet_base, stale_base;

  task automatic poll_word(input logic [12:0] addr, output logic [31:0] value);
    access_word(0,addr,0,0,value,0,0);
  endtask

  task automatic start_run();
    poll_word('h101c,packet_base); poll_word('h1020,stale_base);
    wr(4,1);
  endtask

  // Drain by accepted motor and stale counters before checking IK IDLE.
  task automatic drain(input logic [31:0] injected_count=0);
    logic [31:0] status, presented, packets, drops;
    poll_word(8,status);
    while ((status & 'h13)!=0) begin
      repeat (1024) @(negedge PCLK);
      poll_word(8,status);
    end
    poll_word('h1c,presented);
    presented-=injected_count;
    do begin
      poll_word('h101c,packets); poll_word('h1020,drops);
      if ((packets-packet_base)+(drops-stale_base)!=presented)
        repeat (256) @(negedge PCLK);
    end while ((packets-packet_base)+(drops-stale_base)!=presented);
    rd('h1004,0); rd('h101c,packets); rd('h1020,drops);
    $fdisplay(trace_fd,"N %0d %08h %08h",cycle,packet_base,stale_base);
  endtask

  task automatic run_end_checks(input int n,steps,odom);
    drain();
    rd('h1c,n); rd('h20,steps); rd('h24,odom);
    rd(8,0,'h8033); rd('hc,1); rd('h1008,0);
  endtask

  // I-03: Reject early START, then check one full walk through real IK.
  task automatic startup_guard();
    // Take just the ZGS bank from the released setup, before any IK programming.
    int fd;
    logic [31:0] a,d;
    fd=$fopen({dir,"single/setup.hex"},"r"); if (!fd) fail("missing setup");
    while ($fscanf(fd,"%h %h",a,d)==2)
      if (a>='h40 && a<='h80) wr(a,d);
    $fclose(fd);
    wr(4,8); wr('h18,'h100cd);
    wr(4,1,1); rd(8,'h0104,'h1f07); rd('h1c,0);
    wr('h1014,0); wr('h1018,'h55); wr(4,1,1);
    setup_profile("single"); start_run();
    wait_launch(0); wr('h10b4,0); run_end_checks(601,7,205);
    wr(4,1,1); rd('h10b4,0);
  endtask

  initial begin
    string extra;
    watchdog=3300000; open_test();
    ck(id=="I-03","real IK build expects I-03");
    expected_fd=$fopen({dir,"single/joints.txt"},"r");
    ck(expected_fd!=0,"cannot open expected joint packets");
    startup_guard();
    ck(motors==601 && fresh==motors && !joint_valid,"expected 601 drained motors");
    ck($fscanf(expected_fd,"%s",extra)!=1,"extra expected joint packet");
    $fclose(expected_fd);
    finish_test();
  end
endmodule
