// Block testbench for Michael's APB bridge and ZGS with an IK stub.
//
// B-01 sweeps APB addresses and checks strobes and ARM.
// B-02 checks COMMIT, the step FIFO and planner retry after FLUSH.
//
//   bash src/tb/run_hgc.sh block

`timescale 1ns/1ps

// IK stub for APB and trajectory checks.
module ik_top(
  input logic clk, rst_n, wr_en, input logic [7:0] addr,
  input logic [31:0] wdata, input logic [143:0] traj_data,
  input logic [23:0] traj_user, input logic traj_valid, traj_stale, q_ready,
  output logic [31:0] rdata, output logic pslverr, traj_ready,
  output logic [191:0] joint_q, output logic q_valid, irq
);
  logic [31:0] scratch;
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) scratch <= 32'h5aa51010;
    else if (wr_en && addr==8'h10) scratch <= wdata;
  assign rdata = addr==8'h10 ? scratch :
                 (addr==8'h00 || addr==8'h18) ? 32'd0 : {24'h5aa500,addr};
  assign pslverr = wr_en && addr==8'h18;
  assign traj_ready = q_ready;
  assign joint_q = {23'd0,traj_stale,traj_user,traj_data};
  assign q_valid = traj_valid;
  assign irq = rst_n && scratch[31];
endmodule

module tb_hgc_block;
  `include "hgc_common.svh"

  int native_writes=0;
  logic [31:0] nominal_bank[0:16]='{5000,42949673,61356676,644245094,
       104,2573,0,164,369,14452,10923,523,380,35,690,20,1};
  logic [10:0] flags, mask;
  bit delayed_irq, expected_arm;
  function automatic bit writable(input logic [12:0] a);
    return a=='h1000 || a=='h1008 || a=='h100c || a=='h1010 || a=='h1014 ||
           a=='h1018 || a=='h10b0 ||
           (a[1:0]==0 && ((a>='h1040 && a<='h1078) || (a>='h1080 && a<='h10ac)));
  endfunction
  task automatic observe_endpoint();
    if (!PRESETn) expected_arm=0;
    ck(dut.zgs_sel==(PSEL && !PADDR[12] &&
       !(!expected_arm && PADDR==4 && PWRITE && PWDATA[0])),"ZGS select isolation");
    if (PRESETn && PSEL && PENABLE && PWRITE && PADDR=='h10b4) expected_arm=PWDATA[0];
    ck(dut.ik_wr_en==(PRESETn && PSEL && PENABLE && PWRITE && writable(PADDR)),
       "native write qualification");
    ck({dut.ik_addr,dut.ik_wdata}=={PADDR[7:0],PWDATA},"native address/data");
    ck(dut.traj_ready==joint_ready && joint_valid==dut.traj_valid &&
       joint_q=={23'd0,dut.traj_stale,dut.traj_user,dut.traj_data},"stub stream port wiring");
    if (dut.ik_wr_en) native_writes++;
    if (!PRESETn) begin flags=0; mask=0; delayed_irq=0; end
    else begin
      ck(irq_zgs==delayed_irq && dut.u_zgs.u_regs.irq_status_q==flags,
         "ZGS registered IRQ/sticky flags");
      delayed_irq=|(flags & mask);
      if (PSEL && PENABLE && PWRITE && !PSLVERR) begin
        if (PADDR=='hc) flags &= ~PWDATA[10:0];
        if (PADDR=='h10) mask=PWDATA[10:0];
      end
      flags |= dut.u_zgs.u_regs.ev_vec;
      if (|dut.u_zgs.u_regs.ev_vec)
        $fdisplay(trace_fd,"H %0d %03h",cycle,dut.u_zgs.u_regs.ev_vec);
    end
  endtask
  task automatic config_block();
    for (int j=0;j<17;j++) wr('h40+4*j,nominal_bank[j]);
    wr(4,8); wr('hc,'h7ff); wr('h10,'h7ff); wr('h10b4,1);
  endtask
  task automatic drain();
    while (!dut.u_zgs.ctrl_idle || dut.traj_valid) @(negedge PCLK);
  endtask

  // B-01: APB decode, strobes and ARM with the IK stub.
  task automatic bus_phases();
    bit mapped, readonly_word;
    logic [31:0] exp;
    int count0;
    count0=native_writes;
    PADDR='h1010; PWRITE=1; PWDATA='hdeadbeef; @(negedge PCLK); PENABLE=1; @(negedge PCLK);
    idle_bus(); rd('h1010,'h5aa51010); rd(0,'h5a475332);
    ck(!irq_ik && !irq,"stub IRQ reset wiring");
    wr('h1010,'hca71cafe); ck(irq_ik && irq,"stub IRQ assertion wiring"); rd(0,'h5a475332); rd('h1010,'hca71cafe);
    for (int a=0;a<8192;a++) begin
      mapped=0; readonly_word=0; exp=0;
      if (a%4==0) begin
        case (a)
          0: begin mapped=1; readonly_word=1; exp='h5a475332; end
          8: begin mapped=1; readonly_word=1; exp='h4080; end
          'h14,'h1c,'h20,'h24,'h28,'h1004,'h101c,'h1020,'h1024:
            begin mapped=1; readonly_word=1; end
          4,'hc,'h10,'h18,'h1000,'h1008,'h100c,'h1014,'h1018,'h10b4: mapped=1;
          'h1010: begin mapped=1; exp='hca71cafe; end
          'h10b0: mapped=1;
          default: begin
            if (a>='h40 && a<='h80 || a>='h1040 && a<='h1078) mapped=1;
            if (a>='hc0 && a<='h100) begin mapped=1; readonly_word=1; end
            if (a>='h1080 && a<='h10ac) mapped=1;
          end
        endcase
      end
      if (mapped && a>='h1000 && !(a=='h10b4 || a=='h1010 || a=='h1000 || a=='h1018))
        exp={24'h5aa500,8'(a)};
      rd(a,exp,'1,!mapped);
      if (!mapped || readonly_word) wr(a,'hffffffff,1);
    end
    ck(native_writes==count0+1,"illegal address produced native write");
    for (int a='h1000;a<='h10b0;a+=4)
      if (writable(a)) wr(a,32'hca710000+a,a=='h1018);
    rd('h1010,32'hca711010);
    rd(0,'h5a475332); rd('h100,0); rd('h1100,0,'1,1);
    count0=native_writes;
    PSEL=1; PENABLE=0; PWRITE=1; PADDR='h1010; PWDATA='h12345678;
    @(negedge PCLK); PENABLE=1;
    repeat (2) begin
      @(negedge PCLK);
      $fdisplay(trace_fd,"C %0d 1 1010 12345678 0 00000000 ffffffff",cycle);
    end
    idle_bus(); ck(native_writes==count0+2,"held ACCESS strobes");
    rd('h1010,'h12345678);
    config_block(); wr('h10b4,0); wr('h18,'h100cd); wr(4,1,1);
    rd(8,'h104,'h1f07); rd('h1c,0); rd('h10b4,0);
    PSEL=1; PADDR='h10b4; PWDATA=1; PWRITE=1;
    @(negedge PCLK); idle_bus(); rd('h10b4,0); wr('hb4,1,1);
    wr('h10b4,1); rd('h10b4,1); wr(4,1); wr('h10b4,0);
    wait_launch(1); wr(4,4); drain(); wr(4,1,1);
  endtask

  // B-02: ZGS COMMIT, FIFO and planner retry across FLUSH.
  task automatic scheduler_commands();
    int idx[8],bad[8];
    idx='{0,1,2,3,4,6,10,11};
    bad='{31,0,0,32'h80000001,32768,32767,0,32768};
    wr(4,0); wr(4,4); rd('hc,0); wr('h10b4,1); wr(4,1,1); wr(4,3,1); wr(4,2,1);
    config_block();
    for (int i=0;i<8;i++) begin
      wr('h40+4*idx[i],bad[i]); wr(4,8,1); rd('h14,i+1);
      rd('hc,'h40); wr('hc,'h40); rd('hc,0);
      for (int j=0;j<17;j++) rd('hc0+4*j,nominal_bank[j]);
      wr('h40+4*idx[i],nominal_bank[idx[i]]);
    end
    wr('h40,0); wr('h44,0); wr(4,8,1); rd('h14,1);
    wr('h40,5000); wr('h44,'h20000000); wr('h48,'h40000000);
    wr('h80,0); wr('h68,'h8000); wr(4,8); rd('h14,0); wr('hc,'h7ff);
    for (int i=0;i<16;i++) wr('h18,i+1);
    wr('h18,99,1); rd('hc,'h200); rd(8,'h3000,'h7f00); wr(4,16);
    wr('h80,2); wr(4,8); wr('hc,'h7ff); wr('h18,77,1); rd('hc,0);
    planner_word(71);
    PSEL=1; PENABLE=0; PWRITE=1; PADDR=4; PWDATA=16;
    @(negedge PCLK); PENABLE=1; step_valid=1; step_len=72;
    #1; ck(!step_ready && !PSLVERR,"accepted FLUSH must backpressure planner");
    @(negedge PCLK);
    $fdisplay(trace_fd,"C %0d 1 0004 00000010 0 00000000 ffffffff",cycle);
    idle_bus(); #1; ck(step_ready,"held offer must retry after FLUSH");
    @(negedge PCLK); step_valid=0; rd(8,'h100,'h7f00); wr(4,16);
    for (int i=0;i<16;i++) planner_word(10+i);
    ck(!step_ready,"planner full");
    wr(4,1);
    step_valid=1; step_len=999; step_last=0; // full at first WALK pop
    @(negedge PCLK); step_valid=0; rd(8,'h0f00,'h7f00);
    ck(step_ready,"planner slot freed"); wr(4,16,1); wr(4,1,1);
    before_edge(last_launch+8*5000);
    step_valid=1; step_len=88; @(negedge PCLK); step_valid=0;
    rd(8,'h0f00,'h7f00); rd('h24,10); rd('hc,0,'h200);
    // Queue two shadow changes. The new gain is used on the committing launch.
    wr('h68,'h2000); wr('h50,77); wr(4,8); rd(8,8,8);
    wr('h54,11,1); wr(4,8,1); rd('h14,0); rd('hc,0,'h440);
    rd('he8,'h8000); rd('hd0,104); wait_launch(16);
    rd('he8,'h2000); rd('hd0,77); rd(8,0,8); rd('hc,'h400,'h400);
    wr('h50,66); wr(4,8); wr(4,4); drain();
    rd(8,0,8); rd('hd0,77);
    // In RAMP_UP a pending RAMP_STEP=6000 takes gain 2000 directly to WALK.
    wr(4,16); planner_word(16'h44); wr('hc,'h7ff); wr(4,1);
    wait_launch(0); wr('h68,'h6000); wr(4,8); wait_launch(8);
    ck(dut.u_zgs.mode==1 && dut.u_zgs.u_regs.fifo_level==0,"new ramp step on commit edge");
    // An empty decision cannot see a planner push on the same edge.
    before_edge(last_launch+8*5000); step_valid=1; step_len=777;
    @(negedge PCLK); step_valid=0; rd('hc,'h408,'h408);
    drain(); rd('h24,'h44); rd(8,'h100,'h1f00); ck(step_ready,"planner ready after drain");
    // The pending bank applies at launch 8. The retiring planner owns its input edge.
    wr(4,16); planner_word(100); wr(4,1); wait_launch(0);
    wr('h40,64); wr('h80,0); wr(4,8); rd(8,8,8);
    wait_launch(7); before_edge(last_launch+5000);
    step_valid=1; step_len=321; step_last=1;
    @(negedge PCLK); step_valid=0; step_last=0;
    ck(!step_ready,"new APB producer after applying launch");
    rd('hc0,64); rd(8,'h100,'h1f08);
    begin
      int applied;
      applied=last_launch; wait_launch(9); ck(last_launch==applied+64,"live divider");
    end
    wr('h40,96); wr('hc,'h400);
    while (!dut.u_zgs.eng_final) @(negedge PCLK);
    before_edge(last_launch+13); wr(4,8); // SETUP at publication, ACCESS at terminal transfer
    drain(); rd('h24,421); rd(8,0,'h1f08);
    rd('h40,96); rd('hc0,64); rd('hc,1,'h401);
  endtask

  initial begin
    watchdog=5000; open_test();
    if (id=="B-01") begin watchdog=50000; bus_phases(); end
    else if (id=="B-02") begin watchdog=450000; scheduler_commands(); end
    else fail("expected B-01 or B-02");
    finish_test();
  end
endmodule
