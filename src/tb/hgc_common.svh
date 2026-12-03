// Clock, APB driver and trace monitor shared by both benches.

  bit PCLK;
  logic PRESETn = 1, PSEL = 0, PENABLE = 0, PWRITE = 0;
  logic [12:0] PADDR = 0;
  logic [31:0] PWDATA = 0, PRDATA;
  logic PREADY, PSLVERR, irq_zgs, irq_ik, irq;
  logic step_valid = 0, step_ready, step_last = 0;
  logic [15:0] step_len = 0;
  logic joint_valid, joint_ready = 1;
  logic [191:0] joint_q;
  hgc_top dut (.*);
  always #500 PCLK = !PCLK;

  string id, dir;
  int trace_fd, cycle=0, epoch=0, watchdog;
  int launches, last_launch, pubs, fresh, stale, done_count;
  function automatic void fail(input string message);
    $fatal(1,"%s epoch=%0d edge=%0d addr=%04h %s",id,epoch,cycle,PADDR,message);
  endfunction
  task automatic ck(input logic ok,input string message);
    if (ok !== 1'b1) fail(message);
  endtask
  task automatic idle_bus();
    PSEL=0; PENABLE=0; PWRITE=0; PADDR=0; PWDATA=0;
  endtask

  task automatic reset_dut();
    idle_bus(); step_valid=0; joint_ready=1;
    #10 PRESETn=0;
    repeat (3) @(posedge PCLK);
    PRESETn <= 1;
    @(negedge PCLK);
  endtask

  task automatic access_word(input bit write_op, input logic [12:0] a,
      input logic [31:0] d, input bit error, output logic [31:0] value,
      input logic [31:0] expected=0, input logic [31:0] mask='1);
    PSEL=1; PENABLE=0; PWRITE=write_op; PADDR=a; PWDATA=d;
    #1;
    if ({PREADY,PSLVERR,PRDATA}!=={1'b1,1'b0,32'b0}) fail("SETUP response");
    @(negedge PCLK);
    PENABLE=1;
    #1;
    value=PRDATA;
    if ({PREADY,PSLVERR}!=={1'b1,error} || ((^(value)) === 1'bx) ||
        ((write_op || error) && value!==0))
      fail($sformatf("ACCESS write=%b addr=%04h data=%08h expected err=%b got ready/err/data %b/%b/%08h",
           write_op,a,d,error,PREADY,PSLVERR,value));
    @(negedge PCLK);
    $fdisplay(trace_fd,"C %0d %b %04h %08h %b %08h %08h",cycle,write_op,a,d,error,
              mask==0 ? value : expected, mask==0 ? 32'hffffffff : mask);
    idle_bus();
  endtask

  task automatic wr(input logic [12:0] a, input logic [31:0] d, input bit err=0);
    logic [31:0] unused;
    access_word(1,a,d,err,unused);
  endtask

  task automatic rd(input logic [12:0] a, input logic [31:0] expected,
                    input logic [31:0] mask='1, input bit err=0);
    logic [31:0] value;
    access_word(0,a,0,err,value,expected,mask);
    if ((value & mask)!==(expected & mask))
      fail($sformatf("read %04h mask=%08h expected=%08h got=%08h",a,mask,expected,value));
  endtask

  task automatic planner_word(input logic [16:0] word17);
    step_valid=1; {step_last,step_len}=word17;
    // Sample the handshake edge even if an APB FLUSH just released ready.
    do @(posedge PCLK); while (step_ready!==1);
    @(negedge PCLK); step_valid=0;
  endtask

  task automatic wait_launch(input int index0);
    while (launches<=index0) @(negedge PCLK);
  endtask

  task automatic before_edge(input int target);
    if (cycle>=target) fail($sformatf("missed scheduled edge %0d",target));
    repeat (target-1-cycle) @(negedge PCLK);
  endtask

  // Sample actual transfers before the rising-edge updates. Log only events.
  bit expect_stale, resetting, prev_ready, check_zmp, expect_valid;
  logic [167:0] held_payload;
  always @(posedge PCLK) begin : observe
    logic [10:0] events_z;
    cycle++;
    observe_endpoint();
    if (cycle>watchdog) fail("clock budget exhausted");
    ck(((^({PRESETn,PSEL,PENABLE,PWRITE,step_valid,step_ready,
                    dut.traj_ready,dut.traj_valid,dut.traj_stale,PSLVERR,irq_zgs,irq_ik,irq})) !== 1'bx),
       "unknown bus/stream/IRQ control");
    ck(PREADY && irq==(irq_zgs | irq_ik),"PREADY or IRQ wiring");
    if (!PRESETn || !PSEL || !PENABLE) ck({PRDATA,PSLVERR}==0,"inactive bus leakage");
    if (PWRITE || PSLVERR) ck(PRDATA==0,"data on write/error");
    if (!PRESETn) begin
      if (!resetting) begin epoch++; $fdisplay(trace_fd,"R %0d %0d",cycle,epoch); end
      resetting=1; prev_ready=1; check_zmp=0; expect_valid=0; expect_stale=0;
      launches=0; pubs=0; fresh=0; stale=0; done_count=0;
      if (PSEL && PENABLE && PWRITE)
        $fdisplay(trace_fd,"W %0d %04h %b %b",cycle,PADDR,dut.ik_wr_en,dut.u_zgs.u_regs.shadow_wr_ok);
      ck(!dut.u_zgs.u_regs.shadow_wr_ok,"ZGS write accepted in reset");
      ck({dut.traj_valid,dut.traj_stale,joint_valid,irq,dut.ik_wr_en}==0,"reset outputs");
    end else begin
      resetting=0;
      events_z=dut.u_zgs.u_regs.ev_vec;
      ck(((^({events_z,dut.u_zgs.launch,dut.u_zgs.pub,dut.u_zgs.eval_done})) !== 1'bx),"unknown ZGS event");
      ck(dut.traj_stale==expect_stale,"trajectory stale lifetime");
      if (dut.u_zgs.ev_aborted) expect_stale=0;
      else if (dut.u_zgs.ev_overrun || (dut.u_zgs.eval_done && !dut.u_zgs.pub) ||
               (dut.u_zgs.cmd_abort && dut.traj_valid && !dut.traj_ready)) expect_stale=1;
      if (dut.traj_ready!=prev_ready) $fdisplay(trace_fd,"T %0d %b",cycle,dut.traj_ready);
      prev_ready=dut.traj_ready;
      ck(dut.traj_valid==expect_valid,"trajectory valid lifetime");
      if (expect_valid) ck({dut.traj_data,dut.traj_user}===held_payload,"trajectory changed");
      if (check_zmp) $fdisplay(trace_fd,"Z %0d %08h",cycle,dut.u_zgs.zmp_last);
      check_zmp=dut.u_zgs.eval_done;
      if (events_z[2:0]!=0) $fdisplay(trace_fd,"V %0d %h",cycle,events_z[2:0]);
      if (events_z[0]) done_count++;
      if (dut.traj_valid && dut.traj_ready) begin
        $fdisplay(trace_fd,"X %0d %0d %b %036h %06h",cycle,fresh+stale,dut.traj_stale,dut.traj_data,dut.traj_user);
        if (dut.traj_stale) stale++; else fresh++;
        expect_valid=0;
      end
      if (dut.u_zgs.cmd_start) launches=0;
      if (dut.u_zgs.launch) begin
        last_launch=cycle; launches++;
        $fdisplay(trace_fd,"L %0d %h",cycle,events_z & 11'h508);
      end
      if (dut.u_zgs.eval_done)
        $fdisplay(trace_fd,"E %0d %b %h %0d %b",cycle,dut.u_zgs.pub,events_z & 11'h0b0,
                  dut.u_zgs.mode,dut.u_zgs.eng_final);
      if (dut.u_zgs.pub) begin
        held_payload={dut.u_zgs.pkt_data,dut.u_zgs.pkt_flags,dut.u_zgs.sample_count[15:0]};
        ck(((^(held_payload)) !== 1'bx) && !expect_valid,"bad or overwritten publication");
        $fdisplay(trace_fd,"U %0d %036h %06h",cycle,held_payload[167:24],held_payload[23:0]);
        pubs++; expect_valid=1;
      end
      if (step_valid && dut.u_zgs.u_regs.flush_ok)
        $fdisplay(trace_fd,"F %0d %05h",cycle,{step_last,step_len});
      if (step_valid && step_ready) $fdisplay(trace_fd,"S %0d %05h",cycle,{step_last,step_len});
      if (PSEL && !PENABLE) $fdisplay(trace_fd,"A %0d %b %04h %08h",cycle,PWRITE,PADDR,PWDATA);
      if (PSEL && PENABLE) $fdisplay(trace_fd,"B %0d %b %04h %08h %b %08h",cycle,PWRITE,PADDR,PWDATA,PSLVERR,PRDATA);
    end
  end

  task automatic open_test();
    string trace_path;
    if (!$value$plusargs("test=%s",id)) $fatal(1,"missing +test");
    ck(id=="B-01" || id=="B-02" || id=="I-03","unknown test");
    dir="src/tb/hgc/";
    if (!$value$plusargs("trace=%s",trace_path)) trace_path={"hgc-",id,".trace"};
    trace_fd=$fopen(trace_path,"w");
    if (!trace_fd) fail("cannot open trace");
    #100;
    reset_dut();
  endtask
  task automatic finish_test();
    repeat (3) @(negedge PCLK);
    ck(dut.u_zgs.ctrl_idle && !dut.traj_valid && pubs==fresh+stale,"undrained ZGS");
    $fdisplay(trace_fd,"END %0d %0d %0d %0d %0d",cycle,epoch,pubs,fresh,stale);
    $fclose(trace_fd);
    $display("SV %s PASS",id);
    $finish;
  endtask
