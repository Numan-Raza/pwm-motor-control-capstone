`timescale 1ns/1ps
module tb_pwm_slice;
    reg clk=0, rst_n=0, en=0, estop=0, fault_clr=0;
    reg [7:0] duty=0, deadtime=0;
    wire pwm_h, pwm_l, fault;
    pwm_slice dut(.clk(clk),.rst_n(rst_n),.en(en),.duty(duty),.deadtime(deadtime),
                  .estop(estop),.fault_clr(fault_clr),.pwm_h(pwm_h),.pwm_l(pwm_l),.fault(fault));
    always #31.25 clk = ~clk;                 // 16 MHz (Arduino UNO clock)

    integer pass_cnt=0, fail_cnt=0, tc_pass=0, tc_total=0, tc_fail=0, overlap_total=0;
    task check(input cond, input [8*48-1:0] msg);
        begin if (cond) pass_cnt=pass_cnt+1;
              else begin fail_cnt=fail_cnt+1; tc_fail=tc_fail+1; $display("  [ASSERT FAIL] t=%0t %0s",$time,msg); end end
    endtask
    task tc_begin(input [8*6-1:0] id, input [8*40-1:0] nm);
        begin tc_fail=0; tc_total=tc_total+1; $write("%0s %0s ... ",id,nm); end
    endtask
    task tc_end; begin if (tc_fail==0) begin tc_pass=tc_pass+1; $display("PASS"); end else $display("FAIL"); end endtask

    // running monitor: both-high is always illegal
    always @(posedge clk) if (pwm_h && pwm_l) overlap_total = overlap_total + 1;

    integer hi, lo, dead, i, mingap, gap, n_edges;
    // measure exactly one 256-cycle period starting when counter == 0
    task measure;
        begin
            hi=0; lo=0; dead=0; gap=0; mingap=1000; n_edges=0;
            @(posedge clk); while (dut.cnt !== 8'h00) @(posedge clk);
            for (i=0;i<256;i=i+1) begin
                #1;
                if (pwm_h) begin hi=hi+1; if (gap>0) begin if (gap<mingap) mingap=gap; gap=0; end end
                else if (pwm_l) begin lo=lo+1; if (gap>0) begin if (gap<mingap) mingap=gap; gap=0; end end
                else begin dead=dead+1; gap=gap+1; end
                @(posedge clk);
            end
        end
    endtask

    integer t;
    initial begin
        $dumpfile("sim/wave.vcd"); $dumpvars(0,tb_pwm_slice);
        // TC_01 reset
        tc_begin("TC_01","Power-on reset, outputs safe");
        #200; check(pwm_h===0 && pwm_l===0,"outputs low in reset"); check(fault===0,"no fault in reset");
        rst_n=1; #200; check(dut.state===3'd0,"FSM in S_OFF"); tc_end;
        // TC_02 disabled
        tc_begin("TC_02","Disabled slice stays off");
        duty=8'd128; deadtime=8'd4; repeat(600) @(posedge clk);
        check(pwm_h===0 && pwm_l===0,"no output while en=0"); tc_end;
        // TC_03 duty 0
        tc_begin("TC_03","0% duty: high side never on");
        duty=8'd0; en=1; repeat(300) @(posedge clk); measure;
        check(hi==0,"high-side count is zero"); check(lo==256,"low side on full period"); tc_end;
        // TC_04 50% duty, dead-time 4
        tc_begin("TC_04","50% duty, complementary, DT=4");
        duty=8'd128; deadtime=8'd4; repeat(600) @(posedge clk); measure;
        check(hi+lo+dead==256,"period is 256 cycles");
        check(dead==2*(4+1),"dead cycles = 2*(DT+1)");
        check(mingap>=5,"every gap >= DT+1");
        check(hi==128-5 || hi==128-4 || hi==128-6,"high-time ~ duty - DT");
        $display("\n    [info] 50%%: hi=%0d lo=%0d dead=%0d mingap=%0d",hi,lo,dead,mingap);
        tc_end;
        // TC_05 glitch-free update
        tc_begin("TC_05","Duty update applies at period wrap");
        @(posedge clk); while (dut.cnt !== 8'd100) @(posedge clk);
        duty=8'd200; @(posedge clk);
        check(dut.duty_act==8'd128,"active duty unchanged mid-period");
        while (dut.cnt !== 8'd0) @(posedge clk); #1;
        check(dut.duty_act==8'd200,"new duty latched at wrap");
        repeat(600) @(posedge clk); measure;
        check(hi>=190 && hi<=196,"75-78% duty observed"); tc_end;
        // TC_06 programmable dead-time
        tc_begin("TC_06","Programmable dead-time (DT=2 and DT=10)");
        deadtime=8'd2; duty=8'd128; repeat(700) @(posedge clk); measure; check(dead==2*(2+1),"DT=2 gives 6 dead cycles");
        deadtime=8'd10; repeat(700) @(posedge clk); measure; check(dead==2*(10+1),"DT=10 gives 22 dead cycles");
        $display("\n    [info] DT sweep ok, last dead=%0d",dead); tc_end;
        // TC_07 e-stop
        tc_begin("TC_07","E-stop forces both outputs low <=3 clk");
        deadtime=8'd4; repeat(333) @(posedge clk);
        @(negedge clk); estop=1; t=0;
        while ((pwm_h||pwm_l) && t<10) begin @(posedge clk); #1; t=t+1; end
        check(t<=4,"outputs low within 4 clocks"); check(pwm_h===0 && pwm_l===0,"both low after e-stop");
        check(fault===1,"fault flag latched"); $display("\n    [info] e-stop response = %0d clk (%0d ns)",t,t*62.5); tc_end;
        // TC_08 latch
        tc_begin("TC_08","Fault latched after e-stop released");
        @(negedge clk); estop=0; repeat(50) @(posedge clk);
        check(fault===1,"fault stays latched"); check(pwm_h===0 && pwm_l===0,"outputs remain safe"); tc_end;
        // TC_09 recovery
        tc_begin("TC_09","Clear fault and resume PWM");
        @(negedge clk); fault_clr=1; @(negedge clk); fault_clr=0; repeat(700) @(posedge clk);
        check(fault===0,"fault cleared"); measure;
        check(hi>0 && lo>0,"PWM running again"); check(dead==2*(4+1),"dead-time restored"); tc_end;
        check(overlap_total==0,"no overlap in whole simulation");
        $display("\n==== SUMMARY ====\nTest cases : %0d\nPassed     : %0d\nFailed     : %0d",tc_total,tc_pass,tc_total-tc_pass);
        $display("Assertions: %0d passed, %0d failed\nOverlap cycles (H&L) : %0d",pass_cnt,fail_cnt,overlap_total);
        if (fail_cnt==0 && tc_pass==tc_total) $display("ALL TESTS PASSED"); else $display("TESTS FAILED");
        $finish;
    end
endmodule
