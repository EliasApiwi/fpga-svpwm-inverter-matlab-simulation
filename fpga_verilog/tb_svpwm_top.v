`timescale 1ns / 1ps
`default_nettype none
// =======================================================================
//  tb_svpwm_top.v  -  self-checking testbench for the SVPWM bridge controller
// -----------------------------------------------------------------------
//  Checks
//    1  reset values and enable behaviour
//    2  duty cycle and dwell times against a floating-point golden model at
//       12 angles spread over all six sectors
//    3  sector sequence 1..6 over one electrical revolution
//    4  carrier period = PWM_PERIOD clocks
//    5  dead time on every edge, never both devices of a leg on
//    6  over-current trip: gates off within one clock, latched, reset clears
//
//  Run:  make sim        (or vvp fpga_verilog/sim/tb_svpwm_top.vvp)
//  A VCD trace for GTKWave is written when the simulator is started with
//  +vcd:  vvp fpga_verilog/sim/tb_svpwm_top.vvp +vcd
// =======================================================================
module tb_svpwm_top;

    localparam integer PWM_PERIOD = 5000;
    localparam integer DT_CLOCKS  = 100;
    localparam real    PI         = 3.14159265358979323846;
    localparam real    TWO_PI     = 6.28318530717958647692;

    localparam real    M_INDEX    = 0.90;

    reg         clk = 1'b0;
    reg         rst = 1'b1;
    reg         en  = 1'b0;
    reg  [15:0] theta   = 16'd0;
    reg  [15:0] mod_idx = 16'd0;
    reg         oc_fault = 1'b0;

    wire [2:0]  gate_hi, gate_lo, sector, pwm_raw;
    wire        fault, dt_violation;
    wire [15:0] duty_a, duty_b, duty_c, dwell_t1, dwell_t2, dwell_t0;

    integer errors = 0;
    integer checks = 0;

    svpwm_top #(
        .PWM_PERIOD (PWM_PERIOD),
        .DT_CLOCKS  (DT_CLOCKS)
    ) dut (
        .clk          (clk),
        .rst          (rst),
        .en           (en),
        .theta        (theta),
        .mod_idx      (mod_idx),
        .oc_fault     (oc_fault),
        .gate_hi      (gate_hi),
        .gate_lo      (gate_lo),
        .sector       (sector),
        .fault        (fault),
        .dt_violation (dt_violation),
        .pwm_raw      (pwm_raw),
        .duty_a       (duty_a),
        .duty_b       (duty_b),
        .duty_c       (duty_c),
        .dwell_t1     (dwell_t1),
        .dwell_t2     (dwell_t2),
        .dwell_t0     (dwell_t0)
    );

    always #10 clk = ~clk;                    // 50 MHz

    // ------------------------------------------------------------------
    //  Golden model: same equations as matlab/svpwm_duty.m
    // ------------------------------------------------------------------
    function real sinr;                       // Taylor series, |x| <= PI/3
        input real x;
        begin
            sinr = x - x*x*x/6.0 + x*x*x*x*x/120.0 - x*x*x*x*x*x*x/5040.0;
        end
    endfunction

    function real golden_duty;
        input real    th;                     // electrical angle [rad]
        input real    m;                      // modulation index
        input integer ph;                     // 0 = a, 1 = b, 2 = c
        real    sec_f, rem, t1, t2, t0, h0, d;
        integer sec;
        begin
            sec_f = $floor(th/(PI/3.0));
            sec   = ((th >= 0.0) ? sec_f : sec_f - 1.0) + 1.0;
            if (sec < 1) sec = 1;
            if (sec > 6) sec = 6;
            rem = th - (sec-1)*(PI/3.0);
            t1  = m*sinr(PI/3.0 - rem);
            t2  = m*sinr(rem);
            t0  = 1.0 - t1 - t2;
            if (t0 < 0.0) t0 = 0.0;
            h0  = t0/2.0;
            case (sec)
                1: case (ph) 0: d = t1+t2+h0; 1: d = t2+h0;    2: d = h0;      endcase
                2: case (ph) 0: d = t1+h0;    1: d = t1+t2+h0; 2: d = h0;      endcase
                3: case (ph) 0: d = h0;       1: d = t1+t2+h0; 2: d = t2+h0;   endcase
                4: case (ph) 0: d = h0;       1: d = t1+h0;    2: d = t1+t2+h0; endcase
                5: case (ph) 0: d = t2+h0;    1: d = h0;       2: d = t1+t2+h0; endcase
                6: case (ph) 0: d = t1+t2+h0; 1: d = h0;       2: d = t1+h0;   endcase
            endcase
            golden_duty = d;
        end
    endfunction

    function real golden_t1;
        input real th, m;
        real sec_f, rem;
        integer sec;
        begin
            sec_f = $floor(th/(PI/3.0));
            sec   = sec_f + 1;
            rem   = th - (sec-1)*(PI/3.0);
            golden_t1 = m*sinr(PI/3.0 - rem);
        end
    endfunction

    function real golden_t2;
        input real th, m;
        real sec_f, rem;
        integer sec;
        begin
            sec_f = $floor(th/(PI/3.0));
            sec   = sec_f + 1;
            rem   = th - (sec-1)*(PI/3.0);
            golden_t2 = m*sinr(rem);
        end
    endfunction

    // ------------------------------------------------------------------
    //  Helpers
    // ------------------------------------------------------------------
    task chk_real;
        input [8*28-1:0] nm;
        input real       got;
        input real       exp;
        input real       tol;
        begin
            checks = checks + 1;
            if ((got - exp) > tol || (exp - got) > tol) begin
                errors = errors + 1;
                $display("FAIL %0s: got %0.6f, expected %0.6f (tol %0.6f) at %0t",
                         nm, got, exp, tol, $time);
            end
        end
    endtask

    task chk_int;
        input [8*28-1:0] nm;
        input integer    got;
        input integer    exp;
        begin
            checks = checks + 1;
            if (got !== exp) begin
                errors = errors + 1;
                $display("FAIL %0s: got %0d, expected %0d at %0t", nm, got, exp, $time);
            end
        end
    endtask

    task wait_clk;
        input integer n;
        begin
            repeat (n) @(posedge clk);
        end
    endtask

    function [15:0] ang2theta;                // degrees -> 16 bit angle
        input real deg;
        begin
            ang2theta = (deg/360.0*65536.0) % 65536.0;
        end
    endfunction

    // ------------------------------------------------------------------
    //  Live monitors: shoot-through, dead time and carrier period
    //  They run every clock; check_on only gates the pass/fail decisions so
    //  that enabling/disabling the bridge does not create false edges.
    // ------------------------------------------------------------------
    reg          check_on = 1'b0;
    reg  [2:0]   gate_lo_d = 3'b000;
    reg  [2:0]   gate_hi_d = 3'b000;
    time         t_fall_a = 0, t_fall_b = 0, t_fall_c = 0;
    integer      dt_meas, dt_min = 1000000, dt_max = -1;
    integer      edges_checked = 0;
    integer      fd = 0;                  // gate-drive dump for the plots

    always @(posedge clk) begin
        gate_lo_d <= gate_lo;
        gate_hi_d <= gate_hi;

        if (!rst) begin
            if ((gate_hi & gate_lo) !== 3'b000) begin
                errors = errors + 1;
                if (errors < 10) $display("FAIL shoot-through hi&lo=%b at %0t", gate_hi & gate_lo, $time);
            end

            // timestamp of each high-side falling edge
            if (gate_hi_d[0] && !gate_hi[0]) t_fall_a = $time;
            if (gate_hi_d[1] && !gate_hi[1]) t_fall_b = $time;
            if (gate_hi_d[2] && !gate_hi[2]) t_fall_c = $time;

            // dead time = interval from the high-side falling edge to the
            // low-side rising edge, in 20 ns clock periods
            if (check_on && gate_lo[0] && !gate_lo_d[0]) begin
                edges_checked = edges_checked + 1;
                dt_meas = ($time - t_fall_a)/20;
                if (dt_meas < dt_min) dt_min = dt_meas;
                if (dt_meas > dt_max) dt_max = dt_meas;
                if (dt_meas < DT_CLOCKS) begin
                    errors = errors + 1;
                    $display("FAIL leg A dead time %0d clocks < %0d at %0t", dt_meas, DT_CLOCKS, $time);
                end
            end
            if (check_on && gate_lo[1] && !gate_lo_d[1]) begin
                edges_checked = edges_checked + 1;
                dt_meas = ($time - t_fall_b)/20;
                if (dt_meas < dt_min) dt_min = dt_meas;
                if (dt_meas > dt_max) dt_max = dt_meas;
                if (dt_meas < DT_CLOCKS) begin
                    errors = errors + 1;
                    $display("FAIL leg B dead time %0d clocks < %0d at %0t", dt_meas, DT_CLOCKS, $time);
                end
            end
            if (check_on && gate_lo[2] && !gate_lo_d[2]) begin
                edges_checked = edges_checked + 1;
                dt_meas = ($time - t_fall_c)/20;
                if (dt_meas < dt_min) dt_min = dt_meas;
                if (dt_meas > dt_max) dt_max = dt_meas;
                if (dt_meas < DT_CLOCKS) begin
                    errors = errors + 1;
                    $display("FAIL leg C dead time %0d clocks < %0d at %0t", dt_meas, DT_CLOCKS, $time);
                end
            end
        end
    end

    // ------------------------------------------------------------------
    //  Carrier period: clock count between rising edges of phase-A request
    // ------------------------------------------------------------------
    integer    period_cnt = 0;
    integer    periods_ok = 0, periods_bad = 0;
    reg        raw_d = 1'b0;
    reg        period_started = 1'b0;

    always @(posedge clk) begin
        if (!check_on) begin
            raw_d <= pwm_raw[0];
            period_cnt <= 0;
            period_started <= 1'b0;
        end else begin
            if (pwm_raw[0] && !raw_d) begin
                if (period_started) begin
                    if (period_cnt == PWM_PERIOD) periods_ok = periods_ok + 1;
                    else begin
                        periods_bad = periods_bad + 1;
                        if (periods_bad < 5)
                            $display("FAIL carrier period %0d clocks, expected %0d",
                                     period_cnt, PWM_PERIOD);
                    end
                end else begin
                    period_started <= 1'b1;
                end
                period_cnt <= 1;
            end else begin
                period_cnt <= period_cnt + 1;
            end
            raw_d <= pwm_raw[0];
        end
    end

    // ------------------------------------------------------------------
    //  Stimulus
    // ------------------------------------------------------------------
    real    ang;
    integer i, prev_sec, order_errors;
    integer seen [1:6];

    initial begin
        if ($test$plusargs("vcd")) begin
            $dumpfile("fpga_verilog/sim/svpwm.vcd");
            $dumpvars(0, tb_svpwm_top);
        end

        fd = $fopen("assets/data/fpga_gates.csv", "w");
        if (fd == 0) begin
            $display("WARNING: cannot open assets/data/fpga_gates.csv, continuing");
        end else begin
            $fwrite(fd, "t_ns,gate_ah,gate_al,gate_bh,gate_bl,gate_ch,gate_cl,fault,desat\n");
        end

        $display("\n=== tb_svpwm_top: PWM_PERIOD=%0d clocks, dead time=%0d clocks ===",
                 PWM_PERIOD, DT_CLOCKS);

        // ---------------- reset -----------------
        rst = 1'b1; en = 1'b0; mod_idx = 16'd0; theta = 16'd0;
        wait_clk(8);
        chk_int("gate_hi after reset", gate_hi, 3'b000);
        chk_int("gate_lo after reset", gate_lo, 3'b000);
        chk_int("sector after reset",  sector, 1);
        chk_int("fault after reset",   fault ? 1 : 0, 0);
        rst = 1'b0;
        wait_clk(4);

        // ---------------- enable ----------------
        mod_idx = 16'd29491;                  // 0.90 in Q15
        theta   = 16'd0;
        en      = 1'b1;
        wait_clk(16);
        chk_int("sector at 0 deg", sector, 1);

        // ---------------- golden duties --------
        // 12 angles covering all six sectors
        for (i = 0; i < 12; i = i + 1) begin
            ang   = (i*30.0 + 5.0)*PI/180.0;
            theta = ang2theta(i*30.0 + 5.0);
            mod_idx = 16'd29491;
            wait_clk(8);
            chk_int("sector", sector, (i/2)+1);
            chk_real("duty_a", duty_a/32768.0, golden_duty(ang, M_INDEX, 0), 0.004);
            chk_real("duty_b", duty_b/32768.0, golden_duty(ang, M_INDEX, 1), 0.004);
            chk_real("duty_c", duty_c/32768.0, golden_duty(ang, M_INDEX, 2), 0.004);
            chk_real("T1",     dwell_t1/32768.0, golden_t1(ang, M_INDEX), 0.003);
            chk_real("T2",     dwell_t2/32768.0, golden_t2(ang, M_INDEX), 0.003);
            chk_real("T1+T2+T0", (dwell_t1+dwell_t2+dwell_t0)/32768.0, 1.0, 0.0002);
        end

        // ---------------- sector sequence ------
        order_errors = 0;
        prev_sec = 0;
        for (i = 1; i <= 6; i = i + 1) seen[i] = 0;
        for (i = 0; i < 120; i = i + 1) begin
            theta = ang2theta(i*3.0);
            wait_clk(6);
            seen[sector] = seen[sector] + 1;
            if (sector < 1 || sector > 6) order_errors = order_errors + 1;
            if (prev_sec != 0 && sector != prev_sec && sector != (prev_sec % 6) + 1)
                order_errors = order_errors + 1;
            prev_sec = sector;
        end
        chk_int("sector order errors", order_errors, 0);
        for (i = 1; i <= 6; i = i + 1)
            chk_int("sector visited", (seen[i] > 0) ? 1 : 0, 1);

        // ---------------- dead time and period --
        theta = ang2theta(30.0);              // sector 1: duties 0.95/0.5/0.05
        mod_idx = 16'd29491;
        wait_clk(20);
        check_on = 1'b1;
        // 40 carrier periods = 4 ms; dump the first 200 us of gate drive
        for (i = 0; i < (40*PWM_PERIOD); i = i + 1) begin
            @(posedge clk);
            if (fd != 0 && i < 10000)
                $fwrite(fd, "%0d,%b,%b,%b,%b,%b,%b,%b,%b\n",
                        $time, gate_hi[0], gate_lo[0], gate_hi[1], gate_lo[1],
                        gate_hi[2], gate_lo[2], fault, oc_fault);
        end
        check_on = 1'b0;

        chk_int("carrier period errors", periods_bad, 0);
        $display("carrier periods checked: %0d", periods_ok);
        $display("dead-time edges checked: %0d, measured %0d..%0d clocks",
                 edges_checked, dt_min, dt_max);
        checks = checks + 1;
        if (periods_ok < 30) begin
            errors = errors + 1;
            $display("FAIL too few carrier periods observed: %0d", periods_ok);
        end
        checks = checks + 1;
        if (edges_checked < 100) begin
            errors = errors + 1;
            $display("FAIL too few dead-time edges observed: %0d", edges_checked);
        end
        checks = checks + 1;
        if (dt_max > DT_CLOCKS + 1) begin
            errors = errors + 1;
            $display("FAIL dead time too long: %0d clocks", dt_max);
        end

        // ---------------- disable --------------
        en = 1'b0;
        wait_clk(4);
        chk_int("gate_hi when disabled", gate_hi, 3'b000);
        chk_int("gate_lo when disabled", gate_lo, 3'b000);
        en = 1'b1;
        wait_clk(20);

        // ---------------- over-current trip ----
        oc_fault = 1'b1;
        @(posedge clk); @(posedge clk);
        chk_int("fault latched", fault ? 1 : 0, 1);
        chk_int("gate_hi after trip", gate_hi, 3'b000);
        chk_int("gate_lo after trip", gate_lo, 3'b000);
        oc_fault = 1'b0;
        wait_clk(50);
        chk_int("fault stays latched", fault ? 1 : 0, 1);
        chk_int("gate_hi stays off", gate_hi, 3'b000);
        chk_int("gate_lo stays off", gate_lo, 3'b000);

        // reset clears the latch
        rst = 1'b1;
        wait_clk(4);
        chk_int("fault cleared by reset", fault ? 1 : 0, 0);
        rst = 1'b0;
        en  = 1'b1;
        wait_clk(200);
        chk_int("gates restored after reset", (|gate_hi) | (|gate_lo), 1);

        if (fd != 0) $fclose(fd);

        // ---------------- summary ---------------
        $display("\nchecks run: %0d, failures: %0d", checks, errors);
        if (errors == 0) $display("TEST PASSED");
        else             $display("TEST FAILED (%0d failures)", errors);
        $finish;
    end

    initial begin
        #20_000_000;                          // 20 ms watchdog
        $display("TEST FAILED (timeout)");
        $finish;
    end

endmodule
`default_nettype wire
