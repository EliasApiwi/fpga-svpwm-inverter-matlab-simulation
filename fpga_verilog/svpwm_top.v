`timescale 1ns / 1ps
`default_nettype none
// =======================================================================
//  svpwm_top.v  -  generator + dead time + latched trip, one bridge
// -----------------------------------------------------------------------
//  This is the block that would sit next to the IGBT gate drivers.  All
//  outputs are registered; the last stage additionally forces every gate
//  low when the drive is disabled or the trip latch is set.
//
//  Timing budget at 50 MHz (20 ns period)
//    theta -> pwm_hi               3 clocks  =  60 ns
//    pwm_hi -> gate_hi (dead time) 100 clocks = 2000 ns
//    oc_fault -> gate_hi           1 clock   =  20 ns (combinational latch)
// =======================================================================
module svpwm_top #(
    parameter integer PWM_PERIOD = 5000,     // 50 MHz / 10 kHz
    parameter integer DT_CLOCKS  = 100       // 2.0 us at 50 MHz
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        en,
    input  wire [15:0] theta,
    input  wire [15:0] mod_idx,
    input  wire        oc_fault,             // gate driver / over-current trip
    output wire [2:0]  gate_hi,
    output wire [2:0]  gate_lo,
    output wire [2:0]  sector,
    output wire        fault,
    output wire        dt_violation,
    output wire [2:0]  pwm_raw,
    output wire [15:0] duty_a,
    output wire [15:0] duty_b,
    output wire [15:0] duty_c,
    output wire [15:0] dwell_t1,
    output wire [15:0] dwell_t2,
    output wire [15:0] dwell_t0
);
    wire [2:0] hi_int, lo_int;

    svpwm_generator #(
        .PWM_PERIOD (PWM_PERIOD),
        .PWM_HALF   (PWM_PERIOD/2)
    ) u_gen (
        .clk      (clk),
        .rst      (rst),
        .en       (en),
        .theta    (theta),
        .mod_idx  (mod_idx),
        .duty_a   (duty_a),
        .duty_b   (duty_b),
        .duty_c   (duty_c),
        .dwell_t1 (dwell_t1),
        .dwell_t2 (dwell_t2),
        .dwell_t0 (dwell_t0),
        .sector   (sector),
        .pwm_hi   (pwm_raw)
    );

    deadtime_inserter #(
        .DT_CLOCKS (DT_CLOCKS)
    ) u_dt (
        .clk          (clk),
        .rst          (rst),
        .oc_fault     (oc_fault),
        .raw_hi       (pwm_raw),
        .gate_hi      (hi_int),
        .gate_lo      (lo_int),
        .fault        (fault),
        .dt_violation (dt_violation)
    );

    // Disabled or tripped: every device off, the bridge coasts.
    assign gate_hi = (fault | ~en) ? 3'b000 : hi_int;
    assign gate_lo = (fault | ~en) ? 3'b000 : lo_int;

endmodule
`default_nettype wire
