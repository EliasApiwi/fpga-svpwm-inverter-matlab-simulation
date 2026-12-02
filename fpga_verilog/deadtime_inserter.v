`timescale 1ns / 1ps
`default_nettype none
// =======================================================================
//  deadtime_inserter.v  -  complementary gate drive with programmable dead
//  time, an advisory commutation-rate check and a latched hardware trip.
// -----------------------------------------------------------------------
//  Dead time is counted in clock cycles: DT_CLOCKS = 100 gives 2.0 us at
//  50 MHz, which is the value used for the 1200 V IGBT bridge in this
//  project.  The gate driver itself adds its own propagation delay; that is
//  not modelled here and is listed as an assumption in the README.
//
//  Per leg (a, b, c) the state machine is
//
//      IDLE     low-side on (freewheel), waiting for a high-side request
//        | req
//        v
//      WAIT_HI  both devices off, counting the dead time
//        | DT elapsed
//        v
//      HI_ON    high-side on
//        | !req
//        v
//      WAIT_LO  both devices off, counting the dead time
//        | DT elapsed
//        v
//      IDLE
//
//  dt_violation pulses when a request changes state inside a dead-time
//  window, i.e. the modulator asked for a commutation shorter than the
//  configured dead time.  It is advisory: the state machine simply waits.
//  oc_fault (desaturation comparator, over-current, gate-driver fault) sets
//  an asynchronous latch that forces all six gates low until rst is applied.
// =======================================================================
module dt_leg #(
    parameter integer DT_CLOCKS = 100
)(
    input  wire clk,
    input  wire rst,
    input  wire req,          // raw high-side request from the modulator
    output reg  hi,           // high-side gate
    output reg  lo,           // low-side gate
    output reg  viol          // commutation faster than the dead time
);
    localparam [1:0] IDLE = 2'd0, WAIT_HI = 2'd1, HI_ON = 2'd2, WAIT_LO = 2'd3;

    reg [1:0]   st;
    reg [15:0]  cnt;

    always @(posedge clk) begin
        if (rst) begin
            st   <= IDLE;
            cnt  <= 16'd0;
            hi   <= 1'b0;
            lo   <= 1'b1;
            viol <= 1'b0;
        end else begin
            viol <= 1'b0;
            case (st)
                IDLE: begin
                    hi <= 1'b0;
                    lo <= 1'b1;
                    if (req) begin
                        lo  <= 1'b0;               // break before make
                        cnt <= 16'd0;
                        st  <= WAIT_HI;
                    end
                end
                WAIT_HI: begin
                    hi <= 1'b0;
                    lo <= 1'b0;
                    if (!req) begin
                        viol <= 1'b1;              // released inside the window
                        st   <= IDLE;
                        lo   <= 1'b1;
                    end else if (cnt == DT_CLOCKS-1) begin
                        cnt <= 16'd0;
                        st  <= HI_ON;
                    end else begin
                        cnt <= cnt + 16'd1;
                    end
                end
                HI_ON: begin
                    hi <= 1'b1;
                    lo <= 1'b0;
                    if (!req) begin
                        hi  <= 1'b0;
                        cnt <= 16'd0;
                        st  <= WAIT_LO;
                    end
                end
                WAIT_LO: begin
                    hi <= 1'b0;
                    lo <= 1'b0;
                    if (req) viol <= 1'b1;         // re-request before DT elapsed
                    if (cnt == DT_CLOCKS-1) begin
                        cnt <= 16'd0;
                        lo  <= 1'b1;
                        st  <= IDLE;
                    end else begin
                        cnt <= cnt + 16'd1;
                    end
                end
            endcase
        end
    end
endmodule

// -----------------------------------------------------------------------
module deadtime_inserter #(
    parameter integer DT_CLOCKS = 100
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       oc_fault,     // desaturation / over-current, asynchronous
    input  wire [2:0] raw_hi,
    output wire [2:0] gate_hi,
    output wire [2:0] gate_lo,
    output reg        fault,        // latched, cleared by rst
    output wire       dt_violation
);
    wire [2:0] hi_u, lo_u, viol_u;

    genvar g;
    generate
        for (g = 0; g < 3; g = g + 1) begin : leg
            dt_leg #(.DT_CLOCKS(DT_CLOCKS)) u_leg (
                .clk  (clk),
                .rst  (rst),
                .req  (raw_hi[g]),
                .hi   (hi_u[g]),
                .lo   (lo_u[g]),
                .viol (viol_u[g])
            );
        end
    endgenerate

    // Asynchronous trip latch: a gate-driver fault must remove gate drive
    // in the same clock, so the override is combinational on the latch.
    // Asynchronous set (trip) and asynchronous clear (rst): the flop must
    // not wait for a clock edge when a desaturation fault is latched.
    always @(posedge clk or posedge oc_fault or posedge rst) begin
        if (rst)           fault <= 1'b0;
        else if (oc_fault) fault <= 1'b1;
        else               fault <= fault;
    end

    assign gate_hi      = fault ? 3'b000 : hi_u;
    assign gate_lo      = fault ? 3'b000 : lo_u;
    assign dt_violation = |viol_u;
endmodule
`default_nettype wire
