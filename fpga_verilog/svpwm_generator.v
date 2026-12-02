`timescale 1ns / 1ps
`default_nettype none
// =======================================================================
//  svpwm_generator.v  -  space-vector PWM core, Q15 fixed point
// -----------------------------------------------------------------------
//  One triangular carrier period = PWM_PERIOD clock cycles.  At the default
//  50 MHz clock and 10 kHz carrier that is 5000 cycles (100 us).
//
//  Signal scaling
//    theta    16 bit angle, 0x0000..0xFFFF = 0..2*pi, 65536 counts/rev
//    mod_idx  Q15 modulation index, 0x7FFF = 1.0, 0x7333 = 0.9
//    duty_*   Q15 duty cycle, 0x7FFF = 100 % on, 0x0000 = 0 %
//    t1,t2,t0 Q15 dwell times, per unit of the carrier period
//
//  Datapath (3 clock latency from theta to pwm_hi)
//    stage 1  sector, in-sector angle u, sine indices      (registered)
//    stage 2  dwell times and leg duties                   (registered)
//    stage 3  carrier comparators -> raw high-side gates   (registered)
//
//  The arithmetic mirrors matlab/svpwm_duty.m line by line:
//    T1 = m*sin(pi/3 - theta')   T2 = m*sin(theta')   T0 = 1 - T1 - T2
//  with theta' = u*(pi/3), u in [0,1).  The sine ROM holds sin(60 deg * u)
//  for u = 0..1 in 256 steps (257 entries, Q15).  Index rounding bounds the
//  angle error to half a step (0.117 deg), so |delta sin| <= 2.1e-3, i.e.
//  the duty cycle differs from the floating-point model by <= 0.2 % of Ts.
//  The testbench checks duty and dwell against a double-precision golden
//  model with a 0.3 % tolerance.
// =======================================================================
module svpwm_generator #(
    parameter integer PWM_PERIOD = 5000,     // clock cycles per carrier period
    parameter integer PWM_HALF   = 2500      // PWM_PERIOD/2, carrier peak
)(
    input  wire        clk,
    input  wire        rst,                  // synchronous, active high
    input  wire        en,                   // carrier run enable
    input  wire [15:0] theta,                // electrical angle
    input  wire [15:0] mod_idx,              // Q15 modulation index
    output wire [15:0] duty_a,
    output wire [15:0] duty_b,
    output wire [15:0] duty_c,
    output wire [15:0] dwell_t1,             // observability for the testbench
    output wire [15:0] dwell_t2,
    output wire [15:0] dwell_t0,
    output wire [2:0]  sector,               // 1..6
    output wire [2:0]  pwm_hi                // raw high-side requests {C,B,A}
);

    // ---------------------------------------------------------------
    //  Quarter-sector sine ROM: sin(pi/3 * i/256), Q15
    // ---------------------------------------------------------------
    function [15:0] sin_lut;
        input [8:0] idx;                     // 0..256 -> 0..60 degrees
        begin
            case (idx)
            9'd0: sin_lut = 16'd0; 9'd1: sin_lut = 16'd134; 9'd2: sin_lut = 16'd268; 9'd3: sin_lut = 16'd402; 9'd4: sin_lut = 16'd536; 9'd5: sin_lut = 16'd670; 9'd6: sin_lut = 16'd804; 9'd7: sin_lut = 16'd938;
            9'd8: sin_lut = 16'd1072; 9'd9: sin_lut = 16'd1206; 9'd10: sin_lut = 16'd1340; 9'd11: sin_lut = 16'd1474; 9'd12: sin_lut = 16'd1608; 9'd13: sin_lut = 16'd1742; 9'd14: sin_lut = 16'd1875; 9'd15: sin_lut = 16'd2009;
            9'd16: sin_lut = 16'd2143; 9'd17: sin_lut = 16'd2277; 9'd18: sin_lut = 16'd2410; 9'd19: sin_lut = 16'd2544; 9'd20: sin_lut = 16'd2678; 9'd21: sin_lut = 16'd2811; 9'd22: sin_lut = 16'd2945; 9'd23: sin_lut = 16'd3078;
            9'd24: sin_lut = 16'd3212; 9'd25: sin_lut = 16'd3345; 9'd26: sin_lut = 16'd3478; 9'd27: sin_lut = 16'd3612; 9'd28: sin_lut = 16'd3745; 9'd29: sin_lut = 16'd3878; 9'd30: sin_lut = 16'd4011; 9'd31: sin_lut = 16'd4144;
            9'd32: sin_lut = 16'd4277; 9'd33: sin_lut = 16'd4410; 9'd34: sin_lut = 16'd4543; 9'd35: sin_lut = 16'd4675; 9'd36: sin_lut = 16'd4808; 9'd37: sin_lut = 16'd4940; 9'd38: sin_lut = 16'd5073; 9'd39: sin_lut = 16'd5205;
            9'd40: sin_lut = 16'd5338; 9'd41: sin_lut = 16'd5470; 9'd42: sin_lut = 16'd5602; 9'd43: sin_lut = 16'd5734; 9'd44: sin_lut = 16'd5866; 9'd45: sin_lut = 16'd5998; 9'd46: sin_lut = 16'd6129; 9'd47: sin_lut = 16'd6261;
            9'd48: sin_lut = 16'd6393; 9'd49: sin_lut = 16'd6524; 9'd50: sin_lut = 16'd6655; 9'd51: sin_lut = 16'd6786; 9'd52: sin_lut = 16'd6917; 9'd53: sin_lut = 16'd7048; 9'd54: sin_lut = 16'd7179; 9'd55: sin_lut = 16'd7310;
            9'd56: sin_lut = 16'd7441; 9'd57: sin_lut = 16'd7571; 9'd58: sin_lut = 16'd7701; 9'd59: sin_lut = 16'd7832; 9'd60: sin_lut = 16'd7962; 9'd61: sin_lut = 16'd8092; 9'd62: sin_lut = 16'd8222; 9'd63: sin_lut = 16'd8351;
            9'd64: sin_lut = 16'd8481; 9'd65: sin_lut = 16'd8610; 9'd66: sin_lut = 16'd8739; 9'd67: sin_lut = 16'd8868; 9'd68: sin_lut = 16'd8997; 9'd69: sin_lut = 16'd9126; 9'd70: sin_lut = 16'd9255; 9'd71: sin_lut = 16'd9383;
            9'd72: sin_lut = 16'd9512; 9'd73: sin_lut = 16'd9640; 9'd74: sin_lut = 16'd9768; 9'd75: sin_lut = 16'd9896; 9'd76: sin_lut = 16'd10024; 9'd77: sin_lut = 16'd10151; 9'd78: sin_lut = 16'd10278; 9'd79: sin_lut = 16'd10406;
            9'd80: sin_lut = 16'd10533; 9'd81: sin_lut = 16'd10659; 9'd82: sin_lut = 16'd10786; 9'd83: sin_lut = 16'd10913; 9'd84: sin_lut = 16'd11039; 9'd85: sin_lut = 16'd11165; 9'd86: sin_lut = 16'd11291; 9'd87: sin_lut = 16'd11417;
            9'd88: sin_lut = 16'd11542; 9'd89: sin_lut = 16'd11668; 9'd90: sin_lut = 16'd11793; 9'd91: sin_lut = 16'd11918; 9'd92: sin_lut = 16'd12042; 9'd93: sin_lut = 16'd12167; 9'd94: sin_lut = 16'd12291; 9'd95: sin_lut = 16'd12415;
            9'd96: sin_lut = 16'd12539; 9'd97: sin_lut = 16'd12663; 9'd98: sin_lut = 16'd12787; 9'd99: sin_lut = 16'd12910; 9'd100: sin_lut = 16'd13033; 9'd101: sin_lut = 16'd13156; 9'd102: sin_lut = 16'd13279; 9'd103: sin_lut = 16'd13401;
            9'd104: sin_lut = 16'd13523; 9'd105: sin_lut = 16'd13645; 9'd106: sin_lut = 16'd13767; 9'd107: sin_lut = 16'd13888; 9'd108: sin_lut = 16'd14010; 9'd109: sin_lut = 16'd14131; 9'd110: sin_lut = 16'd14252; 9'd111: sin_lut = 16'd14372;
            9'd112: sin_lut = 16'd14492; 9'd113: sin_lut = 16'd14613; 9'd114: sin_lut = 16'd14732; 9'd115: sin_lut = 16'd14852; 9'd116: sin_lut = 16'd14971; 9'd117: sin_lut = 16'd15090; 9'd118: sin_lut = 16'd15209; 9'd119: sin_lut = 16'd15328;
            9'd120: sin_lut = 16'd15446; 9'd121: sin_lut = 16'd15564; 9'd122: sin_lut = 16'd15682; 9'd123: sin_lut = 16'd15800; 9'd124: sin_lut = 16'd15917; 9'd125: sin_lut = 16'd16034; 9'd126: sin_lut = 16'd16151; 9'd127: sin_lut = 16'd16267;
            9'd128: sin_lut = 16'd16383; 9'd129: sin_lut = 16'd16499; 9'd130: sin_lut = 16'd16615; 9'd131: sin_lut = 16'd16730; 9'd132: sin_lut = 16'd16846; 9'd133: sin_lut = 16'd16960; 9'd134: sin_lut = 16'd17075; 9'd135: sin_lut = 16'd17189;
            9'd136: sin_lut = 16'd17303; 9'd137: sin_lut = 16'd17417; 9'd138: sin_lut = 16'd17530; 9'd139: sin_lut = 16'd17643; 9'd140: sin_lut = 16'd17756; 9'd141: sin_lut = 16'd17869; 9'd142: sin_lut = 16'd17981; 9'd143: sin_lut = 16'd18093;
            9'd144: sin_lut = 16'd18204; 9'd145: sin_lut = 16'd18316; 9'd146: sin_lut = 16'd18427; 9'd147: sin_lut = 16'd18537; 9'd148: sin_lut = 16'd18648; 9'd149: sin_lut = 16'd18758; 9'd150: sin_lut = 16'd18868; 9'd151: sin_lut = 16'd18977;
            9'd152: sin_lut = 16'd19086; 9'd153: sin_lut = 16'd19195; 9'd154: sin_lut = 16'd19303; 9'd155: sin_lut = 16'd19411; 9'd156: sin_lut = 16'd19519; 9'd157: sin_lut = 16'd19627; 9'd158: sin_lut = 16'd19734; 9'd159: sin_lut = 16'd19841;
            9'd160: sin_lut = 16'd19947; 9'd161: sin_lut = 16'd20053; 9'd162: sin_lut = 16'd20159; 9'd163: sin_lut = 16'd20265; 9'd164: sin_lut = 16'd20370; 9'd165: sin_lut = 16'd20475; 9'd166: sin_lut = 16'd20579; 9'd167: sin_lut = 16'd20683;
            9'd168: sin_lut = 16'd20787; 9'd169: sin_lut = 16'd20891; 9'd170: sin_lut = 16'd20994; 9'd171: sin_lut = 16'd21096; 9'd172: sin_lut = 16'd21199; 9'd173: sin_lut = 16'd21301; 9'd174: sin_lut = 16'd21403; 9'd175: sin_lut = 16'd21504;
            9'd176: sin_lut = 16'd21605; 9'd177: sin_lut = 16'd21705; 9'd178: sin_lut = 16'd21806; 9'd179: sin_lut = 16'd21905; 9'd180: sin_lut = 16'd22005; 9'd181: sin_lut = 16'd22104; 9'd182: sin_lut = 16'd22203; 9'd183: sin_lut = 16'd22301;
            9'd184: sin_lut = 16'd22399; 9'd185: sin_lut = 16'd22497; 9'd186: sin_lut = 16'd22594; 9'd187: sin_lut = 16'd22691; 9'd188: sin_lut = 16'd22788; 9'd189: sin_lut = 16'd22884; 9'd190: sin_lut = 16'd22979; 9'd191: sin_lut = 16'd23075;
            9'd192: sin_lut = 16'd23170; 9'd193: sin_lut = 16'd23264; 9'd194: sin_lut = 16'd23359; 9'd195: sin_lut = 16'd23452; 9'd196: sin_lut = 16'd23546; 9'd197: sin_lut = 16'd23639; 9'd198: sin_lut = 16'd23731; 9'd199: sin_lut = 16'd23824;
            9'd200: sin_lut = 16'd23915; 9'd201: sin_lut = 16'd24007; 9'd202: sin_lut = 16'd24098; 9'd203: sin_lut = 16'd24189; 9'd204: sin_lut = 16'd24279; 9'd205: sin_lut = 16'd24369; 9'd206: sin_lut = 16'd24458; 9'd207: sin_lut = 16'd24547;
            9'd208: sin_lut = 16'd24636; 9'd209: sin_lut = 16'd24724; 9'd210: sin_lut = 16'd24811; 9'd211: sin_lut = 16'd24899; 9'd212: sin_lut = 16'd24986; 9'd213: sin_lut = 16'd25072; 9'd214: sin_lut = 16'd25158; 9'd215: sin_lut = 16'd25244;
            9'd216: sin_lut = 16'd25329; 9'd217: sin_lut = 16'd25414; 9'd218: sin_lut = 16'd25498; 9'd219: sin_lut = 16'd25582; 9'd220: sin_lut = 16'd25666; 9'd221: sin_lut = 16'd25749; 9'd222: sin_lut = 16'd25832; 9'd223: sin_lut = 16'd25914;
            9'd224: sin_lut = 16'd25996; 9'd225: sin_lut = 16'd26077; 9'd226: sin_lut = 16'd26158; 9'd227: sin_lut = 16'd26239; 9'd228: sin_lut = 16'd26319; 9'd229: sin_lut = 16'd26398; 9'd230: sin_lut = 16'd26478; 9'd231: sin_lut = 16'd26556;
            9'd232: sin_lut = 16'd26635; 9'd233: sin_lut = 16'd26712; 9'd234: sin_lut = 16'd26790; 9'd235: sin_lut = 16'd26867; 9'd236: sin_lut = 16'd26943; 9'd237: sin_lut = 16'd27019; 9'd238: sin_lut = 16'd27095; 9'd239: sin_lut = 16'd27170;
            9'd240: sin_lut = 16'd27245; 9'd241: sin_lut = 16'd27319; 9'd242: sin_lut = 16'd27393; 9'd243: sin_lut = 16'd27466; 9'd244: sin_lut = 16'd27539; 9'd245: sin_lut = 16'd27611; 9'd246: sin_lut = 16'd27683; 9'd247: sin_lut = 16'd27755;
            9'd248: sin_lut = 16'd27826; 9'd249: sin_lut = 16'd27896; 9'd250: sin_lut = 16'd27966; 9'd251: sin_lut = 16'd28036; 9'd252: sin_lut = 16'd28105; 9'd253: sin_lut = 16'd28174; 9'd254: sin_lut = 16'd28242; 9'd255: sin_lut = 16'd28310;
            9'd256: sin_lut = 16'd28377;
            default: sin_lut = 16'd0;
            endcase
        end
    endfunction

    // ---------------------------------------------------------------
    //  Stage 0 (combinational): sector and in-sector angle
    // ---------------------------------------------------------------
    // Sector boundaries at k*60 deg: 0, 10923, 21845, 32768, 43691, 54613
    // Continuous assignments (not an always block) so the decode can never
    // be left stale by an unsensitivity-listed input.
    wire [2:0] sec_c = (theta < 16'd10923) ? 3'd1 :
                       (theta < 16'd21845) ? 3'd2 :
                       (theta < 16'd32768) ? 3'd3 :
                       (theta < 16'd43691) ? 3'd4 :
                       (theta < 16'd54613) ? 3'd5 : 3'd6;

    wire [16:0] sec_base = (sec_c == 3'd1) ? 17'd0     :
                           (sec_c == 3'd2) ? 17'd10923 :
                           (sec_c == 3'd3) ? 17'd21845 :
                           (sec_c == 3'd4) ? 17'd32768 :
                           (sec_c == 3'd5) ? 17'd43691 : 17'd54613;
    wire [16:0] rem_c = {1'b0, theta} - sec_base;

    // u = (theta - sector_start)/(60 deg) in Q15; the sector spans 10923
    // counts, so multiplying by 3 maps it onto 0..32766.  The sine index is
    // rounded (add half an LSB) to keep the quantisation error below 0.06 %.
    wire [16:0] u3 = rem_c + (rem_c << 1);
    wire [16:0] u  = (u3 > 17'd32767) ? 17'd32767 : u3;
    wire [16:0] uc = 17'd32768 - u;                      // 1 - u

    wire [25:0] ia_prod = uc * 26'd256 + 26'd16384;
    wire [25:0] ib_prod = u  * 26'd256 + 26'd16384;
    wire [8:0]  idx_a = ia_prod[23:15];                  // 0..256
    wire [8:0]  idx_b = ib_prod[23:15];

    // ---------------------------------------------------------------
    //  Stage 1: register the angle context
    // ---------------------------------------------------------------
    reg [15:0] mod_r;
    reg [2:0]  sec_r;
    reg [8:0]  idx_a_r, idx_b_r;

    always @(posedge clk) begin
        if (rst) begin
            mod_r   <= 16'd0;
            sec_r   <= 3'd1;
            idx_a_r <= 9'd0;
            idx_b_r <= 9'd0;
        end else begin
            mod_r   <= mod_idx;
            sec_r   <= sec_c;
            idx_a_r <= idx_a;
            idx_b_r <= idx_b;
        end
    end

    // ---------------------------------------------------------------
    //  Stage 2: dwell times and leg duties
    // ---------------------------------------------------------------
    wire [15:0] sin_a = sin_lut(idx_a_r);                // sin(60 deg * (1-u))
    wire [15:0] sin_b = sin_lut(idx_b_r);                // sin(60 deg * u)
    wire [31:0] p1 = mod_r * sin_a;                      // Q30
    wire [31:0] p2 = mod_r * sin_b;
    wire [15:0] t1_w = p1[30:15];                        // Q15
    wire [15:0] t2_w = p2[30:15];

    wire [16:0] t12   = {1'b0, t1_w} + {1'b0, t2_w};
    wire [16:0] t0_w  = (t12 >= 17'd32768) ? 17'd0 : (17'd32768 - t12);
    wire [15:0] h0_w  = t0_w[16:1];                      // T0/2

    reg [16:0] da, db, dc;
    always @* begin
        case (sec_r)
            3'd1: begin da = {1'b0,t1_w} + {1'b0,t2_w} + {1'b0,h0_w};
                        db = {1'b0,t2_w} + {1'b0,h0_w};
                        dc = {1'b0,h0_w}; end
            3'd2: begin da = {1'b0,t1_w} + {1'b0,h0_w};
                        db = {1'b0,t1_w} + {1'b0,t2_w} + {1'b0,h0_w};
                        dc = {1'b0,h0_w}; end
            3'd3: begin da = {1'b0,h0_w};
                        db = {1'b0,t1_w} + {1'b0,t2_w} + {1'b0,h0_w};
                        dc = {1'b0,t2_w} + {1'b0,h0_w}; end
            3'd4: begin da = {1'b0,h0_w};
                        db = {1'b0,t1_w} + {1'b0,h0_w};
                        dc = {1'b0,t1_w} + {1'b0,t2_w} + {1'b0,h0_w}; end
            3'd5: begin da = {1'b0,t2_w} + {1'b0,h0_w};
                        db = {1'b0,h0_w};
                        dc = {1'b0,t1_w} + {1'b0,t2_w} + {1'b0,h0_w}; end
            default: begin da = {1'b0,t1_w} + {1'b0,t2_w} + {1'b0,h0_w};
                        db = {1'b0,h0_w};
                        dc = {1'b0,t1_w} + {1'b0,h0_w}; end
        endcase
    end

    reg [15:0] duty_a_r, duty_b_r, duty_c_r;
    reg [15:0] t1_r, t2_r, t0_r;
    reg [2:0]  sec_o;

    always @(posedge clk) begin
        if (rst) begin
            duty_a_r <= 16'h4000; duty_b_r <= 16'h4000; duty_c_r <= 16'h4000;
            t1_r <= 16'd0; t2_r <= 16'd0; t0_r <= 16'd0; sec_o <= 3'd1;
        end else begin
            duty_a_r <= (da > 17'd32767) ? 16'h7FFF : da[15:0];
            duty_b_r <= (db > 17'd32767) ? 16'h7FFF : db[15:0];
            duty_c_r <= (dc > 17'd32767) ? 16'h7FFF : dc[15:0];
            t1_r <= t1_w;  t2_r <= t2_w;
            t0_r <= (t0_w > 17'd32767) ? 16'h7FFF : t0_w[15:0];
            sec_o <= sec_r;
        end
    end

    // ---------------------------------------------------------------
    //  Carrier: 0..PWM_PERIOD-1 counted up, folded into a triangle so that
    //  each period is exactly PWM_PERIOD clocks (100 us at 50 MHz).
    // ---------------------------------------------------------------
    reg [12:0] cnt;
    always @(posedge clk) begin
        if (rst)           cnt <= 13'd0;
        else if (en)       cnt <= (cnt == PWM_PERIOD-1) ? 13'd0 : cnt + 13'd1;
    end
    wire [12:0] tri_v = (cnt < PWM_HALF) ? cnt : (PWM_PERIOD-1-cnt);

    // threshold = (1 - duty) * PWM_HALF, so the gate is high while
    // tri >= threshold; duty = 0 gives threshold = PWM_HALF (never reached).
    wire [16:0] na = 17'd32768 - {1'b0, duty_a_r};
    wire [16:0] nb = 17'd32768 - {1'b0, duty_b_r};
    wire [16:0] nc = 17'd32768 - {1'b0, duty_c_r};
    wire [28:0] pa = na * PWM_HALF;
    wire [28:0] pb = nb * PWM_HALF;
    wire [28:0] pc = nc * PWM_HALF;
    wire [12:0] thr_a = pa[27:15];
    wire [12:0] thr_b = pb[27:15];
    wire [12:0] thr_c = pc[27:15];

    reg [2:0] pwm_r;
    always @(posedge clk) begin
        if (rst) pwm_r <= 3'b000;
        else     pwm_r <= { (tri_v >= thr_c), (tri_v >= thr_b), (tri_v >= thr_a) };
    end

    assign duty_a  = duty_a_r;
    assign duty_b  = duty_b_r;
    assign duty_c  = duty_c_r;
    assign dwell_t1 = t1_r;
    assign dwell_t2 = t2_r;
    assign dwell_t0 = t0_r;
    assign sector  = sec_o;
    assign pwm_hi  = pwm_r;

endmodule
`default_nettype wire
