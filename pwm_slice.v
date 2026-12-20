//==============================================================================
// pwm_slice.v : Complementary PWM slice with programmable dead-time and
//               emergency-fault shutdown (L&T Capstone, Problem Statement 3)
// 8-bit up counter, shadowed duty register (glitch-free update at period wrap),
// 6-state output FSM, 2-flop e-stop synchroniser, latched fault.
//==============================================================================
module pwm_slice (
    input  wire       clk,
    input  wire       rst_n,      // active-low asynchronous reset
    input  wire       en,         // slice enable
    input  wire [7:0] duty,       // duty request (0..255 of 256)
    input  wire [7:0] deadtime,   // dead-time = deadtime+1 clock cycles per edge
    input  wire       estop,      // emergency stop, active-high, asynchronous
    input  wire       fault_clr,  // clears latched fault (only if estop released)
    output reg        pwm_h,      // high-side drive
    output reg        pwm_l,      // low-side drive (complementary)
    output wire       fault       // latched fault flag
);
    localparam [2:0] S_OFF = 3'd0, S_LOW = 3'd1, S_DT_LH = 3'd2,
                     S_HIGH = 3'd3, S_DT_HL = 3'd4, S_FAULT = 3'd5;

    // e-stop synchroniser
    reg es1, es2;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin es1 <= 1'b0; es2 <= 1'b0; end
        else        begin es1 <= estop; es2 <= es1; end

    // period counter + shadowed duty
    reg [7:0] cnt, duty_act;
    wire      wrap = (cnt == 8'hFF);
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin cnt <= 8'h00; duty_act <= 8'h00; end
        else if (state == S_OFF || state == S_FAULT) begin cnt <= 8'h00; duty_act <= duty; end
        else begin
            cnt <= cnt + 8'h01;
            if (wrap) duty_act <= duty;
        end
    wire p = (cnt < duty_act);       // ideal (non-dead-time) PWM

    // FSM
    reg [2:0] state, nstate;
    reg [7:0] dtc;
    reg       fault_lat;
    assign fault = fault_lat;

    always @* begin
        nstate = state;
        case (state)
            S_OFF:   if (en && !fault_lat) nstate = S_LOW;
            S_LOW:   if (p)    nstate = S_DT_LH;
            S_DT_LH: if (dtc == 8'h00) nstate = S_HIGH;
            S_HIGH:  if (!p)   nstate = S_DT_HL;
            S_DT_HL: if (dtc == 8'h00) nstate = S_LOW;
            S_FAULT: if (!es2 && fault_clr) nstate = S_OFF;
            default: nstate = S_OFF;
        endcase
        if (es2 && state != S_FAULT) nstate = S_FAULT;   // fault overrides
        else if (!en && state != S_FAULT) nstate = S_OFF;
    end

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            state <= S_OFF; dtc <= 8'h00; fault_lat <= 1'b0;
            pwm_h <= 1'b0;  pwm_l <= 1'b0;
        end else begin
            state <= nstate;
            // registered, decoded outputs (glitch-free, never both high)
            pwm_h <= (nstate == S_HIGH);
            pwm_l <= (nstate == S_LOW);
            if (es2) fault_lat <= 1'b1;
            else if (state == S_FAULT && nstate == S_OFF) fault_lat <= 1'b0;
            if ((state == S_LOW && nstate == S_DT_LH) ||
                (state == S_HIGH && nstate == S_DT_HL)) dtc <= deadtime;
            else if (dtc != 8'h00) dtc <= dtc - 8'h01;
        end
endmodule
