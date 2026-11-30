//==============================================================================
// Discrete PI loop filter following Kim (2014), page 87.
//
// At sample n:
//   control[n] = (Kp*error[n] + Ki*acc[n]) / GAIN_DIVISOR
//   acc[n+1]   = acc[n] + error[n]
//
// GAIN_DIVISOR is one for the standalone Kim phase-domain model. A physical
// DCO followed by an integer-N divider accumulates N output UIs in each
// reference period, so dpll_top sets GAIN_DIVISOR=NDIV.
//==============================================================================

`timescale 1ps / 1fs

module digital_loop_filter #(
    parameter integer KP         = 32,
    parameter integer KI         = 1,
    parameter integer GAIN_DIVISOR = 1,
    parameter integer ACC_INIT   = -256,
    parameter integer CTRL_INIT  = -256,
    parameter integer ACC_MIN    = -10000,
    parameter integer ACC_MAX    =  10000,
    parameter integer CTRL_MIN   = -10000,
    parameter integer CTRL_MAX   =  10000
) (
    input  bit      reset,
    input  bit      sample_toggle,
    input  bit      sample_valid,
    input  integer  error_code,
    output integer  integrator_code,
    output integer  control_code
);

    function automatic integer clamp(
        input longint signed value,
        input integer minimum,
        input integer maximum
    );
        if (value > maximum) return maximum;
        if (value < minimum) return minimum;
        return value;
    endfunction

    function automatic longint signed divide_nearest(input longint signed value);
        if (value >= 0)
            return (value + GAIN_DIVISOR/2) / GAIN_DIVISOR;
        return (value - GAIN_DIVISOR/2) / GAIN_DIVISOR;
    endfunction

    always @(sample_toggle or posedge reset) begin : update_pi
        longint signed old_acc;
        longint signed raw_control;
        longint signed weighted_error;
        if (reset) begin
            integrator_code = ACC_INIT;
            control_code    = CTRL_INIT;
        end else if (sample_valid) begin
            old_acc         = integrator_code;
            weighted_error = longint'(KP) * longint'(error_code) +
                             longint'(KI) * old_acc;
            raw_control     = divide_nearest(weighted_error);
            control_code    = clamp(raw_control, CTRL_MIN, CTRL_MAX);
            integrator_code = clamp(old_acc + error_code, ACC_MIN, ACC_MAX);
        end
    end

    initial begin
        if (ACC_MIN >= ACC_MAX || CTRL_MIN >= CTRL_MAX)
            $fatal(1, "[digital_loop_filter] invalid saturation limits");
        if (GAIN_DIVISOR <= 0)
            $fatal(1, "[digital_loop_filter] GAIN_DIVISOR must be positive");
        integrator_code = ACC_INIT;
        control_code    = CTRL_INIT;
    end

endmodule
