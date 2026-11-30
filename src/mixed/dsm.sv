//==============================================================================
// Second-order Delta-Sigma Modulator (DSM) — pure digital, 4-bit output.
//
// Correct CIFB topology:
//   v1 = 1/(1-z^-1)        first  integrator, no extra delay
//   v2 = z^-1/(1-z^-1)     second integrator (integrates previous v1)
//   y  = trunc(v2 * Q)     combinational quantizer, direct truncation
//
// NTF(z) = (1-z^-1)^2: quantization noise is high-pass shaped at -40 dB/dec.
// The output is 4-bit signed in [-Q, +Q-1] with Q=8 (16 levels), symmetric
// about zero.  mean(dsm_code) = code_norm * Q.
//
// Standard Verilog structure: the quantizer and normalization are pure
// combinational logic (continuous assign), while v1 and v2 are non-blocking
// registers updated on each reference sample.  Because v1 updates with
// non-blocking assignment, v2's RHS sees the PREVIOUS v1 (the z^-1 delay).
//==============================================================================

`timescale 1ps / 1fs

module dsm #(
    parameter real    CTRL_FULL_SCALE = 10000.0,  // DLF code normalization (=CTRL_MAX)
    parameter integer Q_LEVELS        = 8,        // 4-bit full-scale (2^(BITS-1))
    parameter real    INTEGRATOR_LIMIT = 32.0     // v1/v2 anti-windup clamp (x Q)
) (
    input  bit     reset,
    input  bit     sample_toggle,   // from TDC, toggles once per reference period
    input  integer control_code,    // DLF output, integer +/-CTRL_MAX
    output integer dsm_code,        // 4-bit signed output in [-Q, +Q-1]
    output real    code_norm_mon    // normalized input for monitoring
);

    //--- signals ---
    real    v1;          // first  integrator state (register)
    real    v1_d;        // delayed v1 (register)
    real    v2;          // second integrator state (register)
    real    code_norm;   // combinational
    integer y_code;      // combinational quantizer output
    real    y_norm;      // combinational feedback
    // Sample-aligned diagnostics captured before the NBA state update.
    real    accepted_code_norm_mon;
    real    quantizer_input_lsb_mon;
    real    quantization_error_lsb_mon;

    //--- combinational logic (continuous assign) ---
    assign code_norm    = control_code * 1.0 / CTRL_FULL_SCALE;
    assign y_code       = truncate_q(v2 * Q_LEVELS);
    assign y_norm       = y_code * 1.0 / Q_LEVELS;
    assign code_norm_mon = code_norm;
    assign v1 = v1_d + code_norm - y_norm;

    // Direct truncation toward zero, then clamp to 4-bit signed range.
    function automatic integer truncate_q(input real value);
        integer r;
        if (value >= 0.0)
            r = $rtoi($floor(value));
        else
            r = $rtoi($ceil(value));
        if (r > Q_LEVELS-1) r = Q_LEVELS-1;
        if (r < -Q_LEVELS)  r = -Q_LEVELS;
        return r;
    endfunction

    function automatic real clamp_i(input real value);
        if (value >  INTEGRATOR_LIMIT) return  INTEGRATOR_LIMIT;
        if (value < -INTEGRATOR_LIMIT) return -INTEGRATOR_LIMIT;
        return value;
    endfunction

    //--- register update
    // sample_toggle changes state once per valid TDC sample.  It is an event
    // token, not a conventional clock, so both transitions are samples.
    always @(sample_toggle or posedge reset) begin : modulate
        if (reset) begin
            v1_d <= 0.0;
            v2 <= 0.0;
            dsm_code <= 0;
            accepted_code_norm_mon = 0.0;
            quantizer_input_lsb_mon = 0.0;
            quantization_error_lsb_mon = 0.0;
        end else begin
            accepted_code_norm_mon = code_norm;
            quantizer_input_lsb_mon = v2*Q_LEVELS;
            quantization_error_lsb_mon = y_code-v2*Q_LEVELS;
            v1_d <= clamp_i(v1);
            v2 <= clamp_i(v2 + v1 - y_norm);
            dsm_code <= y_code;
        end
    end

    initial begin
        if (CTRL_FULL_SCALE <= 0.0)
            $fatal(1, "[dsm] CTRL_FULL_SCALE must be positive");
        if (Q_LEVELS < 1)
            $fatal(1, "[dsm] Q_LEVELS must be positive");
        v2 = 0.0;
        dsm_code = 0;
        accepted_code_norm_mon = 0.0;
        quantizer_input_lsb_mon = 0.0;
        quantization_error_lsb_mon = 0.0;
    end

endmodule
