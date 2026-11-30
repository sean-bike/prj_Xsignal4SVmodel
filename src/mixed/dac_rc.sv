//==============================================================================
// DAC + first-order RC low-pass filter.
//
// Converts the 4-bit DSM code stream into a continuous analog control voltage
// represented as an xexp.  The DAC steers a current of  dsm_code * I_STEP
// (symmetric about zero), which drives a first-order RC low-pass filter
// (pole f_RC = 1/(2*pi*R*C)).
//
// The RC filter removes the DSM shaped high-frequency quantization noise,
// leaving a smooth Vctrl whose low-frequency value tracks the normalized
// control word.  The step response of a current-driven RC is:
//
//   Vc(t) = I*R + (Vc0 - I*R) * exp(-(t-t0)/(R*C))
//
// which maps exactly to an xexp constant term + single real-pole exponential
// (the same publish_segment pattern used by cp_lf.sv).
//==============================================================================

`timescale 1ps / 1fs

module dac_rc #(
    parameter real R      = 2.0e3,      // RC resistance (Ohm)
    parameter real C      = 5.0e-12,    // RC capacitance (F)  -> tau=10ns, f_RC=16MHz
    parameter real V_FULL = 1.0,        // DAC full-scale output voltage (V)
    parameter integer Q_LEVELS = 8      // DSM output full-scale (4-bit)
) (
    input  bit                 reset,
    input  integer             dsm_code,    // 4-bit signed code [-Q..+Q-1]
    output svmodel_pkg::xexp  Vctrl
);

    // One physical ps in this module's timeunit; independent of its declaration.
    localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;

    // Normalized DAC: Vctrl full-scale V_FULL corresponds to dsm_code = +/-Q.
    //   current = dsm_code * V_FULL / (R * Q)
    //   steady-state Vctrl = dsm_code * V_FULL / Q   (normalized: /Q * V_FULL)
    // So mean(Vctrl) = code_norm * V_FULL, and the DSM 4-bit scale cancels:
    // the loop gain is KVCO * V_FULL / CTRL_FULL, independent of Q.
    localparam real I_STEP = V_FULL / (R * Q_LEVELS);

    import svmodel_pkg::*;

    localparam real TIME_TOLERANCE_PS = 1.0e-9;

    real time_constant_s;
    real pole_rad_s;
    real state_time_ps;
    integer observed_code;
    bit    have_state;

    //--------------------------------------------------------------------------
    // Publish the RC response to a step in driving current as an xexp.
    //   Vc(t) = I_new*R + (V_now - I_new*R) * exp(-(t-t0)/tau)
    //--------------------------------------------------------------------------
    task publish_step(
        input real event_time_ps,
        input real voltage_now,
        input real new_current
    );
        real steady_state_v;
        real transient_amplitude;
        integer i;

        steady_state_v = new_current * R;
        transient_amplitude = voltage_now - steady_state_v;

        // xexp: c0 (steady) + c1*exp(p*(t-t0))
        Vctrl.c0      = steady_state_v;
        Vctrl.c_re[0] = transient_amplitude;
        Vctrl.c_im[0] = 0.0;
        Vctrl.p_re[0] = -pole_rad_s;
        Vctrl.p_im[0] = 0.0;
        Vctrl.t0      = event_time_ps;
        Vctrl.n       = 1;

        for (i = 1; i < MAX_XEXP_TERMS; i = i + 1) begin
            Vctrl.c_re[i] = 0.0;
            Vctrl.c_im[i] = 0.0;
            Vctrl.p_re[i] = 0.0;
            Vctrl.p_im[i] = 0.0;
        end
    endtask

    //--------------------------------------------------------------------------
    // Detect code changes and push a new RC segment.
    //--------------------------------------------------------------------------
    always @(dsm_code or posedge reset) begin
        if (reset) begin
            observed_code = 0;
            state_time_ps = ($realtime / PS_IN_TIMEUNIT);
            have_state = 1;
            init_xexp_constant(Vctrl, 0.0, ($realtime / PS_IN_TIMEUNIT));
        end
        else if (dsm_code != observed_code)
            observed_code = dsm_code;
    end

    initial begin : rc_resolver
        real event_time_ps;
        real voltage_now;
        real new_current;
        forever begin
            @(observed_code);
            #1step;
            if (!reset) begin
                event_time_ps = ($realtime / PS_IN_TIMEUNIT);
                if (event_time_ps < state_time_ps-TIME_TOLERANCE_PS)
                    $fatal(1,
                        "[dac_rc] code event moved backwards: %0.9f < %0.9f ps",
                        event_time_ps, state_time_ps);
                if (event_time_ps < state_time_ps)
                    event_time_ps = state_time_ps;
                voltage_now = have_state ? eval_xexp(Vctrl, event_time_ps) : 0.0;
                new_current = observed_code * I_STEP;
                publish_step(event_time_ps, voltage_now, new_current);
                state_time_ps = event_time_ps;
                have_state = 1;
            end
        end
    end

    initial begin
        if (R <= 0.0 || C <= 0.0)
            $fatal(1, "[dac_rc] R and C must be positive");
        if (V_FULL <= 0.0)
            $fatal(1, "[dac_rc] V_FULL must be positive");

        time_constant_s = R * C;
        pole_rad_s = 1.0 / time_constant_s;
        state_time_ps = 0.0;
        observed_code = 0;
        have_state = 0;
        init_xexp_constant(Vctrl, 0.0, 0.0);

        $display("[dac_rc] pole=%0.6e rad/s (%.3f MHz), V_FULL=%.3f V (%.3f V/code)",
                 pole_rad_s, pole_rad_s/(2.0*3.14159265358979323846)*1.0e-6,
                 V_FULL, V_FULL/Q_LEVELS);
    end

endmodule
