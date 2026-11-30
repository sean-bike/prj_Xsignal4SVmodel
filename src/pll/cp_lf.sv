//==============================================================================
// Charge pump plus passive second-order loop filter.
//
// Topology:
//                       R        C1
//   Icp -> Vctrl o------/\/\-----||----- GND
//                |
//                +---------------||----- GND
//                                C2
//
// For a constant pump current I, define d = Vctrl - Vc1. Then:
//   d(t)     = d_ss + (d0-d_ss)*exp(-omega_p*t)
//   d_ss     = I*R*C1/(C1+C2)
//   Vctrl(t) = V0 + I/(C1+C2)*t + D*(1-exp(-omega_p*t))
//   D        = -(d0-d_ss)*C1/(C1+C2)
//
// This state-space form preserves both capacitor voltages at every UP/DN
// transition and maps exactly to the xexp representation.
//==============================================================================

`timescale 1ps / 1fs

module cp_lf #(
    parameter real Icp   = 0.5e-3,
    parameter real R     = 5.0e3,
    parameter real C1    = 100.0e-12,
    parameter real C2    = 10.0e-12,
    parameter real Vinit = 0.0
) (
    input  svmodel_pkg::xbit UP,
    input  svmodel_pkg::xbit DN,
    output svmodel_pkg::xexp Vctrl,
    output real              I_mon
);

    // One physical ps in this module's timeunit; independent of its declaration.
    localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;

    import svmodel_pkg::*;

    localparam real TIME_TOLERANCE_PS = 1.0e-9;

    real capacitance_sum;
    real omega_p;

    // State at state_time_ps.
    real differential_state;
    real state_time_ps;
    real active_current;
    bit  previous_up;
    bit  previous_dn;
    bit  observed_up;
    bit  observed_dn;
    real up_transition_time_ps;
    real dn_transition_time_ps;
    bit  pump_update_scheduled;
    event pump_update_request;

    function automatic real pump_current(input bit up_value, input bit dn_value);
        if (up_value && !dn_value) return Icp;
        if (!up_value && dn_value) return -Icp;
        return 0.0;
    endfunction

    function automatic real steady_differential(input real current);
        return current * R * C1 / capacitance_sum;
    endfunction

    function automatic real evolve_differential(
        input real d0,
        input real current,
        input real dt_s
    );
        real exponent;
        real d_ss;
        d_ss = steady_differential(current);
        if (dt_s <= 0.0) return d0;
        exponent = -omega_p * dt_s;
        if (exponent < -500.0) return d_ss;
        return d_ss + (d0 - d_ss) * $exp(exponent);
    endfunction

    function automatic real evolve_voltage(
        input real voltage0,
        input real d0,
        input real current,
        input real dt_s
    );
        real d_ss;
        real transient_amplitude;
        real exponent;
        real exp_value;
        begin
            if (dt_s <= 0.0) return voltage0;
            d_ss = steady_differential(current);
            transient_amplitude = -(d0 - d_ss) *
                                  C1 / capacitance_sum;
            exponent = -omega_p * dt_s;
            if (exponent < -500.0)
                exp_value = 0.0;
            else
                exp_value = $exp(exponent);
            return voltage0 + current/capacitance_sum*dt_s +
                   transient_amplitude*(1.0-exp_value);
        end
    endfunction

    task publish_segment(
        input real event_time_ps,
        input real voltage_at_event,
        input real d_at_event,
        input real new_current
    );
        real d_ss;
        real transient_amplitude;
        integer i;

        d_ss = steady_differential(new_current);
        transient_amplitude = -(d_at_event - d_ss) *
                              C1 / capacitance_sum;

        // V(t) = (V0+D) + I/Ceq*dt - D*exp(-omega_p*dt)
        Vctrl.c0      = voltage_at_event + transient_amplitude;
        Vctrl.c_re[0] = new_current / capacitance_sum;
        Vctrl.c_im[0] = 0.0;
        Vctrl.p_re[0] = 0.0;
        Vctrl.p_im[0] = 0.0;
        Vctrl.c_re[1] = -transient_amplitude;
        Vctrl.c_im[1] = 0.0;
        Vctrl.p_re[1] = -omega_p;
        Vctrl.p_im[1] = 0.0;
        Vctrl.t0      = event_time_ps;

        if (abs_real(new_current) > 0.0)
            Vctrl.n = 2;
        else if (abs_real(transient_amplitude) > 1.0e-18)
            Vctrl.n = 2;
        else
            Vctrl.n = 0;

        for (i = 2; i < MAX_XEXP_TERMS; i = i + 1) begin
            Vctrl.c_re[i] = 0.0;
            Vctrl.c_im[i] = 0.0;
            Vctrl.p_re[i] = 0.0;
            Vctrl.p_im[i] = 0.0;
        end

    endtask

    task apply_compound_pulse;
        real up_time_ps;
        real dn_time_ps;
        real start_time_ps;
        real end_time_ps;
        real pulse_current;
        real dt_to_start_s;
        real pulse_width_s;
        real voltage_at_start;
        real voltage_at_end;
        real d_at_start;
        real d_at_end;
        begin
            up_time_ps = up_transition_time_ps;
            dn_time_ps = dn_transition_time_ps;
            if (up_time_ps != up_time_ps || dn_time_ps != dn_time_ps)
                $fatal(1, "[cp_lf] NaN compound pulse time");

            if (up_time_ps <= dn_time_ps) begin
                start_time_ps = up_time_ps;
                end_time_ps = dn_time_ps;
                pulse_current = Icp;
            end else begin
                start_time_ps = dn_time_ps;
                end_time_ps = up_time_ps;
                pulse_current = -Icp;
            end

            if (start_time_ps < state_time_ps-TIME_TOLERANCE_PS)
                $fatal(1,
                    "[cp_lf] compound pulse overlaps prior state: %0.9f < %0.9f ps",
                    start_time_ps, state_time_ps);
            if (start_time_ps < state_time_ps)
                start_time_ps = state_time_ps;
            if (end_time_ps < start_time_ps-TIME_TOLERANCE_PS)
                $fatal(1, "[cp_lf] negative compound pulse width");
            if (end_time_ps < start_time_ps)
                end_time_ps = start_time_ps;
            if (abs_real(active_current) > 1.0e-18)
                $fatal(1, "[cp_lf] compound pulse overlaps active current");

            dt_to_start_s = (start_time_ps-state_time_ps)*1.0e-12;
            voltage_at_start = eval_xexp(Vctrl, start_time_ps);
            d_at_start = evolve_differential(
                differential_state, active_current, dt_to_start_s
            );
            pulse_width_s = (end_time_ps-start_time_ps)*1.0e-12;

            if (pulse_width_s <= TIME_TOLERANCE_PS*1.0e-12) begin
                differential_state = d_at_start;
                state_time_ps = end_time_ps;
                active_current = 0.0;
                I_mon = 0.0;
            end else begin
                voltage_at_end = evolve_voltage(
                    voltage_at_start, d_at_start,
                    pulse_current, pulse_width_s
                );
                d_at_end = evolve_differential(
                    d_at_start, pulse_current, pulse_width_s
                );

                // Publish only the post-pulse zero-current response. The
                // capacitor states contain the exact injected charge.
                publish_segment(
                    end_time_ps, voltage_at_end, d_at_end, 0.0
                );
                differential_state = d_at_end;
                state_time_ps = end_time_ps;
                active_current = 0.0;
                I_mon = 0.0;
            end
        end
    endtask

    task automatic handle_pump_event;
        real event_time_ps;
        real dt_s;
        real voltage_at_event;
        real d_at_event;
        real new_current;
        bit  up_changed;
        bit  dn_changed;

        begin
        up_changed = (UP.value != previous_up);
        dn_changed = (DN.value != previous_dn);

        // Atomic 00->11 is a complete data-supplemented CP pulse. UP and DN
        // offsets are its two real edge times, not a zero-current condition.
        if (up_changed && dn_changed &&
            !previous_up && !previous_dn &&
            UP.value && DN.value) begin
            apply_compound_pulse();
            previous_up = 1;
            previous_dn = 1;
        end else if (up_changed && dn_changed &&
                     previous_up && previous_dn &&
                     !UP.value && !DN.value) begin
            // Reset after a compound pulse carries no additional charge.
            previous_up = 0;
            previous_dn = 0;
            I_mon = 0.0;
        end else begin
            if (up_changed && !dn_changed)
                event_time_ps = up_transition_time_ps;
            else if (dn_changed && !up_changed)
                event_time_ps = dn_transition_time_ps;
            else
                $fatal(1,
                    "[cp_lf] unsupported simultaneous UP/DN transition");

            if (event_time_ps != event_time_ps)
                $fatal(1, "[cp_lf] NaN pump event time");
            if (event_time_ps < state_time_ps-TIME_TOLERANCE_PS)
                $fatal(1,
                    "[cp_lf] pump event moved backwards: event=%0.9f state=%0.9f now=%0.9f prev=%0d%0d curr=%0d%0d up_t=%0.9f dn_t=%0.9f",
                    event_time_ps, state_time_ps, ($realtime / PS_IN_TIMEUNIT),
                    previous_up, previous_dn, UP.value, DN.value,
                    up_transition_time_ps, dn_transition_time_ps);
            if (event_time_ps < state_time_ps)
                event_time_ps = state_time_ps;

            dt_s = (event_time_ps - state_time_ps) * 1.0e-12;
            voltage_at_event = eval_xexp(Vctrl, event_time_ps);
            d_at_event = evolve_differential(
                differential_state, active_current, dt_s
            );
            new_current = pump_current(UP.value, DN.value);

            publish_segment(
                event_time_ps, voltage_at_event, d_at_event, new_current
            );

            differential_state = d_at_event;
            state_time_ps       = event_time_ps;
            active_current      = new_current;
            previous_up         = UP.value;
            previous_dn         = DN.value;
            I_mon               = new_current;
        end
        end
    endtask

    task automatic request_pump_update;
        begin
            if (!pump_update_scheduled) begin
                pump_update_scheduled = 1;
                -> pump_update_request;
            end
        end
    endtask

    // UP and DN are separate struct ports. Even when the PFD updates both in
    // one NBA, ModelSim may propagate the two continuous assignments through
    // different delta cycles. Collect one precision step before decoding.
    always @(UP.value or DN.value) begin
        if (UP.value != observed_up) begin
            up_transition_time_ps = ($realtime / PS_IN_TIMEUNIT)+UP.t_offset;
            observed_up = UP.value;
        end
        if (DN.value != observed_dn) begin
            dn_transition_time_ps = ($realtime / PS_IN_TIMEUNIT)+DN.t_offset;
            observed_dn = DN.value;
        end
        request_pump_update();
    end

    initial begin : pump_update_resolver
        forever begin
            @pump_update_request;
            #1step;
            handle_pump_event();
            pump_update_scheduled = 0;
            if (UP.value != previous_up || DN.value != previous_dn)
                request_pump_update();
        end
    end

    initial begin
        if (R <= 0.0 || C1 <= 0.0 || C2 <= 0.0)
            $fatal(1, "[cp_lf] R, C1 and C2 must be positive");
        if (Icp < 0.0)
            $fatal(1, "[cp_lf] Icp must be non-negative");

        capacitance_sum   = C1 + C2;
        omega_p           = capacitance_sum / (R * C1 * C2);
        differential_state = 0.0;
        state_time_ps     = 0.0;
        active_current    = 0.0;
        previous_up       = 0;
        previous_dn       = 0;
        observed_up       = 0;
        observed_dn       = 0;
        up_transition_time_ps = 0.0;
        dn_transition_time_ps = 0.0;
        pump_update_scheduled = 0;
        I_mon             = 0.0;
        init_xexp_constant(Vctrl, Vinit, 0.0);

        $display("[cp_lf] pole=%0.6e rad/s, Ceq=%0.6e F",
                 omega_p, capacitance_sum);
    end

endmodule
