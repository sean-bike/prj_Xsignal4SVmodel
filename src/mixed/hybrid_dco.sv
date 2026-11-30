//==============================================================================
// Hybrid DCO — analog-input phase-continuous oscillator.
//
// Identical architecture to the CPPLL VCO (src/pll/vco.sv): the control input
// is a continuous analog voltage carried by an xexp.  Frequency is
//   f(t) = FNOM_HZ + KVCO_HZ_PER_V * Vctrl(t)
//
// Each output transition represents one half-cycle:
//   2 * integral(FNOM_HZ + KVCO_HZ_PER_V*Vctrl(t), dt) = 1
//
// A Vctrl coefficient change preempts the pending edge. The phase accumulated
// under the old xexp segment is retained, and the remaining phase is solved
// against the new segment using a safeguarded Newton/bisection search.
//==============================================================================

`timescale 1ps / 1fs

module hybrid_dco #(
    parameter real FNOM_HZ           = 5.0e9,
    parameter real KVCO_HZ_PER_V     = 2.0e8,
    parameter bit  PHASE_NOISE_ENABLE = 0,
    parameter string PHASE_NOISE_MODEL_FILE = "",
    parameter integer MAX_PHASE_SEGMENTS = 262144,
    parameter real ROOT_TIME_TOLERANCE_PS = 0.00025,
    parameter integer MAX_ROOT_ITERATIONS = 24
) (
    input  bit                  reset,
    input  svmodel_pkg::xexp  Vctrl,
    output svmodel_pkg::xbit  Fout,
    output real               freq_mon
);

    // One physical ps in this module's timeunit; independent of its declaration.
    localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;

    import svmodel_pkg::*;

    localparam real PI = 3.14159265358979323846;
    localparam real ROOT_PHASE_RESIDUAL_TOLERANCE = 1.0e-9;

    event vctrl_changed;
    bit phase_noise_ready;
    integer phase_noise_samples;
    real phase_noise_rad_mon;
    real noise_phase_increment_mon;
    integer root_solve_count = 0;
    integer phase_function_evaluation_count = 0;
    integer newton_step_count = 0;
    integer bisection_step_count = 0;
    integer bracket_expansion_count = 0;
    integer vctrl_notification_count = 0;
    integer vctrl_preemption_count = 0;
    integer maximum_root_iterations_used = 0;
    real true_edge_time_ps_mon = 0.0;

    phase_noise_spline #(
        .ENABLE      ( PHASE_NOISE_ENABLE ),
        .FILE_NAME   ( PHASE_NOISE_MODEL_FILE ),
        .MAX_SEGMENTS( MAX_PHASE_SEGMENTS )
    ) u_phase_noise (
        .ready          ( phase_noise_ready   ),
        .loaded_segments( phase_noise_samples )
    );

    // ModelSim 10.5b does not reliably propagate an event stored inside an
    // unpacked struct through ordinary module ports. Enumerate the xexp
    // payload fields so every complete DAC/RC segment update preempts the
    // pending DCO edge.
    always @(
        Vctrl.c0 or Vctrl.t0 or Vctrl.n or
        Vctrl.c_re[0] or Vctrl.c_im[0] or
        Vctrl.p_re[0] or Vctrl.p_im[0] or
        Vctrl.c_re[1] or Vctrl.c_im[1] or
        Vctrl.p_re[1] or Vctrl.p_im[1] or
        Vctrl.c_re[2] or Vctrl.c_im[2] or
        Vctrl.p_re[2] or Vctrl.p_im[2] or
        Vctrl.c_re[3] or Vctrl.c_im[3] or
        Vctrl.p_re[3] or Vctrl.p_im[3] or
        Vctrl.c_re[4] or Vctrl.c_im[4] or
        Vctrl.p_re[4] or Vctrl.p_im[4] or
        Vctrl.c_re[5] or Vctrl.c_im[5] or
        Vctrl.p_re[5] or Vctrl.p_im[5] or
        Vctrl.c_re[6] or Vctrl.c_im[6] or
        Vctrl.p_re[6] or Vctrl.p_im[6] or
        Vctrl.c_re[7] or Vctrl.c_im[7] or
        Vctrl.p_re[7] or Vctrl.p_im[7]
    ) begin
        vctrl_notification_count = vctrl_notification_count+1;
        freq_mon = FNOM_HZ + KVCO_HZ_PER_V * eval_xexp(Vctrl, ($realtime / PS_IN_TIMEUNIT));
        -> vctrl_changed;
    end

    // Reset must also preempt a pending analog edge.
    always @(posedge reset)
        -> vctrl_changed;

    function automatic real instantaneous_frequency(
        const ref xexp signal_model,
        input real time_ps
    );
        real frequency;
        frequency = FNOM_HZ + KVCO_HZ_PER_V * eval_xexp(signal_model, time_ps);
        if (frequency <= 0.0 || frequency != frequency) begin
            $fatal(1,
                "[hybrid_dco] invalid instantaneous frequency=%0.12e Hz at %0.9f ps",
                frequency, time_ps);
            return FNOM_HZ;
        end
        return frequency;
    endfunction

    function automatic real instantaneous_half_cycle_rate_per_ps(
        const ref xexp signal_model,
        input real time_ps
    );
        real rate;
        begin
            rate = 2.0*instantaneous_frequency(
                signal_model, time_ps)*1.0e-12;
            if (PHASE_NOISE_ENABLE)
                rate = rate+
                    u_phase_noise.phase_derivative_rad_per_ps(time_ps)/PI;
            if (rate <= 0.0 || rate != rate) begin
                $fatal(1,
                    "[hybrid_dco] non-monotonic total phase at %0.9f ps rate=%0.12e half-cycles/ps",
                    time_ps, rate);
                return 2.0*FNOM_HZ*1.0e-12;
            end
            return rate;
        end
    endfunction

    function automatic real total_phase_increment(
        const ref xexp signal_model,
        input real t_a_ps,
        input real t_b_ps
    );
        real deterministic_increment;
        real noise_increment;
        begin
            deterministic_increment = phase_increment_xexp(
                signal_model, t_a_ps, t_b_ps, FNOM_HZ, KVCO_HZ_PER_V
            );
            if (PHASE_NOISE_ENABLE)
                noise_increment = (
                    u_phase_noise.phase_at_ps(t_b_ps) -
                    u_phase_noise.phase_at_ps(t_a_ps)
                ) / PI;
            else
                noise_increment = 0.0;
            return deterministic_increment + noise_increment;
        end
    endfunction

    function automatic real total_phase_increment_cached_noise(
        const ref xexp signal_model,
        input real t_a_ps,
        input real t_b_ps,
        input real noise_phase_at_start
    );
        real deterministic_increment;
        real noise_increment;
        begin
            phase_function_evaluation_count =
                phase_function_evaluation_count+1;
            deterministic_increment = phase_increment_xexp(
                signal_model, t_a_ps, t_b_ps, FNOM_HZ, KVCO_HZ_PER_V
            );
            if (PHASE_NOISE_ENABLE)
                noise_increment = (
                    u_phase_noise.phase_at_ps(t_b_ps) -
                    noise_phase_at_start
                ) / PI;
            else
                noise_increment = 0.0;
            return deterministic_increment + noise_increment;
        end
    endfunction

    function automatic real solve_remaining_half_cycle(
        const ref xexp signal_model,
        input real start_time_ps,
        input real target_phase
    );
        real low_ps;
        real high_ps;
        real candidate_ps;
        real next_candidate_ps;
        real phase_at_high;
        real phase_at_candidate;
        real initial_rate;
        real candidate_rate;
        real residual;
        real residual_limit;
        real noise_phase_at_start;
        bit converged;
        integer iteration;

        root_solve_count = root_solve_count+1;
        initial_rate = instantaneous_half_cycle_rate_per_ps(
            signal_model, start_time_ps
        );
        if (PHASE_NOISE_ENABLE)
            noise_phase_at_start =
                u_phase_noise.phase_at_ps(start_time_ps);
        else
            noise_phase_at_start = 0.0;
        high_ps = target_phase/initial_rate;
        if (high_ps < 0.001) high_ps = 0.001;

        phase_at_high = total_phase_increment_cached_noise(
            signal_model, start_time_ps, start_time_ps + high_ps,
            noise_phase_at_start
        );
        iteration = 0;
        while (phase_at_high < target_phase && iteration < 40) begin
            high_ps = high_ps * 2.0;
            phase_at_high = total_phase_increment_cached_noise(
                signal_model, start_time_ps, start_time_ps + high_ps,
                noise_phase_at_start
            );
            bracket_expansion_count = bracket_expansion_count+1;
            iteration = iteration + 1;
        end

        if (phase_at_high < target_phase) begin
            $fatal(1,
                "[hybrid_dco] unable to bracket edge at %0.9f ps target=%0.12e accumulated=%0.12e",
                start_time_ps, target_phase, phase_at_high);
            return target_phase * 1.0e12 / (2.0 * FNOM_HZ);
        end

        low_ps = 0.0;
        candidate_ps = 0.5*(low_ps+high_ps);
        converged = 0;
        iteration = 0;
        while (iteration < MAX_ROOT_ITERATIONS && !converged) begin
            phase_at_candidate = total_phase_increment_cached_noise(
                signal_model, start_time_ps,
                start_time_ps + candidate_ps,
                noise_phase_at_start
            );
            residual = phase_at_candidate-target_phase;
            candidate_rate = instantaneous_half_cycle_rate_per_ps(
                signal_model, start_time_ps+candidate_ps
            );
            residual_limit =
                candidate_rate*ROOT_TIME_TOLERANCE_PS;
            if (residual_limit > ROOT_PHASE_RESIDUAL_TOLERANCE)
                residual_limit = ROOT_PHASE_RESIDUAL_TOLERANCE;

            if (abs_real(residual) <= residual_limit) begin
                converged = 1;
            end else begin
                if (residual < 0.0)
                    low_ps = candidate_ps;
                else
                    high_ps = candidate_ps;

                next_candidate_ps =
                    candidate_ps-residual/candidate_rate;
                if (high_ps-low_ps <= ROOT_TIME_TOLERANCE_PS) begin
                    if (next_candidate_ps > 0.0 &&
                        next_candidate_ps == next_candidate_ps) begin
                        candidate_ps = next_candidate_ps;
                        newton_step_count = newton_step_count+1;
                    end else begin
                        candidate_ps = 0.5*(low_ps+high_ps);
                        bisection_step_count =
                            bisection_step_count+1;
                    end
                    converged = 1;
                end else begin
                    if (next_candidate_ps > low_ps &&
                        next_candidate_ps < high_ps &&
                        next_candidate_ps == next_candidate_ps) begin
                        candidate_ps = next_candidate_ps;
                        newton_step_count = newton_step_count+1;
                    end else begin
                        candidate_ps = 0.5*(low_ps+high_ps);
                        bisection_step_count =
                            bisection_step_count+1;
                    end
                end
            end
            iteration = iteration+1;
        end
        if (iteration > maximum_root_iterations_used)
            maximum_root_iterations_used = iteration;
        if (!converged) begin
            $fatal(1,
                "[hybrid_dco] root did not converge at %0.9f ps after %0d iterations bracket=%0.12e ps",
                start_time_ps, MAX_ROOT_ITERATIONS, high_ps-low_ps);
            return 0.5*(low_ps+high_ps);
        end
        return candidate_ps;
    endfunction

    initial begin : oscillator
        xexp active_model;
        xexp next_model;
        real phase_remaining;
        real phase_time_ps;
        real delay_ps;
        real scheduler_delay_ps;
        real elapsed_ps;
        real now_ps;
        real edge_time_ps;
        real model_boundary_ps;
        real phase_advanced;
        bit  edge_timeout;
        bit  clock_value;

        if (FNOM_HZ <= 0.0)
            $fatal(1, "[hybrid_dco] FNOM_HZ must be positive");
        if (KVCO_HZ_PER_V < 0.0)
            $fatal(1, "[hybrid_dco] KVCO_HZ_PER_V must be non-negative");
        if (ROOT_TIME_TOLERANCE_PS <= 0.0)
            $fatal(1, "[hybrid_dco] ROOT_TIME_TOLERANCE_PS must be positive");
        if (MAX_ROOT_ITERATIONS < 1)
            $fatal(1, "[hybrid_dco] MAX_ROOT_ITERATIONS must be positive");

        root_solve_count = 0;
        phase_function_evaluation_count = 0;
        newton_step_count = 0;
        bisection_step_count = 0;
        bracket_expansion_count = 0;
        vctrl_notification_count = 0;
        vctrl_preemption_count = 0;
        maximum_root_iterations_used = 0;
        true_edge_time_ps_mon = 0.0;
        freq_mon = FNOM_HZ;
        wait (phase_noise_ready);
        clock_value       = 0;
        Fout.value        = 0;
        Fout.t_offset     = 0.0;
        phase_remaining   = 1.0;
        phase_time_ps     = 0.0;
        phase_noise_rad_mon = u_phase_noise.phase_at_ps(0.0);
        noise_phase_increment_mon = 0.0;
        #0;
        copy_xexp_payload(active_model, Vctrl);

        forever begin
            if (reset) begin
                clock_value       = 0;
                Fout.value        = 0;
                Fout.t_offset     = 0.0;
                phase_remaining   = 1.0;
                phase_time_ps     = ($realtime / PS_IN_TIMEUNIT);
                freq_mon          = FNOM_HZ;
                @(negedge reset);
                #0;
                phase_time_ps = ($realtime / PS_IN_TIMEUNIT);
                copy_xexp_payload(active_model, Vctrl);
                freq_mon = instantaneous_frequency(active_model, phase_time_ps);
            end

            delay_ps = solve_remaining_half_cycle(
                active_model, phase_time_ps, phase_remaining
            );
            if (delay_ps < 0.001) delay_ps = 0.001;
            scheduler_delay_ps =
                phase_time_ps+delay_ps-($realtime / PS_IN_TIMEUNIT);
            if (scheduler_delay_ps < 0.001)
                scheduler_delay_ps = 0.001;
            edge_timeout = 0;

            fork : wait_for_edge_or_vctrl
                begin
                    #(scheduler_delay_ps * PS_IN_TIMEUNIT);
                    edge_timeout = 1;
                end
                begin
                    @vctrl_changed;
                    edge_timeout = 0;
                end
            join_any
            disable wait_for_edge_or_vctrl;

            now_ps = ($realtime / PS_IN_TIMEUNIT);

            if (reset) begin
                phase_remaining = 1.0;
            end else if (edge_timeout) begin
                edge_time_ps = phase_time_ps+delay_ps;
                phase_advanced = total_phase_increment(
                    active_model, phase_time_ps, edge_time_ps
                );
                if (PHASE_NOISE_ENABLE)
                    noise_phase_increment_mon = (
                        u_phase_noise.phase_at_ps(edge_time_ps) -
                        u_phase_noise.phase_at_ps(phase_time_ps)
                    ) / PI;
                else
                    noise_phase_increment_mon = 0.0;
                phase_noise_rad_mon =
                    u_phase_noise.phase_at_ps(edge_time_ps);
                phase_remaining = phase_remaining - phase_advanced;
                clock_value     = ~clock_value;
                Fout.value      = clock_value;
                Fout.t_offset   = edge_time_ps-now_ps;
                true_edge_time_ps_mon = edge_time_ps;
                freq_mon = instantaneous_frequency(active_model, edge_time_ps);
                phase_remaining = 1.0;
                phase_time_ps   = edge_time_ps;
            end else begin
                vctrl_preemption_count =
                    vctrl_preemption_count+1;
                // Coefficients may be written in several active-region updates.
                #0;
                copy_xexp_payload(next_model, Vctrl);
                model_boundary_ps = next_model.t0;
                if (model_boundary_ps < phase_time_ps)
                    model_boundary_ps = phase_time_ps;
                if (model_boundary_ps > now_ps)
                    model_boundary_ps = now_ps;

                phase_advanced = total_phase_increment(
                    active_model, phase_time_ps, model_boundary_ps
                );
                phase_remaining = phase_remaining - phase_advanced;

                if (now_ps > model_boundary_ps) begin
                    phase_advanced = total_phase_increment(
                        next_model, model_boundary_ps, now_ps
                    );
                    phase_remaining = phase_remaining - phase_advanced;
                end

                copy_xexp_payload(active_model, next_model);
                phase_time_ps = now_ps;
                phase_noise_rad_mon =
                    u_phase_noise.phase_at_ps(now_ps);
                freq_mon = instantaneous_frequency(active_model, now_ps);

                if (phase_remaining <= 1.0e-12) begin
                    clock_value     = ~clock_value;
                    Fout.value      = clock_value;
                    Fout.t_offset   = 0.0;
                    phase_remaining = 1.0;
                end
            end
        end
    end

endmodule
