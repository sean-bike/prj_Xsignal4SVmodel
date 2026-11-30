//==============================================================================
// Phase-continuous event-driven digitally controlled oscillator.
//
// Frequency is piecewise constant:
//   f = FNOM_HZ * (1 + KDCO_FRAC * control_code)
//
// A control update preempts the pending edge. Phase accumulated with the old
// frequency is retained and only the remaining fraction of the half-cycle is
// rescheduled.
//
// When PHASE_NOISE_ENABLE is set the half-cycle equation becomes:
//   2·fDCO·Δt + [φ_noise(t_b) − φ_noise(t_a)] / π = 1.0
//
// A safeguarded Newton/bisection solver finds the true edge time.  The noise
// phase is supplied by a phase_noise_spline instance that shares the same
// uniform cubic-spline format used by the CPPLL VCO.
//==============================================================================

`timescale 1ps / 1fs

module dco #(
    parameter real    FNOM_HZ                = 5.0e9,
    parameter real    KDCO_FRAC              = 4.0e-6,
    parameter real    FREQ_MIN_HZ            = 1.0e6,
    parameter real    FREQ_MAX_HZ            = 10.0e9,
    parameter real    MIN_HALF_PERIOD_PS     = 0.001,
    parameter bit     PHASE_NOISE_ENABLE     = 0,
    parameter string  PHASE_NOISE_MODEL_FILE = "",
    parameter integer MAX_PHASE_SEGMENTS     = 262144,
    parameter real    ROOT_TIME_TOLERANCE_PS = 0.00025,
    parameter integer MAX_ROOT_ITERATIONS    = 24
) (
    input  bit                 reset,
    input  integer             control_code,
    output svmodel_pkg::xbit  Fout,
    output real                freq_mon
);

    // One physical ps in this module's timeunit; independent of its declaration.
    localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;

    import svmodel_pkg::*;

    localparam real PI = 3.14159265358979323846;
    localparam real ROOT_PHASE_RESIDUAL_TOLERANCE = 1.0e-9;

    event control_changed;
    bit   phase_noise_ready;
    real  phase_noise_rad_mon;
    real  current_frequency;

    //--- performance counters ---
    integer root_solve_count = 0;
    integer phase_function_evaluation_count = 0;
    integer newton_step_count = 0;
    integer bisection_step_count = 0;
    integer bracket_expansion_count = 0;
    integer control_notification_count = 0;
    integer control_preemption_count = 0;
    integer maximum_root_iterations_used = 0;

    phase_noise_spline #(
        .ENABLE      ( PHASE_NOISE_ENABLE ),
        .FILE_NAME   ( PHASE_NOISE_MODEL_FILE ),
        .MAX_SEGMENTS( MAX_PHASE_SEGMENTS )
    ) u_phase_noise (
        .ready          ( phase_noise_ready   ),
        .loaded_segments()
    );

    //--------------------------------------------------------------------------
    // Frequency computation
    //--------------------------------------------------------------------------
    function automatic real frequency_from_code(input integer code);
        real f;
        f = FNOM_HZ * (1.0 + KDCO_FRAC * code);
        if (f < FREQ_MIN_HZ) f = FREQ_MIN_HZ;
        if (f > FREQ_MAX_HZ) f = FREQ_MAX_HZ;
        return f;
    endfunction

    always @(control_code or posedge reset) begin
        if (reset)
            current_frequency = frequency_from_code(control_code);
        else begin
            current_frequency = frequency_from_code(control_code);
            freq_mon = current_frequency;
            control_notification_count = control_notification_count + 1;
            -> control_changed;
        end
    end

    //--------------------------------------------------------------------------
    // Noise-aware phase-increment helpers
    //
    // The deterministic half-cycle progress for a piecewise-constant DCO is
    //   2 · fDCO · Δt_ps · 1e-12   (half-cycles).
    // Phase noise adds  [φ(t_b) − φ(t_a)] / π.
    //--------------------------------------------------------------------------
    function automatic real dco_half_cycle_rate_per_ps(
        input real freq_hz,
        input real time_ps
    );
        real rate;
        rate = 2.0 * freq_hz * 1.0e-12;
        if (PHASE_NOISE_ENABLE)
            rate = rate +
                u_phase_noise.phase_derivative_rad_per_ps(time_ps) / PI;
        if (rate <= 0.0 || rate != rate) begin
            $fatal(1,
                "[dco] non-monotonic total phase at %0.9f ps rate=%0.12e",
                time_ps, rate);
            return 2.0 * FNOM_HZ * 1.0e-12;
        end
        return rate;
    endfunction

    function automatic real dco_total_phase_increment(
        input real freq_hz,
        input real t_a_ps,
        input real t_b_ps
    );
        real deterministic;
        real noise_delta;
        deterministic = 2.0 * freq_hz * (t_b_ps - t_a_ps) * 1.0e-12;
        if (PHASE_NOISE_ENABLE)
            noise_delta = (
                u_phase_noise.phase_at_ps(t_b_ps) -
                u_phase_noise.phase_at_ps(t_a_ps)
            ) / PI;
        else
            noise_delta = 0.0;
        return deterministic + noise_delta;
    endfunction

    // Cached-noise variant: avoids re-reading noise phase at the start
    // time on every function evaluation during root solving.
    function automatic real dco_phase_increment_cached_noise(
        input real freq_hz,
        input real t_a_ps,
        input real t_b_ps,
        input real noise_phase_at_start
    );
        real deterministic;
        real noise_delta;
        phase_function_evaluation_count =
            phase_function_evaluation_count + 1;
        deterministic = 2.0 * freq_hz * (t_b_ps - t_a_ps) * 1.0e-12;
        if (PHASE_NOISE_ENABLE)
            noise_delta = (
                u_phase_noise.phase_at_ps(t_b_ps) -
                noise_phase_at_start
            ) / PI;
        else
            noise_delta = 0.0;
        return deterministic + noise_delta;
    endfunction

    //--------------------------------------------------------------------------
    // Safeguarded Newton/bisection solver for the half-cycle edge time.
    //
    // Solves  F(Δt) = 2·f·Δt·1e-12 + Δφ_noise(Δt)/π − target  = 0
    //
    // Because the DCO frequency is *constant* across a single segment the
    // deterministic term is a straight line, making Newton converge in very
    // few iterations.  Bisection guards the rare case where the noise
    // derivative changes sign within one half-cycle.
    //--------------------------------------------------------------------------
    function automatic real solve_dco_half_cycle(
        input real freq_hz,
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
        bit   converged;
        integer iteration;

        if (!PHASE_NOISE_ENABLE)
            return target_phase * 1.0e12 / (2.0 * freq_hz);

        root_solve_count = root_solve_count + 1;
        initial_rate = dco_half_cycle_rate_per_ps(
            freq_hz, start_time_ps
        );
        if (PHASE_NOISE_ENABLE)
            noise_phase_at_start =
                u_phase_noise.phase_at_ps(start_time_ps);
        else
            noise_phase_at_start = 0.0;

        // Initial estimate from the noiseless half-period.
        high_ps = target_phase / initial_rate;
        if (high_ps < 0.001) high_ps = 0.001;

        // Expand bracket upward until the accumulated phase exceeds target.
        phase_at_high = dco_phase_increment_cached_noise(
            freq_hz, start_time_ps, start_time_ps + high_ps,
            noise_phase_at_start
        );
        iteration = 0;
        while (phase_at_high < target_phase && iteration < 40) begin
            high_ps = high_ps * 2.0;
            phase_at_high = dco_phase_increment_cached_noise(
                freq_hz, start_time_ps, start_time_ps + high_ps,
                noise_phase_at_start
            );
            bracket_expansion_count = bracket_expansion_count + 1;
            iteration = iteration + 1;
        end

        if (phase_at_high < target_phase) begin
            $fatal(1,
                "[dco] unable to bracket edge at %0.9f ps target=%0.12e",
                start_time_ps, target_phase);
            return target_phase * 1.0e12 / (2.0 * FNOM_HZ);
        end

        low_ps        = 0.0;
        candidate_ps  = 0.5 * (low_ps + high_ps);
        converged     = 0;
        iteration     = 0;

        while (iteration < MAX_ROOT_ITERATIONS && !converged) begin
            phase_at_candidate = dco_phase_increment_cached_noise(
                freq_hz, start_time_ps,
                start_time_ps + candidate_ps,
                noise_phase_at_start
            );
            residual = phase_at_candidate - target_phase;
            candidate_rate = dco_half_cycle_rate_per_ps(
                freq_hz, start_time_ps + candidate_ps
            );
            residual_limit =
                candidate_rate * ROOT_TIME_TOLERANCE_PS;
            if (residual_limit > ROOT_PHASE_RESIDUAL_TOLERANCE)
                residual_limit = ROOT_PHASE_RESIDUAL_TOLERANCE;

            if (abs_real(residual) <= residual_limit) begin
                converged = 1;
            end else begin
                if (residual < 0.0)
                    low_ps = candidate_ps;
                else
                    high_ps = candidate_ps;

                // Narrow bracket → final Newton polish.
                next_candidate_ps =
                    candidate_ps - residual / candidate_rate;
                if (high_ps - low_ps <= ROOT_TIME_TOLERANCE_PS) begin
                    if (next_candidate_ps > 0.0 &&
                        next_candidate_ps == next_candidate_ps) begin
                        candidate_ps = next_candidate_ps;
                        newton_step_count = newton_step_count + 1;
                    end else begin
                        candidate_ps = 0.5 * (low_ps + high_ps);
                        bisection_step_count =
                            bisection_step_count + 1;
                    end
                    converged = 1;
                end else begin
                    if (next_candidate_ps > low_ps &&
                        next_candidate_ps < high_ps &&
                        next_candidate_ps == next_candidate_ps) begin
                        candidate_ps = next_candidate_ps;
                        newton_step_count = newton_step_count + 1;
                    end else begin
                        candidate_ps = 0.5 * (low_ps + high_ps);
                        bisection_step_count =
                            bisection_step_count + 1;
                    end
                end
            end
            iteration = iteration + 1;
        end

        if (iteration > maximum_root_iterations_used)
            maximum_root_iterations_used = iteration;
        if (!converged) begin
            $fatal(1,
                "[dco] root did not converge at %0.9f ps after %0d iterations bracket=%0.12e ps",
                start_time_ps, MAX_ROOT_ITERATIONS,
                high_ps - low_ps);
            return 0.5 * (low_ps + high_ps);
        end
        return candidate_ps;
    endfunction

    //--------------------------------------------------------------------------
    // Main oscillator loop
    //--------------------------------------------------------------------------
    initial begin : oscillator
        real phase_remaining;
        real phase_time_ps;
        real delay_ps;
        real scheduler_delay_ps;
        real now_ps;
        real edge_time_ps;
        real phase_advanced;
        real segment_frequency;
        bit   edge_timeout;
        bit   clock_value;

        if (FNOM_HZ <= 0.0 || KDCO_FRAC < 0.0)
            $fatal(1, "[dco] invalid nominal frequency or gain");
        if (FREQ_MIN_HZ <= 0.0 || FREQ_MIN_HZ >= FREQ_MAX_HZ)
            $fatal(1, "[dco] invalid frequency limits");
        if (ROOT_TIME_TOLERANCE_PS <= 0.0)
            $fatal(1, "[dco] ROOT_TIME_TOLERANCE_PS must be positive");
        if (MAX_ROOT_ITERATIONS < 1)
            $fatal(1, "[dco] MAX_ROOT_ITERATIONS must be positive");

        root_solve_count             = 0;
        phase_function_evaluation_count = 0;
        newton_step_count            = 0;
        bisection_step_count         = 0;
        bracket_expansion_count      = 0;
        control_notification_count   = 0;
        control_preemption_count     = 0;
        maximum_root_iterations_used = 0;
        wait (phase_noise_ready);

        current_frequency   = frequency_from_code(control_code);
        freq_mon            = current_frequency;
        clock_value         = 0;
        Fout.value          = 0;
        Fout.t_offset       = 0.0;
        phase_remaining     = 1.0;
        phase_time_ps       = 0.0;
        phase_noise_rad_mon = u_phase_noise.phase_at_ps(0.0);
        #0;

        forever begin
            if (reset) begin
                clock_value        = 0;
                Fout.value         = 0;
                Fout.t_offset      = 0.0;
                phase_remaining    = 1.0;
                phase_time_ps      = ($realtime / PS_IN_TIMEUNIT);
                current_frequency  = frequency_from_code(control_code);
                freq_mon           = current_frequency;
                @(negedge reset);
                #0;
                phase_time_ps      = ($realtime / PS_IN_TIMEUNIT);
                phase_noise_rad_mon =
                    u_phase_noise.phase_at_ps(phase_time_ps);
            end

            segment_frequency = current_frequency;
            delay_ps = solve_dco_half_cycle(
                segment_frequency, phase_time_ps, phase_remaining
            );
            if (delay_ps < MIN_HALF_PERIOD_PS)
                delay_ps = MIN_HALF_PERIOD_PS;
            scheduler_delay_ps =
                phase_time_ps + delay_ps - ($realtime / PS_IN_TIMEUNIT);
            if (scheduler_delay_ps < 0.001)
                scheduler_delay_ps = 0.001;
            edge_timeout = 0;

            fork : wait_for_edge_or_control
                begin
                    #(scheduler_delay_ps * PS_IN_TIMEUNIT);
                    edge_timeout = 1;
                end
                begin
                    @control_changed;
                    edge_timeout = 0;
                end
            join_any
            disable wait_for_edge_or_control;

            now_ps = ($realtime / PS_IN_TIMEUNIT);

            if (reset) begin
                phase_remaining = 1.0;
            end else if (edge_timeout) begin
                // Edge completed without interruption.
                edge_time_ps = phase_time_ps + delay_ps;
                if (PHASE_NOISE_ENABLE)
                    phase_noise_rad_mon =
                        u_phase_noise.phase_at_ps(edge_time_ps);
                else
                    phase_noise_rad_mon = 0.0;
                clock_value     = ~clock_value;
                Fout.value      = clock_value;
                Fout.t_offset   = edge_time_ps - now_ps;
                phase_remaining = 1.0;
                phase_time_ps   = edge_time_ps;
            end else begin
                // Control code changed — preempt and resume with new frequency.
                control_preemption_count =
                    control_preemption_count + 1;
                #0;
                phase_advanced = dco_total_phase_increment(
                    segment_frequency, phase_time_ps, now_ps
                );
                phase_remaining = phase_remaining - phase_advanced;

                phase_time_ps = now_ps;
                phase_noise_rad_mon =
                    u_phase_noise.phase_at_ps(now_ps);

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
