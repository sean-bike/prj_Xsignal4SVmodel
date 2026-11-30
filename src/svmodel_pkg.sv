//==============================================================================
// svmodel_pkg — Data Supplementation Type Definitions
//
// Based on Park (2011) "Fast and Accurate Event-Driven Simulation of
// Mixed-Signal Systems with Data Supplementation" and Kim (2014)
// "Advanced Modeling and Simulation of High-Speed I/O Interfaces"
//
// Implements xbit / xreal data types for event-driven mixed-signal simulation.
//==============================================================================

package svmodel_pkg;

    //--------------------------------------------------------------------------
    // xbit — Digital/clock signal with sub-timestep edge positioning
    //--------------------------------------------------------------------------
    // value:     logic value (0 or 1)
    // t_offset:  actual transition time in ps relative to the event timestamp.
    //            eg. event at physical time 10ps, t_offset=-0.4ps → edge at 9.6ps
    //--------------------------------------------------------------------------
    typedef struct {
        bit  value;
        real t_offset;
    } xbit;

    //--------------------------------------------------------------------------
    // xreal — Analog signal with instantaneous value and time integral
    //--------------------------------------------------------------------------
    // value:      instantaneous voltage at current time
    // int_value:  running time integral ∫value(t)·dt from t=0 to now
    //
    // For PLL loop-filter output Vctrl, the VCO computes its phase as:
    //   φ(t) = 2π × [ Ffree·t + Kvco·Vctrl.int_value(t) ]
    // which requires no ODE integration during simulation.
    //--------------------------------------------------------------------------
    typedef struct {
        real value;
        real int_value;
    } xreal;

    //--------------------------------------------------------------------------
    // xpwl — Piecewise-linear analog signal with slope  (Park 2011 Fig.5)
    //--------------------------------------------------------------------------
    // value:     instantaneous voltage at the event time
    // slope:     rate of change (V/s), constant between events
    // t_offset:  actual event time relative to the simulation timestamp
    //            (same semantics as xbit.t_offset)
    //
    // Between events the signal evolves linearly:
    //   V(t) = value + slope × (t − (event_time + t_offset))
    //
    // A downstream fixed-step VCO uses slope to interpolate Vctrl at each
    // step, avoiding the need for event-driven VCO updates.
    //--------------------------------------------------------------------------
    typedef struct {
        real value;
        real slope;
        real t_offset;
    } xpwl;

    //--------------------------------------------------------------------------
    // xexp — Sum-of-exponentials signal  (Park 2011 §III)
    //
    // Represents a linear system's output as:
    //   V(t) = c0 + Σᵢ cᵢ·exp(pᵢ·(t − t0))
    //
    // For PLL loop filters, all poles are real (p_im = 0).
    // Complex conjugate pairs: store one member, reconstruct the other.
    //--------------------------------------------------------------------------
    // p_re:  pole real parts  (1/s)  — negative for stable systems
    // p_im:  pole imaginary parts (1/s) — zero for real poles
    // c_re:  coefficient real parts (V)
    // c_im:  coefficient imaginary parts (V)
    // c0:    constant term (V)
    // t0:    reference time (ps) — coefficients are relative to this
    // n:     number of active terms (0..MAX_XEXP_TERMS)
    //--------------------------------------------------------------------------
    localparam int MAX_XEXP_TERMS = 8;

    typedef struct {
        real p_re  [0:MAX_XEXP_TERMS-1];
        real p_im  [0:MAX_XEXP_TERMS-1];
        real c_re  [0:MAX_XEXP_TERMS-1];
        real c_im  [0:MAX_XEXP_TERMS-1];
        real c0;
        real t0;
        int  n;
    } xexp;

    //--------------------------------------------------------------------------
    // Evaluate xexp at time t (ps)
    //   V(t) = c0 + Σ cᵢ·exp(pᵢ·(t − t0))
    //--------------------------------------------------------------------------
    function automatic real eval_xexp(
        const ref xexp sig,
        input real  t_ps
    );
        real dt, exp_val, arg;
        real result;
        int  i;
        dt     = (t_ps - sig.t0) * 1.0e-12;   // convert ps → s
        result = sig.c0;
        for (i = 0; i < sig.n && i < MAX_XEXP_TERMS; i++) begin
            if (abs_real(sig.p_re[i]) < 1e-10) begin
                // p≈0: linear ramp → c · dt
                result = result + sig.c_re[i] * dt;
            end else begin
                arg = sig.p_re[i] * dt;
                if (arg > 500.0 || arg < -500.0) begin
                    exp_val = 0.0;
                end else begin
                    exp_val = $exp(arg);
                end
                result = result + sig.c_re[i] * exp_val;
            end
        end
        if (result != result) result = sig.c0;
        return result;
    endfunction

    //--------------------------------------------------------------------------
    // Definite integral of xexp from t_a to t_b (ps)
    //   ∫V(τ)dτ = c0·Δt + Σ (cᵢ/pᵢ)·[exp(pᵢ·(t_b−t0)) − exp(pᵢ·(t_a−t0))]
    //
    // For real poles (p_im=0):  (c_re/p_re)·[exp(p_re·Δt_b) − exp(p_re·Δt_a)]
    // Result in V·s.
    //--------------------------------------------------------------------------
    function automatic real integral_xexp(
        const ref xexp sig,
        input real  t_a_ps,
        input real  t_b_ps
    );
        real dt_a, dt_b, exp_a, exp_b;
        real result, p_mag2, ci_over_pi_re, ci_over_pi_im;
        int  i;
        dt_a   = (t_a_ps - sig.t0) * 1.0e-12;
        dt_b   = (t_b_ps - sig.t0) * 1.0e-12;
        result = sig.c0 * (dt_b - dt_a);
        for (i = 0; i < sig.n && i < MAX_XEXP_TERMS; i++) begin
            if (abs_real(sig.p_re[i]) < 1e-10 && abs_real(sig.p_im[i]) < 1e-10) begin
                // p≈0: ∫c·τ dτ = c·(dt_b² − dt_a²)/2
                result = result + sig.c_re[i] * (dt_b*dt_b - dt_a*dt_a) * 0.5;
            end else if (abs_real(sig.p_im[i]) < 1e-18) begin
                // CP/LF models use real poles. Avoid the general complex
                // path because VCO root solving calls this millions of times.
                exp_a = $exp(sig.p_re[i] * dt_a);
                exp_b = $exp(sig.p_re[i] * dt_b);
                result = result +
                    (sig.c_re[i]/sig.p_re[i])*(exp_b-exp_a);
            end else begin
                exp_a = $exp(sig.p_re[i] * dt_a);
                exp_b = $exp(sig.p_re[i] * dt_b);
                p_mag2 = sig.p_re[i]*sig.p_re[i] + sig.p_im[i]*sig.p_im[i];
                if (p_mag2 > 1e-30) begin
                    ci_over_pi_re = (sig.c_re[i]*sig.p_re[i] + sig.c_im[i]*sig.p_im[i]) / p_mag2;
                    ci_over_pi_im = (sig.c_im[i]*sig.p_re[i] - sig.c_re[i]*sig.p_im[i]) / p_mag2;
                    result += ci_over_pi_re * (exp_b*$cos(sig.p_im[i]*dt_b) - exp_a*$cos(sig.p_im[i]*dt_a))
                            - ci_over_pi_im * (exp_b*$sin(sig.p_im[i]*dt_b) - exp_a*$sin(sig.p_im[i]*dt_a));
                end
            end
        end
        return result;
    endfunction

    //--------------------------------------------------------------------------
    // Phase increment for VCO: ΔΦ = 2·Ffree·dt + 2·Kvco·∫Vctrl dτ  (half-cycles)
    //   t_a, t_b in ps; Ffree in Hz; Kvco in Hz/V
    //--------------------------------------------------------------------------
    function automatic real phase_increment_xexp(
        const ref xexp sig,
        input real   t_a_ps,
        input real   t_b_ps,
        input real   Ffree,
        input real   Kvco
    );
        real dt_s, integ;
        dt_s  = (t_b_ps - t_a_ps) * 1.0e-12;
        integ = integral_xexp(sig, t_a_ps, t_b_ps);
        return 2.0 * Ffree * dt_s + 2.0 * Kvco * integ;
    endfunction

    //--------------------------------------------------------------------------
    // Initialize xexp to constant value
    //--------------------------------------------------------------------------
    function automatic void init_xexp_constant(
        ref xexp sig,
        input real  val,
        input real  t0_ps
    );
        int i;
        sig.c0 = val;
        sig.t0 = t0_ps;
        sig.n  = 0;
        for (i = 0; i < MAX_XEXP_TERMS; i++) begin
            sig.p_re[i] = 0.0;
            sig.p_im[i] = 0.0;
            sig.c_re[i] = 0.0;
            sig.c_im[i] = 0.0;
        end
    endfunction

    // Copy all xexp payload members.
    task automatic copy_xexp_payload(
        ref xexp dst,
        const ref xexp src
    );
        int i;
        dst.c0 = src.c0;
        dst.t0 = src.t0;
        dst.n  = src.n;
        for (i = 0; i < MAX_XEXP_TERMS; i++) begin
            dst.p_re[i] = src.p_re[i];
            dst.p_im[i] = src.p_im[i];
            dst.c_re[i] = src.c_re[i];
            dst.c_im[i] = src.c_im[i];
        end
    endtask

    //--------------------------------------------------------------------------
    // Utility: absolute value for real
    //--------------------------------------------------------------------------
    function automatic real abs_real(input real x);
        return (x >= 0.0) ? x : -x;
    endfunction

    //--------------------------------------------------------------------------
    // Utility: detect xbit rising/falling edge
    //--------------------------------------------------------------------------
    function automatic bit xbit_posed(input xbit s, input xbit prev);
        return (s.value == 1 && prev.value == 0);
    endfunction

    function automatic bit xbit_neged(input xbit s, input xbit prev);
        return (s.value == 0 && prev.value == 1);
    endfunction

endpackage
