//==============================================================================
// Uniform continuous phase-noise model.
//
// CSV:
// segment_index,t0_ps,dt_ps,c0_rad,c1_rad,c2_rad,c3_rad
//
// For u=(t-t0)/dt in [0,1]:
//   phi(u) = ((c3*u+c2)*u+c1)*u+c0
//==============================================================================

`timescale 1ps / 1fs

module phase_noise_spline #(
    parameter bit     ENABLE       = 0,
    parameter string  FILE_NAME    = "",
    parameter integer MAX_SEGMENTS = 262144
) (
    output bit     ready,
    output integer loaded_segments
);

    real segment_t0_ps [0:MAX_SEGMENTS-1];
    real segment_dt_ps [0:MAX_SEGMENTS-1];
    real c0_rad [0:MAX_SEGMENTS-1];
    real c1_rad [0:MAX_SEGMENTS-1];
    real c2_rad [0:MAX_SEGMENTS-1];
    real c3_rad [0:MAX_SEGMENTS-1];
    real uniform_t0_ps;
    real uniform_dt_ps;
    real model_end_ps;

    function automatic real absolute_real(input real value);
        return (value >= 0.0) ? value : -value;
    endfunction

    function automatic integer segment_for_time(input real query_time_ps);
        real relative_index;
        integer index;
        real tolerance_ps;
        begin
            if (!ENABLE)
                return 0;
            if (!ready)
                $fatal(1, "[phase_noise_spline] query before model is ready");
            tolerance_ps = (uniform_dt_ps > 1.0) ?
                           uniform_dt_ps*1.0e-9 : 1.0e-9;
            if (query_time_ps < uniform_t0_ps-tolerance_ps ||
                query_time_ps > model_end_ps+tolerance_ps) begin
                $fatal(1,
                    "[phase_noise_spline] query %0.12f ps outside [%0.12f,%0.12f] ps",
                    query_time_ps, uniform_t0_ps, model_end_ps);
                return 0;
            end
            if (query_time_ps >= model_end_ps)
                return loaded_segments-1;
            relative_index =
                (query_time_ps-uniform_t0_ps)/uniform_dt_ps;
            index = $rtoi(relative_index);
            if (index < 0)
                index = 0;
            if (index >= loaded_segments)
                index = loaded_segments-1;
            return index;
        end
    endfunction

    function automatic real phase_at_ps(input real query_time_ps);
        integer index;
        real u;
        begin
            if (!ENABLE)
                return 0.0;
            index = segment_for_time(query_time_ps);
            if (query_time_ps >= model_end_ps)
                u = 1.0;
            else
                u = (query_time_ps-segment_t0_ps[index])/
                    segment_dt_ps[index];
            if (u < 0.0 && u > -1.0e-9) u = 0.0;
            if (u > 1.0 && u < 1.0+1.0e-9) u = 1.0;
            if (u < 0.0 || u > 1.0 || u != u) begin
                $fatal(1,
                    "[phase_noise_spline] invalid local coordinate u=%0.12e",
                    u);
                return 0.0;
            end
            return ((c3_rad[index]*u+c2_rad[index])*u+
                    c1_rad[index])*u+c0_rad[index];
        end
    endfunction

    function automatic real phase_derivative_rad_per_ps(
        input real query_time_ps
    );
        integer index;
        real u;
        begin
            if (!ENABLE)
                return 0.0;
            index = segment_for_time(query_time_ps);
            if (query_time_ps >= model_end_ps)
                u = 1.0;
            else
                u = (query_time_ps-segment_t0_ps[index])/
                    segment_dt_ps[index];
            if (u < 0.0 && u > -1.0e-9) u = 0.0;
            if (u > 1.0 && u < 1.0+1.0e-9) u = 1.0;
            return (c1_rad[index]+2.0*c2_rad[index]*u+
                    3.0*c3_rad[index]*u*u)/segment_dt_ps[index];
        end
    endfunction

    initial begin : load_model
        integer file_descriptor;
        integer scan_count;
        integer header_count;
        integer file_index;
        reg [8*1024-1:0] header_line;
        real t0_ps;
        real dt_ps;
        real c0;
        real c1;
        real c2;
        real c3;
        real tolerance_ps;

        ready = 0;
        loaded_segments = 0;
        uniform_t0_ps = 0.0;
        uniform_dt_ps = 1.0;
        model_end_ps = 0.0;

        if (!ENABLE) begin
            ready = 1;
        end else begin
            if (MAX_SEGMENTS < 2)
                $fatal(1,
                    "[phase_noise_spline] MAX_SEGMENTS must be >= 2");
            if (FILE_NAME == "")
                $fatal(1,
                    "[phase_noise_spline] enabled with empty FILE_NAME");
            file_descriptor = $fopen(FILE_NAME, "r");
            if (file_descriptor == 0)
                $fatal(1, "[phase_noise_spline] cannot open %s",
                       FILE_NAME);
            header_count = $fgets(header_line, file_descriptor);
            if (header_count == 0)
                $fatal(1, "[phase_noise_spline] empty file %s",
                       FILE_NAME);

            while (!$feof(file_descriptor)) begin
                scan_count = $fscanf(file_descriptor,
                    "%d,%f,%f,%f,%f,%f,%f\n",
                    file_index, t0_ps, dt_ps, c0, c1, c2, c3);
                if (scan_count == 7) begin
                    if (loaded_segments >= MAX_SEGMENTS)
                        $fatal(1,
                            "[phase_noise_spline] %s exceeds MAX_SEGMENTS=%0d",
                            FILE_NAME, MAX_SEGMENTS);
                    if (file_index != loaded_segments || dt_ps <= 0.0 ||
                        t0_ps != t0_ps || dt_ps != dt_ps ||
                        c0 != c0 || c1 != c1 || c2 != c2 || c3 != c3)
                        $fatal(1,
                            "[phase_noise_spline] invalid segment %0d in %s",
                            loaded_segments, FILE_NAME);
                    if (loaded_segments == 0) begin
                        uniform_t0_ps = t0_ps;
                        uniform_dt_ps = dt_ps;
                    end else begin
                        tolerance_ps = (uniform_dt_ps > 1.0) ?
                            uniform_dt_ps*1.0e-9 : 1.0e-9;
                        if (absolute_real(dt_ps-uniform_dt_ps) > tolerance_ps ||
                            absolute_real(t0_ps-
                                (uniform_t0_ps+
                                 loaded_segments*uniform_dt_ps)) >
                                tolerance_ps)
                            $fatal(1,
                                "[phase_noise_spline] non-uniform segment %0d",
                                loaded_segments);
                    end
                    segment_t0_ps[loaded_segments] = t0_ps;
                    segment_dt_ps[loaded_segments] = dt_ps;
                    c0_rad[loaded_segments] = c0;
                    c1_rad[loaded_segments] = c1;
                    c2_rad[loaded_segments] = c2;
                    c3_rad[loaded_segments] = c3;
                    loaded_segments = loaded_segments+1;
                end else if (!$feof(file_descriptor)) begin
                    $fatal(1,
                        "[phase_noise_spline] malformed row in %s",
                        FILE_NAME);
                end
            end
            $fclose(file_descriptor);
            if (loaded_segments < 2)
                $fatal(1,
                    "[phase_noise_spline] %s needs at least 2 segments",
                    FILE_NAME);
            if (absolute_real(uniform_t0_ps) > 1.0e-9)
                $fatal(1,
                    "[phase_noise_spline] model must start at zero");
            model_end_ps = uniform_t0_ps+
                           loaded_segments*uniform_dt_ps;
            ready = 1;
            $display(
                "[phase_noise_spline] loaded %0d uniform segments from %s",
                loaded_segments, FILE_NAME);
        end
    end

endmodule
