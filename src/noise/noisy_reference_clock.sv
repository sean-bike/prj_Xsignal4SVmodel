//==============================================================================
// Reference clock using an offline true-zero-crossing edge schedule.
//
// Edge CSV:
// edge_index,edge_polarity,nominal_edge_time_s,actual_edge_time_s,tie_s,
// phase_at_edge_rad,root_residual_rad
//
// The scheduler emits each transition at the nearest simulator time.  The
// remaining sub-timeprecision displacement is carried by xbit.t_offset.
//==============================================================================

`timescale 1ps / 1fs

module noisy_reference_clock #(
    parameter real    FREQUENCY_HZ          = 100.0e6,
    parameter bit     PHASE_NOISE_ENABLE    = 0,
    parameter string  PHASE_NOISE_EDGE_FILE = "",
    parameter integer MAX_NOISE_EDGES       = 262144
) (
    output svmodel_pkg::xbit Fref,
    output real phase_noise_rad,
    output real time_error_ps
);

    // One physical ps in this module's timeunit; independent of its declaration.
    localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;

    localparam real HALF_PERIOD_PS = 0.5e12/FREQUENCY_HZ;

    integer edge_index [0:MAX_NOISE_EDGES-1];
    integer edge_polarity [0:MAX_NOISE_EDGES-1];
    real nominal_edge_ps [0:MAX_NOISE_EDGES-1];
    real actual_edge_ps [0:MAX_NOISE_EDGES-1];
    real tie_ps [0:MAX_NOISE_EDGES-1];
    real edge_phase_rad [0:MAX_NOISE_EDGES-1];
    real root_residual_rad [0:MAX_NOISE_EDGES-1];
    integer loaded_edges;

    initial begin : generate_reference
        integer file_descriptor;
        integer scan_count;
        integer header_count;
        integer parsed_index;
        integer parsed_polarity;
        integer row;
        reg [8*1024-1:0] header_line;
        real nominal_s;
        real actual_s;
        real parsed_tie_s;
        real parsed_phase;
        real parsed_residual;
        real delay_ps;

        if (FREQUENCY_HZ <= 0.0)
            $fatal(1,
                "[noisy_reference_clock] FREQUENCY_HZ must be positive");

        Fref.value = 0;
        Fref.t_offset = 0.0;
        phase_noise_rad = 0.0;
        time_error_ps = 0.0;
        loaded_edges = 0;

        if (!PHASE_NOISE_ENABLE) begin
            forever begin
                #(HALF_PERIOD_PS * PS_IN_TIMEUNIT);
                Fref.t_offset = 0.0;
                Fref.value = ~Fref.value;
            end
        end else begin
            if (MAX_NOISE_EDGES < 2)
                $fatal(1,
                    "[noisy_reference_clock] MAX_NOISE_EDGES must be >= 2");
            if (PHASE_NOISE_EDGE_FILE == "")
                $fatal(1,
                    "[noisy_reference_clock] enabled with empty edge file");
            file_descriptor = $fopen(PHASE_NOISE_EDGE_FILE, "r");
            if (file_descriptor == 0)
                $fatal(1, "[noisy_reference_clock] cannot open %s",
                       PHASE_NOISE_EDGE_FILE);
            header_count = $fgets(header_line, file_descriptor);
            if (header_count == 0)
                $fatal(1, "[noisy_reference_clock] empty file %s",
                       PHASE_NOISE_EDGE_FILE);

            while (!$feof(file_descriptor)) begin
                scan_count = $fscanf(file_descriptor,
                    "%d,%d,%f,%f,%f,%f,%f\n",
                    parsed_index, parsed_polarity, nominal_s, actual_s,
                    parsed_tie_s, parsed_phase, parsed_residual);
                if (scan_count == 7) begin
                    if (loaded_edges >= MAX_NOISE_EDGES)
                        $fatal(1,
                            "[noisy_reference_clock] %s exceeds MAX_NOISE_EDGES=%0d",
                            PHASE_NOISE_EDGE_FILE, MAX_NOISE_EDGES);
                    if (parsed_index != loaded_edges+1 ||
                        (parsed_polarity != 0 && parsed_polarity != 1) ||
                        nominal_s != nominal_s || actual_s != actual_s ||
                        parsed_tie_s != parsed_tie_s ||
                        parsed_phase != parsed_phase ||
                        parsed_residual != parsed_residual)
                        $fatal(1,
                            "[noisy_reference_clock] invalid edge row %0d",
                            loaded_edges+1);
                    if (parsed_polarity != (parsed_index % 2))
                        $fatal(1,
                            "[noisy_reference_clock] polarity/index mismatch at edge %0d",
                            parsed_index);
                    if (parsed_residual > 1.0e-9 ||
                        parsed_residual < -1.0e-9)
                        $fatal(1,
                            "[noisy_reference_clock] root residual exceeds 1e-9 rad at edge %0d",
                            parsed_index);
                    if ((actual_s-nominal_s-parsed_tie_s) > 1.0e-18 ||
                        (actual_s-nominal_s-parsed_tie_s) < -1.0e-18)
                        $fatal(1,
                            "[noisy_reference_clock] inconsistent TIE at edge %0d",
                            parsed_index);
                    edge_index[loaded_edges] = parsed_index;
                    edge_polarity[loaded_edges] = parsed_polarity;
                    nominal_edge_ps[loaded_edges] = nominal_s*1.0e12;
                    actual_edge_ps[loaded_edges] = actual_s*1.0e12;
                    tie_ps[loaded_edges] = parsed_tie_s*1.0e12;
                    edge_phase_rad[loaded_edges] = parsed_phase;
                    root_residual_rad[loaded_edges] = parsed_residual;
                    if (loaded_edges > 0) begin
                        if (actual_edge_ps[loaded_edges] <=
                            actual_edge_ps[loaded_edges-1])
                            $fatal(1,
                                "[noisy_reference_clock] non-monotonic edge %0d",
                                parsed_index);
                        if (edge_polarity[loaded_edges] ==
                            edge_polarity[loaded_edges-1])
                            $fatal(1,
                                "[noisy_reference_clock] polarity did not toggle at edge %0d",
                                parsed_index);
                    end
                    loaded_edges = loaded_edges+1;
                end else if (!$feof(file_descriptor)) begin
                    $fatal(1,
                        "[noisy_reference_clock] malformed row in %s",
                        PHASE_NOISE_EDGE_FILE);
                end
            end
            $fclose(file_descriptor);
            if (loaded_edges < 2)
                $fatal(1,
                    "[noisy_reference_clock] edge file needs at least 2 rows");

            $display(
                "[noisy_reference_clock] loaded %0d true edges from %s",
                loaded_edges, PHASE_NOISE_EDGE_FILE);
            for (row = 0; row < loaded_edges; row = row+1) begin
                delay_ps = actual_edge_ps[row]-($realtime / PS_IN_TIMEUNIT);
                if (delay_ps < -1.0e-6)
                    $fatal(1,
                        "[noisy_reference_clock] edge %0d is in the past by %0.9f ps",
                        edge_index[row], -delay_ps);
                if (delay_ps < 0.0)
                    delay_ps = 0.0;
                #(delay_ps * PS_IN_TIMEUNIT);
                Fref.t_offset = actual_edge_ps[row]-($realtime / PS_IN_TIMEUNIT);
                phase_noise_rad = edge_phase_rad[row];
                time_error_ps = tie_ps[row];
                Fref.value = edge_polarity[row];
            end
        end
    end

endmodule
