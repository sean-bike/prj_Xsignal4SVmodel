`timescale 1ps / 1fs

// Behavioral equivalent of a flash TDC made from an Fdiv delay chain.  Fref
// samples every tap with a DFF; the sampled bits form a thermometer code.
// Instead of scheduling STAGES transport events per Fdiv edge, the model
// reconstructs the identical tap states from causal Fdiv edge history.
module tdc_delay_chain #(
    parameter real FNOM_HZ = 5.0e9,
    parameter int  KTDC = 500,
    parameter int  OUTPUT_BITS = 10
) (
    input  bit                reset,
    input  svmodel_pkg::xbit  Fref,
    input  svmodel_pkg::xbit  Fdiv,
    output integer            error_code,
    output real               error_ps,
    output integer            thermometer_count,
    output bit                sample_toggle,
    output bit                valid
);

    // One physical ps in this module's timeunit; independent of its declaration.
    localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;
    localparam real UI_PS = 1.0e12 / FNOM_HZ;
    localparam integer STAGES = 1 << OUTPUT_BITS;
    localparam real TAP_DELAY_PS = UI_PS / KTDC;
    localparam real APERTURE_PS = STAGES * TAP_DELAY_PS;
    localparam integer BIAS = STAGES / 2;

    real edge_times[$];
    bit  edge_values[$];
    bit  history_initial_value;

    // Fdiv events may carry a sub-time-step xbit offset.  Store their actual
    // physical times; a reference sample never consumes a future timestamp.
    always @(posedge Fdiv.value or negedge Fdiv.value) begin
        if (!reset) begin
            if (edge_times.size() == 0)
                history_initial_value = ~Fdiv.value;
            edge_times.push_back(($realtime / PS_IN_TIMEUNIT) + Fdiv.t_offset);
            edge_values.push_back(Fdiv.value);
        end
    end

    always @(posedge reset) begin
        edge_times.delete();
        edge_values.delete();
        history_initial_value = Fdiv.value;
        error_code = 0;
        error_ps = 0.0;
        thermometer_count = BIAS;
        sample_toggle = 1'b0;
        valid = 1'b0;
    end

    always @(posedge Fref.value) begin : sample_chain
        real reference_time_ps;
        real edge_age_ps;
        integer edge_index;
        integer transitioned_taps;
        bit sampled_new_value;

        if (!reset) begin
            reference_time_ps = ($realtime / PS_IN_TIMEUNIT) + Fref.t_offset;
            edge_index = edge_times.size() - 1;
            while (edge_index >= 0 && edge_times[edge_index] > reference_time_ps)
                edge_index = edge_index - 1;

            if (edge_index < 0) begin
                thermometer_count = history_initial_value ? STAGES : 0;
                error_code = BIAS - thermometer_count;
                error_ps = error_code * TAP_DELAY_PS;
                valid = 1'b0;
            end else begin
                edge_age_ps = reference_time_ps - edge_times[edge_index];
                transitioned_taps = $rtoi($floor(edge_age_ps / TAP_DELAY_PS));
                if (transitioned_taps < 0) transitioned_taps = 0;
                if (transitioned_taps > STAGES) transitioned_taps = STAGES;
                sampled_new_value = edge_values[edge_index];
                thermometer_count = sampled_new_value ?
                    transitioned_taps : STAGES - transitioned_taps;

                // The analytic thermometer reconstruction assumes at most one
                // Fdiv transition within the complete delay-chain aperture.
                if (edge_index > 0 &&
                    edge_times[edge_index] - edge_times[edge_index-1] <= APERTURE_PS)
                    $fatal(1,
                        "[tdc_delay_chain] multiple Fdiv transitions within the delay-chain aperture");

                // Preserve the existing sign convention: positive means Fref
                // leads the nearby Fdiv rising edge.  Samples before the first
                // causal feedback transition are observable but not valid PI
                // updates; structural MMD startup otherwise appears as phase.
                error_code = BIAS - thermometer_count;
                error_ps = error_code * TAP_DELAY_PS;
                valid = 1'b1;
                sample_toggle = ~sample_toggle;
            end

            // Retain one transition preceding the aperture plus all newer
            // events, bounding memory without losing reconstruction history.
            while (edge_times.size() > 2 &&
                   edge_times[1] < reference_time_ps - APERTURE_PS) begin
                void'(edge_times.pop_front());
                history_initial_value = edge_values.pop_front();
            end
        end
    end

    initial begin
        if (FNOM_HZ <= 0.0)
            $fatal(1, "[tdc_delay_chain] FNOM_HZ must be positive");
        if (KTDC <= 0)
            $fatal(1, "[tdc_delay_chain] KTDC must be positive");
        if (OUTPUT_BITS < 2 || OUTPUT_BITS > 20)
            $fatal(1, "[tdc_delay_chain] OUTPUT_BITS must be in [2,20]");
        error_code = 0;
        error_ps = 0.0;
        thermometer_count = BIAS;
        sample_toggle = 1'b0;
        valid = 1'b0;
        history_initial_value = 1'b0;
    end
endmodule
