//==============================================================================
// Event-driven phase-frequency detector with data-supplemented edge timing.
//
// Input edges are captured as absolute physical times in ps. The first
// edge opens a fixed collection window so that scheduler order can be replaced
// by real-time order. After the transaction is formed, the complete PFD output
// is shifted by OUTPUT_TRANSPORT_DELAY. If both edges are pending before the
// window closes, UP and DN rise atomically and their independent t_offset
// values encode the delayed signed CP pulse for cp_lf.
//==============================================================================

`timescale 1ps / 1fs

module pfd #(
    parameter real RESET_DELAY = 10.0,              // ps
    parameter real EDGE_COLLECTION_WINDOW = 100.0,  // ps
    parameter real OUTPUT_TRANSPORT_DELAY = 100.0   // ps
) (
    input  svmodel_pkg::xbit Fref,
    input  svmodel_pkg::xbit Fdiv,
    output svmodel_pkg::xbit UP,
    output svmodel_pkg::xbit DN
);

    // One physical ps in this module's timeunit; independent of its declaration.
    localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;

    import svmodel_pkg::*;

    typedef enum logic [1:0] {
        IDLE = 0,
        UP_HIGH = 1,
        DN_HIGH = 2,
        BOTH_HIGH = 3
    } state_t;

    localparam real TIME_TOLERANCE_PS = 1.0e-9;

    state_t state;
    xbit up_reg;
    xbit dn_reg;

    bit ref_pending;
    bit div_pending;
    bit resolver_scheduled;
    real ref_edge_time_ps;
    real div_edge_time_ps;
    real ref_scheduler_time_ps;
    real div_scheduler_time_ps;
    real collection_deadline_ps;
    real collection_release_ps;
    real active_time_shift_ps;
    real active_input_ref_time_ps;
    real active_input_div_time_ps;
    real active_output_ref_time_ps;
    real active_output_div_time_ps;
    real last_input_width_ps;
    real last_output_width_ps;
    real last_width_error_ps;
    real max_width_error_ps;
    integer last_transaction_mode;
    integer completed_transaction_count;
    event resolve_request;

    task automatic request_resolution;
        begin
            if (!resolver_scheduled) begin
                resolver_scheduled = 1;
                // The fixed delay is intentional. It must exceed the largest
                // possible scheduler-time displacement represented by an
                // input t_offset.
                collection_deadline_ps =
                    ($realtime / PS_IN_TIMEUNIT)+EDGE_COLLECTION_WINDOW;
                -> resolve_request;
            end
        end
    endtask

    task automatic request_followup_resolution;
        begin
            // A pending edge can arrive while the resolver is waiting for
            // the causal output delay. Triggering resolve_request directly
            // before the resolver returns to @resolve_request loses the
            // event in ModelSim 10.5b. Defer the request by one precision
            // step so the consumer is waiting again.
            fork
                begin
                    #1step;
                    request_resolution();
                end
            join_none
        end
    endtask

    task automatic wait_until_edge(input real edge_time_ps);
        real delay_ps;
        begin
            if (edge_time_ps != edge_time_ps)
                $fatal(1, "[pfd] NaN edge time");
            delay_ps = edge_time_ps - ($realtime / PS_IN_TIMEUNIT);
            if (delay_ps > TIME_TOLERANCE_PS)
                #(delay_ps * PS_IN_TIMEUNIT);
        end
    endtask

    task automatic complete_transaction_monitor(input integer mode);
        begin
            last_input_width_ps =
                active_input_div_time_ps-active_input_ref_time_ps;
            last_output_width_ps =
                active_output_div_time_ps-active_output_ref_time_ps;
            last_width_error_ps =
                last_output_width_ps-last_input_width_ps;
            if (abs_real(last_width_error_ps) > max_width_error_ps)
                max_width_error_ps = abs_real(last_width_error_ps);
            if (abs_real(last_width_error_ps) > 0.002)
                $fatal(1,
                    "[pfd] transport changed pulse width input=%0.9f output=%0.9f error=%0.9f ps",
                    last_input_width_ps, last_output_width_ps,
                    last_width_error_ps);
            last_transaction_mode = mode;
            completed_transaction_count =
                completed_transaction_count+1;
        end
    endtask

    task automatic publish_up(input real edge_time_ps);
        real delayed_edge_time_ps;
        begin
            delayed_edge_time_ps = ($realtime / PS_IN_TIMEUNIT)+OUTPUT_TRANSPORT_DELAY;
            active_time_shift_ps = delayed_edge_time_ps-edge_time_ps;
            active_input_ref_time_ps = edge_time_ps;
            active_output_ref_time_ps = delayed_edge_time_ps;
            wait_until_edge(delayed_edge_time_ps);
            state = UP_HIGH;
            up_reg.t_offset = delayed_edge_time_ps-($realtime / PS_IN_TIMEUNIT);
            up_reg.value = 1;
        end
    endtask

    task automatic publish_dn(input real edge_time_ps);
        real delayed_edge_time_ps;
        begin
            delayed_edge_time_ps = ($realtime / PS_IN_TIMEUNIT)+OUTPUT_TRANSPORT_DELAY;
            active_time_shift_ps = delayed_edge_time_ps-edge_time_ps;
            active_input_div_time_ps = edge_time_ps;
            active_output_div_time_ps = delayed_edge_time_ps;
            wait_until_edge(delayed_edge_time_ps);
            state = DN_HIGH;
            dn_reg.t_offset = delayed_edge_time_ps-($realtime / PS_IN_TIMEUNIT);
            dn_reg.value = 1;
        end
    endtask

    task automatic publish_both(
        input real ref_time_ps,
        input real div_time_ps
    );
        real delayed_end_time_ps;
        real signed_width_ps;
        begin
            signed_width_ps = div_time_ps-ref_time_ps;
            active_input_ref_time_ps = ref_time_ps;
            active_input_div_time_ps = div_time_ps;
            delayed_end_time_ps = ($realtime / PS_IN_TIMEUNIT)+OUTPUT_TRANSPORT_DELAY;
            wait_until_edge(delayed_end_time_ps);

            // Payload first, atomic value commit last. cp_lf observes one
            // 00->11 update and reconstructs a pulse that ends now. Shifting
            // both real edges by the same amount preserves its width and
            // charge while avoiding a historical Vctrl publication.
            if (signed_width_ps >= 0.0) begin
                up_reg.t_offset = -signed_width_ps;
                dn_reg.t_offset = 0.0;
            end else begin
                up_reg.t_offset = 0.0;
                dn_reg.t_offset = signed_width_ps;
            end
            active_output_ref_time_ps =
                ($realtime / PS_IN_TIMEUNIT)+up_reg.t_offset;
            active_output_div_time_ps =
                ($realtime / PS_IN_TIMEUNIT)+dn_reg.t_offset;
            complete_transaction_monitor(0);
            state = BOTH_HIGH;
            up_reg.value <= 1;
            dn_reg.value <= 1;
        end
    endtask

    always @(posedge Fref.value) begin
        ref_scheduler_time_ps = ($realtime / PS_IN_TIMEUNIT);
        ref_edge_time_ps = ($realtime / PS_IN_TIMEUNIT) + Fref.t_offset;
        ref_pending = 1;
        request_resolution();
    end

    always @(posedge Fdiv.value) begin
        div_scheduler_time_ps = ($realtime / PS_IN_TIMEUNIT);
        div_edge_time_ps = ($realtime / PS_IN_TIMEUNIT) + Fdiv.t_offset;
        div_pending = 1;
        request_resolution();
    end

    initial begin : edge_resolver
        forever begin
            @resolve_request;
            // Collect delta-cycle and adjacent precision-step activity before
            // waiting for the remainder of the fixed collection window.
            #1step;
            #1step;

            case (state)
                IDLE: begin
                    // Hold the first decision long enough to collect an input
                    // whose scheduler event is slightly later but whose
                    // t_offset places its real edge earlier.
                    collection_release_ps = collection_deadline_ps;
                    if (ref_pending &&
                        ref_edge_time_ps > collection_release_ps)
                        collection_release_ps = ref_edge_time_ps;
                    if (div_pending &&
                        div_edge_time_ps > collection_release_ps)
                        collection_release_ps = div_edge_time_ps;
                    wait_until_edge(collection_release_ps);
                    #1step;
                    #1step;

                    if (ref_pending && div_pending) begin
                        publish_both(ref_edge_time_ps, div_edge_time_ps);
                        ref_pending = 0;
                        div_pending = 0;
                    end else if (ref_pending) begin
                        publish_up(ref_edge_time_ps);
                        ref_pending = 0;
                    end else if (div_pending) begin
                        publish_dn(div_edge_time_ps);
                        div_pending = 0;
                    end
                end

                UP_HIGH: begin
                    ref_pending = 0;
                    if (div_pending) begin
                        active_input_div_time_ps = div_edge_time_ps;
                        active_output_div_time_ps =
                            div_edge_time_ps+active_time_shift_ps;
                        wait_until_edge(
                            active_output_div_time_ps
                        );
                        dn_reg.t_offset =
                            active_output_div_time_ps-($realtime / PS_IN_TIMEUNIT);
                        complete_transaction_monitor(1);
                        state = BOTH_HIGH;
                        dn_reg.value = 1;
                        div_pending = 0;
                    end
                end

                DN_HIGH: begin
                    div_pending = 0;
                    if (ref_pending) begin
                        if (ref_edge_time_ps <
                            div_edge_time_ps-TIME_TOLERANCE_PS)
                            $display(
                                "[pfd] late real-order reversal ref_sched=%0.9f div_sched=%0.9f ref_real=%0.9f div_real=%0.9f",
                                ref_scheduler_time_ps,
                                div_scheduler_time_ps,
                                ref_edge_time_ps,
                                div_edge_time_ps);
                        active_input_ref_time_ps = ref_edge_time_ps;
                        active_output_ref_time_ps =
                            ref_edge_time_ps+active_time_shift_ps;
                        wait_until_edge(
                            active_output_ref_time_ps
                        );
                        up_reg.t_offset =
                            active_output_ref_time_ps-($realtime / PS_IN_TIMEUNIT);
                        complete_transaction_monitor(2);
                        state = BOTH_HIGH;
                        up_reg.value = 1;
                        ref_pending = 0;
                    end
                end

                BOTH_HIGH: begin
                    ref_pending = 0;
                    div_pending = 0;
                end
            endcase

            resolver_scheduled = 0;
            if (ref_pending || div_pending)
                request_followup_resolution();
        end
    end

    always @(posedge up_reg.value or posedge dn_reg.value) begin
        if (up_reg.value && dn_reg.value) begin
            #(RESET_DELAY * PS_IN_TIMEUNIT);
            up_reg.t_offset = 0.0;
            dn_reg.t_offset = 0.0;
            up_reg.value <= 0;
            dn_reg.value <= 0;
            state <= IDLE;
        end
    end

    assign UP = up_reg;
    assign DN = dn_reg;

    initial begin
        state = IDLE;
        up_reg.value = 0;
        up_reg.t_offset = 0.0;
        dn_reg.value = 0;
        dn_reg.t_offset = 0.0;
        ref_pending = 0;
        div_pending = 0;
        resolver_scheduled = 0;
        ref_edge_time_ps = 0.0;
        div_edge_time_ps = 0.0;
        ref_scheduler_time_ps = 0.0;
        div_scheduler_time_ps = 0.0;
        collection_deadline_ps = 0.0;
        collection_release_ps = 0.0;
        active_time_shift_ps = 0.0;
        active_input_ref_time_ps = 0.0;
        active_input_div_time_ps = 0.0;
        active_output_ref_time_ps = 0.0;
        active_output_div_time_ps = 0.0;
        last_input_width_ps = 0.0;
        last_output_width_ps = 0.0;
        last_width_error_ps = 0.0;
        max_width_error_ps = 0.0;
        last_transaction_mode = -1;
        completed_transaction_count = 0;
        if (EDGE_COLLECTION_WINDOW < 0.0)
            $fatal(1,
                "[pfd] EDGE_COLLECTION_WINDOW must be non-negative");
        if (OUTPUT_TRANSPORT_DELAY < 0.0)
            $fatal(1,
                "[pfd] OUTPUT_TRANSPORT_DELAY must be non-negative");
    end

endmodule
