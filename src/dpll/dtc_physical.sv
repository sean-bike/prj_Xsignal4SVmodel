`timescale 1ps / 1fs

// Finite-code DTC with static gain error, global curvature and binary-array
// mismatch. Code zero has the intrinsic delay; full scale adds ACTUAL_RANGE_UI.
module dtc_physical #(
    parameter real    FNOM_HZ             = 5.0e9,
    parameter integer CODE_WIDTH          = 8,
    parameter real    REQUIRED_RANGE_UI   = 2.0,
    parameter real    ACTUAL_RANGE_UI     = 2.2,
    parameter real    INTRINSIC_DELAY_UI  = 1.0,
    parameter real    GLOBAL_BOW_PEAK_LSB = 0.0,
    parameter real    GLOBAL_SKEW_PEAK_LSB = 0.0,
    parameter [CODE_WIDTH*32-1:0] BIT_MISMATCH_PPM = '0,
    parameter integer MIN_DIV_RATIO       = 32
) (
    input  bit                              reset,
    input  svmodel_pkg::xbit                raw_Fdiv,
    input  logic [CODE_WIDTH-1:0]           delay_code,
    output svmodel_pkg::xbit                dtc_Fdiv,
    output integer                          delay_code_mon,
    output real                             applied_delay_ps_mon,
    output real                             variable_delay_ui_mon,
    output real                             gain_error_mon,
    output real                             global_inl_lsb_mon,
    output real                             local_inl_lsb_mon,
    output real                             total_inl_lsb_mon,
    output real                             dnl_lsb_mon,
    output bit                              monotonic_mon
);

    // One physical ps in this module's timeunit; independent of its declaration.
    localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;
    localparam real UI_PS = 1.0e12 / FNOM_HZ;
    localparam longint unsigned MAX_CODE = (64'd1 << CODE_WIDTH) - 1;
    localparam real ACTUAL_LSB_UI = ACTUAL_RANGE_UI / MAX_CODE;
    localparam real SIX_SQRT_THREE = 10.392304845413264;
    localparam real MAX_GLOBAL_INL_UI =
        ((GLOBAL_BOW_PEAK_LSB < 0.0) ? -GLOBAL_BOW_PEAK_LSB : GLOBAL_BOW_PEAK_LSB) * ACTUAL_LSB_UI +
        ((GLOBAL_SKEW_PEAK_LSB < 0.0) ? -GLOBAL_SKEW_PEAK_LSB : GLOBAL_SKEW_PEAK_LSB) * ACTUAL_LSB_UI;

    real held_delay_ps;
    real last_target_time_ps;
    integer reset_epoch;

    function automatic real mismatch_fraction(input integer bit_index);
        integer signed mismatch_ppm;
        begin
            mismatch_ppm = $signed(
                BIT_MISMATCH_PPM[bit_index*32 +: 32]);
            return mismatch_ppm * 1.0e-6;
        end
    endfunction

    function automatic real capacitor_coordinate(
        input longint unsigned code
    );
        real numerator;
        real denominator;
        real weight;
        integer bit_index;
        begin
            numerator = 0.0;
            denominator = 0.0;
            for (bit_index = 0; bit_index < CODE_WIDTH;
                 bit_index = bit_index + 1) begin
                weight = (1.0 * (64'd1 << bit_index)) *
                         (1.0 + mismatch_fraction(bit_index));
                denominator = denominator + weight;
                if (code[bit_index])
                    numerator = numerator + weight;
            end
            return numerator / denominator;
        end
    endfunction

    function automatic real global_inl_ui(input real coordinate);
        real bow;
        real skew;
        begin
            bow = 4.0 * coordinate * (1.0 - coordinate);
            skew = SIX_SQRT_THREE * coordinate *
                   (1.0 - coordinate) * (2.0 * coordinate - 1.0);
            return ACTUAL_LSB_UI *
                (GLOBAL_BOW_PEAK_LSB * bow +
                 GLOBAL_SKEW_PEAK_LSB * skew);
        end
    endfunction

    function automatic real delay_ui_from_code(
        input longint unsigned code
    );
        real coordinate;
        begin
            coordinate = capacitor_coordinate(code);
            return INTRINSIC_DELAY_UI + ACTUAL_RANGE_UI * coordinate +
                   global_inl_ui(coordinate);
        end
    endfunction

    task automatic initialize_state;
        real initial_delay_ui;
        begin
            delay_code_mon = 0;
            initial_delay_ui = delay_ui_from_code(0);
            applied_delay_ps_mon = initial_delay_ui * UI_PS;
            variable_delay_ui_mon = initial_delay_ui - INTRINSIC_DELAY_UI;
            gain_error_mon = ACTUAL_RANGE_UI / REQUIRED_RANGE_UI - 1.0;
            global_inl_lsb_mon = 0.0;
            local_inl_lsb_mon = 0.0;
            total_inl_lsb_mon = 0.0;
            dnl_lsb_mon = 0.0;
            monotonic_mon = 1'b1;
            held_delay_ps = applied_delay_ps_mon;
            last_target_time_ps = -1.0;
            dtc_Fdiv.value = 1'b0;
            dtc_Fdiv.t_offset = 0.0;
        end
    endtask

    always @(raw_Fdiv.value) begin : transport_edge
        real ideal_coordinate;
        real actual_coordinate;
        real global_inl_ui_value;
        real local_inl_ui_value;
        real delay_ui;
        real previous_delay_ui;
        real target_time_ps;
        real wait_ps;
        longint unsigned code_value;
        bit captured_value;
        integer captured_epoch;

        if (!reset) begin
            if (raw_Fdiv.value) begin
                delay_code_mon = delay_code;
                code_value = delay_code_mon;
                ideal_coordinate = 1.0 * code_value / MAX_CODE;
                actual_coordinate = capacitor_coordinate(code_value);
                global_inl_ui_value = global_inl_ui(actual_coordinate);
                local_inl_ui_value = ACTUAL_RANGE_UI *
                    (actual_coordinate - ideal_coordinate);
                delay_ui = INTRINSIC_DELAY_UI +
                    ACTUAL_RANGE_UI * actual_coordinate +
                    global_inl_ui_value;

                held_delay_ps = delay_ui * UI_PS;
                applied_delay_ps_mon = held_delay_ps;
                variable_delay_ui_mon = delay_ui - INTRINSIC_DELAY_UI;
                global_inl_lsb_mon = global_inl_ui_value / ACTUAL_LSB_UI;
                local_inl_lsb_mon = local_inl_ui_value / ACTUAL_LSB_UI;
                total_inl_lsb_mon =
                    global_inl_lsb_mon + local_inl_lsb_mon;

                if (code_value == 0) begin
                    dnl_lsb_mon = 0.0;
                    monotonic_mon = 1'b1;
                end else begin
                    previous_delay_ui = delay_ui_from_code(code_value - 1);
                    dnl_lsb_mon =
                        (delay_ui - previous_delay_ui) / ACTUAL_LSB_UI - 1.0;
                    monotonic_mon = dnl_lsb_mon >= -1.0;
                end
            end

            target_time_ps = ($realtime / PS_IN_TIMEUNIT) + raw_Fdiv.t_offset + held_delay_ps;
            captured_value = raw_Fdiv.value;
            captured_epoch = reset_epoch;

            if (last_target_time_ps >= 0.0 &&
                target_time_ps <= last_target_time_ps)
                $fatal(1, "[dtc_physical] non-monotonic output edge");
            last_target_time_ps = target_time_ps;

            wait_ps = target_time_ps - ($realtime / PS_IN_TIMEUNIT);
            if (wait_ps < 0.0)
                $fatal(1, "[dtc_physical] non-causal edge schedule");
            #(wait_ps * PS_IN_TIMEUNIT);

            if (!reset && captured_epoch == reset_epoch) begin
                dtc_Fdiv.t_offset = target_time_ps - ($realtime / PS_IN_TIMEUNIT);
                dtc_Fdiv.value = captured_value;
            end
        end
    end

    always @(posedge reset) begin
        reset_epoch = reset_epoch + 1;
        initialize_state();
    end

    initial begin : validate_parameters
        integer bit_index;
        reset_epoch = 0;
        initialize_state();
        if (FNOM_HZ <= 0.0 || CODE_WIDTH < 2 || CODE_WIDTH > 62)
            $fatal(1, "[dtc_physical] invalid frequency or code width");
        if (REQUIRED_RANGE_UI <= 0.0 || ACTUAL_RANGE_UI <= 0.0 ||
            INTRINSIC_DELAY_UI < 0.0)
            $fatal(1, "[dtc_physical] invalid delay range");
        for (bit_index = 0; bit_index < CODE_WIDTH;
             bit_index = bit_index + 1)
            if (mismatch_fraction(bit_index) <= -1.0)
                $fatal(1, "[dtc_physical] bit weight must be positive");
        if (INTRINSIC_DELAY_UI + ACTUAL_RANGE_UI + MAX_GLOBAL_INL_UI >=
            1.0 * (MIN_DIV_RATIO / 2))
            $fatal(1, "[dtc_physical] maximum delay overlaps the next raw edge");
    end
endmodule
