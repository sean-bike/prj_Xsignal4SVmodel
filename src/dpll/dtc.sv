//==============================================================================
// DTC controller, delayed-output reload register and selectable delay element.
//==============================================================================

`timescale 1ps / 1fs

module dtc #(
    parameter real    FNOM_HZ             = 5.0e9,
    parameter integer NDIV                = 32,
    parameter integer MIN_DIV_RATIO       = NDIV,
    parameter integer FRAC_WIDTH          = 20,
    parameter real    DTC_LSB_PS          = 0.0,
    parameter real    DTC_RANGE_UI        = 4.0,
    parameter real    DTC_BIAS_UI         = 2.0,
    parameter real    DTC_FIXED_DELAY_UI  = 1.0,
    parameter bit     PHYSICAL_MODEL_ENABLE = 0,
    parameter integer PHYSICAL_CODE_WIDTH = 8,
    parameter real    PHYSICAL_REQUIRED_RANGE_UI = 2.0,
    parameter real    PHYSICAL_ACTUAL_RANGE_UI = 2.2,
    parameter real    PHYSICAL_INTRINSIC_DELAY_UI = 1.0,
    parameter real    PHYSICAL_GLOBAL_BOW_PEAK_LSB = 0.0,
    parameter real    PHYSICAL_GLOBAL_SKEW_PEAK_LSB = 0.0,
    parameter [PHYSICAL_CODE_WIDTH*32-1:0] PHYSICAL_BIT_MISMATCH_PPM = '0,
    parameter integer GAIN_CAL_LMS_STEP_SHIFT = 4,
    parameter bit     FATAL_ON_SATURATION = 1
) (
    input  bit                              reset,
    input  bit                              gain_cal_enable,
    input  bit                              tdc_positive,
    input  bit                              tdc_negative,
    input  svmodel_pkg::xbit                raw_Fdiv,
    input  integer                          div_ratio_next,
    input  logic [FRAC_WIDTH-1:0]           frac_word_next,
    input  bit                              next_metadata_valid,
    output svmodel_pkg::xbit                dtc_Fdiv,
    output real                             phase_error_ui_mon,
    output real                             ideal_delay_ps_mon,
    output real                             applied_delay_ps_mon,
    output integer                          delay_code_mon,
    output bit                              saturation_mon,
    output bit                              compensation_valid_mon,
    output real                             physical_variable_delay_ui_mon,
    output real                             physical_gain_error_mon,
    output real                             physical_global_inl_lsb_mon,
    output real                             physical_local_inl_lsb_mon,
    output real                             physical_total_inl_lsb_mon,
    output real                             physical_dnl_lsb_mon,
    output bit                              physical_monotonic_mon,
    output logic [17:0]                     gain_cal_scale_q_mon,
    output bit                              gain_cal_update_mon,
    output bit                              gain_cal_overflow_mon,
    output integer                          gain_cal_paired_code_mon
);

    // One physical ps in this module's timeunit; independent of its declaration.
    localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;
    localparam real UI_NOM_PS = 1.0e12 / FNOM_HZ;
    localparam longint signed FRAC_SCALE = 64'sd1 << FRAC_WIDTH;
    localparam real CONTROL_RANGE_UI = PHYSICAL_MODEL_ENABLE ?
        PHYSICAL_REQUIRED_RANGE_UI : DTC_RANGE_UI;
    localparam real CONTROL_BIAS_UI = PHYSICAL_MODEL_ENABLE ?
        PHYSICAL_REQUIRED_RANGE_UI / 2.0 : DTC_BIAS_UI;
    localparam longint signed DTC_BIAS_CODE = longint'(
        $floor(CONTROL_BIAS_UI * FRAC_SCALE + 0.5));
    localparam longint signed DTC_RANGE_CODE = longint'(
        $floor(CONTROL_RANGE_UI * FRAC_SCALE + 0.5));
    localparam longint unsigned PHYSICAL_MAX_CODE =
        (64'd1 << PHYSICAL_CODE_WIDTH) - 1;

    wire signed [63:0] control_phase_error_num;
    wire signed [63:0] control_ideal_delay_word;
    wire        [63:0] control_delay_word;
    wire               control_saturation;
    wire               control_valid;
    longint signed reload_phase_error_num;
    longint signed reload_ideal_delay_word;
    longint unsigned reload_delay_word;
    bit reload_saturation;
    bit reload_valid;

    dtc_controller #(
        .NDIV       (NDIV),
        .FRAC_WIDTH (FRAC_WIDTH),
        .BIAS_CODE  (DTC_BIAS_CODE),
        .RANGE_CODE (DTC_RANGE_CODE)
    ) u_controller (
        .clk               (raw_Fdiv.value),
        .reset             (reset),
        .enable            (next_metadata_valid),
        .div_ratio_used    (div_ratio_next),
        .frac_word_used    (frac_word_next),
        .phase_error_num   (control_phase_error_num),
        .ideal_delay_word  (control_ideal_delay_word),
        .delay_word        (control_delay_word),
        .saturation        (control_saturation),
        .valid             (control_valid)
    );

    // The controller computes one interval ahead. The delayed rising edge
    // reloads that result, guaranteeing setup/hold margin for the next raw edge.
    always @(posedge dtc_Fdiv.value or posedge reset) begin
        if (reset) begin
            reload_phase_error_num <= 0;
            reload_ideal_delay_word <= DTC_BIAS_CODE;
            reload_delay_word <= DTC_BIAS_CODE;
            reload_saturation <= 1'b0;
            reload_valid <= 1'b0;
        end else if (control_valid) begin
            reload_phase_error_num <= control_phase_error_num;
            reload_ideal_delay_word <= control_ideal_delay_word;
            reload_delay_word <= control_delay_word;
            reload_saturation <= control_saturation;
            reload_valid <= 1'b1;
            if (control_saturation && FATAL_ON_SATURATION)
                $fatal(1, "[dtc] delay saturation in reload control word");
        end
    end

    generate
        if (PHYSICAL_MODEL_ENABLE) begin : gen_physical
            logic [PHYSICAL_CODE_WIDTH-1:0] physical_delay_code;
            logic [63:0] calibrated_delay_word;
            logic signed [63:0] paired_code_internal;
            longint unsigned scaled_delay_code;
            integer physical_delay_code_mon_internal;
            real physical_applied_delay_ps;
            real physical_variable_delay_ui;
            real physical_gain_error;
            real physical_global_inl_lsb;
            real physical_local_inl_lsb;
            real physical_total_inl_lsb;
            real physical_dnl_lsb;
            bit physical_monotonic;

            always @* begin
                scaled_delay_code = 0;
                if (calibrated_delay_word >= DTC_RANGE_CODE) begin
                    physical_delay_code = PHYSICAL_MAX_CODE;
                end else begin
                    scaled_delay_code =
                        calibrated_delay_word * PHYSICAL_MAX_CODE +
                        DTC_RANGE_CODE / 2;
                    physical_delay_code =
                        scaled_delay_code / DTC_RANGE_CODE;
                end
            end

            dtc_gain_calibrator #(
                .CODE_WIDTH(PHYSICAL_CODE_WIDTH),
                .LMS_STEP_SHIFT(GAIN_CAL_LMS_STEP_SHIFT),
                .RANGE_WORD(DTC_RANGE_CODE),
                .BIAS_WORD(DTC_BIAS_CODE)
            ) u_gain_calibrator (
                .clk(raw_Fdiv.value),
                .reset(reset),
                .cal_enable(gain_cal_enable),
                .tdc_positive(tdc_positive),
                .tdc_negative(tdc_negative),
                .raw_word(reload_delay_word),
                .calibrated_word(calibrated_delay_word),
                .scale_q(gain_cal_scale_q_mon),
                .update(gain_cal_update_mon),
                .overflow(gain_cal_overflow_mon),
                .paired_code(paired_code_internal)
            );

            dtc_physical #(
                .FNOM_HZ(FNOM_HZ),
                .CODE_WIDTH(PHYSICAL_CODE_WIDTH),
                .REQUIRED_RANGE_UI(PHYSICAL_REQUIRED_RANGE_UI),
                .ACTUAL_RANGE_UI(PHYSICAL_ACTUAL_RANGE_UI),
                .INTRINSIC_DELAY_UI(PHYSICAL_INTRINSIC_DELAY_UI),
                .GLOBAL_BOW_PEAK_LSB(PHYSICAL_GLOBAL_BOW_PEAK_LSB),
                .GLOBAL_SKEW_PEAK_LSB(PHYSICAL_GLOBAL_SKEW_PEAK_LSB),
                .BIT_MISMATCH_PPM(PHYSICAL_BIT_MISMATCH_PPM),
                .MIN_DIV_RATIO(MIN_DIV_RATIO)
            ) u_delay_element (
                .reset(reset),
                .raw_Fdiv(raw_Fdiv),
                .delay_code(physical_delay_code),
                .dtc_Fdiv(dtc_Fdiv),
                .delay_code_mon(physical_delay_code_mon_internal),
                .applied_delay_ps_mon(physical_applied_delay_ps),
                .variable_delay_ui_mon(physical_variable_delay_ui),
                .gain_error_mon(physical_gain_error),
                .global_inl_lsb_mon(physical_global_inl_lsb),
                .local_inl_lsb_mon(physical_local_inl_lsb),
                .total_inl_lsb_mon(physical_total_inl_lsb),
                .dnl_lsb_mon(physical_dnl_lsb),
                .monotonic_mon(physical_monotonic)
            );

            always @(posedge raw_Fdiv.value or posedge reset) begin
                if (reset) begin
                    phase_error_ui_mon = 0.0;
                    ideal_delay_ps_mon =
                        (PHYSICAL_INTRINSIC_DELAY_UI + CONTROL_BIAS_UI) *
                        UI_NOM_PS;
                    saturation_mon = 1'b0;
                    compensation_valid_mon = 1'b0;
                end else begin
                    phase_error_ui_mon =
                        1.0 * reload_phase_error_num / FRAC_SCALE;
                    ideal_delay_ps_mon =
                        (PHYSICAL_INTRINSIC_DELAY_UI +
                         1.0 * reload_ideal_delay_word / FRAC_SCALE) *
                        UI_NOM_PS;
                    saturation_mon = reload_saturation;
                    compensation_valid_mon = reload_valid;
                end
            end

            always @* begin
                applied_delay_ps_mon = physical_applied_delay_ps;
                delay_code_mon = physical_delay_code_mon_internal;
                physical_variable_delay_ui_mon = physical_variable_delay_ui;
                physical_gain_error_mon = physical_gain_error;
                physical_global_inl_lsb_mon = physical_global_inl_lsb;
                physical_local_inl_lsb_mon = physical_local_inl_lsb;
                physical_total_inl_lsb_mon = physical_total_inl_lsb;
                physical_dnl_lsb_mon = physical_dnl_lsb;
                physical_monotonic_mon = physical_monotonic;
                gain_cal_paired_code_mon = paired_code_internal;
            end
        end else begin : gen_ideal
            real held_delay_ps;
            real last_target_time_ps;
            integer reset_epoch;

            task automatic initialize_state;
                begin
                    phase_error_ui_mon = 0.0;
                    ideal_delay_ps_mon =
                        (DTC_FIXED_DELAY_UI + CONTROL_BIAS_UI) * UI_NOM_PS;
                    held_delay_ps = ideal_delay_ps_mon;
                    applied_delay_ps_mon = held_delay_ps;
                    delay_code_mon = 0;
                    saturation_mon = 1'b0;
                    compensation_valid_mon = 1'b0;
                    physical_variable_delay_ui_mon = 0.0;
                    physical_gain_error_mon = 0.0;
                    physical_global_inl_lsb_mon = 0.0;
                    physical_local_inl_lsb_mon = 0.0;
                    physical_total_inl_lsb_mon = 0.0;
                    physical_dnl_lsb_mon = 0.0;
                    physical_monotonic_mon = 1'b1;
                    gain_cal_scale_q_mon = 18'd65536;
                    gain_cal_update_mon = 1'b0;
                    gain_cal_overflow_mon = 1'b0;
                    gain_cal_paired_code_mon = 0;
                    last_target_time_ps = -1.0;
                    dtc_Fdiv.t_offset = 0.0;
                    dtc_Fdiv.value = 1'b0;
                end
            endtask

            function automatic real quantize_delay(input real delay_ps);
                real code_real;
                begin
                    if (DTC_LSB_PS <= 0.0)
                        return delay_ps;
                    code_real = $floor(delay_ps / DTC_LSB_PS + 0.5);
                    return code_real * DTC_LSB_PS;
                end
            endfunction

            always @(raw_Fdiv.value) begin : transport_edge
                real target_time_ps;
                real wait_ps;
                real programmable_delay_ps;
                real quantized_delay_ps;
                bit captured_value;
                integer captured_epoch;

                if (!reset) begin
                    if (raw_Fdiv.value) begin
                        phase_error_ui_mon =
                            1.0 * reload_phase_error_num / FRAC_SCALE;
                        ideal_delay_ps_mon = DTC_FIXED_DELAY_UI * UI_NOM_PS +
                            1.0 * reload_ideal_delay_word /
                            FRAC_SCALE * UI_NOM_PS;
                        programmable_delay_ps =
                            1.0 * reload_delay_word /
                            FRAC_SCALE * UI_NOM_PS;
                        quantized_delay_ps = quantize_delay(
                            programmable_delay_ps);
                        if (quantized_delay_ps < 0.0)
                            quantized_delay_ps = 0.0;
                        if (quantized_delay_ps >
                            CONTROL_RANGE_UI * UI_NOM_PS)
                            quantized_delay_ps =
                                CONTROL_RANGE_UI * UI_NOM_PS;
                        held_delay_ps = DTC_FIXED_DELAY_UI * UI_NOM_PS +
                                        quantized_delay_ps;
                        applied_delay_ps_mon = held_delay_ps;
                        saturation_mon = reload_saturation;
                        compensation_valid_mon = reload_valid;
                        if (DTC_LSB_PS > 0.0)
                            delay_code_mon = $rtoi($floor(
                                quantized_delay_ps / DTC_LSB_PS + 0.5));
                        else
                            delay_code_mon = 0;
                    end

                    target_time_ps = ($realtime / PS_IN_TIMEUNIT) + raw_Fdiv.t_offset +
                                     held_delay_ps;
                    captured_value = raw_Fdiv.value;
                    captured_epoch = reset_epoch;
                    if (last_target_time_ps >= 0.0 &&
                        target_time_ps <= last_target_time_ps)
                        $fatal(1, "[dtc] non-monotonic output edge");
                    last_target_time_ps = target_time_ps;
                    wait_ps = target_time_ps - ($realtime / PS_IN_TIMEUNIT);
                    if (wait_ps < 0.0)
                        $fatal(1, "[dtc] non-causal edge schedule");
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

            initial begin
                reset_epoch = 0;
                initialize_state();
            end
        end
    endgenerate

    initial begin
        if (FNOM_HZ <= 0.0 || NDIV < 1 || MIN_DIV_RATIO < 2)
            $fatal(1, "[dtc] invalid frequency or divider ratio");
        if (FRAC_WIDTH < 2 || FRAC_WIDTH > 30)
            $fatal(1, "[dtc] FRAC_WIDTH must be in [2,30]");
        if (CONTROL_RANGE_UI <= 0.0)
            $fatal(1, "[dtc] control range must be positive");
        if (!PHYSICAL_MODEL_ENABLE &&
            (DTC_FIXED_DELAY_UI < 0.0 ||
             DTC_FIXED_DELAY_UI + DTC_RANGE_UI >=
             1.0 * (MIN_DIV_RATIO / 2)))
            $fatal(1, "[dtc] ideal delay range overlaps the next raw edge");
        if (!PHYSICAL_MODEL_ENABLE &&
            (DTC_BIAS_UI < 0.0 || DTC_BIAS_UI > DTC_RANGE_UI))
            $fatal(1, "[dtc] DTC_BIAS_UI must lie inside the delay range");
        if (DTC_LSB_PS < 0.0)
            $fatal(1, "[dtc] DTC_LSB_PS cannot be negative");
    end
endmodule
