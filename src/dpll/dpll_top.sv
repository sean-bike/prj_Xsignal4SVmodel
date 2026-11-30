`timescale 1ps / 1fs

module dpll_top #(
    parameter real    FNOM_HZ    = 5.0e9,
    parameter integer NDIV       = 16,
    parameter integer KTDC       = 500,
    parameter integer TDC_OUTPUT_BITS = 10,
    parameter real    KDCO_FRAC  = 4.0e-6,
    parameter integer KP         = 32,
    parameter integer KI         = 1,
    parameter integer LOOP_GAIN_DIVISOR = NDIV,
    parameter integer ACC_INIT   = -4096,
    parameter integer CTRL_INIT  = -256,
    parameter integer ACC_MIN    = -10000,
    parameter integer ACC_MAX    =  10000,
    parameter integer CTRL_MIN   = -10000,
    parameter integer CTRL_MAX   =  10000,

    parameter bit     DCO_PHASE_NOISE_ENABLE     = 0,
    parameter string  DCO_PHASE_NOISE_MODEL_FILE = "",
    parameter integer DCO_MAX_PHASE_SEGMENTS     = 262144,

    parameter integer DIVIDER_MODE       = dpll_mode_pkg::DIVIDER_INTEGER,
    parameter integer DSM_WIDTH          = 20,
    parameter integer DSM_ORDER          = 2,
    parameter integer FRAC_WORD          = 0,
    parameter bit     DSM_DITHER_ENABLE  = 0,
    parameter integer DSM_DITHER_SEED    = 1,

    parameter real    DTC_LSB_PS          = 0.0,
    parameter real    DTC_RANGE_UI        = 4.0,
    parameter real    DTC_BIAS_UI         = 2.0,
    parameter real    DTC_FIXED_DELAY_UI  = 1.0,
    parameter bit     DTC_PHYSICAL_MODEL_ENABLE = 0,
    parameter integer DTC_PHYSICAL_CODE_WIDTH = 8,
    parameter real    DTC_PHYSICAL_REQUIRED_RANGE_UI = 2.0,
    parameter real    DTC_PHYSICAL_ACTUAL_RANGE_UI = 2.2,
    parameter real    DTC_PHYSICAL_INTRINSIC_DELAY_UI = 1.0,
    parameter real    DTC_PHYSICAL_GLOBAL_BOW_PEAK_LSB = 0.0,
    parameter real    DTC_PHYSICAL_GLOBAL_SKEW_PEAK_LSB = 0.0,
    parameter [DTC_PHYSICAL_CODE_WIDTH*32-1:0]
        DTC_PHYSICAL_BIT_MISMATCH_PPM = '0,
    parameter integer DTC_GAIN_CAL_LMS_STEP_SHIFT = 4,
    parameter bit     DTC_FATAL_ON_SATURATION = 1
) (
    input  bit                              reset,
    input  bit                              dtc_gain_cal_enable,
    input  svmodel_pkg::xbit                Fref,
    output svmodel_pkg::xbit                Fout,
    output integer                          tdc_code_mon,
    output integer                          tdc_thermometer_count_mon,
    output integer                          integrator_code_mon,
    output integer                          control_code_mon,
    output real                             dco_frequency_mon,
    output integer                          dsm_out_mon,
    output logic                            dsm_clk_mon,
    output svmodel_pkg::xbit                raw_Fdiv_mon,
    output svmodel_pkg::xbit                dtc_Fdiv_mon,
    output svmodel_pkg::xbit                feedback_Fdiv_mon,
    output integer                          div_ratio_used_mon,
    output logic [DSM_WIDTH-1:0]            frac_word_used_mon,
    output bit                              divider_metadata_valid_mon,
    output integer                          dither_lsb_mon,
    output real                             dtc_phase_error_ui_mon,
    output real                             dtc_ideal_delay_ps_mon,
    output real                             dtc_applied_delay_ps_mon,
    output integer                          dtc_delay_code_mon,
    output bit                              dtc_saturation_mon,
    output bit                              dtc_compensation_valid_mon,
    output real                             dtc_variable_delay_ui_mon,
    output real                             dtc_physical_gain_error_mon,
    output real                             dtc_global_inl_lsb_mon,
    output real                             dtc_local_inl_lsb_mon,
    output real                             dtc_total_inl_lsb_mon,
    output real                             dtc_dnl_lsb_mon,
    output bit                              dtc_monotonic_mon,
    output logic [17:0]                     dtc_gain_cal_scale_q_mon,
    output bit                              dtc_gain_cal_update_mon,
    output bit                              dtc_gain_cal_overflow_mon,
    output integer                          dtc_gain_cal_paired_code_mon
);
    import dpll_mode_pkg::*;
    import mmd_ratio_pkg::*;
    import svmodel_pkg::*;

    localparam bit FRACTIONAL_ENABLE = divider_mode_is_fractional(DIVIDER_MODE);
    localparam integer DSM_MIN = FRACTIONAL_ENABLE ? dsm_output_min(DSM_ORDER) : 0;
    localparam integer MIN_DIV_RATIO = NDIV + DSM_MIN;

    bit  tdc_sample_toggle;
    bit  tdc_valid;
    real tdc_error_ps;
    integer div_ratio_next;
    logic [DSM_WIDTH-1:0] frac_word_next;
    bit next_metadata_valid;

    tdc_delay_chain #(
        .FNOM_HZ(FNOM_HZ),
        .KTDC(KTDC),
        .OUTPUT_BITS(TDC_OUTPUT_BITS)
    ) u_tdc (
        .reset(reset),
        .Fref(Fref),
        .Fdiv(feedback_Fdiv_mon),
        .error_code(tdc_code_mon),
        .error_ps(tdc_error_ps),
        .thermometer_count(tdc_thermometer_count_mon),
        .sample_toggle(tdc_sample_toggle),
        .valid(tdc_valid)
    );

    digital_loop_filter #(
        .KP           (KP),
        .KI           (KI),
        .GAIN_DIVISOR (LOOP_GAIN_DIVISOR),
        .ACC_INIT     (ACC_INIT),
        .CTRL_INIT    (CTRL_INIT),
        .ACC_MIN      (ACC_MIN),
        .ACC_MAX      (ACC_MAX),
        .CTRL_MIN     (CTRL_MIN),
        .CTRL_MAX     (CTRL_MAX)
    ) u_loop_filter (
        .reset           (reset),
        .sample_toggle   (tdc_sample_toggle),
        .sample_valid    (tdc_valid),
        .error_code      (tdc_code_mon),
        .integrator_code (integrator_code_mon),
        .control_code    (control_code_mon)
    );

    dco #(
        .FNOM_HZ               (FNOM_HZ),
        .KDCO_FRAC             (KDCO_FRAC),
        .PHASE_NOISE_ENABLE    (DCO_PHASE_NOISE_ENABLE),
        .PHASE_NOISE_MODEL_FILE(DCO_PHASE_NOISE_MODEL_FILE),
        .MAX_PHASE_SEGMENTS    (DCO_MAX_PHASE_SEGMENTS)
    ) u_dco (
        .reset        (reset),
        .control_code (control_code_mon),
        .Fout         (Fout),
        .freq_mon     (dco_frequency_mon)
    );

    fractional_mmd_core #(
        .NDIV              (NDIV),
        .FRAC_WIDTH        (DSM_WIDTH),
        .DSM_ORDER         (DSM_ORDER),
        .FRAC_WORD         (FRAC_WORD),
        .FRACTIONAL_ENABLE (FRACTIONAL_ENABLE),
        .DSM_DITHER_ENABLE (DSM_DITHER_ENABLE),
        .DSM_DITHER_SEED   (DSM_DITHER_SEED)
    ) u_divider (
        .reset                  (reset),
        .Fin                    (Fout),
        .raw_Fdiv               (raw_Fdiv_mon),
        .dsm_out_mon            (dsm_out_mon),
        .dsm_clk_mon            (dsm_clk_mon),
        .div_ratio_used_mon     (div_ratio_used_mon),
        .frac_word_used_mon     (frac_word_used_mon),
        .metadata_valid_mon     (divider_metadata_valid_mon),
        .div_ratio_next_mon     (div_ratio_next),
        .frac_word_next_mon     (frac_word_next),
        .next_metadata_valid_mon(next_metadata_valid),
        .dither_lsb_mon         (dither_lsb_mon)
    );

    generate
        if (DIVIDER_MODE == DIVIDER_DTC_FRAC) begin : gen_dtc
            dtc #(
                .FNOM_HZ             (FNOM_HZ),
                .NDIV                (NDIV),
                .MIN_DIV_RATIO       (MIN_DIV_RATIO),
                .FRAC_WIDTH          (DSM_WIDTH),
                .DTC_LSB_PS          (DTC_LSB_PS),
                .DTC_RANGE_UI        (DTC_RANGE_UI),
                .DTC_BIAS_UI         (DTC_BIAS_UI),
                .DTC_FIXED_DELAY_UI  (DTC_FIXED_DELAY_UI),
                .PHYSICAL_MODEL_ENABLE(DTC_PHYSICAL_MODEL_ENABLE),
                .PHYSICAL_CODE_WIDTH(DTC_PHYSICAL_CODE_WIDTH),
                .PHYSICAL_REQUIRED_RANGE_UI(DTC_PHYSICAL_REQUIRED_RANGE_UI),
                .PHYSICAL_ACTUAL_RANGE_UI(DTC_PHYSICAL_ACTUAL_RANGE_UI),
                .PHYSICAL_INTRINSIC_DELAY_UI(DTC_PHYSICAL_INTRINSIC_DELAY_UI),
                .PHYSICAL_GLOBAL_BOW_PEAK_LSB(DTC_PHYSICAL_GLOBAL_BOW_PEAK_LSB),
                .PHYSICAL_GLOBAL_SKEW_PEAK_LSB(DTC_PHYSICAL_GLOBAL_SKEW_PEAK_LSB),
                .PHYSICAL_BIT_MISMATCH_PPM(DTC_PHYSICAL_BIT_MISMATCH_PPM),
                .GAIN_CAL_LMS_STEP_SHIFT(DTC_GAIN_CAL_LMS_STEP_SHIFT),
                .FATAL_ON_SATURATION (DTC_FATAL_ON_SATURATION)
            ) u_dtc (
                .reset                  (reset),
                .gain_cal_enable        (dtc_gain_cal_enable),
                .tdc_positive           (tdc_valid && tdc_code_mon > 0),
                .tdc_negative           (tdc_valid && tdc_code_mon < 0),
                .raw_Fdiv               (raw_Fdiv_mon),
                .div_ratio_next         (div_ratio_next),
                .frac_word_next         (frac_word_next),
                .next_metadata_valid    (next_metadata_valid),
                .dtc_Fdiv               (dtc_Fdiv_mon),
                .phase_error_ui_mon     (dtc_phase_error_ui_mon),
                .ideal_delay_ps_mon     (dtc_ideal_delay_ps_mon),
                .applied_delay_ps_mon   (dtc_applied_delay_ps_mon),
                .delay_code_mon         (dtc_delay_code_mon),
                .saturation_mon         (dtc_saturation_mon),
                .compensation_valid_mon (dtc_compensation_valid_mon),
                .physical_variable_delay_ui_mon(dtc_variable_delay_ui_mon),
                .physical_gain_error_mon(dtc_physical_gain_error_mon),
                .physical_global_inl_lsb_mon(dtc_global_inl_lsb_mon),
                .physical_local_inl_lsb_mon(dtc_local_inl_lsb_mon),
                .physical_total_inl_lsb_mon(dtc_total_inl_lsb_mon),
                .physical_dnl_lsb_mon(dtc_dnl_lsb_mon),
                .physical_monotonic_mon(dtc_monotonic_mon),
                .gain_cal_scale_q_mon(dtc_gain_cal_scale_q_mon),
                .gain_cal_update_mon(dtc_gain_cal_update_mon),
                .gain_cal_overflow_mon(dtc_gain_cal_overflow_mon),
                .gain_cal_paired_code_mon(dtc_gain_cal_paired_code_mon)
            );
            always @(dtc_Fdiv_mon.value or dtc_Fdiv_mon.t_offset) begin
                feedback_Fdiv_mon.t_offset = dtc_Fdiv_mon.t_offset;
                feedback_Fdiv_mon.value    = dtc_Fdiv_mon.value;
            end
        end else begin : gen_dtc_passthrough
            always @(raw_Fdiv_mon.value or raw_Fdiv_mon.t_offset) begin
                dtc_Fdiv_mon.t_offset = raw_Fdiv_mon.t_offset;
                dtc_Fdiv_mon.value    = raw_Fdiv_mon.value;
                feedback_Fdiv_mon.t_offset = raw_Fdiv_mon.t_offset;
                feedback_Fdiv_mon.value    = raw_Fdiv_mon.value;
            end
            assign dtc_phase_error_ui_mon     = 0.0;
            assign dtc_ideal_delay_ps_mon     = 0.0;
            assign dtc_applied_delay_ps_mon   = 0.0;
            assign dtc_delay_code_mon         = 0;
            assign dtc_saturation_mon         = 1'b0;
            assign dtc_compensation_valid_mon = 1'b0;
            assign dtc_variable_delay_ui_mon  = 0.0;
            assign dtc_physical_gain_error_mon = 0.0;
            assign dtc_global_inl_lsb_mon     = 0.0;
            assign dtc_local_inl_lsb_mon      = 0.0;
            assign dtc_total_inl_lsb_mon      = 0.0;
            assign dtc_dnl_lsb_mon            = 0.0;
            assign dtc_monotonic_mon          = 1'b1;
            assign dtc_gain_cal_scale_q_mon   = 18'd65536;
            assign dtc_gain_cal_update_mon    = 1'b0;
            assign dtc_gain_cal_overflow_mon  = 1'b0;
            assign dtc_gain_cal_paired_code_mon = 0;
        end
    endgenerate

    initial begin
        if (!divider_mode_is_valid(DIVIDER_MODE))
            $fatal(1, "[dpll_top] invalid DIVIDER_MODE");
        if (NDIV < 16)
            $fatal(1, "[dpll_top] NDIV must be at least 16");
        if (LOOP_GAIN_DIVISOR <= 0)
            $fatal(1, "[dpll_top] LOOP_GAIN_DIVISOR must be positive");
        if (FRACTIONAL_ENABLE && (FRAC_WORD < 0 || FRAC_WORD >= (1 << DSM_WIDTH)))
            $fatal(1, "[dpll_top] FRAC_WORD is outside DSM_WIDTH bits");
    end
endmodule
