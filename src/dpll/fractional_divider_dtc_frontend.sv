`timescale 1ps / 1fs

module fractional_divider_dtc_frontend #(
    parameter real    FNOM_HZ             = 5.0e9,
    parameter integer NDIV                = 32,
    parameter integer FRAC_WIDTH          = 20,
    parameter integer DSM_ORDER           = 2,
    parameter integer FRAC_WORD           = 524288,
    parameter bit     DSM_DITHER_ENABLE   = 0,
    parameter integer DSM_DITHER_SEED     = 1,
    parameter real    DTC_LSB_PS          = 0.0,
    parameter real    DTC_RANGE_UI        = 4.0,
    parameter real    DTC_BIAS_UI         = 2.0,
    parameter real    DTC_FIXED_DELAY_UI  = 1.0,
    parameter bit     FATAL_ON_SATURATION = 1
) (
    input  bit                              reset,
    input  svmodel_pkg::xbit                Fin,
    output svmodel_pkg::xbit                raw_Fdiv,
    output svmodel_pkg::xbit                dtc_Fdiv,
    output integer                          dsm_out_mon,
    output logic                            dsm_clk_mon,
    output integer                          div_ratio_used_mon,
    output logic [FRAC_WIDTH-1:0]           frac_word_used_mon,
    output bit                              metadata_valid_mon,
    output integer                          dither_lsb_mon,
    output real                             phase_error_ui_mon,
    output real                             ideal_delay_ps_mon,
    output real                             applied_delay_ps_mon,
    output integer                          delay_code_mon,
    output bit                              saturation_mon,
    output bit                              compensation_valid_mon
);
    import mmd_ratio_pkg::*;

    localparam integer MIN_DIV_RATIO = NDIV + dsm_output_min(DSM_ORDER);
    integer div_ratio_next;
    logic [FRAC_WIDTH-1:0] frac_word_next;
    bit next_metadata_valid;

    fractional_mmd_core #(
        .NDIV              (NDIV),
        .FRAC_WIDTH        (FRAC_WIDTH),
        .DSM_ORDER         (DSM_ORDER),
        .FRAC_WORD         (FRAC_WORD),
        .FRACTIONAL_ENABLE (1'b1),
        .DSM_DITHER_ENABLE (DSM_DITHER_ENABLE),
        .DSM_DITHER_SEED   (DSM_DITHER_SEED)
    ) u_core (
        .reset                  (reset),
        .Fin                    (Fin),
        .raw_Fdiv               (raw_Fdiv),
        .dsm_out_mon            (dsm_out_mon),
        .dsm_clk_mon            (dsm_clk_mon),
        .div_ratio_used_mon     (div_ratio_used_mon),
        .frac_word_used_mon     (frac_word_used_mon),
        .metadata_valid_mon     (metadata_valid_mon),
        .div_ratio_next_mon     (div_ratio_next),
        .frac_word_next_mon     (frac_word_next),
        .next_metadata_valid_mon(next_metadata_valid),
        .dither_lsb_mon         (dither_lsb_mon)
    );

    dtc #(
        .FNOM_HZ             (FNOM_HZ),
        .NDIV                (NDIV),
        .MIN_DIV_RATIO       (MIN_DIV_RATIO),
        .FRAC_WIDTH          (FRAC_WIDTH),
        .DTC_LSB_PS          (DTC_LSB_PS),
        .DTC_RANGE_UI        (DTC_RANGE_UI),
        .DTC_BIAS_UI         (DTC_BIAS_UI),
        .DTC_FIXED_DELAY_UI  (DTC_FIXED_DELAY_UI),
        .FATAL_ON_SATURATION (FATAL_ON_SATURATION)
    ) u_dtc (
        .reset                  (reset),
        .gain_cal_enable        (1'b0),
        .tdc_positive           (1'b0),
        .tdc_negative           (1'b0),
        .raw_Fdiv               (raw_Fdiv),
        .div_ratio_next         (div_ratio_next),
        .frac_word_next         (frac_word_next),
        .next_metadata_valid    (next_metadata_valid),
        .dtc_Fdiv               (dtc_Fdiv),
        .phase_error_ui_mon     (phase_error_ui_mon),
        .ideal_delay_ps_mon     (ideal_delay_ps_mon),
        .applied_delay_ps_mon   (applied_delay_ps_mon),
        .delay_code_mon         (delay_code_mon),
        .saturation_mon         (saturation_mon),
        .compensation_valid_mon (compensation_valid_mon),
        .physical_variable_delay_ui_mon(), .physical_gain_error_mon(),
        .physical_global_inl_lsb_mon(), .physical_local_inl_lsb_mon(),
        .physical_total_inl_lsb_mon(), .physical_dnl_lsb_mon(),
        .physical_monotonic_mon(), .gain_cal_scale_q_mon(),
        .gain_cal_update_mon(), .gain_cal_overflow_mon(),
        .gain_cal_paired_code_mon()
    );
endmodule
