//==============================================================================
// Mixed-DPLL top level:
//   TDC -> digital loop filter -> DSM -> DAC+RC -> hybrid DCO -> divider
//
// The digital loop filter produces an integer control word (unchanged).
// A second-order DSM converts it to a 1-bit stream with shaped quantization
// noise; the DAC + first-order RC filter turns the bit stream into a
// continuous analog Vctrl (xexp); the hybrid DCO is an analog-input
// oscillator whose frequency follows Vctrl continuously.
//==============================================================================

`timescale 1ps / 1fs

module mixed_dpll_top #(
    //--- digital loop (unchanged) ---
    parameter real    FREF_HZ    = 312.5e6,
    parameter real    FNOM_HZ    = 5.0e9,
    parameter integer NDIV       = 16,
    parameter integer KTDC       = 500,
    parameter integer TDC_OUTPUT_BITS = 10,
    parameter integer KP         = 32,
    parameter integer KI         = 1,
    parameter integer ACC_INIT   = -4096,
    parameter integer CTRL_INIT  = -256,
    parameter integer ACC_MIN    = -10000,
    parameter integer ACC_MAX    =  10000,
    parameter integer CTRL_MIN   = -10000,
    parameter integer CTRL_MAX   =  10000,

    //--- DSM / DAC / RC control path ---
    parameter real    CTRL_FULL_SCALE = 10000.0,
    parameter integer DSM_Q_LEVELS    = 8,       // 4-bit full-scale
    parameter real    RC_R_OHM        = 2.0e3,
    parameter real    RC_C_F          = 5.0e-12,
    parameter real    DAC_V_FULL_V    = 1.0,     // DAC full-scale voltage

    //--- hybrid DCO ---
    parameter real    KVCO_HZ_PER_V   = 2.0e8,
    parameter bit     DCO_PHASE_NOISE_ENABLE     = 0,
    parameter string  DCO_PHASE_NOISE_MODEL_FILE = "",
    parameter integer DCO_MAX_PHASE_SEGMENTS     = 262144,
    parameter real    DCO_ROOT_TIME_TOLERANCE_PS = 0.00025,
    parameter integer DCO_MAX_ROOT_ITERATIONS    = 24
) (
    input  bit                 reset,
    input  svmodel_pkg::xbit  Fref,
    output svmodel_pkg::xbit  Fout,
    output integer             tdc_code_mon,
    output integer             tdc_thermometer_count_mon,
    output integer             control_code_mon,
    output integer             dsm_code_mon,
    output svmodel_pkg::xexp  Vctrl_mon,
    output real                dco_frequency_mon
);

    svmodel_pkg::xbit feedback_clock;
    bit               tdc_sample_toggle;
    bit               tdc_valid;
    real              tdc_error_ps;
    integer           control_code;
    integer           dsm_code;
    svmodel_pkg::xexp Vctrl;

    //--- MMD divider signals ---
    localparam bit MMD_RANGE =
        mmd_ratio_pkg::select_mmd_range(NDIV, NDIV);
    localparam bit [6:0] MMD_PIN =
        mmd_ratio_pkg::encode_ratio(NDIV, MMD_RANGE);

    //--- TDC ---
    tdc_delay_chain #(
        .FNOM_HZ     (FNOM_HZ),
        .KTDC        (KTDC),
        .OUTPUT_BITS (TDC_OUTPUT_BITS)
    ) u_tdc (
        .reset         (reset),
        .Fref          (Fref),
        .Fdiv          (feedback_clock),
        .error_code    (tdc_code_mon),
        .error_ps      (tdc_error_ps),
        .thermometer_count(tdc_thermometer_count_mon),
        .sample_toggle (tdc_sample_toggle),
        .valid         (tdc_valid)
    );

    //--- digital loop filter (unchanged) ---
    digital_loop_filter #(
        .KP        (KP),
        .KI        (KI),
        .GAIN_DIVISOR (NDIV),
        .ACC_INIT  (ACC_INIT),
        .CTRL_INIT (CTRL_INIT),
        .ACC_MIN   (ACC_MIN),
        .ACC_MAX   (ACC_MAX),
        .CTRL_MIN  (CTRL_MIN),
        .CTRL_MAX  (CTRL_MAX)
    ) u_loop_filter (
        .reset           (reset),
        .sample_toggle   (tdc_sample_toggle),
        .sample_valid    (tdc_valid),
        .error_code      (tdc_code_mon),
        .integrator_code (),
        .control_code    (control_code)
    );

    //--- DSM (second order, 4-bit output) ---
    dsm #(
        .CTRL_FULL_SCALE (CTRL_FULL_SCALE),
        .Q_LEVELS        (DSM_Q_LEVELS)
    ) u_dsm (
        .reset         (reset),
        .sample_toggle (tdc_sample_toggle),
        .control_code  (control_code),
        .dsm_code      (dsm_code),
        .code_norm_mon ()
    );

    //--- DAC + first-order RC ---
    dac_rc #(
        .R        (RC_R_OHM),
        .C        (RC_C_F),
        .V_FULL   (DAC_V_FULL_V),
        .Q_LEVELS (DSM_Q_LEVELS)
    ) u_dac_rc (
        .reset    (reset),
        .dsm_code (dsm_code),
        .Vctrl    (Vctrl)
    );

    //--- hybrid DCO (analog input) ---
    hybrid_dco #(
        .FNOM_HZ           (FNOM_HZ),
        .KVCO_HZ_PER_V     (KVCO_HZ_PER_V),
        .PHASE_NOISE_ENABLE(DCO_PHASE_NOISE_ENABLE),
        .PHASE_NOISE_MODEL_FILE(DCO_PHASE_NOISE_MODEL_FILE),
        .MAX_PHASE_SEGMENTS(DCO_MAX_PHASE_SEGMENTS),
        .ROOT_TIME_TOLERANCE_PS(DCO_ROOT_TIME_TOLERANCE_PS),
        .MAX_ROOT_ITERATIONS(DCO_MAX_ROOT_ITERATIONS)
    ) u_dco (
        .reset    (reset),
        .Vctrl    (Vctrl),
        .Fout     (Fout),
        .freq_mon (dco_frequency_mon)
    );

    mmd_extended #(
        .RESET_P (MMD_PIN)
    ) u_divider (
        .Fin     (Fout),
        .rst_n   (~reset),
        .P_in    (MMD_PIN),
        .range   (MMD_RANGE),
        .Fdiv    (feedback_clock),
        .dsm_clk (),             // unused in mixed_dpll_top
        .div_ratio_used (),
        .ratio_valid    ()
    );

    //--- monitoring ---
    assign control_code_mon = control_code;
    assign dsm_code_mon     = dsm_code;
    assign Vctrl_mon        = Vctrl;

    initial begin
        if (NDIV < 16)
            $fatal(1, "[mixed_dpll_top] NDIV must be >= 16 for mmd_extended");
        if (FNOM_HZ / NDIV != FREF_HZ)
            $display("[mixed_dpll_top] NOTE: FNOM_HZ/NDIV differs from FREF_HZ");
    end

endmodule
