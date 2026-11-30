//==============================================================================
// pll_top — Charge-Pump PLL Top Level
//
// Wires together: PFD → CP_LF → VCO → DIV → (feedback to PFD)
//
// All parameters are user-fillable (see doc/pll_interface_spec.md §5).
//==============================================================================

`timescale 1ps / 1fs

module pll_top #(
    //--- CP + Loop Filter (ORDER=2 T-network) ---
    parameter real Icp   = 0.5e-3,
    parameter real R     = 5.0e3,
    parameter real C1    = 100.0e-12,
    parameter real C2    = 10.0e-12,
    parameter real Vinit = 0.0,

    //--- PFD event ordering and causal output delay (ps) ---
    parameter real PFD_RESET_DELAY = 10.0,
    parameter real PFD_COLLECTION_WINDOW = 100.0,
    parameter real PFD_OUTPUT_TRANSPORT_DELAY = 100.0,

    //--- VCO ---
    parameter real Ffree = 1.0e9,
    parameter real Kvco  = 2.0e9,
    parameter bit VCO_PHASE_NOISE_ENABLE = 0,
    parameter string VCO_PHASE_NOISE_MODEL_FILE = "",
    parameter integer VCO_MAX_PHASE_SEGMENTS = 262144,
    parameter real VCO_ROOT_TIME_TOLERANCE_PS = 0.00025,
    parameter integer VCO_MAX_ROOT_ITERATIONS = 24,

    //--- Divider ---
    parameter int NDIV = 1
) (
    input  svmodel_pkg::xbit  Fref,
    output svmodel_pkg::xbit  Fout,
    output svmodel_pkg::xexp Vctrl_mon,  // monitoring/debug
    output real               Icp_mon     // CP net current (A), monitoring
);

    import svmodel_pkg::*;

    //--- internal signals ---
    xbit  UP, DN;       // PFD → CP_LF
    xbit  Fdiv;         // DIV → PFD
    xbit  vco_clk;      // VCO → DIV (internal); also Fout
    xexp  Vctrl;        // CP_LF → VCO
    real  I_int;        // CP_LF → Icp_mon

    //--------------------------------------------------------------------------
    // Instantiate sub-blocks
    //--------------------------------------------------------------------------

    pfd #(
        .RESET_DELAY           ( PFD_RESET_DELAY           ),
        .EDGE_COLLECTION_WINDOW( PFD_COLLECTION_WINDOW     ),
        .OUTPUT_TRANSPORT_DELAY( PFD_OUTPUT_TRANSPORT_DELAY )
    ) u_pfd (
        .Fref ( Fref ),
        .Fdiv ( Fdiv ),
        .UP   ( UP   ),
        .DN   ( DN   )
    );

    cp_lf #(
        .Icp   ( Icp   ),
        .R     ( R     ),
        .C1    ( C1    ),
        .C2    ( C2    ),
        .Vinit ( Vinit )
    ) u_cp_lf (
        .UP    ( UP    ),
        .DN    ( DN    ),
        .Vctrl ( Vctrl ),
        .I_mon ( I_int )
    );

    vco #(
        .Ffree             ( Ffree                   ),
        .Kvco              ( Kvco                    ),
        .PHASE_NOISE_ENABLE( VCO_PHASE_NOISE_ENABLE ),
        .PHASE_NOISE_MODEL_FILE( VCO_PHASE_NOISE_MODEL_FILE ),
        .MAX_PHASE_SEGMENTS( VCO_MAX_PHASE_SEGMENTS ),
        .ROOT_TIME_TOLERANCE_PS( VCO_ROOT_TIME_TOLERANCE_PS ),
        .MAX_ROOT_ITERATIONS( VCO_MAX_ROOT_ITERATIONS )
    ) u_vco (
        .Vctrl ( Vctrl ),
        .Fout  ( vco_clk )
    );

    divider #(
        .N ( NDIV )
    ) u_divider (
        .Fin  ( vco_clk ),
        .Fdiv ( Fdiv    )
    );

    //--- output ---
    assign Fout      = vco_clk;
    assign Vctrl_mon = Vctrl;
    assign Icp_mon   = I_int;

endmodule
