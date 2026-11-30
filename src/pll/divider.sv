//==============================================================================
// divider — Frequency Divider (÷N)
//
// Counts input clock cycles (rising edges) and produces a divided output.
// Toggles the output every N input cycles (= N rising edges for 50%-duty).
// For even N, this simplifies to N/2 rising edges per toggle.
//
// Example: VCO = 4 GHz, N = 40
//   → one VCO cycle = 250 ps (rising edge every 250 ps)
//   → toggle every N/2 = 20 edges = 5000 ps (output half-period)
//   → output period = 10000 ps → Fdiv = 100 MHz = VCO/40  ✓
//==============================================================================

`timescale 1ps / 1fs

module divider #(
    parameter int  N         = 16,    // divide ratio (must be even)
    parameter real T_DELAY   = 50.0   // propagation delay (ps)
) (
    input  svmodel_pkg::xbit  Fin,
    output svmodel_pkg::xbit  Fdiv
);

    // One physical ps in this module's timeunit; independent of its declaration.
    localparam real PS_IN_TIMEUNIT = 1s / 1.0e12;

    import svmodel_pkg::*;

    int edge_cnt;
    bit fdiv_val;

    initial begin
        edge_cnt = 0;
        fdiv_val = 0;
        Fdiv.value    <= 0;
        Fdiv.t_offset <= 0.0;
    end

    // Count rising edges of Fin.  A 50%-duty VCO has one rising edge
    // per full cycle.  To divide by N, toggle after N/2 edges.
    always @(posedge Fin.value) begin
        edge_cnt <= edge_cnt + 1;

        if (edge_cnt >= N / 2 - 1) begin
            edge_cnt <= 0;
            fdiv_val <= ~fdiv_val;
            #(T_DELAY * PS_IN_TIMEUNIT);                         // propagation delay
            Fdiv.value    <= fdiv_val;
            Fdiv.t_offset <= Fin.t_offset;      // propagate precise timing
        end
    end

endmodule
