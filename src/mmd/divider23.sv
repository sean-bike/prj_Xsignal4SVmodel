//==============================================================================
// divider23 — /2 /3 dual-modulus prescaler (latch-based, xbit interface)
//
// Based on D:\prj_div\sim\divider23\divider23.v, rewritten with xbit ports.
// P=0 → /2, P=1 → /3. Min is cascade enable from downstream stage.
//==============================================================================

`timescale 1ps / 1fs

module divider23 (
    input  svmodel_pkg::xbit  Fin,
    input  bit                rst_n,
    input  bit                P,
    input  svmodel_pkg::xbit  Min,
    output svmodel_pkg::xbit  Fdiv,
    output svmodel_pkg::xbit  Mout
);

    reg LP1, LN1, LP2, LN2;

    // LP1/LP2: high-level transparent D latches (transparent when Fin=1)
    always @(*) begin
        if (!rst_n) begin
            LP1 = 1'b0;
            LP2 = 1'b1;
        end else if (Fin.value) begin
            LP1 = ~(LN1 | LN2);
            LP2 = LN1 & Min.value;
        end
    end

    // LN1/LN2: low-level transparent D latches (transparent when Fin=0)
    always @(*) begin
        if (!rst_n) begin
            LN1 = 1'b1;
            LN2 = 1'b1;
        end else if (!Fin.value) begin
            LN1 = LP1;
            LN2 = LP2 & P;
        end
    end

    // Publish the data-supplemented edge atomically.  A receiver is allowed to
    // sample t_offset in the same active region as the value transition, so
    // t_offset must be written before value is allowed to change.
    always @(LN1 or LP2 or Fin.t_offset) begin
        Fdiv.t_offset = Fin.t_offset;
        Mout.t_offset = Fin.t_offset;
        Fdiv.value    = LN1;
        Mout.value    = LP2;
    end

    initial begin
        Fdiv.value    = 1'b0;
        Mout.value    = 1'b1;
        Fdiv.t_offset = 0.0;
        Mout.t_offset = 0.0;
    end

endmodule
