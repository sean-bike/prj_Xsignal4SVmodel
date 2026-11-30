//==============================================================================
// mmd_extended — 6-stage multi-modulus divider with range MUX (xbit interface)
//
// Based on D:\prj_div\sim\mmd_extended\mmd_extended.v, rewritten with xbit.
// 6 cascaded divider23 stages. P register sampled on Fdiv rising edge.
// range selects output: 0→M3 (4~5 stages), 1→M4 (5~6 stages).
// dsm_clk follows Fdiv.value for DSM sampling.
//==============================================================================

`timescale 1ps / 1fs

module mmd_extended #(
    parameter bit [6:0] RESET_P = 7'd32
) (
    input  svmodel_pkg::xbit  Fin,
    input  bit                rst_n,
    input  bit [6:0]          P_in,
    input  bit                range,
    output svmodel_pkg::xbit  Fdiv,
    output bit                dsm_clk,
    output integer            div_ratio_used,
    output bit                ratio_valid
);

    import svmodel_pkg::*;
    import mmd_ratio_pkg::*;

    xbit F1, F2, F3, F4, F5, F6;
    xbit M0, M1, M2, M3, M4, M5;

    logic [6:0] P = RESET_P;
    wire R5 = rst_n & (P[5] | P[6]);
    wire R6 = rst_n & P[6];

    // Constant Min for last stage (always active)
    xbit MIN_ONE;
    assign MIN_ONE.value    = 1'b1;
    assign MIN_ONE.t_offset = 0.0;

    always_comb begin
        div_ratio_used = decode_ratio(P, range);
    end

    // P register: the old value describes the interval ending at this edge;
    // P_in is captured for the following complete divider interval.
    always @(posedge Fdiv.value or negedge rst_n) begin
        if (!rst_n) begin
            P           <= RESET_P;
            ratio_valid <= 1'b0;
        end else begin
            P           <= P_in;
            ratio_valid <= 1'b1;
        end
    end

    // 6-stage cascade
    divider23 u_div1 (.Fin(Fin), .rst_n(rst_n), .P(P[0]), .Min(M1),    .Fdiv(F1), .Mout(M0));
    divider23 u_div2 (.Fin(F1),  .rst_n(rst_n), .P(P[1]), .Min(M2),    .Fdiv(F2), .Mout(M1));
    divider23 u_div3 (.Fin(F2),  .rst_n(rst_n), .P(P[2]), .Min(M3),    .Fdiv(F3), .Mout(M2));
    divider23 u_div4 (.Fin(F3),  .rst_n(rst_n), .P(P[3]), .Min(M4),    .Fdiv(F4), .Mout(M3));
    divider23 u_div5 (.Fin(F4),  .rst_n(R5),    .P(P[4]), .Min(M5),    .Fdiv(F5), .Mout(M4));
    divider23 u_div6 (.Fin(F5),  .rst_n(R6),    .P(P[5]), .Min(MIN_ONE), .Fdiv(F6), .Mout(M5));

    // Output MUX.  Publish t_offset before value so a same-delta TDC sample
    // cannot observe the preceding edge's offset.
    always @(M3.value or M4.value or M3.t_offset or M4.t_offset or range) begin
        Fdiv.t_offset = range ? M4.t_offset : M3.t_offset;
        Fdiv.value    = range ? M4.value    : M3.value;
    end

    // dsm_clk follows Fdiv value
    assign dsm_clk = Fdiv.value;

    initial begin
        ratio_valid       = 1'b0;
        Fdiv.value        = 1'b0;
        Fdiv.t_offset = 0.0;
    end

endmodule
