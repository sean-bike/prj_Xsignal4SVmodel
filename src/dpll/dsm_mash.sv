//==============================================================================
// dsm_mash — MASH Delta-Sigma Modulator (synthesizable)
//
// Configurable order:
//   ORDER=1  MASH 1   : NTF = (1 - z^-1),         output ∈ {0, 1}
//   ORDER=2  MASH 1-1 : NTF = (1 - z^-1)^2,       output ∈ {-1, 0, 1, 2}
//
// Data format:
//   frac_word : WIDTH-bit unsigned, represents [0, 1-2^{-WIDTH}]
//   dsm_out   : integer stream, time-average = frac_word / 2^WIDTH
//
// Architecture (ORDER=2):
//   Stage 1 accumulator  → e1 (overflow bit), residue → Stage 2
//   Stage 2 accumulator  → e2 (overflow bit)
//   Output: e1 + e2 - e2_prev   (error cancellation)
//==============================================================================

`timescale 1ps / 1fs

module dsm_mash #(
    parameter int WIDTH = 12,        // fractional word bit-width
    parameter int ORDER = 2          // 1 or 2
) (
    input  logic                clk,
    input  logic                rst_n,       // active-low reset
    input  logic [WIDTH-1:0]    frac_word,
    output integer              dsm_out,
    output logic [WIDTH-1:0]    frac_word_used,
    output logic                sample_valid
);

    //--------------------------------------------------------------------------
    // Stage 1 — first-order ΣΔ
    //--------------------------------------------------------------------------
    logic [WIDTH-1:0] acc1;
    logic [WIDTH:0]   sum1;            // combinational: acc1 + frac_word
    logic             e1;              // overflow bit (stage 1 quantizer)
    logic [WIDTH-1:0] residue1;        // residue fed to stage 2

    always_comb begin
        sum1              = {1'b0, acc1} + {1'b0, frac_word};
        e1                = sum1[WIDTH];
        residue1          = sum1[WIDTH-1:0];
    end

    //--------------------------------------------------------------------------
    // Stage 2 — second first-order ΣΔ (ORDER=2 only)
    //--------------------------------------------------------------------------
    logic [WIDTH-1:0] acc2;
    logic [WIDTH:0]   sum2;
    logic             e2;
    logic             e2_prev;         // e2[n-1] for error cancellation

    always_comb begin
        sum2              = {1'b0, acc2} + {1'b0, residue1};
        e2                = sum2[WIDTH];
    end

    //--------------------------------------------------------------------------
    // Error cancellation output
    //--------------------------------------------------------------------------
    wire signed [2:0] dsm_out_2nd = {1'b0, e1} + {1'b0, e2} - {1'b0, e2_prev};

    //--------------------------------------------------------------------------
    // Register update
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            acc1    <= 0;
            acc2    <= 0;
            e2_prev <= 1'b0;
            dsm_out <= 0;
            frac_word_used <= '0;
            sample_valid <= 1'b0;
        end else begin
            frac_word_used <= frac_word;
            sample_valid <= 1'b1;
            acc1 <= sum1[WIDTH-1:0];
            if (ORDER >= 2) begin
                acc2 <= sum2[WIDTH-1:0];
                e2_prev          <= e2;
                dsm_out          <= 32'(signed'(dsm_out_2nd));
            end else begin
                dsm_out <= 32'(e1);
            end
        end
    end

    //--------------------------------------------------------------------------
    // Sanity checks
    //--------------------------------------------------------------------------
    initial begin
        if (WIDTH < 2)
            $fatal(1, "[dsm_mash] WIDTH must be >= 2");
        if (ORDER != 1 && ORDER != 2)
            $fatal(1, "[dsm_mash] ORDER must be 1 or 2");
    end

endmodule
