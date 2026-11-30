`timescale 1ps / 1fs

module dsm_frac_dither #(
    parameter integer WIDTH       = 20,
    parameter integer FRAC_WORD   = 256,
    parameter bit     ENABLE      = 0,
    parameter integer DITHER_SEED = 1
) (
    input  logic                   clk,
    input  logic                   rst_n,
    output logic [WIDTH-1:0]       frac_word_out,
    output integer                 dither_lsb_mon
);
    integer random_state;
    integer seed_work;
    integer adjusted_word;

    always_comb begin
        dither_lsb_mon = 0;
        if (ENABLE)
            dither_lsb_mon = random_state[0] ? 1 : -1;
        adjusted_word = FRAC_WORD + dither_lsb_mon;
        frac_word_out = WIDTH'(adjusted_word);
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            seed_work = DITHER_SEED;
            random_state <= $urandom(seed_work);
        end
        else if (ENABLE)
            random_state <= $urandom();
    end

    initial begin
        random_state = DITHER_SEED;
        if (WIDTH < 2 || WIDTH > 30)
            $fatal(1, "[dsm_frac_dither] WIDTH must be in [2,30]");
        if (FRAC_WORD < 0 || FRAC_WORD >= (1 << WIDTH))
            $fatal(1, "[dsm_frac_dither] FRAC_WORD is outside WIDTH bits");
        if (ENABLE && (FRAC_WORD < 1 || FRAC_WORD > (1 << WIDTH) - 2))
            $fatal(1, "[dsm_frac_dither] +/-1 LSB dither requires an interior FRAC_WORD");
    end
endmodule
