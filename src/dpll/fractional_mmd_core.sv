`timescale 1ps / 1fs

module fractional_mmd_core #(
    parameter integer NDIV                = 32,
    parameter integer FRAC_WIDTH          = 20,
    parameter integer DSM_ORDER           = 2,
    parameter integer FRAC_WORD           = 0,
    parameter bit     FRACTIONAL_ENABLE   = 1,
    parameter bit     DSM_DITHER_ENABLE   = 0,
    parameter integer DSM_DITHER_SEED     = 1
) (
    input  bit                              reset,
    input  svmodel_pkg::xbit                Fin,
    output svmodel_pkg::xbit                raw_Fdiv,
    output integer                          dsm_out_mon,
    output logic                            dsm_clk_mon,
    output integer                          div_ratio_used_mon,
    output logic [FRAC_WIDTH-1:0]           frac_word_used_mon,
    output bit                              metadata_valid_mon,
    output integer                          div_ratio_next_mon,
    output logic [FRAC_WIDTH-1:0]           frac_word_next_mon,
    output bit                              next_metadata_valid_mon,
    output integer                          dither_lsb_mon
);
    import mmd_ratio_pkg::*;

    localparam integer DSM_MIN = FRACTIONAL_ENABLE ? dsm_output_min(DSM_ORDER) : 0;
    localparam integer DSM_MAX = FRACTIONAL_ENABLE ? dsm_output_max(DSM_ORDER) : 0;
    localparam bit MMD_RANGE = select_mmd_range(NDIV + DSM_MIN, NDIV + DSM_MAX);
    localparam bit [6:0] RESET_P = encode_ratio(NDIV, MMD_RANGE);

    logic [FRAC_WIDTH-1:0] dithered_frac_word;
    logic [FRAC_WIDTH-1:0] dsm_frac_word_used;
    logic [FRAC_WIDTH-1:0] active_frac_tag;
    logic                  dsm_sample_valid;
    bit                    active_tag_valid;
    bit                    mmd_ratio_valid;
    bit [6:0]              mmd_pin;
    integer                dsm_out_int;
    integer                ratio_command;
    integer                ratio_used_int;

    dsm_frac_dither #(
        .WIDTH       (FRAC_WIDTH),
        .FRAC_WORD   (FRAC_WORD),
        .ENABLE      (FRACTIONAL_ENABLE && DSM_DITHER_ENABLE),
        .DITHER_SEED (DSM_DITHER_SEED)
    ) u_dither (
        .clk            (dsm_clk_mon),
        .rst_n          (~reset),
        .frac_word_out  (dithered_frac_word),
        .dither_lsb_mon (dither_lsb_mon)
    );

    generate
        if (FRACTIONAL_ENABLE) begin : gen_dsm
            dsm_mash #(
                .WIDTH (FRAC_WIDTH),
                .ORDER (DSM_ORDER)
            ) u_dsm (
                .clk            (dsm_clk_mon),
                .rst_n          (~reset),
                .frac_word      (dithered_frac_word),
                .dsm_out        (dsm_out_int),
                .frac_word_used (dsm_frac_word_used),
                .sample_valid   (dsm_sample_valid)
            );
        end else begin : gen_integer
            assign dsm_out_int        = 0;
            assign dsm_frac_word_used = '0;
            assign dsm_sample_valid   = 1'b1;
        end
    endgenerate

    always_comb begin
        ratio_command = NDIV + dsm_out_int;
        mmd_pin = encode_ratio(ratio_command, MMD_RANGE);
    end

    mmd_extended #(
        .RESET_P (RESET_P)
    ) u_mmd (
        .Fin            (Fin),
        .rst_n          (~reset),
        .P_in           (mmd_pin),
        .range          (MMD_RANGE),
        .Fdiv           (raw_Fdiv),
        .dsm_clk        (dsm_clk_mon),
        .div_ratio_used (ratio_used_int),
        .ratio_valid    (mmd_ratio_valid)
    );

    always_ff @(posedge raw_Fdiv.value or posedge reset) begin
        if (reset) begin
            active_frac_tag <= '0;
            active_tag_valid <= 1'b0;
        end else begin
            active_frac_tag <= dsm_frac_word_used;
            active_tag_valid <= dsm_sample_valid;
        end
    end

    assign dsm_out_mon        = dsm_out_int;
    assign div_ratio_used_mon = ratio_used_int;
    assign frac_word_used_mon = active_frac_tag;
    assign metadata_valid_mon = mmd_ratio_valid & active_tag_valid;
    assign div_ratio_next_mon = ratio_command;
    assign frac_word_next_mon = dsm_frac_word_used;
    assign next_metadata_valid_mon = dsm_sample_valid;

    initial begin
        if (DSM_ORDER != 1 && DSM_ORDER != 2)
            $fatal(1, "[fractional_mmd_core] DSM_ORDER must be 1 or 2");
        if (!ratio_is_valid(NDIV + DSM_MIN, MMD_RANGE) ||
            !ratio_is_valid(NDIV + DSM_MAX, MMD_RANGE))
            $fatal(1, "[fractional_mmd_core] DSM stream exceeds selected MMD range");
        if (!FRACTIONAL_ENABLE && FRAC_WORD != 0)
            $display("[fractional_mmd_core] NOTE: FRAC_WORD is ignored in integer mode");
    end
endmodule
