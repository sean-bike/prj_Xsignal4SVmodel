`timescale 1ps / 1fs

module dtc_controller #(
    parameter integer NDIV = 32,
    parameter integer FRAC_WIDTH = 20,
    parameter signed [63:0] BIAS_CODE = 64'sd0,
    parameter signed [63:0] RANGE_CODE = 64'sd0
) (
    input  wire                         clk,
    input  wire                         reset,
    input  wire                         enable,
    input  wire signed [31:0]           div_ratio_used,
    input  wire        [FRAC_WIDTH-1:0] frac_word_used,
    output reg  signed [63:0]           phase_error_num,
    output reg  signed [63:0]           ideal_delay_word,
    output reg         [63:0]           delay_word,
    output reg                          saturation,
    output reg                          valid
);

    localparam signed [63:0] FRAC_SCALE = 64'sd1 << FRAC_WIDTH;
    reg signed [63:0] interval_error_num;
    reg signed [63:0] next_phase_error_num;
    reg signed [63:0] requested_delay_word;

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            phase_error_num <= 64'sd0;
            ideal_delay_word <= BIAS_CODE;
            delay_word <= BIAS_CODE;
            saturation <= 1'b0;
            valid <= 1'b0;
        end else if (enable) begin
            interval_error_num =
                ($signed(div_ratio_used) - NDIV) * FRAC_SCALE -
                $signed({1'b0, frac_word_used});
            next_phase_error_num = phase_error_num + interval_error_num;
            requested_delay_word = BIAS_CODE - next_phase_error_num;

            phase_error_num <= next_phase_error_num;
            ideal_delay_word <= requested_delay_word;
            saturation <= requested_delay_word < 0 ||
                          requested_delay_word > RANGE_CODE;
            if (requested_delay_word < 0)
                delay_word <= 64'd0;
            else if (requested_delay_word > RANGE_CODE)
                delay_word <= RANGE_CODE;
            else
                delay_word <= requested_delay_word;
            valid <= 1'b1;
        end
    end

endmodule
