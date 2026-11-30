// Synthesizable sign-error LMS gain calibration for an offset-binary DTC.
module dtc_gain_calibrator #(
    parameter integer CODE_WIDTH = 8,
    parameter integer LMS_STEP_SHIFT = 4,
    parameter [63:0] RANGE_WORD = 64'd2097152,
    parameter [63:0] BIAS_WORD = 64'd1048576
) (
    input  wire                      clk,
    input  wire                      reset,
    input  wire                      cal_enable,
    input  wire                      tdc_positive,
    input  wire                      tdc_negative,
    input  wire [63:0]               raw_word,
    output reg  [63:0]               calibrated_word,
    output reg  [17:0]               scale_q,
    output reg                       update,
    output reg                       overflow,
    output reg signed [63:0]         paired_code
);
    localparam integer MAX_CODE = (1 << CODE_WIDTH) - 1;
    localparam [17:0] SCALE_ONE = 18'd65536;
    localparam [17:0] SCALE_MAX = 18'h3ffff;

    reg tdc_pos_meta, tdc_pos_sync;
    reg tdc_neg_meta, tdc_neg_sync;
    reg signed [63:0] code_pipe0, code_pipe1, code_pipe2;

    reg signed [63:0] centered_word;
    reg signed [63:0] scale_product;
    reg signed [63:0] rounded_word;
    reg signed [63:0] output_word;
    reg signed [63:0] lms_step;
    reg signed [63:0] scale_candidate;

    function signed [63:0] round_shift;
        input signed [63:0] value;
        input integer shift;
        reg signed [63:0] magnitude;
        begin
            if (shift == 0)
                round_shift = value;
            else if (value >= 0)
                round_shift = (value + (64'sd1 << (shift-1))) >>> shift;
            else begin
                magnitude = -value;
                round_shift = -((magnitude + (64'sd1 << (shift-1))) >>> shift);
            end
        end
    endfunction

    function signed [63:0] round_div;
        input signed [63:0] value;
        input signed [63:0] divisor;
        reg signed [63:0] magnitude;
        begin
            if (value >= 0)
                round_div = (value + divisor / 2) / divisor;
            else begin
                magnitude = -value;
                round_div = -((magnitude + divisor / 2) / divisor);
            end
        end
    endfunction

    always @* begin
        centered_word = $signed(raw_word) - $signed(BIAS_WORD);
        scale_product = centered_word * $signed({1'b0, scale_q});
        rounded_word = round_shift(scale_product, 16);
        output_word = $signed(BIAS_WORD) + rounded_word;
        if (output_word < 0)
            calibrated_word = 64'd0;
        else if (output_word > $signed(RANGE_WORD))
            calibrated_word = RANGE_WORD;
        else
            calibrated_word = output_word;
    end

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            tdc_pos_meta <= 1'b0;
            tdc_pos_sync <= 1'b0;
            tdc_neg_meta <= 1'b0;
            tdc_neg_sync <= 1'b0;
            code_pipe0 <= 0;
            code_pipe1 <= 0;
            code_pipe2 <= 0;
            paired_code <= 0;
            scale_q <= SCALE_ONE;
            update <= 1'b0;
            overflow <= 1'b0;
        end else begin
            tdc_pos_meta <= tdc_positive;
            tdc_pos_sync <= tdc_pos_meta;
            tdc_neg_meta <= tdc_negative;
            tdc_neg_sync <= tdc_neg_meta;
            code_pipe0 <= $signed(raw_word) - $signed(BIAS_WORD);
            code_pipe1 <= code_pipe0;
            code_pipe2 <= code_pipe1;
            paired_code <= code_pipe2;
            update <= 1'b0;
            overflow <= 1'b0;

            if (cal_enable && (tdc_pos_sync ^ tdc_neg_sync) &&
                code_pipe2 != 0) begin
                lms_step = round_div(code_pipe2 * MAX_CODE,
                    $signed(RANGE_WORD) * (64'sd1 << LMS_STEP_SHIFT));
                if (tdc_pos_sync)
                    scale_candidate = $signed({1'b0, scale_q}) - lms_step;
                else
                    scale_candidate = $signed({1'b0, scale_q}) + lms_step;

                update <= 1'b1;
                if (scale_candidate < 0) begin
                    scale_q <= 0;
                    overflow <= 1'b1;
                end else if (scale_candidate > SCALE_MAX) begin
                    scale_q <= SCALE_MAX;
                    overflow <= 1'b1;
                end else begin
                    scale_q <= scale_candidate[17:0];
                end
            end
        end
    end
endmodule
