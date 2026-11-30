package mmd_ratio_pkg;

    localparam integer MMD_LOW_MIN  = 16;
    localparam integer MMD_LOW_MAX  = 63;
    localparam integer MMD_HIGH_MIN = 32;
    localparam integer MMD_HIGH_MAX = 127;

    function automatic integer dsm_output_min(input integer order);
        return (order == 2) ? -1 : 0;
    endfunction

    function automatic integer dsm_output_max(input integer order);
        return (order == 2) ? 2 : 1;
    endfunction

    function automatic bit select_mmd_range(
        input integer minimum_ratio,
        input integer maximum_ratio
    );
        return !((minimum_ratio >= MMD_LOW_MIN) &&
                 (maximum_ratio <= MMD_LOW_MAX));
    endfunction

    function automatic bit ratio_is_valid(
        input integer ratio,
        input bit     range_code
    );
        if (range_code)
            return (ratio >= MMD_HIGH_MIN) && (ratio <= MMD_HIGH_MAX);
        return (ratio >= MMD_LOW_MIN) && (ratio <= MMD_LOW_MAX);
    endfunction

    function automatic bit [6:0] encode_ratio(
        input integer ratio,
        input bit     range_code
    );
        if (!range_code) begin
            if (ratio < 32)
                return 7'(ratio - 16);
            return 7'(ratio - 32) | 7'd32;
        end
        if (ratio < 64)
            return 7'(ratio - 32) | 7'd32;
        return 7'(ratio - 64) | 7'd64;
    endfunction

    function automatic integer decode_ratio(
        input bit [6:0] code,
        input bit       range_code
    );
        if (!range_code) begin
            if (code[5])
                return 32 + code[4:0];
            return 16 + code[3:0];
        end
        if (code[6])
            return 64 + code[5:0];
        return 32 + code[4:0];
    endfunction

endpackage
