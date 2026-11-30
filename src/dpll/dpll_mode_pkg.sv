package dpll_mode_pkg;
    localparam integer DIVIDER_INTEGER  = 0;
    localparam integer DIVIDER_RAW_FRAC = 1;
    localparam integer DIVIDER_DTC_FRAC = 2;

    function automatic bit divider_mode_is_valid(input integer mode);
        return mode == DIVIDER_INTEGER ||
               mode == DIVIDER_RAW_FRAC ||
               mode == DIVIDER_DTC_FRAC;
    endfunction

    function automatic bit divider_mode_is_fractional(input integer mode);
        return mode == DIVIDER_RAW_FRAC || mode == DIVIDER_DTC_FRAC;
    endfunction
endpackage
