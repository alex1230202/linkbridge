// Local module helper. Signed rounding to nearest, ties away from zero.
function automatic signed [17:0] round_clip18;
    input signed [39:0] value;
    input integer shift;
    reg signed [39:0] bias;
    reg signed [39:0] rounded;
    begin
        bias = (40'sd1 <<< (shift-1)) - (value < 0 ? 40'sd1 : 40'sd0);
        rounded = (value + bias) >>> shift;
        if (rounded > 40'sd131071) round_clip18 = 18'sh1ffff;
        else if (rounded < -40'sd131072) round_clip18 = 18'sh20000;
        else round_clip18 = rounded[17:0];
    end
endfunction
