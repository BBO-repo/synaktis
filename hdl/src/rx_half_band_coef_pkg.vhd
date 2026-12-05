-- 11-tap half-band filter coefficients, scaled by 2^17 (COEF_FRAC): centre tap 65536 = 0.5.
package rx_half_band_coef_pkg is
    type coefs_t is array (0 to 0, 0 to 10) of integer;
    constant COEFS : coefs_t := (
        0 => (20, 0, -3155, 0, 35889, 65536, 35889, 0, -3155, 0, 20));
end package;
