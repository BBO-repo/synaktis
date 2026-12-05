-- Arithmetic conventions of the PL blocks, mirrored by the Python fixed-point models (pc/).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package dsp_fixed_point_pkg is
    constant SAMPLE_W    : positive := 16;
    constant WEIGHT_FRAC : natural  := 15;
    constant COEF_W      : positive := 18;
    constant COEF_FRAC   : natural  := 17;
    constant SHARE_MAX   : positive := 4;    -- l_clk cycles per sample in 2R2T

    subtype sample_t is signed(SAMPLE_W - 1 downto 0);
    subtype weight_t is signed(SAMPLE_W - 1 downto 0);
    subtype coef_t   is signed(COEF_W - 1 downto 0);

    -- Round to nearest, then shift right by s bits. Result on x'length + 1 - s bits.
    function round_shift(x : signed; s : natural) return signed;
    -- Saturate to w bits.
    function saturate(x : signed; w : positive) return signed;
    -- Round, then saturate to the sample format.
    function round_sat(x : signed; s : natural) return sample_t;
    -- (a + b) / 2 rounded, cannot overflow.
    function half_sum(a, b : sample_t) return sample_t;
end package;

package body dsp_fixed_point_pkg is
    function round_shift(x : signed; s : natural) return signed is
        constant N : positive := x'length + 1;
        variable v : signed(N - 1 downto 0) := resize(x, N);
    begin
        if s > 0 then
            v := v + shift_left(to_signed(1, N), s - 1);
        end if;
        return resize(shift_right(v, s), N - s);
    end function;

    function saturate(x : signed; w : positive) return signed is
        constant N   : positive := x'length;
        constant v   : signed(N - 1 downto 0) := x;
        variable r   : signed(w - 1 downto 0);
        variable ovf : boolean := false;
    begin
        if N <= w then
            return resize(v, w);
        end if;
        for i in N - 2 downto w - 1 loop
            if v(i) /= v(N - 1) then
                ovf := true;
            end if;
        end loop;
        if ovf then
            r := (others => not v(N - 1));
            r(w - 1) := v(N - 1);
        else
            r := resize(v, w);
        end if;
        return r;
    end function;

    function round_sat(x : signed; s : natural) return sample_t is
    begin
        return saturate(round_shift(x, s), SAMPLE_W);
    end function;

    function half_sum(a, b : sample_t) return sample_t is
    begin
        return resize(round_shift(resize(a, SAMPLE_W + 1) + resize(b, SAMPLE_W + 1), 1), SAMPLE_W);
    end function;
end package body;
