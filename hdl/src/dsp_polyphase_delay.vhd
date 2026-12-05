-- Polyphase fractional delay: 64 phases of 16 coefficients, selected by phase_sel and applied by the
-- shared 16-tap FIR. The coefficients are read from a ROM in BRAM (address phase_sel, same latency):
-- a LUT ROM did not meet 4 ns in the full design, and Vivado hung at the end of synthesis on the
-- implicit ROM of an earlier version. ce_r is replicated (max_fanout).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;
use work.dsp_fir16_pkg.all;
use work.dsp_polyphase_coef_pkg.all;

entity dsp_polyphase_delay is
    generic (SHARE : positive := 4);
    port (
        clk, ce    : in  std_logic;
        phase_sel  : in  unsigned(5 downto 0);
        d_i, d_q   : in  sample_t;
        y_i, y_q   : out sample_t := (others => '0');
        dout_valid : out std_logic := '0');
end entity;

architecture rtl of dsp_polyphase_delay is
    signal ce_r           : std_logic := '0';
    signal dr_i, dr_q     : sample_t := (others => '0');
    signal coefs_r        : coefs16_t := (others => (others => '0'));
    type rom_t is array (0 to 63) of std_logic_vector(287 downto 0);
    function rom_init return rom_t is
        variable r : rom_t;
    begin
        for p in 0 to 63 loop
            for k in 0 to 15 loop
                r(p)(18 * k + 17 downto 18 * k) := std_logic_vector(to_signed(COEFS(p, k), 18));
            end loop;
        end loop;
        return r;
    end function;
    constant ROM : rom_t := rom_init;
    signal rom_q : std_logic_vector(287 downto 0) := (others => '0');
    attribute rom_style : string;
    attribute rom_style of rom_q : signal is "block";
    attribute max_fanout : integer;
    attribute max_fanout of ce_r : signal is 32;
    signal acc_i, acc_q   : signed(FIR_ACC_W - 1 downto 0);
    signal acc_valid, v_r : std_logic := '0';
    signal r_i, r_q       : signed(FIR_ACC_W - COEF_FRAC downto 0) := (others => '0');
begin
    assert SHARE = 4 report "SHARE must be 4" severity failure;

    process (clk)
    begin
        if rising_edge(clk) then
            ce_r    <= ce;
            dr_i    <= d_i;
            dr_q    <= d_q;
            rom_q   <= ROM(to_integer(phase_sel));     -- phase present together with ce
            if ce_r = '1' then
                for k in 0 to 15 loop
                    coefs_r(k) <= signed(rom_q(18 * k + 17 downto 18 * k));
                end loop;
            end if;
            r_i <= round_shift(acc_i, COEF_FRAC);
            r_q <= round_shift(acc_q, COEF_FRAC);
            v_r <= acc_valid;
            y_i <= saturate(r_i, SAMPLE_W);
            y_q <= saturate(r_q, SAMPLE_W);
            dout_valid <= v_r;
        end if;
    end process;

    fir : entity work.dsp_fir16_shared
        port map (clk => clk, ce => ce_r, coefs => coefs_r, d_i => dr_i, d_q => dr_q,
                  meta_in => (others => '0'), acc_i => acc_i, acc_q => acc_q,
                  meta_out => open, acc_valid => acc_valid);
end architecture;
