-- Additive pilot: adds a low-level pilot to the signal, weighted by a Q1.15 gain.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;

entity tx_additive_pilot is
    port (
        clk, ce            : in  std_logic;
        d_i, d_q, p_i, p_q : in  sample_t;
        gain               : in  weight_t;
        y_i, y_q           : out sample_t := (others => '0');
        dout_valid         : out std_logic := '0');
end entity;

architecture rtl of tx_additive_pilot is
    type d_t is array (0 to 3) of sample_t;
    signal rd_i, rd_q         : d_t := (others => (others => '0'));
    signal rp_i, rp_q, rg     : sample_t := (others => '0');
    signal m_i, m_q, p2_i, p2_q : signed(31 downto 0) := (others => '0');
    signal r_i, r_q           : signed(17 downto 0) := (others => '0');
    signal s_i, s_q           : signed(18 downto 0) := (others => '0');
    signal v                  : std_logic_vector(0 to 4) := (others => '0');
begin
    process (clk)
    begin
        if rising_edge(clk) then
            rd_i <= d_i & rd_i(0 to 2);
            rd_q <= d_q & rd_q(0 to 2);
            rp_i <= p_i; rp_q <= p_q; rg <= gain;
            m_i  <= rg * rp_i;
            m_q  <= rg * rp_q;
            p2_i <= m_i;
            p2_q <= m_q;
            r_i  <= round_shift(p2_i, WEIGHT_FRAC);
            r_q  <= round_shift(p2_q, WEIGHT_FRAC);
            s_i  <= resize(rd_i(3), 19) + resize(r_i, 19);
            s_q  <= resize(rd_q(3), 19) + resize(r_q, 19);
            y_i  <= saturate(s_i, SAMPLE_W);
            y_q  <= saturate(s_q, SAMPLE_W);
            v    <= ce & v(0 to 3);
            dout_valid <= v(4);
        end if;
    end process;
end architecture;
