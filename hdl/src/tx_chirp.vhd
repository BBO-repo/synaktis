-- Chirp generator: quadratic phase (the frequency changes by a constant slope).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;
use work.tx_sine_table_pkg.all;

entity tx_chirp is
    port (
        clk, ce, start               : in  std_logic;
        phase_init, freq_init, slope : in  signed(31 downto 0);
        y_i, y_q                     : out sample_t := (others => '0');
        dout_valid                   : out std_logic := '0');
end entity;

architecture rtl of tx_chirp is
    signal ce_r, start_r            : std_logic := '0';
    signal phase_r, freq_r, slope_r : unsigned(31 downto 0) := (others => '0');
    signal phase, freq              : unsigned(31 downto 0) := (others => '0');
    signal adr_s, adr_c             : unsigned(TABLE_W - 1 downto 0) := (others => '0');
    signal sin_m, cos_m             : sample_t := (others => '0');
    signal v                        : std_logic_vector(1 downto 0) := (others => '0');
    signal rom            : sine_table_t := SINE_TABLE;
    attribute rom_style : string;
    attribute rom_style of rom : signal is "block";
begin
    process (clk)
        variable p, f : unsigned(31 downto 0);
    begin
        if rising_edge(clk) then
            ce_r    <= ce;
            start_r <= start;
            phase_r <= unsigned(phase_init);
            freq_r  <= unsigned(freq_init);
            slope_r <= unsigned(slope);
            if ce_r = '1' then
                p := phase;
                f := freq;
                if start_r = '1' then
                    p := phase_r;
                    f := freq_r;
                end if;
                adr_s <= p(31 downto 20);
                adr_c <= p(31 downto 20) + 1024;
                phase <= p + f;
                freq  <= f + slope_r;
            end if;
            sin_m <= rom(to_integer(adr_s));
            cos_m <= rom(to_integer(adr_c));
            y_q   <= sin_m;
            y_i   <= cos_m;
            v          <= v(0) & ce_r;
            dout_valid <= v(1);
        end if;
    end process;
end architecture;
