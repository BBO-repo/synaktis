-- NCO: 32-bit phase accumulator, sine and cosine read from the table.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;
use work.tx_sine_table_pkg.all;

entity tx_nco is
    port (
        clk, ce, rst_phase : in  std_logic;
        phase_inc          : in  signed(31 downto 0);
        cos_o, sin_o       : out sample_t := (others => '0');
        dout_valid         : out std_logic := '0');
end entity;

architecture rtl of tx_nco is
    signal ce_r, rst_r    : std_logic := '0';
    signal inc_r          : unsigned(31 downto 0) := (others => '0');
    signal phase          : unsigned(31 downto 0) := (others => '0');
    signal adr_s, adr_c   : unsigned(TABLE_W - 1 downto 0) := (others => '0');
    signal sin_m, cos_m   : sample_t := (others => '0');
    signal v              : std_logic_vector(1 downto 0) := (others => '0');
    signal rom            : sine_table_t := SINE_TABLE;
    attribute rom_style : string;
    attribute rom_style of rom : signal is "block";
begin
    process (clk)
        variable p : unsigned(31 downto 0);
    begin
        if rising_edge(clk) then
            ce_r  <= ce;
            rst_r <= rst_phase;
            inc_r <= unsigned(phase_inc);
            if ce_r = '1' then
                p := phase;
                if rst_r = '1' then
                    p := (others => '0');
                end if;
                adr_s <= p(31 downto 20);
                adr_c <= p(31 downto 20) + 1024;
                phase <= p + inc_r;
            end if;
            sin_m <= rom(to_integer(adr_s));
            cos_m <= rom(to_integer(adr_c));
            sin_o <= sin_m;
            cos_o <= cos_m;
            v          <= v(0) & ce_r;
            dout_valid <= v(1);
        end if;
    end process;
end architecture;
