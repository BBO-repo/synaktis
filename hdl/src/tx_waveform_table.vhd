-- Waveform table: a 64 k-word I/Q BRAM, written then read for both channels at every sample.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;

entity tx_waveform_table is
    generic (ADDR_W : positive := 16);
    port (
        clk, ce            : in  std_logic;
        wr_en              : in  std_logic;
        wr_addr            : in  unsigned(ADDR_W - 1 downto 0);
        wr_i, wr_q         : in  sample_t;
        rd_addr0, rd_addr1 : in  unsigned(ADDR_W - 1 downto 0);
        y0_i, y0_q         : out sample_t := (others => '0');
        y1_i, y1_q         : out sample_t := (others => '0');
        dout_valid         : out std_logic := '0');
end entity;

architecture rtl of tx_waveform_table is
    type ram_t is array (0 to 2**ADDR_W - 1) of std_logic_vector(31 downto 0);
    signal ram : ram_t := (others => (others => '0'));
    attribute ram_style : string;
    attribute ram_style of ram : signal is "block";
    signal ce_r, we_r            : std_logic := '0';
    signal wa_r, ra0_r, ra1_r    : unsigned(ADDR_W - 1 downto 0) := (others => '0');
    signal rd_adr, rd_adr2, wa_r2 : unsigned(ADDR_W - 1 downto 0) := (others => '0');
    signal we_r2                 : std_logic := '0';
    signal din_r, din_r2         : std_logic_vector(31 downto 0) := (others => '0');
    signal ram_q, ram_qq, ram_q3 : std_logic_vector(31 downto 0) := (others => '0');
    signal s                     : std_logic_vector(1 to 6) := (others => '0');
begin
    process (clk)
    begin
        if rising_edge(clk) then
            if we_r2 = '1' then
                ram(to_integer(wa_r2)) <= din_r2;
            end if;
            ram_q  <= ram(to_integer(rd_adr2));
            ram_qq <= ram_q;
            ram_q3 <= ram_qq;
        end if;
    end process;

    process (clk)
    begin
        if rising_edge(clk) then
            ce_r  <= ce;
            we_r  <= wr_en;
            wa_r  <= wr_addr;
            din_r <= std_logic_vector(wr_i) & std_logic_vector(wr_q);
            ra0_r <= rd_addr0;
            ra1_r <= rd_addr1;
            s     <= ce_r & s(1 to 5);
            we_r2  <= ce_r and we_r;
            wa_r2  <= wa_r;
            din_r2 <= din_r;
            rd_adr2 <= rd_adr;
            if ce_r = '1' then
                rd_adr <= ra0_r;
            elsif s(1) = '1' then
                rd_adr <= ra1_r;
            end if;
            if s(5) = '1' then
                y0_i <= signed(ram_q3(31 downto 16));
                y0_q <= signed(ram_q3(15 downto 0));
            end if;
            if s(6) = '1' then
                y1_i <= signed(ram_q3(31 downto 16));
                y1_q <= signed(ram_q3(15 downto 0));
            end if;
            dout_valid <= s(6);
        end if;
    end process;
end architecture;
