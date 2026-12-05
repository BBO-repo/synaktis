-- Decimator of rx_bf, on NR components: two rx_half_band stages in cascade, with the three outputs (x1, x2,
-- x4) presented in the same cycle; the current window picks its own. A decimated output is presented
-- with the x1 output that follows it (v1, v2). The phase of the stages is reset at each rst pulse (taken
-- with a sample): a periodic rst, with a period of 4 samples, aligns the decimated outputs on the sample
-- counter.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;

entity rx_decimator is
    generic (NR : positive := 4);                    -- components (2 per complex channel)
    port (
        clk, ce, rst   : in  std_logic;
        d              : in  std_logic_vector(16 * NR - 1 downto 0);
        y0, y1, y2     : out std_logic_vector(16 * NR - 1 downto 0) := (others => '0');
        v1, v2         : out std_logic := '0';       -- y1, y2 carry a decimated sample
        dout_valid     : out std_logic := '0');      -- y0: one sample per ce
end entity;

architecture rtl of rx_decimator is
    constant STAGE_LAT : positive := 14;
    constant TOTAL_LAT : positive := 2 * STAGE_LAT + 2;
    type rail_t is array (0 to NR - 1) of sample_t;
    type dly_t is array (natural range <>) of rail_t;
    constant RAIL0 : rail_t := (others => (others => '0'));
    signal ce_r, rst_r : std_logic := '0';
    attribute max_fanout : integer;
    attribute max_fanout of ce_r : signal is 16;
    signal rst_p       : std_logic;
    signal din         : rail_t := RAIL0;
    signal s1, s2      : rail_t;
    signal o1, o2      : std_logic_vector(0 to NR - 1);
    signal rst_d       : std_logic_vector(1 to STAGE_LAT) := (others => '0');
    signal byp         : dly_t(1 to TOTAL_LAT) := (others => RAIL0);
    signal byp_v       : std_logic_vector(1 to TOTAL_LAT) := (others => '0');
    signal h1, h2      : rail_t := RAIL0;           -- latest outputs of the two stages
    signal f1, f2      : std_logic := '0';          -- not presented yet

    function rail_to_slv(r : rail_t) return std_logic_vector is
        variable v : std_logic_vector(16 * NR - 1 downto 0);
    begin
        for k in 0 to NR - 1 loop
            v(16 * k + 15 downto 16 * k) := std_logic_vector(r(k));
        end loop;
        return v;
    end function;
begin
    rst_p <= ce_r and rst_r;

    gen_rail : for k in 0 to NR - 1 generate
        e1 : entity work.rx_half_band
            port map (clk => clk, in_valid => ce_r, rst => rst_p, d => din(k), y => s1(k), out_valid => o1(k));
        e2 : entity work.rx_half_band
            port map (clk => clk, in_valid => o1(k), rst => rst_d(STAGE_LAT), d => s1(k), y => s2(k), out_valid => o2(k));
    end generate gen_rail;

    process (clk)
    begin
        if rising_edge(clk) then
            ce_r  <= ce;
            rst_r <= rst;
            for k in 0 to NR - 1 loop
                din(k) <= signed(d(16 * k + 15 downto 16 * k));
            end loop;
            rst_d <= rst_p & rst_d(1 to STAGE_LAT - 1);
            byp   <= din & byp(1 to TOTAL_LAT - 1);
            byp_v <= ce_r & byp_v(1 to TOTAL_LAT - 1);
            -- stage outputs kept until the next x1 output: three outputs in the same cycle, constant
            -- latencies (aligned on the sample dates by the gate of rx_bf)
            dout_valid <= byp_v(TOTAL_LAT);
            if byp_v(TOTAL_LAT) = '1' then
                y0 <= rail_to_slv(byp(TOTAL_LAT));
                y1 <= rail_to_slv(h1);
                y2 <= rail_to_slv(h2);
                v1 <= f1;
                v2 <= f2;
                f1 <= '0';
                f2 <= '0';
            end if;
            if o1(0) = '1' then
                h1 <= s1;
                f1 <= '1';
            end if;
            if o2(0) = '1' then
                h2 <= s2;
                f2 <= '1';
            end if;
        end if;
    end process;
end architecture;
