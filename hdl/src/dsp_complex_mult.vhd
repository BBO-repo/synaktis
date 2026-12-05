-- Complex multiplier a x w, Q1.15 weights. SHARE = 4: one DSP for the 4 products. SHARE = 1: 4 DSPs.
-- Accumulation without feedback (first product of each part kept in its own register, then a single
-- addition), so that the full design with rx_bf meets 4 ns.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;

entity dsp_complex_mult is
    generic (SHARE : positive := 4);
    port (
        clk        : in  std_logic;
        ce         : in  std_logic;
        a_i, a_q   : in  sample_t;
        w_i, w_q   : in  weight_t;
        y_i, y_q   : out sample_t := (others => '0');
        dout_valid : out std_logic := '0');
end entity;

architecture rtl of dsp_complex_mult is
    constant ACC_W : positive := 33;
    signal re_acc, im_acc : signed(ACC_W - 1 downto 0) := (others => '0');
    signal done_acc, v_r  : std_logic := '0';
    signal r_i, r_q       : signed(ACC_W - WEIGHT_FRAC downto 0) := (others => '0');
begin
    assert SHARE = 1 or SHARE = 4 report "SHARE must be 1 or 4" severity failure;

    gen_arch : if SHARE = 4 generate
        type tag_t is array (0 to 2) of unsigned(2 downto 0);
        signal ra_i, ra_q   : sample_t := (others => '0');
        signal rw_i, rw_q   : weight_t := (others => '0');
        signal ph           : unsigned(1 downto 0) := "00";
        signal run          : std_logic := '0';
        signal mul_a, mul_b : signed(15 downto 0) := (others => '0');
        signal m_r, p_r     : signed(31 downto 0) := (others => '0');
        signal tag          : tag_t := (others => "000");
        signal pa_re, pa_im : signed(31 downto 0) := (others => '0');
    begin
        process (clk)
        begin
            if rising_edge(clk) then
                if ce = '1' then
                    ra_i <= a_i; ra_q <= a_q; rw_i <= w_i; rw_q <= w_q;
                    ph   <= "00";
                    run  <= '1';
                elsif run = '1' then
                    if ph = "11" then
                        run <= '0';
                    else
                        ph <= ph + 1;
                    end if;
                end if;

                case ph is
                    when "00"   => mul_a <= ra_i; mul_b <= rw_i;
                    when "01"   => mul_a <= ra_q; mul_b <= rw_q;
                    when "10"   => mul_a <= ra_i; mul_b <= rw_q;
                    when others => mul_a <= ra_q; mul_b <= rw_i;
                end case;
                tag(0) <= run & ph;
                tag(1) <= tag(0);
                tag(2) <= tag(1);
                m_r    <= mul_a * mul_b;
                p_r    <= m_r;

                done_acc <= '0';
                if tag(2)(2) = '1' then
                    case tag(2)(1 downto 0) is
                        when "00"   => pa_re  <= p_r;
                        when "01"   => re_acc <= resize(pa_re, ACC_W) - resize(p_r, ACC_W);
                        when "10"   => pa_im  <= p_r;
                        when others => im_acc <= resize(pa_im, ACC_W) + resize(p_r, ACC_W);
                                       done_acc <= '1';
                    end case;
                end if;
            end if;
        end process;
    else generate
        type prod_t is array (0 to 3) of signed(31 downto 0);
        signal ra_i, ra_q : sample_t := (others => '0');
        signal rw_i, rw_q : weight_t := (others => '0');
        signal m_r, p_r   : prod_t := (others => (others => '0'));
        signal v          : std_logic_vector(2 downto 0) := (others => '0');
    begin
        process (clk)
        begin
            if rising_edge(clk) then
                ra_i <= a_i; ra_q <= a_q; rw_i <= w_i; rw_q <= w_q;
                m_r(0) <= ra_i * rw_i;
                m_r(1) <= ra_q * rw_q;
                m_r(2) <= ra_i * rw_q;
                m_r(3) <= ra_q * rw_i;
                p_r    <= m_r;
                re_acc <= resize(p_r(0), ACC_W) - resize(p_r(1), ACC_W);
                im_acc <= resize(p_r(2), ACC_W) + resize(p_r(3), ACC_W);
                v        <= v(1 downto 0) & ce;
                done_acc <= v(2);
            end if;
        end process;
    end generate gen_arch;

    output : process (clk)
    begin
        if rising_edge(clk) then
            r_i <= round_shift(re_acc, WEIGHT_FRAC);
            r_q <= round_shift(im_acc, WEIGHT_FRAC);
            v_r <= done_acc;
            y_i <= saturate(r_i, SAMPLE_W);
            y_q <= saturate(r_q, SAMPLE_W);
            dout_valid <= v_r;
        end if;
    end process;
end architecture;
