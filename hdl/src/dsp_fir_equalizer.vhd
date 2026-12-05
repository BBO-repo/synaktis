-- FIR equalizer: complex FIR with 8 coefficients loaded through a port, 1 DSP per coefficient for 4 products.
-- Pipelined to meet 4 ns in the full design: register stages before and after the last addition of the
-- adder tree, first adder level split in two halves (low bits one cycle earlier, same sum), and
-- accumulation without feedback (first term kept in its own register).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;

entity dsp_fir_equalizer is
    generic (SHARE : positive := 4);
    port (
        clk, ce    : in  std_logic;
        c_we       : in  std_logic;
        c_addr     : in  unsigned(2 downto 0);
        c_i, c_q   : in  coef_t;
        d_i, d_q   : in  sample_t;
        y_i, y_q   : out sample_t := (others => '0');
        dout_valid : out std_logic := '0');
end entity;

architecture rtl of dsp_fir_equalizer is
    constant ACC_W : positive := 38;
    type dl_t  is array (0 to 7) of sample_t;
    type c_t   is array (0 to 7) of coef_t;
    type p_t   is array (0 to 7) of signed(33 downto 0);
    type l1_t  is array (0 to 3) of signed(34 downto 0);
    type l2_t  is array (0 to 1) of signed(35 downto 0);
    type tag_t is array (0 to 7) of unsigned(2 downto 0);
    signal ce_r, we_r     : std_logic := '0';
    signal adr_r          : unsigned(2 downto 0) := (others => '0');
    signal ci_r, cq_r     : coef_t := (others => '0');
    signal dr_i, dr_q     : sample_t := (others => '0');
    signal dl_i, dl_q     : dl_t := (others => (others => '0'));
    signal co_i, co_q     : c_t := (others => (others => '0'));
    signal ph             : unsigned(1 downto 0) := "00";
    signal run            : std_logic := '0';
    signal mul_a          : dl_t := (others => (others => '0'));
    signal mul_b          : c_t := (others => (others => '0'));
    type lo_t is array (0 to 3) of std_logic_vector(17 downto 0);
    signal pl_lo                  : lo_t := (others => (others => '0'));   -- low bits of l1, carry in bit 17
    signal m_r, p_r       : p_t := (others => (others => '0'));
    signal l1             : l1_t := (others => (others => '0'));
    signal l2             : l2_t := (others => (others => '0'));
    signal l2r          : l2_t := (others => (others => '0'));
    signal l3r          : signed(36 downto 0) := (others => '0');
    signal pa_i, pa_q   : signed(ACC_W - 1 downto 0) := (others => '0');
    signal l3             : signed(36 downto 0) := (others => '0');
    signal tag            : tag_t := (others => "000");
    signal acc_i, acc_q   : signed(ACC_W - 1 downto 0) := (others => '0');
    signal done, v_r      : std_logic := '0';
    signal r_i, r_q       : signed(ACC_W - COEF_FRAC downto 0) := (others => '0');
begin
    assert SHARE = 4 report "SHARE must be 4" severity failure;

    process (clk)
    begin
        if rising_edge(clk) then
            ce_r  <= ce;
            we_r  <= c_we;
            adr_r <= c_addr;
            ci_r  <= c_i;
            cq_r  <= c_q;
            dr_i  <= d_i;
            dr_q  <= d_q;

            if ce_r = '1' then
                dl_i <= dr_i & dl_i(0 to 6);
                dl_q <= dr_q & dl_q(0 to 6);
                if we_r = '1' then
                    co_i(to_integer(adr_r)) <= ci_r;
                    co_q(to_integer(adr_r)) <= cq_r;
                end if;
                ph  <= "00";
                run <= '1';
            elsif run = '1' then
                if ph = "11" then
                    run <= '0';
                else
                    ph <= ph + 1;
                end if;
            end if;

            for m in 0 to 7 loop
                case ph is
                    when "00"   => mul_a(m) <= dl_i(m); mul_b(m) <= co_i(m);
                    when "01"   => mul_a(m) <= dl_q(m); mul_b(m) <= co_q(m);
                    when "10"   => mul_a(m) <= dl_i(m); mul_b(m) <= co_q(m);
                    when others => mul_a(m) <= dl_q(m); mul_b(m) <= co_i(m);
                end case;
                m_r(m) <= mul_a(m) * mul_b(m);
                p_r(m) <= m_r(m);
            end loop;

            for j in 0 to 3 loop
                pl_lo(j) <= std_logic_vector(resize(unsigned(m_r(2 * j)(16 downto 0)), 18)
                                             + resize(unsigned(m_r(2 * j + 1)(16 downto 0)), 18));
            end loop;
            for j in 0 to 3 loop
                -- first level in two halves: 17 low bits at the p_r cycle, then high bits and carry;
                -- same sum, same latency
                l1(j) <= (resize(p_r(2 * j)(33 downto 17), 18) + resize(p_r(2 * j + 1)(33 downto 17), 18)
                          + signed(resize(unsigned(pl_lo(j)(17 downto 17)), 18))) & signed(pl_lo(j)(16 downto 0));
            end loop;
            l2(0) <= resize(l1(0), 36) + resize(l1(1), 36);
            l2(1) <= resize(l1(2), 36) + resize(l1(3), 36);
            l2r   <= l2;                          -- added register stage
            l3    <= resize(l2r(0), 37) + resize(l2r(1), 37);
            l3r   <= l3;                          -- added register stage

            tag <= (run & ph) & tag(0 to 6);

            done <= '0';
            if tag(7)(2) = '1' then
                case tag(7)(1 downto 0) is
                    when "00"   => pa_i  <= resize(l3r, ACC_W);         -- first term kept apart:
                    when "01"   => acc_i <= pa_i - resize(l3r, ACC_W);  -- no feedback on acc
                    when "10"   => pa_q  <= resize(l3r, ACC_W);
                    when others => acc_q <= pa_q + resize(l3r, ACC_W);
                                   done <= '1';
                end case;
            end if;

            r_i <= round_shift(acc_i, COEF_FRAC);
            r_q <= round_shift(acc_q, COEF_FRAC);
            v_r <= done;
            y_i <= saturate(r_i, SAMPLE_W);
            y_q <= saturate(r_q, SAMPLE_W);
            dout_valid <= v_r;
        end if;
    end process;
end architecture;
