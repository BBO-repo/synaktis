-- One half-band stage on one component: 11 coefficients, 1 output for 2 inputs, 1 DSP in series.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;
use work.rx_half_band_coef_pkg.all;

entity rx_half_band is
    port (
        clk, in_valid, rst : in  std_logic;
        d                  : in  sample_t;
        y                  : out sample_t := (others => '0');
        out_valid          : out std_logic := '0');
end entity;

architecture rtl of rx_half_band is
    constant ACC_W : positive := 38;
    type dl_t   is array (0 to 10) of sample_t;
    type snap_t is array (0 to 6) of sample_t;
    type int_t  is array (0 to 6) of natural;
    constant TAPS : int_t := (0, 2, 4, 5, 6, 8, 10);

    function bool_to_sl(c : boolean) return std_logic is
    begin
        if c then
            return '1';
        end if;
        return '0';
    end function;

    signal dl          : dl_t := (others => (others => '0'));
    signal half        : std_logic := '0';
    signal trig, trig2 : std_logic := '0';
    signal snap        : snap_t := (others => (others => '0'));
    signal cnt         : unsigned(2 downto 0) := "000";
    signal run         : std_logic := '0';
    signal mul_a       : sample_t := (others => '0');
    signal mul_b       : coef_t := (others => '0');
    signal m_r, p_r    : signed(33 downto 0) := (others => '0');
    signal v           : std_logic_vector(0 to 2) := (others => '0');
    signal first       : std_logic_vector(0 to 2) := (others => '0');
    signal last        : std_logic_vector(0 to 2) := (others => '0');
    signal acc         : signed(ACC_W - 1 downto 0) := (others => '0');
    signal done, v_r   : std_logic := '0';
    signal r           : signed(ACC_W - COEF_FRAC downto 0) := (others => '0');
begin
    process (clk)
        variable d_v : std_logic;
    begin
        if rising_edge(clk) then
            trig <= '0';
            d_v  := half;
            if rst = '1' then
                d_v := '0';
            end if;
            if in_valid = '1' then
                dl   <= d & dl(0 to 9);
                trig <= d_v;
                d_v  := not d_v;
            end if;
            half  <= d_v;
            trig2 <= trig;

            if trig = '1' then
                for i in 0 to 6 loop
                    snap(i) <= dl(TAPS(i));
                end loop;
            end if;
            if trig2 = '1' then
                cnt <= "000";
                run <= '1';
            elsif run = '1' then
                if cnt = 6 then
                    run <= '0';
                else
                    cnt <= cnt + 1;
                end if;
            end if;

            mul_a <= snap(to_integer(cnt));
            mul_b <= to_signed(COEFS(0, TAPS(to_integer(cnt))), COEF_W);
            m_r   <= mul_a * mul_b;
            p_r   <= m_r;

            v     <= run & v(0 to 1);
            first <= (run and bool_to_sl(cnt = 0)) & first(0 to 1);
            last  <= (run and bool_to_sl(cnt = 6)) & last(0 to 1);

            done <= '0';
            if v(2) = '1' then
                if first(2) = '1' then
                    acc <= resize(p_r, ACC_W);
                else
                    acc <= acc + resize(p_r, ACC_W);
                end if;
                done <= last(2);
            end if;

            r         <= round_shift(acc, COEF_FRAC);
            v_r       <= done;
            y         <= saturate(r, SAMPLE_W);
            out_valid <= v_r;
        end if;
    end process;
end architecture;
