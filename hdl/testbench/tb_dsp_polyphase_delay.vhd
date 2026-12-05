-- Testbench of dsp_polyphase_delay: inputs from stim.txt (phase_sel d_i d_q), expected outputs from
-- expected.txt (y_i y_q, Python model). Checks the error (at most MAX_ERR LSB), a constant latency,
-- and no missing or extra output.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use work.dsp_fixed_point_pkg.all;

entity tb_dsp_polyphase_delay is
    generic (SHARE : positive := 4; MAX_ERR : natural := 1);
end entity;

architecture sim of tb_dsp_polyphase_delay is
    signal clk            : std_logic := '0';
    signal ce, dout_valid : std_logic := '0';
    signal phase_sel : unsigned(5 downto 0) := (others => '0');
    signal d_i : sample_t := (others => '0');
    signal d_q : sample_t := (others => '0');
    signal y_i : sample_t;
    signal y_q : sample_t;
    signal done           : boolean := false;
begin
    clk <= not clk after 2 ns when not done;

    dut : entity work.dsp_polyphase_delay
        generic map (SHARE => SHARE)
        port map (clk => clk, ce => ce, phase_sel => phase_sel, d_i => d_i, d_q => d_q,
                  y_i => y_i, y_q => y_q, dout_valid => dout_valid);

    stimuli : process
        file f : text open read_mode is "stim.txt";
        variable l : line;
        variable v : integer_vector(1 to 3);
    begin
        wait until rising_edge(clk);
        while not endfile(f) loop
            readline(f, l);
            for c in v'range loop
                read(l, v(c));
            end loop;
            phase_sel <= to_unsigned(v(1), 6);
            d_i <= to_signed(v(2), SAMPLE_W);
            d_q <= to_signed(v(3), SAMPLE_W);
            ce <= '1';
            wait until rising_edge(clk);
            ce <= '0';
            for k in 2 to SHARE loop
                wait until rising_edge(clk);
            end loop;
        end loop;
        wait;
    end process;

    check : process
        file f : text open read_mode is "expected.txt";
        variable l : line;
        variable e, obs : integer_vector(1 to 2);
        variable err, err_max, n, silence : integer := 0;
        variable cycle, wr, rd, lat : integer := 0;
        variable lat_ref : integer := -1;
        type tab_t is array (0 to 63) of integer;
        variable t_ce : tab_t := (others => 0);
    begin
        while not endfile(f) loop
            wait until rising_edge(clk);
            silence := silence + 1;
            assert silence < 1000 report "missing output" severity failure;
            cycle := cycle + 1;
            if ce = '1' then
                t_ce(wr mod 64) := cycle;
                wr := wr + 1;
            end if;
            if dout_valid = '1' then
                silence := 0;
                assert rd < wr report "output without input" severity failure;
                lat := cycle - t_ce(rd mod 64);
                rd  := rd + 1;
                if lat_ref < 0 then
                    lat_ref := lat;
                end if;
                assert lat = lat_ref report "variable latency" severity failure;
                readline(f, l);
                n := n + 1;
                obs(1) := to_integer(y_i);
                obs(2) := to_integer(y_q);
                err := 0;
                for c in e'range loop
                    read(l, e(c));
                    if abs(obs(c) - e(c)) > err then
                        err := abs(obs(c) - e(c));
                    end if;
                end loop;
                if err > err_max then
                    err_max := err;
                end if;
                assert err <= MAX_ERR
                    report "ERROR sample " & integer'image(n) & " error " & integer'image(err)
                    severity failure;
            end if;
        end loop;
        for k in 1 to 100 loop
            wait until rising_edge(clk);
            assert dout_valid = '0' report "unexpected output" severity failure;
        end loop;
        report "RESULT: PASS block=dsp_polyphase_delay n=" & integer'image(n)
            & " err_max=" & integer'image(err_max) & " latency=" & integer'image(lat_ref);
        done <= true;
        wait;
    end process;
end architecture;
