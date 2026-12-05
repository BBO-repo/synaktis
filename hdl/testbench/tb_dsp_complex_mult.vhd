-- Testbench of dsp_complex_mult: inputs from stim.txt, expected outputs from expected.txt (Python model).
-- Checks the error (at most MAX_ERR LSB), a constant latency, and no missing or extra output.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use work.dsp_fixed_point_pkg.all;

entity tb_dsp_complex_mult is
    generic (SHARE : positive := 4; MAX_ERR : natural := 1);
end entity;

architecture sim of tb_dsp_complex_mult is
    signal clk            : std_logic := '0';
    signal ce, dout_valid : std_logic := '0';
    signal a_i, a_q       : sample_t := (others => '0');
    signal w_i, w_q       : weight_t := (others => '0');
    signal y_i, y_q       : sample_t;
    signal done           : boolean := false;
begin
    clk <= not clk after 2 ns when not done;

    dut : entity work.dsp_complex_mult
        generic map (SHARE => SHARE)
        port map (clk => clk, ce => ce, a_i => a_i, a_q => a_q, w_i => w_i, w_q => w_q,
                  y_i => y_i, y_q => y_q, dout_valid => dout_valid);

    stimuli : process
        file f : text open read_mode is "stim.txt";
        variable l : line;
        variable v1, v2, v3, v4 : integer;
    begin
        wait until rising_edge(clk);
        while not endfile(f) loop
            readline(f, l);
            read(l, v1); read(l, v2); read(l, v3); read(l, v4);
            a_i <= to_signed(v1, SAMPLE_W);
            a_q <= to_signed(v2, SAMPLE_W);
            w_i <= to_signed(v3, SAMPLE_W);
            w_q <= to_signed(v4, SAMPLE_W);
            ce  <= '1';
            wait until rising_edge(clk);
            ce  <= '0';
            for k in 2 to SHARE loop
                wait until rising_edge(clk);
            end loop;
        end loop;
        wait;
    end process;

    check : process
        file f : text open read_mode is "expected.txt";
        type tab_t is array (0 to 63) of integer;
        variable l : line;
        variable ei, eq, err, err_max, n, silence : integer := 0;
        variable t_ce : tab_t := (others => 0);
        variable cycle, wr, rd, lat : integer := 0;
        variable lat_ref : integer := -1;
    begin
        while not endfile(f) loop
            wait until rising_edge(clk);
            cycle   := cycle + 1;
            silence := silence + 1;
            assert silence < 1000 report "missing output" severity failure;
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
                read(l, ei); read(l, eq);
                n   := n + 1;
                err := abs(to_integer(y_i) - ei);
                if abs(to_integer(y_q) - eq) > err then
                    err := abs(to_integer(y_q) - eq);
                end if;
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
        report "RESULT: PASS block=dsp_complex_mult n=" & integer'image(n)
            & " err_max=" & integer'image(err_max) & " latency=" & integer'image(lat_ref);
        done <= true;
        wait;
    end process;
end architecture;
