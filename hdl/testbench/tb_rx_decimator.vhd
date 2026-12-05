-- Testbench of rx_decimator (NR = 4): inputs from stim.txt (rst d0 d1 d2 d3), expected outputs from the
-- Python model: expected0.txt (y0, one line per sample), expected1.txt / expected2.txt (one line per new
-- x2 / x4 output). Checks y0 against the input with a constant latency, and that the sequence of new y1
-- (v1 = '1') and new y2 (v2 = '1') values is exactly the sequence of x2 and x4 outputs of the model.
-- Which decimated sample is presented with which y0 depends on the cycle timing: it is checked in context
-- by the rx_bf testbench.
-- At start-up, the rx_decimator keeps only the latest stage output until the first x1 output, so the first
-- decimated outputs can be overwritten before being presented: on the first new y1 (and y2), the
-- testbench skips at most MAX_SKIP lines of the model to find the presented value, then compares strictly.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use work.dsp_fixed_point_pkg.all;

entity tb_rx_decimator is
    generic (SHARE : positive := 4; MAX_ERR : natural := 1; MAX_SKIP : natural := 2);
end entity;

architecture sim of tb_rx_decimator is
    constant NR : positive := 4;
    signal clk            : std_logic := '0';
    signal ce, rst        : std_logic := '0';
    signal d              : std_logic_vector(16 * NR - 1 downto 0) := (others => '0');
    signal y0, y1, y2     : std_logic_vector(16 * NR - 1 downto 0);
    signal v1, v2         : std_logic;
    signal dout_valid     : std_logic;
    signal done           : boolean := false;

    -- Largest difference between the NR components of y and one line of an expected file
    procedure compare(variable l : inout line; y : std_logic_vector; variable err : out integer) is
        variable e, obs : integer;
    begin
        err := 0;
        for k in 0 to NR - 1 loop
            read(l, e);
            obs := to_integer(signed(y(16 * k + 15 downto 16 * k)));
            if abs(obs - e) > err then
                err := abs(obs - e);
            end if;
        end loop;
    end procedure;
begin
    clk <= not clk after 2 ns when not done;

    dut : entity work.rx_decimator
        generic map (NR => NR)
        port map (clk => clk, ce => ce, rst => rst, d => d, y0 => y0, y1 => y1, y2 => y2,
                  v1 => v1, v2 => v2, dout_valid => dout_valid);

    stimuli : process
        file f : text open read_mode is "stim.txt";
        variable l : line;
        variable v : integer_vector(0 to NR);
    begin
        wait until rising_edge(clk);
        while not endfile(f) loop
            readline(f, l);
            for c in v'range loop
                read(l, v(c));
            end loop;
            rst <= '1' when v(0) = 1 else '0';
            for k in 0 to NR - 1 loop
                d(16 * k + 15 downto 16 * k) <= std_logic_vector(to_signed(v(k + 1), 16));
            end loop;
            ce <= '1';
            wait until rising_edge(clk);
            ce  <= '0';
            rst <= '0';
            for k in 2 to SHARE loop
                wait until rising_edge(clk);
            end loop;
        end loop;
        wait;
    end process;

    check : process
        file f0 : text open read_mode is "expected0.txt";
        file f1 : text open read_mode is "expected1.txt";
        file f2 : text open read_mode is "expected2.txt";
        variable l : line;
        variable err, err_max, n0, n1, n2, silence, left1, left2, skip1, skip2 : integer := 0;
        variable cycle, wr, rd, lat : integer := 0;
        variable lat_ref : integer := -1;
        type tab_t is array (0 to 63) of integer;
        variable t_ce : tab_t := (others => 0);
    begin
        while not endfile(f0) loop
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

                readline(f0, l);                       -- x1 output: the input sample
                n0 := n0 + 1;
                compare(l, y0, err);
                err_max := maximum(err_max, err);
                assert err <= MAX_ERR
                    report "ERROR y0 sample " & integer'image(n0) & " error " & integer'image(err)
                    severity failure;

                if v1 = '1' then                       -- new x2 output
                    assert not endfile(f1) report "extra x2 output" severity failure;
                    readline(f1, l);
                    n1 := n1 + 1;
                    compare(l, y1, err);
                    while n1 = 1 and err > MAX_ERR and skip1 < MAX_SKIP and not endfile(f1) loop
                        readline(f1, l);               -- start-up: output overwritten before presentation
                        skip1 := skip1 + 1;
                        compare(l, y1, err);
                    end loop;
                    err_max := maximum(err_max, err);
                    assert err <= MAX_ERR
                        report "ERROR y1 output " & integer'image(n1) & " error " & integer'image(err)
                        severity failure;
                end if;

                if v2 = '1' then                       -- new x4 output
                    assert not endfile(f2) report "extra x4 output" severity failure;
                    readline(f2, l);
                    n2 := n2 + 1;
                    compare(l, y2, err);
                    while n2 = 1 and err > MAX_ERR and skip2 < MAX_SKIP and not endfile(f2) loop
                        readline(f2, l);               -- start-up: output overwritten before presentation
                        skip2 := skip2 + 1;
                        compare(l, y2, err);
                    end loop;
                    err_max := maximum(err_max, err);
                    assert err <= MAX_ERR
                        report "ERROR y2 output " & integer'image(n2) & " error " & integer'image(err)
                        severity failure;
                end if;
            end if;
        end loop;
        for k in 1 to 100 loop
            wait until rising_edge(clk);
            assert dout_valid = '0' report "unexpected output" severity failure;
        end loop;
        -- The last decimated output may still be waiting for a x1 output that never comes
        while not endfile(f1) loop
            readline(f1, l);
            left1 := left1 + 1;
        end loop;
        while not endfile(f2) loop
            readline(f2, l);
            left2 := left2 + 1;
        end loop;
        assert left1 <= 1 and left2 <= 1
            report "missing decimated outputs: x2 " & integer'image(left1) & ", x4 " & integer'image(left2)
            severity failure;
        report "RESULT: PASS block=rx_decimator n=" & integer'image(n0) & " n_x2=" & integer'image(n1)
            & " n_x4=" & integer'image(n2) & " skipped_x2=" & integer'image(skip1)
            & " skipped_x4=" & integer'image(skip2) & " err_max=" & integer'image(err_max)
            & " latency=" & integer'image(lat_ref);
        done <= true;
        wait;
    end process;
end architecture;
