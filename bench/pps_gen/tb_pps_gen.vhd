-- Self-checking testbench of pps_gen (short period: 100 cycles, width 10): width, period, LED, removal of one pulse
-- by the button, return to normal.
library ieee;
use ieee.std_logic_1164.all;

entity tb_pps_gen is
end entity;

architecture sim of tb_pps_gen is
    constant T : time := 8 ns;
    signal clk, btn, pps, led : std_logic := '0';
    signal done               : boolean := false;
begin
    clk <= not clk after T / 2 when not done;

    dut : entity work.pps_gen
        generic map (DIV => 100, WIDTH => 10)
        port map (clk => clk, btn => btn, pps => pps, led => led);

    process
        variable t0 : time;
    begin
        wait until pps = '1';
        t0 := now;
        wait until pps = '0';
        assert now - t0 = 10 * T report "wrong width" severity failure;
        wait until pps = '1';
        assert now - t0 = 100 * T report "wrong period" severity failure;
        assert led = pps report "LED differs from the PPS" severity failure;
        t0 := now;
        wait for 30 * T;
        btn <= '1';
        wait for 5 * T;
        btn <= '0';
        wait until pps = '1';
        assert now - t0 = 200 * T report "pulse not removed" severity failure;
        t0 := now;
        wait until pps = '1';
        assert now - t0 = 100 * T report "no return to normal" severity failure;
        report "RESULT: PASS block=pps_gen";
        done <= true;
        wait;
    end process;
end architecture;
