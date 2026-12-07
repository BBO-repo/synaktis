-- Test bench equipment, not part of the node: simulated PPS generator on a Zybo Z7-20. 1 Hz derived from the
-- 125 MHz clock of the Zybo, pulse of 100 ms on Pmod JE1, copied on LED LD0. A press on BTN0 removes the next pulse
-- (test of a PPS loss).
library ieee;
use ieee.std_logic_1164.all;

entity pps_gen is
    generic (
        DIV   : positive := 125_000_000;  -- clock cycles per second
        WIDTH : positive := 12_500_000);  -- width of the pulse, in clock cycles
    port (
        clk : in  std_logic;
        btn : in  std_logic;
        pps : out std_logic := '0';
        led : out std_logic := '0');
end entity;

architecture rtl of pps_gen is
    signal cnt        : natural range 0 to DIV - 1 := 0;
    signal btn_s      : std_logic_vector(2 downto 0) := (others => '0');
    signal skip, mask : std_logic := '0';
begin
    process (clk)
        variable active : std_logic;
    begin
        if rising_edge(clk) then
            btn_s <= btn_s(1 downto 0) & btn;              -- synchronizer, rising edge of the button
            if btn_s(2) = '0' and btn_s(1) = '1' then
                skip <= '1';
            end if;
            if cnt = DIV - 1 then
                cnt  <= 0;
                mask <= skip;
                skip <= '0';
            else
                cnt <= cnt + 1;
            end if;
            active := '0';
            if cnt < WIDTH and mask = '0' then
                active := '1';
            end if;
            pps <= active;
            led <= active;
        end if;
    end process;
end architecture;
