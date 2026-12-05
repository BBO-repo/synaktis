-- Testbench of the sys_safety block (self-checking, no vectors). AXI at 10 ns.
-- l_clk activity detector at each l_clk frequency of the profiles (4 cycles per sample: 62.5, 122.88 and
-- 245.76 MHz): no false detection during 200 us of normal running, loss declared within 10 us after l_clk
-- stops, forcing kept when l_clk comes back until LCLK_CLEAR.
-- Input filter: IN_FILTER read back as 100 000 at start-up; with IN_FILTER = 50 (500 ns), a 300 ns break
-- forces the outputs while it lasts without setting a cause or cutting the WTE, a 2 us break sets the cause
-- after 500 ns (safe_out, event). Then, with IN_FILTER = 0 (no filter), interlock and emergency stop force
-- the outputs within 1 us, and are cleared only once gone.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_sys_safety is
end entity;

architecture sim of tb_sys_safety is
    constant TA : time := 10 ns;
    type periods_t is array (0 to 2) of time;
    constant PERIODS : periods_t := (16 ns, 8138 ps, 4069 ps);

    signal l_clk, aclk  : std_logic := '0';
    signal tl           : time := 16 ns;
    signal l_on         : boolean := true;
    signal done         : boolean := false;
    signal aresetn      : std_logic := '0';
    signal ilk, estop   : std_logic := '1';
    signal rf_in        : std_logic_vector(7 downto 0) := x"3C";
    signal rf_out       : std_logic_vector(7 downto 0);
    signal safe         : std_logic;
    signal sevt         : std_logic_vector(3 downto 0);
    signal awaddr, araddr : std_logic_vector(11 downto 0) := (others => '0');
    signal awvalid, wvalid, bready, arvalid, rready : std_logic := '0';
    signal awready, wready, bvalid, arready, rvalid : std_logic;
    signal wdata        : std_logic_vector(31 downto 0) := (others => '0');
    signal rdata        : std_logic_vector(31 downto 0);
    signal bresp, rresp : std_logic_vector(1 downto 0);
    signal false_trips  : natural := 0;
    signal measuring    : boolean := false;
begin
    process
    begin
        while not done loop
            if l_on then
                l_clk <= not l_clk;
            end if;
            wait for tl / 2;
        end loop;
        wait;
    end process;
    aclk <= not aclk after TA / 2 when not done;

    dut : entity work.sys_safety
        generic map (LCLK_TIMEOUT => 500, HPA_INIT => 1000)
        port map (
            l_clk => l_clk, rf_in => rf_in, rf_out => rf_out, ilk_ok => ilk, estop_n => estop, gpi_spare => '0',
            evt_in => '0' & rf_out, safe_out => safe, safe_evt_t => sevt,
            s_axi_aclk => aclk, s_axi_aresetn => aresetn,
            s_axi_awaddr => awaddr, s_axi_awprot => "000", s_axi_awvalid => awvalid, s_axi_awready => awready,
            s_axi_wdata => wdata, s_axi_wstrb => "1111", s_axi_wvalid => wvalid, s_axi_wready => wready,
            s_axi_bresp => bresp, s_axi_bvalid => bvalid, s_axi_bready => bready,
            s_axi_araddr => araddr, s_axi_arprot => "000", s_axi_arvalid => arvalid, s_axi_arready => arready,
            s_axi_rdata => rdata, s_axi_rresp => rresp, s_axi_rvalid => rvalid, s_axi_rready => rready);

    -- False detection: rf_out leaves rf_in during normal running
    monitor : process (aclk)
    begin
        if rising_edge(aclk) then
            if measuring and rf_out /= rf_in then
                false_trips <= false_trips + 1;
            end if;
        end if;
    end process;

    main : process
        variable v   : std_logic_vector(31 downto 0);
        variable t0  : time;
        variable ev0 : std_logic_vector(3 downto 0);

        procedure axi_write(a : natural; d : std_logic_vector(31 downto 0)) is
        begin
            awaddr <= std_logic_vector(to_unsigned(a, 12)); wdata <= d;
            awvalid <= '1'; wvalid <= '1';
            wait until rising_edge(aclk) and awready = '1';
            awvalid <= '0'; wvalid <= '0'; bready <= '1';
            wait until rising_edge(aclk) and bvalid = '1';
            bready <= '0';
        end procedure;

        procedure axi_read(a : natural; d : out std_logic_vector(31 downto 0)) is
        begin
            araddr <= std_logic_vector(to_unsigned(a, 12)); arvalid <= '1';
            wait until rising_edge(aclk) and arready = '1';
            arvalid <= '0'; rready <= '1';
            wait until rising_edge(aclk) and rvalid = '1';
            d := rdata; rready <= '0';
        end procedure;

        procedure check(cond : boolean; msg : string) is
        begin
            assert cond report "FAILED: " & msg severity failure;
        end procedure;
    begin
        wait for 100 ns;
        aresetn <= '1';
        wait for 100 ns;
        axi_read(16#00#, v);
        check(v = x"53460101", "safety ID");
        axi_read(16#38#, v);
        check(v = x"000186A0", "IN_FILTER at start-up (100 000)");
        axi_write(16#24#, x"00000000");                -- HPA_MASK = 0
        axi_write(16#04#, x"000000A5");                -- SAFE_LEVEL
        for f in PERIODS'range loop
            tl <= PERIODS(f);
            wait for 1 us;
            axi_write(16#2C#, x"00000001");            -- LCLK_CLEAR (frequency change)
            wait for 1 us;
            measuring <= true;
            wait for 200 us;
            measuring <= false;
            check(false_trips = 0, "false detection at " & time'image(PERIODS(f)) & ": " & integer'image(false_trips));
            axi_read(16#28#, v);
            check(v(1 downto 0) = "00", "LCLK_STATUS while running at " & time'image(PERIODS(f)));
            -- l_clk stops
            l_on <= false;
            t0 := now;
            wait until rf_out = x"A5" for 20 us;
            report "period " & time'image(PERIODS(f)) & ": loss declared in " & time'image(now - t0);
            check(rf_out = x"A5" and now - t0 <= 10 us, "l_clk loss in more than 10 us");
            check(safe = '1', "safe_out during the loss");
            wait for 20 us;
            l_on <= true;
            wait for 10 us;
            check(rf_out = x"A5", "forcing kept when l_clk comes back");
            axi_read(16#28#, v);
            check(v(1 downto 0) = "10", "LCLK_STATUS when l_clk comes back: latched only");
            axi_write(16#2C#, x"00000001");
            wait for 1 us;
            check(rf_out = rf_in and safe = '0', "LCLK_CLEAR");
        end loop;
        -- LCLK_CLEAR refused during the loss
        l_on <= false;
        wait for 15 us;
        axi_write(16#2C#, x"00000001");
        wait for 1 us;
        check(rf_out = x"A5", "LCLK_CLEAR refused during the loss");
        l_on <= true;
        wait for 5 us;
        axi_write(16#2C#, x"00000001");
        wait for 1 us;
        check(rf_out = rf_in, "LCLK_CLEAR after l_clk comes back");
        -- Input filter: IN_FILTER = 50 cycles (500 ns)
        axi_write(16#38#, x"00000032");
        for c in 0 to 1 loop
            -- 300 ns break: outputs forced during the break, no cause, no WTE cut, no event
            ev0 := sevt;
            if c = 0 then ilk <= '0'; else estop <= '0'; end if;
            wait until rf_out = x"A5" for 1 us;
            check(rf_out = x"A5", "short break: outputs forced");
            wait for 300 ns;
            check(safe = '0', "short break: WTE not cut");
            if c = 0 then ilk <= '1'; else estop <= '1'; end if;
            wait for 200 ns;
            check(rf_out = rf_in and safe = '0' and sevt = ev0, "short break: recovers by itself, no event");
            axi_read(16#0C#, v);
            check(v(5 downto 4) = "00", "short break: no latched cause");
            -- 2 us break: cause set 500 ns after the start
            if c = 0 then ilk <= '0'; else estop <= '0'; end if;
            t0 := now;
            wait until safe = '1' for 2 us;
            report "cause " & integer'image(c) & ": set in " & time'image(now - t0);
            check(safe = '1' and now - t0 >= 500 ns and now - t0 <= 700 ns, "long break: cause set after the filter");
            check(sevt /= ev0, "long break: event");
            wait for 1500 ns;
            if c = 0 then ilk <= '1'; else estop <= '1'; end if;
            wait for 200 ns;
            check(rf_out = x"A5", "long break: no recovery without clearing");
            axi_write(16#10#, x"00000030");
            wait for 200 ns;
            check(rf_out = rf_in and safe = '0', "long break: recovery after clearing");
        end loop;
        -- Interlock and emergency stop with IN_FILTER = 0 (no filter): 1 us at most, clearing refused
        -- while the cause is present
        axi_write(16#38#, x"00000000");
        for c in 0 to 1 loop
            if c = 0 then ilk <= '0'; else estop <= '0'; end if;
            t0 := now;
            wait until rf_out = x"A5" for 2 us;
            report "cause " & integer'image(c) & ": safe level in " & time'image(now - t0);
            check(now - t0 <= 1 us, "cut in more than 1 us");
            axi_write(16#10#, x"00000030");
            wait for 200 ns;
            check(rf_out = x"A5", "clearing refused while the cause is present");
            if c = 0 then ilk <= '1'; else estop <= '1'; end if;
            wait for 200 ns;
            check(rf_out = x"A5", "no recovery without clearing");
            axi_write(16#10#, x"00000030");
            wait for 200 ns;
            check(rf_out = rf_in, "recovery after clearing");
        end loop;
        report "RESULT: PASS block=sys_safety";
        done <= true;
        wait;
    end process;
end architecture;
