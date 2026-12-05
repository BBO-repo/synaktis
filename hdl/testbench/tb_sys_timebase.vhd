-- Testbench of sys_timebase (self-checking, no vectors). The second is reduced to 1 000 samples, one sample
-- every 4 l_clk cycles (4 ns), AXI at 10 ns. The counter starts near 2^32 to test the atomic read.
-- Checks the identity (DNA read from the DNA_PORT model, BUILD_HASH), also with l_clk stopped; counter,
-- arming, TAI, period and its errors, missing PPS; event log (order, reserve, mask, full FIFO); evt_in
-- timestamping; MCS gate; too-short PPS; SLVERR answer of the bridge without l_clk.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_sys_timebase is
end entity;

architecture sim of tb_sys_timebase is
    constant TL : time := 4 ns;
    constant TA : time := 10 ns;
    constant DNA_SIM  : std_logic_vector(56 downto 0) := 57x"1A5C3F0E9D2B4C7";
    constant HASH_SIM : std_logic_vector(31 downto 0) := x"B72ADF10";

    signal l_clk, aclk          : std_logic := '0';
    signal l_clk_en             : boolean := true;
    signal done                 : boolean := false;
    signal adc_valid, adc_ovf   : std_logic := '0';
    signal pps                  : std_logic := '0';
    signal evt_in               : std_logic_vector(8 downto 0) := (others => '0');
    signal ps_gpio              : std_logic := '0';
    signal sync_out, sync_oe, sync_mon : std_logic;
    signal aresetn              : std_logic := '0';
    signal awaddr, araddr       : std_logic_vector(11 downto 0) := (others => '0');
    signal awvalid, wvalid, bready, arvalid, rready : std_logic := '0';
    signal awready, wready, bvalid, arready, rvalid : std_logic;
    signal wdata, rdata         : std_logic_vector(31 downto 0) := (others => '0');
    signal bresp, rresp         : std_logic_vector(1 downto 0);

    -- PPS generator: period in samples, width in l_clk cycles
    signal n_samples                : natural := 0;
    signal pps_on            : boolean := false;
    signal pps_period              : natural := 1000;
    signal glitch_req           : boolean := false;
    signal n_pps_edges        : natural := 0;

    -- sync_out monitor
    signal n_sync              : natural := 0;
    signal sync_width            : natural := 0;
begin
    l_clk <= not l_clk after TL / 2 when l_clk_en and not done else l_clk when not done;
    aclk  <= not aclk after TA / 2 when not done;

    dut : entity work.sys_timebase
        generic map (COUNTER_INIT => x"00000000FFFFFE00", TIMEOUT_AXI => 200,
                     SIM_DNA => to_bitvector(DNA_SIM), SIM_HASH => HASH_SIM)
        port map (
            l_clk => l_clk, adc_valid => adc_valid, adc_ovf => adc_ovf, pps_in => pps, evt_in => evt_in,
            ps_sync_gpio => ps_gpio, sync_out => sync_out, sync_oe => sync_oe, sync_mon => sync_mon,
            s_axi_aclk => aclk, s_axi_aresetn => aresetn,
            s_axi_awaddr => awaddr, s_axi_awprot => "000", s_axi_awvalid => awvalid, s_axi_awready => awready,
            s_axi_wdata => wdata, s_axi_wstrb => "1111", s_axi_wvalid => wvalid, s_axi_wready => wready,
            s_axi_bresp => bresp, s_axi_bvalid => bvalid, s_axi_bready => bready,
            s_axi_araddr => araddr, s_axi_arprot => "000", s_axi_arvalid => arvalid, s_axi_arready => arready,
            s_axi_rdata => rdata, s_axi_rresp => rresp, s_axi_rvalid => rvalid, s_axi_rready => rready);

    -- One sample every 4 cycles
    samples : process (l_clk)
        variable k : natural range 0 to 3 := 0;
    begin
        if rising_edge(l_clk) then
            adc_valid <= '0';
            if k = 3 then
                k := 0;
                adc_valid <= '1';
                n_samples <= n_samples + 1;
            else
                k := k + 1;
            end if;
        end if;
    end process;

    -- Edges on a fixed grid: the period is read at the edge and applies to the next interval
    pps_generator : process
        variable t, p : natural := 1000;
    begin
        wait until n_samples >= t;
        p := pps_period;
        if glitch_req then
            wait until n_samples >= t + 300;
            pps <= '1';
            for k in 1 to 5 loop
                wait until rising_edge(l_clk);
            end loop;
            pps <= '0';
        elsif pps_on then
            pps <= '1';
            n_pps_edges <= n_pps_edges + 1;
            for k in 1 to 400 loop
                wait until rising_edge(l_clk);
            end loop;
            pps <= '0';
        end if;
        t := t + p;
    end process;

    sync_monitor : process (l_clk)
        variable n : natural := 0;
    begin
        if rising_edge(l_clk) then
            if sync_out = '1' and sync_oe = '1' then
                n := n + 1;
            elsif n > 0 then
                n_sync   <= n_sync + 1;
                sync_width <= n;
                n := 0;
            end if;
        end if;
    end process;

    main : process
        variable v, v2, ts1, ts2 : std_logic_vector(31 downto 0);
        variable resp            : std_logic_vector(1 downto 0);
        variable n0              : natural;

        procedure axi_write(a : natural; d : std_logic_vector(31 downto 0)) is
        begin
            awaddr  <= std_logic_vector(to_unsigned(a, 12));
            wdata   <= d;
            awvalid <= '1';
            wvalid  <= '1';
            wait until rising_edge(aclk) and awready = '1';
            awvalid <= '0';
            wvalid  <= '0';
            bready  <= '1';
            wait until rising_edge(aclk) and bvalid = '1';
            bready  <= '0';
            assert bresp = "00" report "write refused at " & integer'image(a) severity failure;
        end procedure;

        procedure axi_read_r(a : natural; d : out std_logic_vector(31 downto 0); r : out std_logic_vector(1 downto 0)) is
        begin
            araddr  <= std_logic_vector(to_unsigned(a, 12));
            arvalid <= '1';
            wait until rising_edge(aclk) and arready = '1';
            arvalid <= '0';
            rready  <= '1';
            wait until rising_edge(aclk) and rvalid = '1';
            d := rdata;
            r := rresp;
            rready <= '0';
        end procedure;

        procedure axi_read(a : natural; d : out std_logic_vector(31 downto 0)) is
            variable r : std_logic_vector(1 downto 0);
        begin
            axi_read_r(a, d, r);
            assert r = "00" report "read refused at " & integer'image(a) severity failure;
        end procedure;

        function u(x : std_logic_vector) return natural is
        begin
            return to_integer(unsigned(x));
        end function;

        procedure wait_samples(n : natural) is
            variable d : natural;
        begin
            d := n_samples;
            wait until n_samples >= d + n;
        end procedure;

        procedure wait_pps(n : natural) is
            variable d : natural;
        begin
            d := n_pps_edges;
            wait until n_pps_edges >= d + n;
            wait_samples(50);
        end procedure;

        procedure check(cond : boolean; msg : string) is
        begin
            assert cond report "FAILED: " & msg severity failure;
        end procedure;

        procedure log_entry(code : natural; msg : string) is
            variable e : std_logic_vector(31 downto 0);
        begin
            axi_read(16#7C#, e);
            check(u(e(23 downto 16)) = code, msg & ": code " & integer'image(u(e(23 downto 16))));
            axi_write(16#80#, x"00000001");
        end procedure;
    begin
        wait for 100 ns;
        aresetn <= '1';

        -- Identity. DNA_HI bit 31 at 0 until the DNA read is finished (59 AXI cycles)
        axi_read(16#5C#, v);
        check(v(31) = '0', "DNA not valid yet just after reset");
        wait for 1 us;
        axi_read(16#58#, v);
        check(v = DNA_SIM(31 downto 0), "DNA_LO = " & to_hstring(v));
        axi_read(16#5C#, v);
        check(v(31) = '1' and v(30 downto 25) = "000000" and v(24 downto 0) = DNA_SIM(56 downto 32),
                 "DNA_HI = " & to_hstring(v));
        axi_read(16#60#, v);
        check(v = HASH_SIM, "BUILD_HASH = " & to_hstring(v));
        axi_write(16#58#, x"FFFFFFFF");                               -- read-only register
        axi_read(16#58#, v);
        check(v = DNA_SIM(31 downto 0), "DNA_LO unchanged after a write");

        -- ID and atomic read (the counter starts at 2^32 - 512)
        axi_read(16#00#, v);
        check(v = x"54420103", "ID");
        axi_read(16#10#, v);
        check(u(v(31 downto 16)) = 16#FFFF#, "counter close to 2^32");
        wait_samples(600);
        axi_read(16#14#, v2);
        check(u(v2) = 0, "high word latched by the read of the low word");
        axi_read(16#10#, v);
        axi_read(16#14#, v2);
        check(u(v2) = 1, "high word after crossing 2^32");

        -- Configuration
        axi_write(16#2C#, std_logic_vector(to_unsigned(1000, 32)));   -- EXPECTED_FS
        axi_write(16#34#, std_logic_vector(to_unsigned(2, 32)));      -- PERIOD_TOL
        axi_write(16#9C#, x"00000000");                               -- PPS_MIN_WIDTH
        axi_write(16#68#, x"00000003");                               -- log enabled, reset

        -- The counter advances one step per sample
        axi_read(16#10#, ts1);
        wait_samples(400);
        axi_read(16#10#, ts2);
        check(u(ts2) - u(ts1) >= 395 and u(ts2) - u(ts1) <= 430, "counter rate");

        -- Arming, TAI, period
        axi_write(16#38#, std_logic_vector(to_unsigned(1000, 32)));   -- TAI_LO
        axi_write(16#3C#, x"00000000");                               -- TAI_HI
        axi_write(16#04#, x"00000001");                               -- arming
        pps_on <= true;
        wait_pps(1);
        axi_read(16#08#, v);
        check(v(0) = '1' and v(2) = '0', "STATUS after arming");
        axi_read(16#18#, v);
        check(u(v) = 0, "PPS_LATCH = 0 at the arming PPS");
        axi_read(16#10#, v);
        check(u(v) >= 45 and u(v) <= 90, "counter restarted from 0 at the edge");
        axi_read(16#38#, v);
        check(u(v) = 1000, "TAI loaded at the PPS");
        wait_pps(1);
        axi_read(16#18#, v);
        check(u(v) >= 999 and u(v) <= 1001, "PPS_LATCH at the next PPS");
        axi_read(16#20#, v);
        check(u(v) >= 999 and u(v) <= 1001, "PPS_PERIOD");
        axi_read(16#38#, v);
        check(u(v) = 1001, "TAI + 1 at the PPS");
        axi_read(16#30#, v);
        check(u(v) = 0, "no period error");

        -- Period out of tolerance
        pps_period <= 1005;
        wait_pps(1);
        pps_period <= 1000;
        wait_pps(1);
        axi_read(16#30#, v);
        check(u(v) = 1, "PERIOD_ERR after a period of 1005");
        axi_read(16#28#, v);
        check(u(v) >= 1004 and u(v) <= 1006, "PERIOD_MAX");
        axi_read(16#08#, v);
        check(v(3) = '1', "period error latched");

        -- Missing PPS, then back
        pps_on <= false;
        wait_samples(2000);
        axi_read(16#08#, v);
        check(v(1) = '1', "missing PPS reported");
        pps_on <= true;
        wait_pps(1);
        axi_read(16#08#, v);
        check(v(1) = '0', "PPS back");

        -- Log in order: ARMED, PERIOD_ERR, PPS_LOST, PPS_BACK, PERIOD_ERR
        axi_read(16#70#, v);
        check(u(v(10 downto 0)) = 5, "log level: " & integer'image(u(v(10 downto 0))));
        log_entry(16#01#, "ARMED");
        log_entry(16#82#, "PERIOD_ERR");
        log_entry(16#81#, "PPS_LOST");
        log_entry(16#02#, "PPS_BACK");
        log_entry(16#82#, "PERIOD_ERR after PPS back");
        axi_read(16#84#, v);
        check(u(v) = 0, "no loss");

        -- evt_in inputs: two edges 37 samples apart, two simultaneous inputs
        evt_in(3) <= '1';
        wait_samples(37);
        evt_in(3) <= '0';
        wait_samples(10);
        evt_in(0) <= '1';
        evt_in(5) <= '1';
        wait_samples(10);
        axi_read(16#40#, v);
        check(u(v(6 downto 0)) = 4, "evt_in FIFO level");
        axi_read(16#44#, ts1);
        axi_read(16#4C#, v);
        check(u(v(3 downto 0)) = 3 and v(8) = '1', "rising edge of evt_in(3)");
        axi_write(16#4C#, x"00000000");
        axi_read(16#44#, ts2);
        axi_read(16#4C#, v);
        check(u(v(3 downto 0)) = 3 and v(8) = '0', "falling edge of evt_in(3)");
        check(u(ts2) - u(ts1) >= 36 and u(ts2) - u(ts1) <= 38, "distance between the edges of evt_in(3)");
        axi_write(16#4C#, x"00000000");
        axi_read(16#44#, ts1);
        axi_write(16#4C#, x"00000000");
        axi_read(16#44#, ts2);
        check(ts1 = ts2, "simultaneous edges of evt_in(0) and evt_in(5) get the same timestamp");
        axi_write(16#4C#, x"00000000");

        -- Reserve, mask, full queue
        axi_write(16#68#, x"00000003");
        for k in 0 to 799 loop
            axi_write(16#88#, x"0010" & std_logic_vector(to_unsigned(k, 16)));
        end loop;
        axi_read(16#70#, v);
        check(u(v(10 downto 0)) = 768, "768 information entries at most");
        axi_read(16#84#, v);
        check(u(v) = 32, "32 information entries lost");
        for k in 0 to 9 loop
            axi_write(16#88#, x"0090" & std_logic_vector(to_unsigned(k, 16)));
        end loop;
        axi_read(16#70#, v);
        check(u(v(10 downto 0)) = 778, "errors accepted in the reserve");
        axi_write(16#6C#, x"00008000");                               -- masks the PS source
        for k in 0 to 4 loop
            axi_write(16#88#, x"0010" & std_logic_vector(to_unsigned(k, 16)));
        end loop;
        axi_write(16#88#, x"00900000");
        axi_read(16#70#, v);
        check(u(v(10 downto 0)) = 779, "mask: information ignored, error accepted");
        axi_read(16#84#, v);
        check(u(v) = 32, "the mask does not count losses");
        axi_write(16#6C#, x"00000000");
        for k in 0 to 299 loop
            axi_write(16#88#, x"0090" & std_logic_vector(to_unsigned(k, 16)));
        end loop;
        axi_read(16#70#, v);
        check(u(v(10 downto 0)) = 1024, "queue full");
        axi_read(16#84#, v);
        check(u(v) = 87, "losses with a full queue: " & integer'image(u(v)));
        axi_read(16#7C#, v);
        check(v = x"0F100000", "oldest entry kept");
        axi_read(16#74#, ts1);
        axi_write(16#80#, x"00000001");
        axi_read(16#7C#, v);
        check(v = x"0F100001", "order of the entries");
        axi_read(16#74#, ts2);
        check(u(ts2) >= u(ts1), "increasing timestamps");
        axi_read(16#70#, v);
        check(u(v(10 downto 0)) = 1023, "LOG_POP removes one entry");

        -- MCS gate
        axi_write(16#68#, x"00000003");
        axi_write(16#8C#, x"00000000");                               -- SYNC_SRC = 0: PS GPIO
        ps_gpio <= '1';
        wait for 20 ns;
        check(sync_out = '1' and sync_oe = '1' and sync_mon = '1', "mode 0: GPIO copied");
        ps_gpio <= '0';
        wait for 20 ns;
        axi_write(16#8C#, x"00000002");                               -- high impedance
        check(sync_oe = '0', "mode 2: high impedance");
        axi_write(16#8C#, x"00000001");                               -- PPS gate, arming by GPIO
        n0 := n_sync;
        wait_pps(3);
        check(n_sync = n0, "no pulse without arming");
        ps_gpio <= '1';
        wait for 200 ns;
        ps_gpio <= '0';
        wait for 200 ns;
        axi_read(16#90#, v);
        check(v(0) = '1', "gate armed by the GPIO");
        wait_pps(1);
        axi_read(16#18#, ts1);
        axi_read(16#94#, ts2);
        check(abs(u(ts2) - u(ts1)) <= 2, "SYNC_TS at PPS_LATCH");
        wait_pps(2);
        check(n_sync = n0 + 1, "a single pulse per arming: " & integer'image(n_sync - n0) & " width " & integer'image(sync_width));
        check(sync_width >= 395 and sync_width <= 410, "closing at the end of the PPS");
        axi_write(16#8C#, x"00001111");                               -- arming by register, closing at the edge
        wait_pps(2);
        check(n_sync = n0 + 2, "arming by register");
        check(sync_width <= 10, "closing at the edge: " & integer'image(sync_width));
        axi_read(16#90#, v);
        check(u(v(31 downto 16)) = 2 and v(0) = '0', "SYNC_STATUS");
        log_entry(16#04#, "SYNC_ARMED");
        log_entry(16#05#, "SYNC_PULSE");
        log_entry(16#04#, "SYNC_ARMED");
        log_entry(16#05#, "SYNC_PULSE");

        -- Too-short PPS
        axi_write(16#9C#, std_logic_vector(to_unsigned(20, 32)));     -- minimum width 20 cycles
        axi_read(16#18#, ts1);
        glitch_req <= true;
        wait until pps = '1';
        wait until pps = '0';
        glitch_req <= false;
        wait_samples(50);
        axi_read(16#18#, ts2);
        check(ts1 = ts2, "glitch ignored");
        log_entry(16#84#, "PPS_GLITCH");
        wait_pps(1);
        axi_read(16#20#, v);
        check(u(v) >= 1999 and u(v) <= 2001, "period measured skipping the glitch: " & integer'image(u(v)));

        -- Bridge: l_clk stopped, SLVERR answer instead of blocking the bus
        l_clk_en <= false;
        wait for 100 ns;
        axi_read_r(16#00#, v, resp);
        check(resp = "10" and v = x"DEADBEEF", "give-up without l_clk");
        -- Identity readable without l_clk (OKAY answer of the bridge)
        axi_read_r(16#58#, v, resp);
        check(resp = "00" and v = DNA_SIM(31 downto 0), "DNA_LO without l_clk");
        axi_read_r(16#5C#, v, resp);
        check(resp = "00" and v(31) = '1' and v(24 downto 0) = DNA_SIM(56 downto 32), "DNA_HI without l_clk");
        axi_read_r(16#60#, v, resp);
        check(resp = "00" and v = HASH_SIM, "BUILD_HASH without l_clk");
        l_clk_en <= true;
        wait for 1 us;
        axi_read(16#00#, v);
        check(v = x"54420103", "recovery after l_clk is back");

        report "RESULT: PASS block=sys_timebase";
        done <= true;
        wait;
    end process;
end architecture;
