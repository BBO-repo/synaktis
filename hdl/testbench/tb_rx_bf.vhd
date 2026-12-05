-- Testbench of rx_bf, with sys_timebase (counter, log). One sample every 4 l_clk cycles (4 ns), AXI at 10 ns.
-- The counter starts at 2^32 - 3000 (2^32 is crossed during the windows).
--
-- Part 1: RX1 and RX2 carry tones, a tx_chirp and pseudo-random noise; correction, beam sets and a test
-- equalizer are programmed, then 16 windows (M1, M2, M3; x1, x2, x4; contiguous, continuous, overlapping,
-- test pattern, snapshot). The testbench writes the inputs (rx_bf_in.txt), the register writes
-- (rx_bf_regs.txt), the elements sent to the two DMAs, the log and the snapshots (rx_bf_out.txt);
-- pc/rx_bf_model.py compares them with the Python model, element by element.
-- Part 2: cases checked here (transparent mode, full queue, flush, overflows, sys_timebase log, l_clk loss).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.textio.all;

entity tb_rx_bf is
end entity;

architecture sim of tb_rx_bf is
    constant TL : time := 4 ns;
    constant TA : time := 10 ns;
    constant ADVANCE_EXP : natural := 344;

    signal l_clk, aclk          : std_logic := '0';
    signal l_on                 : boolean := true;
    signal done                 : boolean := false;
    signal adc_valid            : std_logic := '0';
    signal cnt                  : std_logic_vector(63 downto 0);
    signal sync_out, sync_oe, sync_mon : std_logic;
    signal aresetn              : std_logic := '0';
    signal adc_i0, adc_q0, adc_i1, adc_q1 : std_logic_vector(15 downto 0) := (others => '0');
    signal f_v, b_v             : std_logic;
    signal f_i0, f_q0, f_i1, f_q1, b_i, b_q : std_logic_vector(15 downto 0);
    signal bf_ovf               : std_logic := '0';
    signal evt_v                : std_logic_vector(1 downto 0);
    signal evt_code             : std_logic_vector(15 downto 0);
    signal evt_arg              : std_logic_vector(31 downto 0);
    signal evt_ts               : std_logic_vector(127 downto 0);

    -- AXI buses: t = sys_timebase, r = rx_bf
    signal t_awaddr, t_araddr   : std_logic_vector(11 downto 0) := (others => '0');
    signal r_awaddr, r_araddr   : std_logic_vector(15 downto 0) := (others => '0');
    signal t_awvalid, t_wvalid, t_bready, t_arvalid, t_rready : std_logic := '0';
    signal r_awvalid, r_wvalid, r_bready, r_arvalid, r_rready : std_logic := '0';
    signal t_awready, t_wready, t_bvalid, t_arready, t_rvalid : std_logic;
    signal r_awready, r_wready, r_bvalid, r_arready, r_rvalid : std_logic;
    signal t_wdata, r_wdata     : std_logic_vector(31 downto 0) := (others => '0');
    signal t_rdata, r_rdata     : std_logic_vector(31 downto 0);
    signal t_bresp, t_rresp, r_bresp, r_rresp : std_logic_vector(1 downto 0);

    signal dump_on              : boolean := true;
    signal mode_tr              : boolean := true;       -- rx_bf in transparent mode
    signal n_tr_err            : natural := 0;
    signal n_a, n_b           : natural := 0;
    file fo                     : text open write_mode is "rx_bf_out.txt";

    function s16(x : real) return std_logic_vector is
    begin
        return std_logic_vector(to_signed(integer(round(x)), 16));
    end function;
begin
    l_clk <= not l_clk after TL / 2 when not done and l_on;
    aclk  <= not aclk after TA / 2 when not done;

    tb : entity work.sys_timebase
        generic map (COUNTER_INIT => x"00000000FFFFF448", TIMEOUT_AXI => 200)
        port map (
            l_clk => l_clk, adc_valid => adc_valid, adc_ovf => '0', pps_in => '0', evt_in => (others => '0'),
            ps_sync_gpio => '0', sync_out => sync_out, sync_oe => sync_oe, sync_mon => sync_mon,
            counter => cnt, rxb_evt_v => evt_v, rxb_evt_code => evt_code, rxb_evt_arg => evt_arg,
            rxb_evt_ts => evt_ts,
            s_axi_aclk => aclk, s_axi_aresetn => aresetn,
            s_axi_awaddr => t_awaddr, s_axi_awprot => "000", s_axi_awvalid => t_awvalid, s_axi_awready => t_awready,
            s_axi_wdata => t_wdata, s_axi_wstrb => "1111", s_axi_wvalid => t_wvalid, s_axi_wready => t_wready,
            s_axi_bresp => t_bresp, s_axi_bvalid => t_bvalid, s_axi_bready => t_bready,
            s_axi_araddr => t_araddr, s_axi_arprot => "000", s_axi_arvalid => t_arvalid, s_axi_arready => t_arready,
            s_axi_rdata => t_rdata, s_axi_rresp => t_rresp, s_axi_rvalid => t_rvalid, s_axi_rready => t_rready);

    rxbf : entity work.rx_bf
        generic map (TIMEOUT_AXI => 200)
        port map (
            l_clk => l_clk, counter => cnt, adc_valid => adc_valid,
            adc_i0 => adc_i0, adc_q0 => adc_q0, adc_i1 => adc_i1, adc_q1 => adc_q1,
            fifo_valid => f_v, fifo_i0 => f_i0, fifo_q0 => f_q0, fifo_i1 => f_i1, fifo_q1 => f_q1,
            bf_valid => b_v, bf_i => b_i, bf_q => b_q, bf_ovf => bf_ovf,
            evt_v => evt_v, evt_code => evt_code, evt_arg => evt_arg, evt_ts => evt_ts,
            s_axi_aclk => aclk, s_axi_aresetn => aresetn,
            s_axi_awaddr => r_awaddr, s_axi_awprot => "000", s_axi_awvalid => r_awvalid, s_axi_awready => r_awready,
            s_axi_wdata => r_wdata, s_axi_wstrb => "1111", s_axi_wvalid => r_wvalid, s_axi_wready => r_wready,
            s_axi_bresp => r_bresp, s_axi_bvalid => r_bvalid, s_axi_bready => r_bready,
            s_axi_araddr => r_araddr, s_axi_arprot => "000", s_axi_arvalid => r_arvalid, s_axi_arready => r_arready,
            s_axi_rdata => r_rdata, s_axi_rresp => r_rresp, s_axi_rvalid => r_rvalid, s_axi_rready => r_rready);

    -- ADC source: one sample every 4 cycles; RX1 = tone + tx_chirp + noise, RX2 = phase-shifted tone +
    -- negative tone + noise (12 bits sign-extended, like axi_ad9361); each sample is written with its
    -- date to rx_bf_in.txt
    source : process (l_clk)
        file fi        : text open write_mode is "rx_bf_in.txt";
        variable l     : line;
        variable ph    : natural := 0;
        variable k     : natural := 0;
        variable lcg   : unsigned(31 downto 0) := x"12345678";
        variable a, b, c, e, t : real;
        variable n1, n2, n3, n4 : integer;
        variable i0, q0, i1, q1 : std_logic_vector(15 downto 0);
    begin
        if rising_edge(l_clk) then
            adc_valid <= '0';
            if ph = 3 then
                ph := 0;
                t := real(k);
                lcg := resize(lcg * 1664525, 32) + 1013904223; n1 := to_integer(lcg(31 downto 25)) - 64;
                lcg := resize(lcg * 1664525, 32) + 1013904223; n2 := to_integer(lcg(31 downto 25)) - 64;
                lcg := resize(lcg * 1664525, 32) + 1013904223; n3 := to_integer(lcg(31 downto 25)) - 64;
                lcg := resize(lcg * 1664525, 32) + 1013904223; n4 := to_integer(lcg(31 downto 25)) - 64;
                a := MATH_2_PI * 0.0371 * t;
                b := MATH_2_PI * (0.00002 * t * t mod 1.0);
                c := MATH_2_PI * (-0.11) * t;
                i0 := s16(1100.0 * cos(a) + 450.0 * cos(b) + real(n1));
                q0 := s16(1100.0 * sin(a) + 450.0 * sin(b) + real(n2));
                i1 := s16(950.0 * cos(a + 1.0) + 650.0 * cos(c) + real(n3));
                q1 := s16(950.0 * sin(a + 1.0) + 650.0 * sin(c) + real(n4));
                adc_i0 <= i0; adc_q0 <= q0; adc_i1 <= i1; adc_q1 <= q1;
                adc_valid <= '1';
                write(l, to_integer(unsigned(cnt(31 downto 0)))); write(l, ' ');
                write(l, to_integer(signed(i0))); write(l, ' '); write(l, to_integer(signed(q0))); write(l, ' ');
                write(l, to_integer(signed(i1))); write(l, ' '); write(l, to_integer(signed(q1)));
                writeline(fi, l);
                k := k + 1;
            else
                ph := ph + 1;
            end if;
        end if;
    end process;

    -- Outputs to the two DMAs, rx_bf log; transparent mode: output = input
    monitor : process (l_clk)
        variable l : line;
        alias mode_r is <<signal .tb_rx_bf.rxbf.mode : std_logic>>;
    begin
        if rising_edge(l_clk) then
            if mode_tr then
                if f_v /= adc_valid or (adc_valid = '1' and (f_i0 /= adc_i0 or f_q0 /= adc_q0 or f_i1 /= adc_i1
                                                               or f_q1 /= adc_q1)) then
                    n_tr_err <= n_tr_err + 1;
                end if;
            elsif dump_on then
                if f_v = '1' and mode_r = '1' then
                    write(l, string'("A "));
                    write(l, to_integer(signed(f_i0))); write(l, ' '); write(l, to_integer(signed(f_q0))); write(l, ' ');
                    write(l, to_integer(signed(f_i1))); write(l, ' '); write(l, to_integer(signed(f_q1)));
                    writeline(fo, l);
                    n_a <= n_a + 1;
                end if;
            end if;
            if dump_on and b_v = '1' then
                write(l, string'("B "));
                write(l, to_integer(signed(b_i))); write(l, ' '); write(l, to_integer(signed(b_q)));
                writeline(fo, l);
                n_b <= n_b + 1;
            end if;
            if dump_on then
                for c in 0 to 1 loop
                    if evt_v(c) = '1' then
                        write(l, string'("E ")); write(l, c); write(l, ' ');
                        write(l, to_integer(unsigned(evt_code(8 * c + 7 downto 8 * c)))); write(l, ' ');
                        write(l, to_integer(unsigned(evt_arg(16 * c + 15 downto 16 * c)))); write(l, ' ');
                        write(l, to_integer(unsigned(evt_ts(64 * c + 31 downto 64 * c))));
                        writeline(fo, l);
                    end if;
                end loop;
            end if;
        end if;
    end process;

    main : process
        file sc        : text open write_mode is "rx_bf_regs.txt";
        variable l     : line;
        variable v     : std_logic_vector(31 downto 0);
        variable b0    : unsigned(63 downto 0);
        variable n     : natural;

        type bus_t is (BT, BR);
        procedure axi_write(bl : bus_t; a : natural; d : std_logic_vector(31 downto 0)) is
        begin
            case bl is
                when BR =>
                    r_awaddr <= std_logic_vector(to_unsigned(a, 16)); r_wdata <= d;
                    r_awvalid <= '1'; r_wvalid <= '1';
                    wait until rising_edge(aclk) and r_awready = '1';
                    r_awvalid <= '0'; r_wvalid <= '0'; r_bready <= '1';
                    wait until rising_edge(aclk) and r_bvalid = '1';
                    r_bready <= '0';
                    assert r_bresp = "00" report "rx_bf write refused at " & integer'image(a) severity failure;
                    -- trace for the model: address, value, counter at the end of the write
                    write(l, string'("w ")); write(l, a); write(l, ' ');
                    write(l, to_integer(unsigned(d(31 downto 16)))); write(l, ' ');
                    write(l, to_integer(unsigned(d(15 downto 0)))); write(l, ' ');
                    write(l, to_integer(unsigned(cnt(31 downto 0))));
                    writeline(sc, l);
                when BT =>
                    t_awaddr <= std_logic_vector(to_unsigned(a, 12)); t_wdata <= d;
                    t_awvalid <= '1'; t_wvalid <= '1';
                    wait until rising_edge(aclk) and t_awready = '1';
                    t_awvalid <= '0'; t_wvalid <= '0'; t_bready <= '1';
                    wait until rising_edge(aclk) and t_bvalid = '1';
                    t_bready <= '0';
            end case;
        end procedure;

        procedure axi_read(bl : bus_t; a : natural; d : out std_logic_vector(31 downto 0)) is
        begin
            case bl is
                when BR =>
                    r_araddr <= std_logic_vector(to_unsigned(a, 16)); r_arvalid <= '1';
                    wait until rising_edge(aclk) and r_arready = '1';
                    r_arvalid <= '0'; r_rready <= '1';
                    wait until rising_edge(aclk) and r_rvalid = '1';
                    d := r_rdata; r_rready <= '0';
                when BT =>
                    t_araddr <= std_logic_vector(to_unsigned(a, 12)); t_arvalid <= '1';
                    wait until rising_edge(aclk) and t_arready = '1';
                    t_arvalid <= '0'; t_rready <= '1';
                    wait until rising_edge(aclk) and t_rvalid = '1';
                    d := t_rdata; t_rready <= '0';
            end case;
        end procedure;

        procedure check(cond : boolean; msg : string) is
        begin
            assert cond report "FAILED: " & msg severity failure;
        end procedure;

        procedure check_reg(a : natural; expected : natural; msg : string) is
            variable r : std_logic_vector(31 downto 0);
        begin
            axi_read(BR, a, r);
            check(to_integer(unsigned(r)) = expected,
                     msg & " = " & integer'image(to_integer(unsigned(r))) & ", expected " & integer'image(expected));
        end procedure;

        -- weight a*exp(j*phi) in Q1.15: I on 31:16, Q on 15:0
        function weight(a, phi_deg : real) return std_logic_vector is
            variable p : real := phi_deg * MATH_PI / 180.0;
        begin
            return s16(32767.0 * a * cos(p)) & s16(32767.0 * a * sin(p));
        end function;

        function delay(di, df : natural) return std_logic_vector is
        begin
            return std_logic_vector(to_unsigned(df * 256 + di, 32));
        end function;

        -- flags: mode (1 M1, 2 M2, 3 M3), ratio (0 x1, 1 x2, 2 x4), raw_cal, rx_mask, set
        function flags(m, r, raw, msk, j : natural) return std_logic_vector is
        begin
            return std_logic_vector(to_unsigned(j * 256 + msk * 32 + raw * 16 + r * 4 + m, 32));
        end function;

        procedure push_window(t : unsigned(63 downto 0); dur, m, r, raw, msk, j : natural) is
        begin
            axi_write(BR, 16#10#, std_logic_vector(t(31 downto 0)));
            axi_write(BR, 16#14#, std_logic_vector(t(63 downto 32)));
            axi_write(BR, 16#18#, std_logic_vector(to_unsigned(dur, 32)));
            axi_write(BR, 16#1C#, flags(m, r, raw, msk, j));
            axi_write(BR, 16#20#, x"00000001");
        end procedure;

        procedure wait_count(t : unsigned(63 downto 0)) is
        begin
            while unsigned(cnt) < t loop
                wait until rising_edge(aclk);
            end loop;
        end procedure;

        procedure out_line(s : string) is
        begin
            write(l, s);
            writeline(fo, l);
        end procedure;

        procedure read_snapshot(name : string) is
            variable r, info : std_logic_vector(31 downto 0);
        begin
            axi_read(BR, 16#5C#, info);
            write(l, string'("S ")); write(l, name); write(l, ' ');
            write(l, to_integer(unsigned(info(13 downto 0)))); write(l, ' ');
            write(l, to_integer(unsigned(info(31 downto 16)))); write(l, ' ');
            axi_read(BR, 16#54#, r);
            write(l, to_integer(unsigned(r)));
            writeline(fo, l);
            for k in 0 to to_integer(unsigned(info(13 downto 0))) - 1 loop
                axi_read(BR, 16#8000# + 4 * k, r);
                write(l, string'("s ")); write(l, to_integer(signed(r(31 downto 16)))); write(l, ' ');
                write(l, to_integer(signed(r(15 downto 0))));
                writeline(fo, l);
            end loop;
        end procedure;
    begin
        wait for 100 ns;
        aresetn <= '1';
        wait for 200 ns;

        -------------------------------------------------------------------------------------------
        -- Part 1. Identity, transparent mode during configuration
        axi_read(BR, 16#00#, v);
        check(v = x"52420100", "rx_bf ID");
        check_reg(16#0C#, ADVANCE_EXP, "ADVANCE");
        axi_read(BT, 16#00#, v);
        check(v = x"54420103", "timebase ID");

        -- Correction: weights, integer and fractional delays, test equalizer on RX2
        axi_write(BR, 16#80#, weight(0.8, 30.0));
        axi_write(BR, 16#84#, delay(2, 17));
        axi_write(BR, 16#88#, weight(0.9, -20.0));
        axi_write(BR, 16#8C#, delay(0, 40));
        axi_write(BR, 16#240#, std_logic_vector(to_signed(78643, 32)));     -- RX2: c0 = 0.6
        axi_write(BR, 16#248#, std_logic_vector(to_signed(52429, 32)));     --       c1 = 0.4
        axi_write(BR, 16#24C#, std_logic_vector(to_signed(-13107, 32)));    --       c1 Q = -0.1
        -- Beam sets: 1 (short delays), 2 (long delays), 3 (RX1 only through the mask)
        axi_write(BR, 16#110#, weight(0.7, 45.0));
        axi_write(BR, 16#114#, delay(3, 10));
        axi_write(BR, 16#118#, weight(0.6, -60.0));
        axi_write(BR, 16#11C#, delay(0, 50));
        axi_write(BR, 16#120#, weight(0.95, 170.0));
        axi_write(BR, 16#124#, delay(200, 63));
        axi_write(BR, 16#128#, weight(1.0, 0.0));
        axi_write(BR, 16#12C#, delay(17, 1));
        axi_write(BR, 16#130#, weight(0.5, -90.0));
        axi_write(BR, 16#134#, delay(1, 32));
        axi_write(BR, 16#138#, weight(0.5, 90.0));
        axi_write(BR, 16#13C#, delay(5, 5));
        axi_read(BR, 16#124#, v);
        check(v = x"00003FC8", "read-back of a set delay");
        axi_read(BR, 16#24C#, v);
        check(v = std_logic_vector(to_signed(-13107, 32)), "read-back of an equalizer coefficient");

        -- Rejected at write: late, invalid (x2 ratio and odd t_open)
        b0 := unsigned(cnt);
        push_window(b0 + 100, 400, 2, 0, 1, 3, 0);
        b0 := unsigned(cnt) + 1001;
        push_window(b0, 400, 2, 1, 1, 3, 0);
        check_reg(16#34#, 1, "EVT_LATE");
        check_reg(16#3C#, 1, "EVT_BAD");
        check_reg(16#28#, 0, "EVT_ACCEPTED");

        -- Snapshot armed, rx_bf active, 16 windows
        mode_tr <= false;
        axi_write(BR, 16#04#, x"00000041");
        b0 := (unsigned(cnt) + 1200) and not to_unsigned(15, 64);
        push_window(b0,          600, 3, 0, 1, 3, 1);    -- W1 : M3 x1, set 1 (snapshot)
        push_window(b0 + 1000,   800, 2, 1, 0, 3, 2);    -- W2 : M2 x2 raw, set 2
        push_window(b0 + 2200,   400, 1, 2, 1, 3, 1);    -- W3 : M1 x4
        push_window(b0 + 2800,   200, 2, 1, 1, 3, 1);    -- W4 : M2 x2
        push_window(b0 + 3000,   200, 3, 1, 1, 3, 1);    -- W5 : M3 x2, contiguous
        push_window(b0 + 3600,   400, 1, 2, 1, 1, 3);    -- W6 : M1 x4, RX1 only
        push_window(b0 + 4000,   400, 1, 2, 1, 1, 3);    -- W7 : M1 x4, contiguous
        push_window(b0 + 4800,     0, 3, 2, 1, 3, 1);    -- W8 : M3 x4 continuous
        push_window(b0 + 5600,   400, 2, 2, 1, 3, 1);    -- W9 : M2 x4, closes W8
        push_window(b0 + 6400,   100, 2, 0, 1, 3, 1);    -- W10: M2 x1
        push_window(b0 + 6504,   100, 3, 0, 1, 3, 1);    -- W11: M3 x1, gap of 4
        push_window(b0 + 7000,   300, 2, 0, 1, 3, 1);    -- W12: M2 x1
        push_window(b0 + 7200,   100, 2, 0, 1, 3, 1);    -- W13: inside W12, removed as late
        push_window(b0 + 7400,   100, 2, 0, 1, 3, 1);    -- W14: M2 x1
        push_window(b0 + 7800,   200, 3, 1, 1, 3, 1);    -- W15: M3 x2, test pattern
        push_window(b0 + 8400,  9000, 3, 0, 1, 3, 2);    -- W16: M3 x1, 9 000 samples (full snapshot)
        check_reg(16#28#, 16, "EVT_ACCEPTED");
        check_reg(16#40#, 16, "QUEUE_LEVEL");

        wait_count(b0 + 1100);
        read_snapshot("1");
        wait_count(b0 + 7600);
        axi_write(BR, 16#04#, x"00000003");               -- test pattern
        wait_count(b0 + 8100);
        axi_write(BR, 16#04#, x"00000041");               -- no test pattern, snapshot re-armed
        wait_count(b0 + 17600);
        check_reg(16#2C#, 15, "EVT_DONE");
        check_reg(16#34#, 2, "EVT_LATE");
        check_reg(16#40#, 0, "QUEUE_LEVEL");
        check_reg(16#44#, 0, "OVF_FIFO");
        axi_read(BR, 16#08#, v);
        check(v(0) = '0' and v(3) = '1', "STATUS: window closed, snapshot done");
        read_snapshot("2");
        axi_read(BR, 16#4C#, v);
        write(l, string'("C ita ")); write(l, to_integer(unsigned(v))); writeline(fo, l);
        axi_read(BR, 16#50#, v);
        write(l, string'("C itb ")); write(l, to_integer(unsigned(v))); writeline(fo, l);
        -- sys_timebase log: entries of source 4
        n := 0;
        for k in 0 to 200 loop
            axi_read(BT, 16#70#, v);
            exit when v(16) = '1' or unsigned(v(10 downto 0)) = 0;
            axi_read(BT, 16#74#, v);
            write(l, string'("L ")); write(l, to_integer(unsigned(v))); write(l, ' ');
            axi_read(BT, 16#7C#, v);
            write(l, to_integer(unsigned(v(31 downto 24)))); write(l, ' ');
            write(l, to_integer(unsigned(v(23 downto 16)))); write(l, ' ');
            write(l, to_integer(unsigned(v(15 downto 0))));
            writeline(fo, l);
            axi_write(BT, 16#80#, x"00000001");
            n := n + 1;
        end loop;
        out_line("END1");
        dump_on <= false;

        -------------------------------------------------------------------------------------------
        -- Part 2. Full queue, flush
        axi_write(BR, 16#04#, x"00000011");               -- counters reset
        b0 := (unsigned(cnt) + 100000) and not to_unsigned(15, 64);
        for k in 0 to 16 loop
            push_window(b0 + 1000 * k, 100, 2, 0, 1, 3, 0);
        end loop;
        check_reg(16#28#, 16, "full queue: EVT_ACCEPTED");
        check_reg(16#38#, 1, "full queue: EVT_FULL");
        axi_read(BR, 16#08#, v);
        check(v(2) = '1' and v(9) = '1', "STATUS: full queue");
        axi_write(BR, 16#04#, x"00000021");               -- flush
        check_reg(16#40#, 0, "flush: QUEUE_LEVEL");
        check_reg(16#30#, 16, "flush: EVT_FLUSHED");

        -- Overflow: 40 x1 windows 3 samples apart (below the rule of 4): each window
        -- leaves one more element in the output FIFO (32 elements)
        axi_write(BR, 16#04#, x"00000011");
        b0 := (unsigned(cnt) + 600) and not to_unsigned(15, 64);
        for k in 0 to 39 loop
            loop
                axi_read(BR, 16#40#, v);
                exit when unsigned(v) < 16;
            end loop;
            push_window(b0 + 203 * k, 200, 2, 0, 1, 3, 0);
        end loop;
        wait_count(b0 + 40 * 203 + 100);
        check_reg(16#2C#, 40, "windows 3 apart: EVT_DONE");
        axi_read(BR, 16#44#, v);
        check(unsigned(v) > 0, "windows 3 apart: OVF_FIFO > 0");
        axi_read(BR, 16#08#, v);
        check(v(10) = '1', "STATUS: overflow latched");
        -- overflow of the second DMA (edge of bf_ovf)
        wait until rising_edge(l_clk);
        bf_ovf <= '1';
        wait for 100 ns;
        bf_ovf <= '0';
        wait for 100 ns;
        check_reg(16#48#, 1, "OVF_DMA2");

        -- Back to transparent mode: ADI stream unchanged
        axi_write(BR, 16#04#, x"00000000");
        mode_tr <= true;
        wait for 20 us;
        check(n_tr_err = 0, "transparent mode: output = input (" & integer'image(n_tr_err) & " differences)");

        -- l_clk loss: SLVERR, then recovery
        l_on <= false;
        wait for 1 us;
        r_araddr <= x"0000"; r_arvalid <= '1';
        wait until rising_edge(aclk) and r_arready = '1';
        r_arvalid <= '0'; r_rready <= '1';
        wait until rising_edge(aclk) and r_rvalid = '1';
        r_rready <= '0';
        check(r_rresp = "10" and r_rdata = x"DEADBEEF", "without l_clk: SLVERR");
        l_on <= true;
        wait for 1 us;
        axi_read(BR, 16#00#, v);
        check(v = x"52420100", "recovery after l_clk is back");

        report "RESULT: PASS block=rx_bf A=" & integer'image(n_a) & " B=" & integer'image(n_b);
        done <= true;
        wait;
    end process;
end architecture;
