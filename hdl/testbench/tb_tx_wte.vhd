-- Testbench of the WTE, with sys_timebase (counter, log, timestamping of the RF outputs looped back to evt_in),
-- the sys_safety block and the ADI DAC FIFO (util_rfifo) fed by a cyclic DMA buffer. One sample every 4 l_clk
-- cycles (4 ns), dac_valid 2 cycles after adc_valid, AXI at 10 ns. The counter starts at 2^32 - 3000.
--
-- Part 1 (bursts): the testbench writes the scenario to wte_scenario.txt and all the outputs (TX1, TX2,
-- RF outputs) to wte_outputs.txt; pc/wte_model.py compares them with the Python model (bursts, channel
-- sets, t_frac, test equalizer on TX2, pair of bursts for the guard check).
-- Part 3: 10 MHz chirps with programmed delays and equalizer, written to wte_delays.txt for
-- pc/wte_delay_check.py. Part 2: the error cases are checked here (late, chaining, DMA not ready,
-- watchdogs, cuts, sys_safety, l_clk loss).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use work.dsp_fixed_point_pkg.all;

entity tb_tx_wte is
end entity;

architecture sim of tb_tx_wte is
    constant TL : time := 4 ns;
    constant TA : time := 10 ns;
    constant ADVANCE_EXP : natural := 285;

    component util_rfifo is
        generic (NUM_OF_CHANNELS : integer := 4; DIN_DATA_WIDTH : integer := 32;
                 DOUT_DATA_WIDTH : integer := 64; DIN_ADDRESS_WIDTH : integer := 8);
        port (
            din_rstn, din_clk : in std_logic;
            din_enable_0, din_valid_0, din_enable_1, din_valid_1, din_enable_2, din_valid_2,
            din_enable_3, din_valid_3, din_enable_4, din_valid_4, din_enable_5, din_valid_5,
            din_enable_6, din_valid_6, din_enable_7, din_valid_7 : out std_logic;
            din_valid_in_0, din_valid_in_1, din_valid_in_2, din_valid_in_3, din_valid_in_4,
            din_valid_in_5, din_valid_in_6, din_valid_in_7 : in std_logic;
            din_data_0, din_data_1, din_data_2, din_data_3, din_data_4, din_data_5, din_data_6,
            din_data_7 : in std_logic_vector(DIN_DATA_WIDTH - 1 downto 0);
            din_unf : in std_logic;
            dout_rst, dout_clk : in std_logic;
            dout_enable_0, dout_valid_0, dout_enable_1, dout_valid_1, dout_enable_2, dout_valid_2,
            dout_enable_3, dout_valid_3, dout_enable_4, dout_valid_4, dout_enable_5, dout_valid_5,
            dout_enable_6, dout_valid_6, dout_enable_7, dout_valid_7 : in std_logic;
            dout_valid_out_0, dout_valid_out_1, dout_valid_out_2, dout_valid_out_3, dout_valid_out_4,
            dout_valid_out_5, dout_valid_out_6, dout_valid_out_7 : out std_logic;
            dout_data_0, dout_data_1, dout_data_2, dout_data_3, dout_data_4, dout_data_5, dout_data_6,
            dout_data_7 : out std_logic_vector(DOUT_DATA_WIDTH - 1 downto 0);
            dout_unf : out std_logic);
    end component;

    signal l_clk, aclk          : std_logic := '0';
    signal l_on                 : boolean := true;
    signal done                 : boolean := false;
    signal adc_valid, dac_valid : std_logic := '0';
    signal cnt                  : std_logic_vector(63 downto 0);
    signal sync_out, sync_oe, sync_mon : std_logic;
    signal aresetn              : std_logic := '0';

    -- AXI buses: t = sys_timebase, w = WTE, s = sys_safety
    signal t_awaddr, t_araddr, w_awaddr, w_araddr, s_awaddr, s_araddr : std_logic_vector(11 downto 0) := (others => '0');
    signal t_awvalid, t_wvalid, t_bready, t_arvalid, t_rready : std_logic := '0';
    signal w_awvalid, w_wvalid, w_bready, w_arvalid, w_rready : std_logic := '0';
    signal s_awvalid, s_wvalid, s_bready, s_arvalid, s_rready : std_logic := '0';
    signal t_awready, t_wready, t_bvalid, t_arready, t_rvalid : std_logic;
    signal w_awready, w_wready, w_bvalid, w_arready, w_rvalid : std_logic;
    signal s_awready, s_wready, s_bvalid, s_arready, s_rvalid : std_logic;
    signal t_wdata, w_wdata, s_wdata : std_logic_vector(31 downto 0) := (others => '0');
    signal t_rdata, w_rdata, s_rdata : std_logic_vector(31 downto 0);
    signal t_bresp, t_rresp, w_bresp, w_rresp, s_bresp, s_rresp : std_logic_vector(1 downto 0);

    -- DAC, ADC paths, DMA FIFO
    signal fifo_valid           : std_logic;
    signal dma_i0, dma_q0, dma_i1, dma_q1 : std_logic_vector(15 downto 0);
    signal dac_i0, dac_q0, dac_i1, dac_q1 : std_logic_vector(15 downto 0);
    signal adc_i0, adc_q0       : std_logic_vector(15 downto 0);
    signal evt_v                : std_logic_vector(3 downto 0);
    signal evt_code             : std_logic_vector(31 downto 0);
    signal evt_arg              : std_logic_vector(63 downto 0);
    signal evt_ts               : std_logic_vector(255 downto 0);
    signal tx_active             : std_logic;
    signal din_req, din_rstn    : std_logic := '0';
    signal din_i0, din_q0, din_i1, din_q1 : std_logic_vector(15 downto 0) := (others => '0');
    signal dma_k                : natural := 0;
    constant DMA_N              : natural := 50;           -- cyclic DMA buffer, marker on the last sample

    -- RF outputs, sys_safety
    signal rf_wte, rf_pin       : std_logic_vector(7 downto 0);
    signal ilk, estop           : std_logic := '1';
    signal safe, gpi            : std_logic := '0';
    signal sevt                 : std_logic_vector(3 downto 0);
    signal evt_in               : std_logic_vector(8 downto 0);

    -- Recording of the outputs and count of the samples sent
    signal dump_on              : boolean := false;
    signal dump3_on             : boolean := false;
    signal n_tx                : natural := 0;              -- non-zero TX samples
    signal n_inv_err, n_tag_err : natural := 0;
    signal last_tx              : unsigned(63 downto 0) := (others => '0');
    signal first_tx              : unsigned(63 downto 0) := (others => '1');
    signal mon_clr              : boolean := false;

    function dma_val(k : natural; c : natural) return std_logic_vector is
    begin
        if k = DMA_N - 1 and c < 2 then
            return x"8000";                                   -- marker on I0, Q0
        end if;
        case c is
            when 0      => return std_logic_vector(to_signed(k * 7 + 1, 16));
            when 1      => return std_logic_vector(to_signed(-k - 1, 16));
            when 2      => return std_logic_vector(to_signed(1000 + k, 16));
            when others => return std_logic_vector(to_signed(3 * k - 100, 16));
        end case;
    end function;
begin
    l_clk <= not l_clk after TL / 2 when not done and l_on;
    aclk  <= not aclk after TA / 2 when not done;

    tb : entity work.sys_timebase
        generic map (COUNTER_INIT => x"00000000FFFFF448", TIMEOUT_AXI => 200)
        port map (
            l_clk => l_clk, adc_valid => adc_valid, adc_ovf => '0', pps_in => '0', evt_in => evt_in,
            ps_sync_gpio => '0', sync_out => sync_out, sync_oe => sync_oe, sync_mon => sync_mon,
            counter => cnt, wte_evt_v => evt_v, wte_evt_code => evt_code, wte_evt_arg => evt_arg,
            wte_evt_ts => evt_ts,
            s_axi_aclk => aclk, s_axi_aresetn => aresetn,
            s_axi_awaddr => t_awaddr, s_axi_awprot => "000", s_axi_awvalid => t_awvalid, s_axi_awready => t_awready,
            s_axi_wdata => t_wdata, s_axi_wstrb => "1111", s_axi_wvalid => t_wvalid, s_axi_wready => t_wready,
            s_axi_bresp => t_bresp, s_axi_bvalid => t_bvalid, s_axi_bready => t_bready,
            s_axi_araddr => t_araddr, s_axi_arprot => "000", s_axi_arvalid => t_arvalid, s_axi_arready => t_arready,
            s_axi_rdata => t_rdata, s_axi_rresp => t_rresp, s_axi_rvalid => t_rvalid, s_axi_rready => t_rready);
    evt_in <= '0' & rf_pin;

    wte : entity work.tx_wte
        generic map (TIMEOUT_AXI => 200)
        port map (
            l_clk => l_clk, counter => cnt, dac_valid => dac_valid, fifo_valid => fifo_valid,
            dma_i0 => dma_i0, dma_q0 => dma_q0, dma_i1 => dma_i1, dma_q1 => dma_q1,
            dac_i0 => dac_i0, dac_q0 => dac_q0, dac_i1 => dac_i1, dac_q1 => dac_q1,
            adc_i0_in => x"AAA0", adc_q0_in => x"BBB0", adc_i0_out => adc_i0, adc_q0_out => adc_q0,
            rf_out => rf_wte, safe_in => safe, safe_evt_t => sevt,
            evt_v => evt_v, evt_code => evt_code, evt_arg => evt_arg, evt_ts => evt_ts, tx_active => tx_active,
            s_axi_aclk => aclk, s_axi_aresetn => aresetn,
            s_axi_awaddr => w_awaddr, s_axi_awprot => "000", s_axi_awvalid => w_awvalid, s_axi_awready => w_awready,
            s_axi_wdata => w_wdata, s_axi_wstrb => "1111", s_axi_wvalid => w_wvalid, s_axi_wready => w_wready,
            s_axi_bresp => w_bresp, s_axi_bvalid => w_bvalid, s_axi_bready => w_bready,
            s_axi_araddr => w_araddr, s_axi_arprot => "000", s_axi_arvalid => w_arvalid, s_axi_arready => w_arready,
            s_axi_rdata => w_rdata, s_axi_rresp => w_rresp, s_axi_rvalid => w_rvalid, s_axi_rready => w_rready);

    safety_blk : entity work.sys_safety
        generic map (LCLK_TIMEOUT => 500, HPA_INIT => 3000, FILTER_INIT => 0)
        port map (
            l_clk => l_clk, rf_in => rf_wte, rf_out => rf_pin, ilk_ok => ilk, estop_n => estop,
            gpi_spare => gpi, evt_in => evt_in, safe_out => safe, safe_evt_t => sevt,
            s_axi_aclk => aclk, s_axi_aresetn => aresetn,
            s_axi_awaddr => s_awaddr, s_axi_awprot => "000", s_axi_awvalid => s_awvalid, s_axi_awready => s_awready,
            s_axi_wdata => s_wdata, s_axi_wstrb => "1111", s_axi_wvalid => s_wvalid, s_axi_wready => s_wready,
            s_axi_bresp => s_bresp, s_axi_bvalid => s_bvalid, s_axi_bready => s_bready,
            s_axi_araddr => s_araddr, s_axi_arprot => "000", s_axi_arvalid => s_arvalid, s_axi_arready => s_arready,
            s_axi_rdata => s_rdata, s_axi_rresp => s_rresp, s_axi_rvalid => s_rvalid, s_axi_rready => s_rready);

    -- ADI DAC FIFO, read by fifo_valid; DMA side, a cyclic buffer of DMA_N samples
    fifo : util_rfifo
        generic map (NUM_OF_CHANNELS => 4, DIN_DATA_WIDTH => 16, DOUT_DATA_WIDTH => 16, DIN_ADDRESS_WIDTH => 4)
        port map (
            din_rstn => din_rstn, din_clk => l_clk,
            din_enable_0 => open, din_valid_0 => din_req, din_enable_1 => open, din_valid_1 => open,
            din_enable_2 => open, din_valid_2 => open, din_enable_3 => open, din_valid_3 => open,
            din_enable_4 => open, din_valid_4 => open, din_enable_5 => open, din_valid_5 => open,
            din_enable_6 => open, din_valid_6 => open, din_enable_7 => open, din_valid_7 => open,
            din_valid_in_0 => din_req, din_valid_in_1 => din_req, din_valid_in_2 => din_req,
            din_valid_in_3 => din_req, din_valid_in_4 => '0', din_valid_in_5 => '0', din_valid_in_6 => '0',
            din_valid_in_7 => '0',
            din_data_0 => din_i0, din_data_1 => din_q0, din_data_2 => din_i1, din_data_3 => din_q1,
            din_data_4 => x"0000", din_data_5 => x"0000", din_data_6 => x"0000", din_data_7 => x"0000",
            din_unf => '0',
            dout_rst => '0', dout_clk => l_clk,
            dout_enable_0 => din_rstn, dout_valid_0 => fifo_valid, dout_enable_1 => din_rstn,
            dout_valid_1 => fifo_valid, dout_enable_2 => din_rstn, dout_valid_2 => fifo_valid,
            dout_enable_3 => din_rstn, dout_valid_3 => fifo_valid, dout_enable_4 => '0', dout_valid_4 => '0',
            dout_enable_5 => '0', dout_valid_5 => '0', dout_enable_6 => '0', dout_valid_6 => '0',
            dout_enable_7 => '0', dout_valid_7 => '0',
            dout_valid_out_0 => open, dout_valid_out_1 => open, dout_valid_out_2 => open,
            dout_valid_out_3 => open, dout_valid_out_4 => open, dout_valid_out_5 => open,
            dout_valid_out_6 => open, dout_valid_out_7 => open,
            dout_data_0 => dma_i0, dout_data_1 => dma_q0, dout_data_2 => dma_i1, dout_data_3 => dma_q1,
            dout_data_4 => open, dout_data_5 => open, dout_data_6 => open, dout_data_7 => open,
            dout_unf => open);

    din_i0 <= dma_val(dma_k, 0);
    din_q0 <= dma_val(dma_k, 1);
    din_i1 <= dma_val(dma_k, 2);
    din_q1 <= dma_val(dma_k, 3);
    dma : process (l_clk)
    begin
        if rising_edge(l_clk) then
            if din_req = '1' then
                dma_k <= (dma_k + 1) mod DMA_N;
            end if;
        end if;
    end process;

    -- adc_valid every 4 cycles, dac_valid 2 cycles later
    samples : process (l_clk)
        variable k : natural range 0 to 3 := 0;
    begin
        if rising_edge(l_clk) then
            adc_valid <= '1' when k = 3 else '0';
            dac_valid <= '1' when k = 1 else '0';
            k := (k + 1) mod 4;
        end if;
    end process;

    -- Outputs: the sample loaded at the dac_valid where COUNTER = n is read the next cycle
    outputs : process (l_clk)
        file f           : text open write_mode is "wte_outputs.txt";
        file f3          : text open write_mode is "wte_delays.txt";
        variable l       : line;
        variable pending : boolean := false;
        variable n       : unsigned(63 downto 0);
    begin
        if rising_edge(l_clk) then
            if mon_clr then
                n_tx   <= 0;
                first_tx <= (others => '1');
            elsif pending then
                if dump_on then
                    write(l, to_integer(n(29 downto 0))); write(l, ' ');
                    write(l, to_integer(signed(dac_i0))); write(l, ' ');
                    write(l, to_integer(signed(dac_q0))); write(l, ' ');
                    write(l, to_integer(signed(dac_i1))); write(l, ' ');
                    write(l, to_integer(signed(dac_q1))); write(l, ' ');
                    write(l, to_integer(unsigned(rf_pin)));
                    writeline(f, l);
                end if;
                if dump3_on then
                    write(l, to_integer(n(29 downto 0))); write(l, ' ');
                    write(l, to_integer(signed(dac_i0))); write(l, ' ');
                    write(l, to_integer(signed(dac_q0))); write(l, ' ');
                    write(l, to_integer(signed(dac_i1))); write(l, ' ');
                    write(l, to_integer(signed(dac_q1)));
                    writeline(f3, l);
                end if;
                if dac_i0 /= x"0000" or dac_q0 /= x"0000" or dac_i1 /= x"0000" or dac_q1 /= x"0000" then
                    n_tx   <= n_tx + 1;
                    last_tx <= n;
                    if first_tx = (63 downto 0 => '1') then
                        first_tx <= n;
                    end if;
                end if;
            end if;
            pending := dac_valid = '1';
            n := unsigned(cnt);
        end if;
    end process;

    -- RX1 marking and counter invariant
    monitor : process (l_clk)
        alias n_acc is <<signal .tb_tx_wte.wte.n_acc : unsigned(31 downto 0)>>;
        alias n_exe is <<signal .tb_tx_wte.wte.n_exe : unsigned(31 downto 0)>>;
        alias n_flu is <<signal .tb_tx_wte.wte.n_flu : unsigned(31 downto 0)>>;
        alias f_level is <<signal .tb_tx_wte.wte.f_level : unsigned(6 downto 0)>>;
        alias s3 is <<signal .tb_tx_wte.wte.s3 : std_logic>>;
    begin
        if rising_edge(l_clk) then
            if adc_valid = '1' and adc_i0 /= x"AAA0" then
                if adc_i0 /= cnt(15 downto 0) or adc_q0 /= cnt(31 downto 16) then
                    n_tag_err <= n_tag_err + 1;
                end if;
            end if;
            if s3 = '1' and n_acc /= n_exe + n_flu + f_level then
                n_inv_err <= n_inv_err + 1;
            end if;
        end if;
    end process;

    main : process
        file sc        : text open write_mode is "wte_scenario.txt";
        variable l     : line;
        variable v, v2 : std_logic_vector(31 downto 0);
        variable t, t0, tb0 : unsigned(63 downto 0);
        variable delta : integer;
        variable edges : natural;
        variable ts_e  : unsigned(63 downto 0);
        variable tmp   : time;
        variable n_exp : natural;

        type bus_t is (BT, BW, BS);
        procedure axi_write(b : bus_t; a : natural; d : std_logic_vector(31 downto 0)) is
        begin
            case b is
                when BW =>
                    w_awaddr <= std_logic_vector(to_unsigned(a, 12)); w_wdata <= d;
                    w_awvalid <= '1'; w_wvalid <= '1';
                    wait until rising_edge(aclk) and w_awready = '1';
                    w_awvalid <= '0'; w_wvalid <= '0'; w_bready <= '1';
                    wait until rising_edge(aclk) and w_bvalid = '1';
                    w_bready <= '0';
                    assert w_bresp = "00" report "WTE write refused at " & integer'image(a) severity failure;
                when BT =>
                    t_awaddr <= std_logic_vector(to_unsigned(a, 12)); t_wdata <= d;
                    t_awvalid <= '1'; t_wvalid <= '1';
                    wait until rising_edge(aclk) and t_awready = '1';
                    t_awvalid <= '0'; t_wvalid <= '0'; t_bready <= '1';
                    wait until rising_edge(aclk) and t_bvalid = '1';
                    t_bready <= '0';
                    assert t_bresp = "00" report "timebase write refused at " & integer'image(a) severity failure;
                when BS =>
                    s_awaddr <= std_logic_vector(to_unsigned(a, 12)); s_wdata <= d;
                    s_awvalid <= '1'; s_wvalid <= '1';
                    wait until rising_edge(aclk) and s_awready = '1';
                    s_awvalid <= '0'; s_wvalid <= '0'; s_bready <= '1';
                    wait until rising_edge(aclk) and s_bvalid = '1';
                    s_bready <= '0';
            end case;
        end procedure;

        procedure axi_read(b : bus_t; a : natural; d : out std_logic_vector(31 downto 0)) is
        begin
            case b is
                when BW =>
                    w_araddr <= std_logic_vector(to_unsigned(a, 12)); w_arvalid <= '1';
                    wait until rising_edge(aclk) and w_arready = '1';
                    w_arvalid <= '0'; w_rready <= '1';
                    wait until rising_edge(aclk) and w_rvalid = '1';
                    d := w_rdata; w_rready <= '0';
                    assert w_rresp = "00" report "WTE read refused at " & integer'image(a) severity failure;
                when BT =>
                    t_araddr <= std_logic_vector(to_unsigned(a, 12)); t_arvalid <= '1';
                    wait until rising_edge(aclk) and t_arready = '1';
                    t_arvalid <= '0'; t_rready <= '1';
                    wait until rising_edge(aclk) and t_rvalid = '1';
                    d := t_rdata; t_rready <= '0';
                when BS =>
                    s_araddr <= std_logic_vector(to_unsigned(a, 12)); s_arvalid <= '1';
                    wait until rising_edge(aclk) and s_arready = '1';
                    s_arvalid <= '0'; s_rready <= '1';
                    wait until rising_edge(aclk) and s_rvalid = '1';
                    d := s_rdata; s_rready <= '0';
            end case;
        end procedure;

        function u(x : std_logic_vector) return natural is
        begin
            return to_integer(unsigned(x));
        end function;

        function w32(x : integer) return std_logic_vector is
        begin
            return std_logic_vector(to_signed(x, 32));
        end function;

        procedure check(cond : boolean; msg : string) is
        begin
            assert cond report "FAILED: " & msg severity failure;
        end procedure;

        procedure check_reg(b : bus_t; a : natural; expected : natural; msg : string) is
            variable r : std_logic_vector(31 downto 0);
        begin
            axi_read(b, a, r);
            check(u(r) = expected, msg & " = " & integer'image(u(r)) & ", expected " & integer'image(expected));
        end procedure;

        procedure sc_line(s : string) is
        begin
            write(l, s);
            writeline(sc, l);
        end procedure;

        procedure slot(k : natural; a0, a1, a2, a3 : std_logic_vector(31 downto 0)) is
        begin
            axi_write(BW, 16#100# + 16 * k, a0);
            axi_write(BW, 16#104# + 16 * k, a1);
            axi_write(BW, 16#108# + 16 * k, a2);
            axi_write(BW, 16#10C# + 16 * k, a3);
            write(l, string'("slot ")); write(l, k);
            write(l, ' '); write(l, to_integer(signed(a0))); write(l, ' '); write(l, to_integer(signed(a1)));
            write(l, ' '); write(l, to_integer(signed(a2))); write(l, ' '); write(l, to_integer(signed(a3)));
            writeline(sc, l);
        end procedure;

        -- Table sel (0 waveforms, 1 PRI, 2 PW): n words from adr; values given by a
        -- simple function, copied into the scenario
        procedure table_lin(sel, adr, n : natural; a, b : integer) is
            variable x : std_logic_vector(31 downto 0);
        begin
            axi_write(BW, 16#7C#, std_logic_vector(to_unsigned(sel * 65536 + adr, 32)));
            for k in 0 to n - 1 loop
                if sel = 0 then
                    x := std_logic_vector(to_signed(((k * a + adr) mod 20011) - 10005, 16))
                         & std_logic_vector(to_signed(((k * b + 3 * adr) mod 16007) - 8003, 16));
                else
                    x := std_logic_vector(to_unsigned(a + b * k, 32));
                end if;
                axi_write(BW, 16#80#, x);
                write(l, string'("tab ")); write(l, sel); write(l, ' '); write(l, adr + k);
                write(l, ' '); write(l, to_integer(signed(x(31 downto 16)))); write(l, ' ');
                write(l, to_integer(signed(x(15 downto 0))));
                writeline(sc, l);
            end loop;
        end procedure;

        procedure table_val(sel, adr : natural; v0, v1, v2, v3 : natural; n : natural) is
            type t4 is array (0 to 3) of natural;
            constant vals : t4 := (v0, v1, v2, v3);
        begin
            axi_write(BW, 16#7C#, std_logic_vector(to_unsigned(sel * 65536 + adr, 32)));
            for k in 0 to n - 1 loop
                axi_write(BW, 16#80#, std_logic_vector(to_unsigned(vals(k), 32)));
                write(l, string'("tab ")); write(l, sel); write(l, ' '); write(l, adr + k);
                write(l, ' '); write(l, vals(k) / 65536); write(l, ' '); write(l, vals(k) mod 65536);
                writeline(sc, l);
            end loop;
        end procedure;

        procedure rfcfg(k, src, pol, av, re : natural) is
        begin
            axi_write(BW, 16#A0# + 4 * k, std_logic_vector(to_unsigned(re * 65536 + av * 256 + pol * 8 + src, 32)));
            write(l, string'("rf ")); write(l, k); write(l, ' '); write(l, src); write(l, ' '); write(l, pol);
            write(l, ' '); write(l, av); write(l, ' '); write(l, re);
            writeline(sc, l);
        end procedure;

        -- Burst descriptor, written into the queue; recorded in the scenario if sc_log = true
        procedure burst(t1 : unsigned(63 downto 0); np, prib, pril, pwb, pwl, sl, mask, pil, chain, amp : natural;
                         sc_log : boolean := true; cset : natural := 0; tf : natural := 0) is
        begin
            axi_write(BW, 16#10#, std_logic_vector(t1(31 downto 0)));
            axi_write(BW, 16#14#, std_logic_vector(t1(63 downto 32)));
            axi_write(BW, 16#18#, std_logic_vector(to_unsigned(np, 32)));
            axi_write(BW, 16#1C#, std_logic_vector(to_unsigned((pril - 1) * 65536 + prib, 32)));
            axi_write(BW, 16#20#, std_logic_vector(to_unsigned((pwl - 1) * 65536 + pwb, 32)));
            axi_write(BW, 16#24#, std_logic_vector(to_unsigned(tf, 6))
                   & std_logic_vector(to_unsigned(chain * 2**24 + pil * 2**20 + mask * 65536 + cset * 256 + sl, 26)));
            axi_write(BW, 16#28#, std_logic_vector(to_unsigned(amp, 32)));
            axi_write(BW, 16#2C#, x"00000001");
            if sc_log then
                write(l, string'("burst ")); write(l, to_integer(t1(29 downto 0)));
                write(l, ' '); write(l, np); write(l, ' '); write(l, prib); write(l, ' '); write(l, pril);
                write(l, ' '); write(l, pwb); write(l, ' '); write(l, pwl); write(l, ' '); write(l, sl);
                write(l, ' '); write(l, mask); write(l, ' '); write(l, pil); write(l, ' '); write(l, chain);
                write(l, ' '); write(l, amp); write(l, ' '); write(l, cset); write(l, ' '); write(l, tf);
                writeline(sc, l);
            end if;
        end procedure;

        -- Channel set j: weight (I, Q) and delay (integer, fraction in 1/64) of TX1 and TX2
        procedure cset(j : natural; w1i, w1q : integer; d1, f1 : natural; w2i, w2q : integer; d2, f2 : natural) is
            variable m : std_logic_vector(31 downto 0);
        begin
            axi_write(BW, 16#200# + 16 * j, std_logic_vector(to_signed(w1i, 16)) & std_logic_vector(to_signed(w1q, 16)));
            axi_write(BW, 16#204# + 16 * j, std_logic_vector(to_unsigned(f1 * 256 + d1, 32)));
            axi_write(BW, 16#208# + 16 * j, std_logic_vector(to_signed(w2i, 16)) & std_logic_vector(to_signed(w2q, 16)));
            axi_write(BW, 16#20C# + 16 * j, std_logic_vector(to_unsigned(f2 * 256 + d2, 32)));
            axi_read(BW, 16#20C# + 16 * j, m);
            check(u(m) = f2 * 256 + d2, "read-back of set " & integer'image(j));
            write(l, string'("set ")); write(l, j);
            write(l, ' '); write(l, to_integer(signed(std_logic_vector(to_signed(w1i, 16)) & std_logic_vector(to_signed(w1q, 16)))));
            write(l, ' '); write(l, f1 * 256 + d1);
            write(l, ' '); write(l, to_integer(signed(std_logic_vector(to_signed(w2i, 16)) & std_logic_vector(to_signed(w2q, 16)))));
            write(l, ' '); write(l, f2 * 256 + d2);
            writeline(sc, l);
        end procedure;

        -- Coefficient k of the equalizer of channel v (Q1.17)
        procedure eqc(v, k : natural; ci, cq : integer) is
            variable m : std_logic_vector(31 downto 0);
        begin
            axi_write(BW, 16#300# + 64 * v + 8 * k, std_logic_vector(to_signed(ci, 32)));
            axi_write(BW, 16#304# + 64 * v + 8 * k, std_logic_vector(to_signed(cq, 32)));
            axi_read(BW, 16#304# + 64 * v + 8 * k, m);
            check(to_integer(signed(m)) = cq, "equalizer read-back");
            write(l, string'("eq ")); write(l, v); write(l, ' '); write(l, k);
            write(l, ' '); write(l, ci); write(l, ' '); write(l, cq);
            writeline(sc, l);
        end procedure;

        impure function current_count return unsigned is
        begin
            return unsigned(cnt);
        end function;

        procedure wait_count(t1 : unsigned(63 downto 0)) is
        begin
            wait until rising_edge(l_clk) and unsigned(cnt) >= t1;
        end procedure;

        -- Oldest log entry: source 3, code, timestamp (if ts /= 0), argument (if >= 0)
        procedure log_entry(code : natural; ts : unsigned(63 downto 0); arg : integer; msg : string) is
            variable lo, hi, e : std_logic_vector(31 downto 0);
        begin
            axi_read(BT, 16#70#, lo);
            check(lo(16) = '0', msg & ": log empty");
            axi_read(BT, 16#74#, lo);
            axi_read(BT, 16#78#, hi);
            axi_read(BT, 16#7C#, e);
            check(u(e(31 downto 24)) = 3, msg & ": source " & integer'image(u(e(31 downto 24))));
            check(u(e(23 downto 16)) = code, msg & ": code " & integer'image(u(e(23 downto 16))));
            check(ts = 0 or unsigned(hi & lo) = ts, msg & ": timestamp " & to_hstring(hi & lo) & ", expected "
                     & to_hstring(ts));
            if arg >= 0 then
                check(u(e(15 downto 0)) = arg, msg & ": argument " & integer'image(u(e(15 downto 0))));
            end if;
            axi_write(BT, 16#80#, x"00000001");
        end procedure;

        -- Two entries in any order (cut and sys_safety event, nearly simultaneous)
        procedure log_entry2(c1, c2 : natural; msg : string) is
            variable s, e1, e2 : std_logic_vector(31 downto 0);
        begin
            axi_read(BT, 16#7C#, e1);
            axi_write(BT, 16#80#, x"00000001");
            axi_read(BT, 16#7C#, e2);
            axi_write(BT, 16#80#, x"00000001");
            check((u(e1(23 downto 16)) = c1 and u(e2(23 downto 16)) = c2) or
                     (u(e1(23 downto 16)) = c2 and u(e2(23 downto 16)) = c1), msg & ": codes "
                     & integer'image(u(e1(23 downto 16))) & " " & integer'image(u(e2(23 downto 16))));
        end procedure;

        procedure log_empty(msg : string) is
            variable s : std_logic_vector(31 downto 0);
        begin
            axi_read(BT, 16#70#, s);
            check(s(16) = '1', msg & ": log not empty");
        end procedure;

        procedure clr_mon is
        begin
            mon_clr <= true;
            wait until rising_edge(l_clk);
            wait until rising_edge(l_clk);
            mon_clr <= false;
        end procedure;

        -- Next edge of the evt_in FIFO: timestamp, input, direction
        procedure edge(ts : out unsigned(63 downto 0); e : out natural; m : out std_logic) is
            variable lo, hi, s : std_logic_vector(31 downto 0);
        begin
            axi_read(BT, 16#40#, s);
            check(u(s(6 downto 0)) > 0, "evt_in FIFO empty");
            axi_read(BT, 16#44#, lo);
            axi_read(BT, 16#48#, hi);
            axi_read(BT, 16#4C#, s);
            ts := unsigned(hi & lo);
            e  := u(s(3 downto 0));
            m  := s(8);
            axi_write(BT, 16#4C#, x"00000000");
        end procedure;

        procedure flush_edges is
            variable s : std_logic_vector(31 downto 0);
        begin
            loop
                axi_read(BT, 16#40#, s);
                exit when u(s(6 downto 0)) = 0;
                axi_write(BT, 16#4C#, x"00000000");
            end loop;
        end procedure;

        procedure flush_log is
            variable s : std_logic_vector(31 downto 0);
        begin
            loop
                axi_read(BT, 16#70#, s);
                exit when s(16) = '1';
                axi_write(BT, 16#80#, x"00000001");
            end loop;
        end procedure;

        variable fts   : unsigned(63 downto 0);
        variable fe    : natural;
        variable fm    : std_logic;
        variable bucket  : integer;
        variable k_trip : natural := 0;
        constant INC_16 : std_logic_vector(31 downto 0) := x"10000000";   -- fs / 16
        constant NO_TS   : unsigned(63 downto 0) := (others => '0');               -- timestamp not checked
        constant R2     : integer_vector(0 to 5) := (0, 16, 32, 64, 237, 6400);  -- TX2 delays, 1/64
    begin
        wait for 100 ns;
        aresetn  <= '1';
        din_rstn <= '1';
        wait for 200 ns;

        -------------------------------------------------------------------------------------------
        -- Start-up values
        axi_read(BW, 16#00#, v);
        check(v = x"57540300", "WTE ID");
        axi_read(BS, 16#00#, v);
        check(v = x"53460101", "safety ID");
        check_reg(BW, 16#04#, 0, "CTRL");
        check_reg(BW, 16#0C#, 1562500, "WDG_MAX");
        check_reg(BW, 16#54#, ADVANCE_EXP, "ADVANCE");
        check_reg(BW, 16#64#, 0, "DUTY_MAX");
        check_reg(BW, 16#68#, 0, "DUTY_RATE");
        axi_read(BW, 16#78#, v);
        check(v = x"80008000", "DMA_MARK");
        check_reg(BS, 16#04#, 0, "SAFE_LEVEL");
        check_reg(BS, 16#08#, 255, "RF_OUT_FORCE");
        check_reg(BS, 16#24#, 32, "HPA_MASK");
        check_reg(BS, 16#1C#, 3000, "HPA_TIMEOUT");
        axi_read(BS, 16#0C#, v);
        check(v(3 downto 0) = "1011" and v(10) = '0' and v(9) = '0', "SAFETY_STATUS at start-up");

        -------------------------------------------------------------------------------------------
        -- Part 1: bursts compared with the Python model
        axi_write(BW, 16#64#, w32(1000));                  -- duty cycle: 100 %, no cut
        axi_write(BW, 16#68#, w32(65536));
        axi_write(BS, 16#24#, x"00000000");                -- HPA_MASK = 0: no forcing of rf_out(5)
        axi_write(BW, 16#70#, x"2E000000");                -- pilot
        axi_write(BW, 16#74#, w32(3000));
        sc_line("pilot " & integer'image(16#2E000000#) & " 3000");
        sc_line("dma " & integer'image(DMA_N));
        table_val(1, 0, 40, 52, 40, 70, 4);
        table_val(2, 0, 10, 5, 20, 1, 4);
        table_val(1, 10, 30, 0, 0, 0, 1);
        table_val(2, 10, 30, 0, 0, 0, 1);
        table_val(1, 20, 25, 35, 0, 0, 2);
        table_val(2, 20, 12, 0, 0, 0, 2);
        table_val(1, 30, 100, 0, 0, 0, 1);
        table_val(2, 30, 40, 0, 0, 0, 1);
        table_lin(0, 0, 37, 977, 331);
        table_lin(0, 100, 23, 1543, 2111);
        slot(0, x"00000000", INC_16, x"00000000", x"00000000");                        -- CW
        slot(1, x"00000001", x"F8000000", x"00100000", x"00000000");                   -- tx_chirp
        slot(2, x"00000002", x"08000000", x"00000003", x"00000000");                   -- Barker, 3 samples
        slot(3, x"00000003", x"00000000", "1" & std_logic_vector(to_unsigned(36 * 2**15, 31)),
             std_logic_vector(to_unsigned(22 * 2**15 + 100, 32)));                     -- table
        slot(4, x"00000104", x"00000000", x"00000000", x"00000000");                   -- Re-aligned DMA
        slot(5, x"00000004", x"00000000", x"00000000", x"00000000");                   -- Continuous DMA
        rfcfg(0, 2, 0, 5, 3);
        rfcfg(1, 3, 1, 0, 0);
        rfcfg(2, 4, 0, 2, 2);
        rfcfg(3, 5, 0, 0, 4);
        rfcfg(4, 1, 0, 255, 0);
        rfcfg(5, 6, 0, 0, 0);
        rfcfg(6, 0, 1, 0, 0);
        rfcfg(7, 1, 0, 0, 255);
        axi_write(BW, 16#84#, x"00000020");
        sc_line("direct 32");
        -- Channel sets and test equalizer on TX2
        cset(1, 20000, 10000, 3, 17, -16000, 25000, 100, 45);
        cset(2, 32767, 0, 0, 32, 0, 32767, 255, 0);
        cset(3, 30000, -5000, 5, 10, 25000, 20000, 110, 50);
        eqc(1, 0, 98304, 0);
        eqc(1, 1, 0, 32768);
        eqc(1, 3, -13107, 6553);
        sc_line("guard 10 11");

        -- DMA stream: in bypass the FIFO is read continuously; switch to tx_wte mode, marker search
        wait for 2 us;
        axi_write(BW, 16#04#, x"00000043");                -- tx_wte mode, RX1 marking, marker search
        wait for 2 us;
        axi_read(BW, 16#08#, v);
        check(v(4) = '1' and v(5) = '0', "DMA stream re-aligned on the marker");
        flush_edges;
        flush_log;

        t0 := current_count + 1500;                       -- 12 descriptors to write before the start
        tb0 := t0;
        burst(t0, 4, 0, 4, 0, 4, 0, 2, 0, 0, 20000);                       -- B1: CW, 4 pulses, TX2
        burst(t0 + 300, 3, 30, 1, 30, 1, 1, 3, 1, 0, 25000);               -- B2: tx_chirp, pilot
        burst(t0 + 700, 2, 30, 1, 30, 1, 2, 1, 0, 0, 30000);               -- B3: Barker, TX1
        burst(t0 + 1000, 3, 30, 1, 30, 1, 3, 3, 0, 0, 32767);              -- B4: table
        burst(t0 + 1400, 5, 20, 2, 20, 2, 0, 3, 0, 1, 12000);              -- B5: chained CW, PW = 0
        burst(t0 + 1545, 1, 30, 1, 30, 1, 2, 2, 1, 0, 16000);              -- B6: Barker, back to back
        burst(t0 + 1800, 2, 30, 1, 30, 1, 4, 3, 0, 0, 30000);              -- B7: re-aligned DMA
        burst(t0 + 2100, 1, 30, 1, 30, 1, 5, 3, 0, 0, 30000);              -- B8: continuous DMA
        burst(t0 + 2400, 2, 30, 1, 30, 1, 1, 3, 0, 0, 20000, true, 1, 0);  -- B9: tx_chirp, set 1
        burst(t0 + 2700, 1, 30, 1, 30, 1, 0, 3, 0, 0, 15000, true, 2, 63); -- B10: CW, set 2, t_frac
        burst(t0 + 3200, 1, 30, 1, 30, 1, 2, 3, 0, 0, 20000, true, 1, 0);  -- B11: Barker, set 1
        burst(t0 + 3300, 1, 30, 1, 30, 1, 1, 3, 0, 0, 20000, true, 3, 9);  -- B12: tx_chirp, set 3 (guard)
        axi_read(BW, 16#4C#, v);
        check(u(v) = 12, "12 bursts queued");
        wait_count(t0 - 100);
        dump_on <= true;
        wait_count(t0 + 4000);
        dump_on <= false;
        check_reg(BW, 16#38#, 12, "EVT_EXECUTED");
        check_reg(BW, 16#58#, 4 + 3 + 2 + 3 + 5 + 1 + 2 + 1 + 2 + 1 + 1 + 1, "PULSES_EMITTED");
        check_reg(BW, 16#5C#, 0, "UNDERRUN");
        check_reg(BW, 16#40#, 0, "EVT_LATE");
        log_entry(16#01#, t0, 1, "TX_START B1");
        log_entry(16#01#, t0 + 300, 2, "TX_START B2");
        log_entry(16#01#, t0 + 700, 3, "TX_START B3");
        log_entry(16#01#, t0 + 1000, 4, "TX_START B4");
        log_entry(16#01#, t0 + 1400, 5, "TX_START B5");
        log_entry(16#01#, t0 + 1545, 6, "TX_START B6");
        log_entry(16#01#, t0 + 1800, 7, "TX_START B7");
        log_entry(16#01#, t0 + 2100, 8, "TX_START B8");
        log_entry(16#01#, t0 + 2400, 9, "TX_START B9");
        log_entry(16#01#, t0 + 2700, 10, "TX_START B10");
        log_entry(16#01#, t0 + 3200, 11, "TX_START B11");
        log_entry(16#01#, t0 + 3300, 12, "TX_START B12");
        log_empty("one entry per burst");
        sc_line("end");
        -- TX2 equalizer back to identity for the rest
        eqc(1, 0, 131071, 0);
        eqc(1, 1, 0, 0);
        eqc(1, 3, 0, 0);

        -------------------------------------------------------------------------------------------
        -- Part 3: tx_chirp from -5 to +5 MHz in 512 samples, PRI 1024, on TX1 (delay
        -- zero) and TX2 (delay of the set); t_frac; test equalizer on TX2. Outputs to wte_delays.txt,
        -- preceded by a line "# measure k t set t_frac delay_tx1 delay_tx2 eq" per burst (delays
        -- programmed in 1/64 of a sample) and by the coefficients of the test equalizer.
        slot(6, x"00000001", std_logic_vector(to_signed(-1374389535, 32)), std_logic_vector(to_signed(5368709, 32)),
             x"00000000");
        table_val(1, 80, 1024, 0, 0, 0, 1);
        table_val(2, 80, 512, 0, 0, 0, 1);
        cset(4, 16384, 0, 0, 0, 16384, 0, 0, 0);          -- delta = 0
        cset(5, 16384, 0, 0, 0, 16384, 0, 0, 16);         -- delta = 0.25
        cset(6, 16384, 0, 0, 0, 16384, 0, 0, 32);         -- delta = 0.5
        cset(7, 16384, 0, 0, 0, 16384, 0, 1, 0);          -- delta = 1
        cset(8, 16384, 0, 0, 0, 16384, 0, 3, 45);         -- delta = 3.7 (3 + 45/64)
        cset(9, 16384, 0, 0, 0, 16384, 0, 100, 0);        -- delta = 100
        flush_log;
        axi_write(BW, 16#04#, x"00000013");                -- counter reset
        t0 := current_count + 1500;
        -- after "end" (ignored by wte_model.py): measure k date set t_frac delay_tx1 delay_tx2 (1/64)
        for k in 0 to 8 loop
            case k is
                when 0 to 5 => sc_line("measure " & integer'image(k) & " "
                                   & integer'image(to_integer(t0(29 downto 0)) + 1500 * k) & " "
                                   & integer'image(4 + k) & " 0 0 " & integer'image(R2(k)));
                when 6      => sc_line("measure 6 " & integer'image(to_integer(t0(29 downto 0)) + 9000) & " 4 16 16 16");
                when 7      => sc_line("measure 7 " & integer'image(to_integer(t0(29 downto 0)) + 10500) & " 4 32 32 32");
                when others => sc_line("measure 8 " & integer'image(to_integer(t0(29 downto 0)) + 12000) & " 5 32 32 48");
            end case;
        end loop;
        for k in 0 to 8 loop
            case k is
                when 0 to 5 => burst(t0 + 1500 * k, 1, 80, 1, 80, 1, 6, 3, 0, 0, 24000, false, 4 + k, 0);
                when 6      => burst(t0 + 1500 * k, 1, 80, 1, 80, 1, 6, 3, 0, 0, 24000, false, 4, 16);
                when 7      => burst(t0 + 1500 * k, 1, 80, 1, 80, 1, 6, 3, 0, 0, 24000, false, 4, 32);
                when others => burst(t0 + 1500 * k, 1, 80, 1, 80, 1, 6, 3, 0, 0, 24000, false, 5, 32);
            end case;
        end loop;
        wait_count(t0 - 100);
        dump3_on <= true;
        wait_count(t0 + 1500 * 9 + 500);
        -- Test equalizer on TX2, c0 = 0.6, c1 = 0.4 (Q1.17), then the reference burst
        eqc(1, 0, 78643, 0);
        eqc(1, 1, 52429, 0);
        t := current_count + 1500;
        burst(t, 1, 80, 1, 80, 1, 6, 3, 0, 0, 24000, false, 4, 0);
        sc_line("eqtest " & integer'image(to_integer(t(29 downto 0))) & " 78643 0 52429 0");
        wait_count(t + 1500);
        dump3_on <= false;
        check_reg(BW, 16#38#, 10, "EVT_EXECUTED (part 3)");
        eqc(1, 0, 131071, 0);
        eqc(1, 1, 0, 0);
        report "RESULT: delays t0=" & integer'image(to_integer(t0(29 downto 0))) & " t_eq="
            & integer'image(to_integer(t(29 downto 0)));

        -------------------------------------------------------------------------------------------
        -- Timestamping of the RF outputs read back on evt_in: rf_out(0) = TX2 envelope, advance 5, delay 3
        for k in 1 to 7 loop
            rfcfg(k, 0, 0, 0, 0);
        end loop;
        wait for 1 us;
        flush_edges;
        t0 := current_count + 600;
        burst(t0, 4, 0, 4, 0, 4, 0, 2, 0, 0, 20000, false);
        wait_count(t0 + 300);
        delta := -1000;
        t := t0;
        for k in 0 to 3 loop
            edge(fts, fe, fm);
            check(fe = 0 and fm = '1', "rising edge of rf_out(0)");
            if delta = -1000 then
                delta := to_integer(fts - (t - 5));
                report "evt_in / RF output offset = " & integer'image(delta) & " sample(s)";
            end if;
            check(to_integer(fts - (t - 5)) = delta, "rising edge " & integer'image(k) & ": offset");
            edge(fts, fe, fm);
            check(fe = 0 and fm = '0', "falling edge of rf_out(0)");
            case k is
                when 0 => n_exp := 10;
                when 1 => n_exp := 5;
                when 2 => n_exp := 20;
                when others => n_exp := 1;
            end case;
            check(to_integer(fts - (t + n_exp + 3)) = delta, "falling edge " & integer'image(k) & ": offset");
            case k is
                when 0 => t := t + 40;
                when 1 => t := t + 52;
                when 2 => t := t + 40;
                when others => null;
            end case;
        end loop;
        report "RESULT: evt_in delta=" & integer'image(delta);
        flush_log;

        -------------------------------------------------------------------------------------------
        -- Part 2: error cases
        -- Descriptor late when written
        axi_write(BW, 16#04#, x"00000013");                -- counter reset
        t := current_count + 100;
        burst(t, 1, 30, 1, 30, 1, 0, 2, 0, 0, 1000, false);
        check_reg(BW, 16#40#, 1, "EVT_LATE (write)");
        check_reg(BW, 16#34#, 0, "EVT_ACCEPTED (late)");
        log_entry(16#81#, NO_TS, -1, "LATE_REJECT");

        -- Chaining without a next burst: UNDERRUN at the end of the burst
        t0 := current_count + 600;
        burst(t0, 2, 30, 1, 30, 1, 0, 2, 0, 1, 1000, false);
        wait_count(t0 + 250);
        check_reg(BW, 16#5C#, 1, "UNDERRUN (empty queue)");
        log_entry(16#01#, t0, -1, "TX_START (chaining)");
        log_entry(16#85#, t0 + 200, -1, "UNDERRUN (empty queue)");

        -- DMA not ready: PRI of 45, 10 samples are needed to find the marker again after 40 sent
        t0 := current_count + 600;
        clr_mon;
        table_val(1, 40, 45, 0, 0, 0, 1);
        axi_write(BW, 16#04#, x"00000043");                -- marker search
        wait for 2 us;
        t0 := current_count + 600;
        clr_mon;
        burst(t0, 2, 40, 1, 30, 1, 4, 2, 0, 0, 30000, false);
        burst(t0 + 200, 2, 40, 1, 30, 1, 4, 2, 0, 0, 30000, false);
        wait_count(t0 + 400);
        check_reg(BW, 16#5C#, 3, "UNDERRUN (DMA not ready)");
        check(n_tx = 40 + 40, "DMA not ready: " & integer'image(n_tx) & " samples sent, expected 80");
        -- DMA UNDERRUN is seen at transmission, TX_START at the decision (AV + LEAD earlier): the
        -- log is not in timestamp order
        axi_read(BW, 16#30#, v);
        log_entry(16#01#, t0, u(v) - 1, "TX_START (DMA 1)");
        log_entry(16#01#, t0 + 200, u(v), "TX_START (DMA 2)");
        log_entry(16#85#, t0 + 45, u(v) - 1, "UNDERRUN (DMA 1)");
        log_entry(16#85#, t0 + 245, u(v), "UNDERRUN (DMA 2)");

        -- Duration watchdog: WDG_MAX = 15, pulse of 40
        axi_write(BW, 16#0C#, w32(15));
        t0 := current_count + 600;
        clr_mon;
        burst(t0, 3, 30, 1, 30, 1, 0, 2, 0, 0, 1000, false);
        wait_count(t0 + 400);
        check(n_tx = 15 and first_tx = t0 and last_tx = t0 + 14, "watchdog: " & integer'image(n_tx)
                 & " samples sent");
        check_reg(BW, 16#48#, 1, "WDG_TRIPS");
        log_entry(16#01#, t0, -1, "TX_START (watchdog)");
        log_entry(16#83#, t0 + 15, -1, "WATCHDOG");
        axi_write(BW, 16#0C#, w32(1562500));

        -- Duty cycle: 25 %, bucket of 100 samples
        axi_write(BW, 16#64#, w32(100));
        axi_write(BW, 16#68#, w32(16384));
        table_val(1, 50, 2000, 0, 0, 0, 1);
        table_val(2, 50, 130, 140, 0, 0, 2);
        -- CW of 130 samples: below the threshold
        t0 := current_count + 600;
        clr_mon;
        burst(t0, 1, 50, 1, 50, 1, 0, 2, 0, 0, 1000, false);
        wait_count(t0 + 1700);
        check(n_tx = 130, "CW below the threshold: " & integer'image(n_tx) & " sent");
        check_reg(BW, 16#60#, 0, "DUTY_TRIPS below the threshold (CW)");
        log_entry(16#01#, t0, -1, "TX_START (CW below the threshold)");
        -- CW of 140 samples: cut at 133 (bucket = 0.75 x k > 99)
        t0 := current_count + 600;
        clr_mon;
        burst(t0, 1, 50, 1, 51, 1, 0, 2, 0, 0, 1000, false);
        burst(t0 + 400, 1, 50, 1, 50, 1, 0, 2, 0, 0, 1000, false);   -- flushed by the cut
        wait_count(t0 + 700);
        check(n_tx = 133 and last_tx = t0 + 132, "CW above the threshold: " & integer'image(n_tx) & " sent");
        check_reg(BW, 16#60#, 1, "DUTY_TRIPS (CW)");
        axi_read(BW, 16#08#, v);
        check(v(12) = '1', "DUTY flag latched");
        check(rf_pin(0) = '0', "rf_out(0) cut");
        log_entry(16#01#, t0, -1, "TX_START (duty cycle)");
        log_entry(16#84#, t0 + 133, -1, "DUTY_TRIP (CW)");
        -- No recovery without acknowledgement
        t0 := current_count + 600;
        clr_mon;
        burst(t0, 1, 50, 1, 50, 1, 0, 2, 0, 0, 1000, false);
        wait_count(t0 + 200);
        check(n_tx = 0, "no recovery without acknowledgement");
        log_entry(16#81#, NO_TS, -1, "LATE_REJECT (start forbidden)");
        axi_write(BW, 16#04#, x"000000C3");                -- acknowledgement (bit 7)
        wait for 30 us;                                -- the bucket empties
        -- Bursts: 30 pulses of 20 out of 100 (20 %), then of 30 out of 100 (30 %)
        table_val(1, 60, 100, 0, 0, 0, 1);
        table_val(2, 60, 20, 30, 0, 0, 2);
        t0 := current_count + 600;
        clr_mon;
        burst(t0, 30, 60, 1, 60, 1, 0, 2, 0, 0, 1000, false);
        wait_count(t0 + 3100);
        check(n_tx = 600, "burst at 20 %: " & integer'image(n_tx) & " sent");
        check_reg(BW, 16#60#, 1, "DUTY_TRIPS below the threshold (burst)");
        log_entry(16#01#, t0, -1, "TX_START (20 %)");
        -- 30 %: bucket + 0.75 per sample sent, - 0.25 otherwise; cut at the sample that would make it
        -- exceed 99
        bucket := 0;
        k_trip := 0;
        for k in 0 to 2999 loop
            if (k mod 100) < 30 then
                if bucket + 65536 > 100 * 65536 then
                    k_trip := k;
                    exit;
                end if;
                bucket := bucket + 65536 - 16384;
            else
                bucket := bucket - 16384;
                if bucket < 0 then
                    bucket := 0;
                end if;
            end if;
        end loop;
        report "duty cycle 30 %: cut expected at t_start + " & integer'image(k_trip);
        t0 := current_count + 600;
        clr_mon;
        burst(t0, 30, 60, 1, 61, 1, 0, 2, 0, 0, 1000, false);
        wait_count(t0 + 3100);
        check(k_trip > 0 and last_tx = t0 + k_trip - 1, "burst at 30 %: last sent at t_start + "
                 & integer'image(to_integer(last_tx - t0)));
        check_reg(BW, 16#60#, 2, "DUTY_TRIPS (burst)");
        log_entry(16#01#, t0, -1, "TX_START (30 %)");
        log_entry(16#84#, t0 + k_trip, -1, "DUTY_TRIP (burst)");
        axi_write(BW, 16#04#, x"000000C3");
        axi_write(BW, 16#64#, w32(1000));
        axi_write(BW, 16#68#, w32(65536));

        -- Flush during a transmission: immediate cut, TX_STOP dated on the first blanked sample
        table_val(2, 70, 3000, 0, 0, 0, 1);
        table_val(1, 70, 3000, 0, 0, 0, 1);
        t0 := current_count + 600;
        clr_mon;
        burst(t0, 1, 70, 1, 70, 1, 0, 2, 0, 0, 1000, false);
        wait_count(t0 + 500);
        axi_write(BW, 16#04#, x"00000023");
        t := current_count;
        wait for 1 us;
        check(last_tx < t + 8 and rf_pin(0) = '0', "flush: transmission cut");
        log_entry(16#01#, t0, -1, "TX_START (flush)");
        log_entry(16#02#, last_tx + 1, -1, "TX_STOP (flush)");
        check_reg(BW, 16#4C#, 0, "queue empty after flush");

        -------------------------------------------------------------------------------------------
        -- Safety: interlock, emergency stop, manual forcing, HPA watchdog
        rfcfg(0, 2, 0, 5, 3);
        rfcfg(6, 0, 1, 0, 0);                           -- rf_out(6) at 1
        axi_write(BS, 16#04#, x"00000040");                -- SAFE_LEVEL: rf_out(6) at 1, the others at 0
        axi_write(BS, 16#04#, x"00000000");
        t0 := current_count + 600;
        clr_mon;
        burst(t0, 1, 70, 1, 70, 1, 0, 2, 0, 0, 1000, false);
        wait_count(t0 + 500);
        check(rf_pin(0) = '1' and rf_pin(6) = '1', "rf_out(0) and (6) at 1 during transmission");
        ilk <= '0';
        tmp := now;
        wait until rf_pin = x"00" for 2 us;
        check(rf_pin = x"00", "interlock: outputs at the safe level");
        report "interlock: outputs at the safe level in " & time'image(now - tmp);
        check(now - tmp <= 1 us, "interlock in more than 1 us");
        wait for 1 us;
        t := last_tx;
        check(dac_i1 = x"0000", "interlock: transmission cut");
        ilk <= '1';
        wait for 2 us;
        check(rf_pin = x"00", "interlock: no recovery without SAFETY_CLEAR");
        axi_read(BS, 16#0C#, v);
        check(v(4) = '1' and v(9) = '1', "SAFETY_STATUS: ILK latched, forcing");
        log_entry(16#01#, t0, -1, "TX_START (interlock)");
        log_entry2(16#02#, 16#86#, "TX_STOP and ILK_TRIP");
        axi_write(BS, 16#10#, x"00000010");
        wait for 1 us;
        check(rf_pin = x"40", "interlock acknowledged: rf_out(6) back to the WTE");
        -- Emergency stop
        estop <= '0';
        tmp := now;
        wait until rf_pin = x"00" for 2 us;
        check(now - tmp <= 1 us, "emergency stop in more than 1 us");
        estop <= '1';
        wait for 1 us;
        check(rf_pin = x"00", "emergency stop: no recovery without SAFETY_CLEAR");
        log_entry(16#87#, NO_TS, -1, "ESTOP");
        axi_write(BS, 16#10#, x"00000020");
        wait for 1 us;
        check(rf_pin = x"40", "emergency stop acknowledged");
        -- Manual forcing, safe levels and mask
        axi_write(BS, 16#04#, x"000000A5");
        axi_write(BS, 16#08#, x"0000000F");
        axi_write(BS, 16#14#, x"00000001");
        wait for 200 ns;
        check(rf_pin = x"45", "manual forcing: outputs 0 to 3 at the safe level, 4 to 7 from the WTE");
        axi_read(BS, 16#0C#, v);
        check(v(23 downto 16) = x"45" and v(31 downto 24) = x"45", "SAFETY_STATUS: outputs and read-back");
        axi_write(BS, 16#14#, x"00000000");
        axi_write(BS, 16#08#, x"000000FF");
        axi_write(BS, 16#04#, x"00000000");
        wait for 200 ns;
        check(rf_pin = x"40", "end of manual forcing");
        flush_log;
        -- HPA watchdog: rf_out(5) under direct control at 1, HPA_MASK = 0x20
        axi_write(BW, 16#84#, x"00000020");
        rfcfg(5, 6, 0, 0, 0);
        axi_write(BS, 16#24#, x"00000020");
        wait for 200 ns;
        check(rf_pin(5) = '0', "HPA not armed: rf_out(5) at 0");
        axi_write(BS, 16#20#, x"41524D32");
        wait for 200 ns;
        check(rf_pin(5) = '0', "ARM2 alone does not re-arm");
        axi_write(BS, 16#20#, x"41524D31");
        axi_write(BS, 16#20#, x"41524D32");
        wait for 200 ns;
        check(rf_pin(5) = '1', "ARM1 then ARM2: rf_out(5) at 1");
        for k in 1 to 5 loop
            wait for 20 us;
            axi_write(BS, 16#18#, x"00000001");
        end loop;
        check(rf_pin(5) = '1', "HPA_KICK every 20 us: rf_out(5) stays at 1");
        tmp := now;
        wait until rf_pin(5) = '0' for 40 us;
        check(rf_pin(5) = '0' and now - tmp > 25 us and now - tmp < 32 us, "HPA watchdog: "
                 & time'image(now - tmp));
        axi_write(BS, 16#18#, x"00000001");
        wait for 1 us;
        check(rf_pin(5) = '0', "HPA_KICK does not re-arm");
        axi_read(BS, 16#0C#, v);
        check(v(6) = '1' and v(10) = '0', "SAFETY_STATUS: HPA_WDG latched, HPA disarmed");
        log_entry(16#88#, NO_TS, -1, "HPA_WDG");
        axi_write(BS, 16#20#, x"41524D31");
        axi_write(BS, 16#20#, x"41524D32");
        wait for 200 ns;
        check(rf_pin(5) = '1', "explicit re-arm");
        axi_write(BS, 16#24#, x"00000000");

        -------------------------------------------------------------------------------------------
        -- l_clk loss (in the design): rf_out(0) under direct control at 1
        axi_write(BW, 16#84#, x"00000001");
        rfcfg(0, 6, 0, 0, 0);
        wait for 1 us;
        check(rf_pin(0) = '1', "rf_out(0) at 1 before the l_clk loss");
        l_on <= false;
        tmp := now;
        wait until rf_pin(0) = '0' for 20 us;
        report "l_clk loss: outputs at the safe level in " & time'image(now - tmp);
        check(rf_pin(0) = '0' and now - tmp <= 10 us, "l_clk loss detected in less than 10 us");
        axi_read(BS, 16#28#, v);
        check(v(1 downto 0) = "11", "LCLK_STATUS: loss in progress, latched");
        wait for 5 us;
        l_on <= true;
        wait for 5 us;
        check(rf_pin(0) = '0', "l_clk back: forcing kept");
        axi_read(BS, 16#28#, v);
        check(v(1 downto 0) = "10", "LCLK_STATUS: loss latched only");
        log_entry(16#89#, NO_TS, -1, "LCLK_FAULT");
        axi_write(BS, 16#2C#, x"00000001");
        wait for 1 us;
        check(rf_pin(0) = '1', "LCLK_CLEAR: rf_out(0) back to the WTE");

        -------------------------------------------------------------------------------------------
        axi_read(BT, 16#84#, v);
        check(u(v) = 0, "LOG_LOST = " & integer'image(u(v)));
        check(n_tag_err = 0, "RX1 marking: " & integer'image(n_tag_err) & " errors");
        check(n_inv_err = 0, "counter invariant: " & integer'image(n_inv_err) & " cycles in error");
        report "RESULT: PASS block=tx_wte";
        done <= true;
        wait;
    end process;
end architecture;
