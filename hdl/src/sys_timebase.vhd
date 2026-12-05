-- Node sys_timebase: 64-bit sample counter, PPS, TAI second, timestamping of the evt_in inputs, event log and
-- MCS gate. The registers live in the l_clk domain and are reached through a handshake AXI-Lite bridge (one
-- transaction at a time); without l_clk, the bridge answers SLVERR instead of blocking the bus. Also serves
-- the board identity and the bitstream version through the bridge itself (s_axi_aclk domain, readable
-- without l_clk): Zynq DNA (DNA_PORT, 57 bits, read once after reset) and BUILD_HASH (USR_ACCESSE2, value
-- written into the bitstream by the build script at write_bitstream, without changing the netlist).
-- Exports the counter to the WTE and logs the events of the WTE (4 channels) and of rx_bf (2 channels,
-- source 4), timestamped by them. Pipelined to meet 4 ns in the full design (log copied by quarters with
-- 15 channels, MCS arming by register, log mask taken one cycle earlier). ID 0x54420103.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
library unisim;
use unisim.vcomponents.all;

entity sys_timebase is
    generic (
        COUNTER_INIT : std_logic_vector(63 downto 0) := (others => '0');  -- counter start value (simulation)
        TIMEOUT_AXI  : positive := 1024;                                  -- AXI cycles before giving up
        SIM_DNA      : bit_vector(56 downto 0) := 57x"0123456789ABCDE";    -- DNA of the DNA_PORT model (simulation)
        SIM_HASH     : std_logic_vector(31 downto 0) := x"00000000");      -- BUILD_HASH in simulation
    port (
        l_clk         : in  std_logic;
        adc_valid     : in  std_logic;
        adc_ovf       : in  std_logic;
        pps_in        : in  std_logic;
        evt_in        : in  std_logic_vector(8 downto 0);
        ps_sync_gpio  : in  std_logic;
        sync_out      : out std_logic;
        sync_oe       : out std_logic;
        sync_mon      : out std_logic;
        -- counter to the WTE, WTE events to the log (4 channels, timestamped by the WTE)
        counter       : out std_logic_vector(63 downto 0);
        wte_evt_v     : in  std_logic_vector(3 downto 0)   := (others => '0');
        wte_evt_code  : in  std_logic_vector(31 downto 0)  := (others => '0');
        wte_evt_arg   : in  std_logic_vector(63 downto 0)  := (others => '0');
        wte_evt_ts    : in  std_logic_vector(255 downto 0) := (others => '0');
        -- rx_bf events to the log (2 channels, timestamped by rx_bf)
        rxb_evt_v     : in  std_logic_vector(1 downto 0)   := (others => '0');
        rxb_evt_code  : in  std_logic_vector(15 downto 0)  := (others => '0');
        rxb_evt_arg   : in  std_logic_vector(31 downto 0)  := (others => '0');
        rxb_evt_ts    : in  std_logic_vector(127 downto 0) := (others => '0');
        s_axi_aclk    : in  std_logic;
        s_axi_aresetn : in  std_logic;
        s_axi_awaddr  : in  std_logic_vector(11 downto 0);
        s_axi_awprot  : in  std_logic_vector(2 downto 0);
        s_axi_awvalid : in  std_logic;
        s_axi_awready : out std_logic;
        s_axi_wdata   : in  std_logic_vector(31 downto 0);
        s_axi_wstrb   : in  std_logic_vector(3 downto 0);
        s_axi_wvalid  : in  std_logic;
        s_axi_wready  : out std_logic;
        s_axi_bresp   : out std_logic_vector(1 downto 0);
        s_axi_bvalid  : out std_logic;
        s_axi_bready  : in  std_logic;
        s_axi_araddr  : in  std_logic_vector(11 downto 0);
        s_axi_arprot  : in  std_logic_vector(2 downto 0);
        s_axi_arvalid : in  std_logic;
        s_axi_arready : out std_logic;
        s_axi_rdata   : out std_logic_vector(31 downto 0);
        s_axi_rresp   : out std_logic_vector(1 downto 0);
        s_axi_rvalid  : out std_logic;
        s_axi_rready  : in  std_logic);
end entity;

architecture rtl of sys_timebase is
    constant ID_VAL : std_logic_vector(31 downto 0) := x"54420103";

    -- Register indexes (offset / 4)
    constant R_ID        : natural := 16#00#;
    constant R_CTRL      : natural := 16#01#;
    constant R_STATUS    : natural := 16#02#;
    constant R_CNT_LO    : natural := 16#04#;
    constant R_CNT_HI    : natural := 16#05#;
    constant R_LATCH_LO  : natural := 16#06#;
    constant R_LATCH_HI  : natural := 16#07#;
    constant R_PERIOD    : natural := 16#08#;
    constant R_PMIN      : natural := 16#09#;
    constant R_PMAX      : natural := 16#0A#;
    constant R_EXP_FS    : natural := 16#0B#;
    constant R_PERR      : natural := 16#0C#;
    constant R_TOL       : natural := 16#0D#;
    constant R_TAI_LO    : natural := 16#0E#;
    constant R_TAI_HI    : natural := 16#0F#;
    constant R_EVT_STAT  : natural := 16#10#;
    constant R_EVT_TS_LO : natural := 16#11#;
    constant R_EVT_TS_HI : natural := 16#12#;
    constant R_EVT_SRC   : natural := 16#13#;
    constant R_DNA_LO    : natural := 16#16#;      -- served by the bridge (s_axi_aclk domain)
    constant R_DNA_HI    : natural := 16#17#;
    constant R_HASH      : natural := 16#18#;
    constant R_OVF       : natural := 16#19#;
    constant R_LOG_CTRL  : natural := 16#1A#;
    constant R_LOG_MASK  : natural := 16#1B#;
    constant R_LOG_STAT  : natural := 16#1C#;
    constant R_LOG_TS_LO : natural := 16#1D#;
    constant R_LOG_TS_HI : natural := 16#1E#;
    constant R_LOG_ENTRY : natural := 16#1F#;
    constant R_LOG_POP   : natural := 16#20#;
    constant R_LOG_LOST  : natural := 16#21#;
    constant R_LOG_INJ   : natural := 16#22#;
    constant R_SYNC_CTRL : natural := 16#23#;
    constant R_SYNC_STAT : natural := 16#24#;
    constant R_SYNC_TS_LO: natural := 16#25#;
    constant R_SYNC_TS_HI: natural := 16#26#;
    constant R_MIN_WIDTH : natural := 16#27#;

    -- Log codes (bit 7 = error)
    constant C_ARMED      : std_logic_vector(7 downto 0) := x"01";
    constant C_PPS_BACK   : std_logic_vector(7 downto 0) := x"02";
    constant C_OVF_END    : std_logic_vector(7 downto 0) := x"03";
    constant C_SYNC_ARMED : std_logic_vector(7 downto 0) := x"04";
    constant C_SYNC_PULSE : std_logic_vector(7 downto 0) := x"05";
    constant C_PPS_LOST   : std_logic_vector(7 downto 0) := x"81";
    constant C_PERIOD_ERR : std_logic_vector(7 downto 0) := x"82";
    constant C_OVF_START  : std_logic_vector(7 downto 0) := x"83";
    constant C_PPS_GLITCH : std_logic_vector(7 downto 0) := x"84";

    -- Log channels: 0 arming, 1 PPS back, 2 period, 3 ADC overflow, 4 MCS arming,
    -- 5 MCS pulse, 6 PPS too short, 7 PPS lost, 8 injection by the PS, 9 to 12 WTE, 13 and 14 rx_bf
    constant N_CHANNELS  : natural := 15;
    constant CHANNEL_PS  : natural := 8;
    constant CHANNEL_WTE : natural := 9;
    constant CHANNEL_RXB : natural := 13;
    type ts_t   is array (0 to N_CHANNELS - 1) of unsigned(63 downto 0);
    type code_t is array (0 to N_CHANNELS - 1) of std_logic_vector(7 downto 0);
    type arg_t  is array (0 to N_CHANNELS - 1) of std_logic_vector(15 downto 0);

    function sat16(v : unsigned) return std_logic_vector is
    begin
        if v > 65535 then
            return x"FFFF";
        end if;
        return std_logic_vector(resize(v, 16));
    end function;

    -- AXI bridge (s_axi_aclk domain)
    type axi_state_t is (A_IDLE, A_START, A_WAIT, A_IDENT, A_RESPONSE);
    signal a_state     : axi_state_t := A_IDLE;
    signal req_t      : std_logic := '0';
    signal ack_s      : std_logic_vector(1 downto 0) := "00";
    signal req_adr    : std_logic_vector(9 downto 0) := (others => '0');
    signal req_dat    : std_logic_vector(31 downto 0) := (others => '0');
    signal req_wr    : std_logic := '0';
    signal timer  : natural range 0 to TIMEOUT_AXI := 0;
    signal awready_r, wready_r, arready_r, bvalid_r, rvalid_r : std_logic := '0';
    signal bresp_r, rresp_r : std_logic_vector(1 downto 0) := "00";
    signal rdata_r    : std_logic_vector(31 downto 0) := (others => '0');

    -- Identity (s_axi_aclk domain): DNA read bit by bit, most significant first (read, then
    -- 57 shifts); BUILD_HASH copied from USR_ACCESSE2
    type dna_state_t is (D_READ, D_LOAD, D_SHIFT, D_DONE);
    signal dna_state   : dna_state_t := D_READ;
    signal dna_read, dna_shift, dna_dout : std_logic := '0';
    signal dna_n      : natural range 0 to 56 := 0;
    signal dna_sr     : std_logic_vector(56 downto 0) := (others => '0');
    signal dna_ok     : std_logic := '0';
    signal usr_data, hash_r : std_logic_vector(31 downto 0) := (others => '0');

    -- Bridge, l_clk side
    signal req_s      : std_logic_vector(2 downto 0) := (others => '0');
    signal req_seen     : std_logic := '0';
    signal ack_t      : std_logic := '0';
    signal resp_dat    : std_logic_vector(31 downto 0) := (others => '0');
    signal cmd_rd, cmd_wr, rd_g, rd_2 : std_logic := '0';
    type grp_t is array (0 to 4) of std_logic_vector(31 downto 0);
    signal rd_grp     : grp_t := (others => (others => '0'));
    signal log_pop_r, evt_pop_r : std_logic := '0';
    signal log_full, log_reserved, log_nonempty : std_logic := '0';
    signal rd_r       : std_logic_vector(31 downto 0) := (others => '0');
    signal h_cnt, h_latch, h_tai, h_sync, h_evt, h_log : std_logic_vector(31 downto 0) := (others => '0');

    attribute ASYNC_REG : string;
    attribute ASYNC_REG of ack_s, req_s : signal is "TRUE";
    attribute ram_style : string;

    -- Configuration
    signal pol, arm_pend          : std_logic := '0';
    signal exp_fs                 : unsigned(31 downto 0) := to_unsigned(15_625_000, 32);
    signal miss_threshold           : unsigned(31 downto 0) := to_unsigned(23_437_500, 32);
    signal tol                    : unsigned(31 downto 0) := to_unsigned(1600, 32);
    signal min_width               : unsigned(31 downto 0) := (others => '0');
    signal tai, tai_pend          : unsigned(63 downto 0) := (others => '0');
    signal tai_loaded             : std_logic := '0';
    signal tai_p1                 : unsigned(63 downto 0) := to_unsigned(1, 64);   -- tai + 1, precomputed
    signal log_en                 : std_logic := '1';
    signal log_mask               : std_logic_vector(31 downto 0) := (others => '0');
    signal sync_src               : std_logic_vector(1 downto 0) := "00";
    signal arm_src, close_mode    : std_logic := '0';

    -- Counter and PPS
    signal count               : unsigned(63 downto 0) := unsigned(COUNTER_INIT);
    signal pps_s                  : std_logic_vector(2 downto 0) := (others => '0');
    signal min_small              : std_logic := '1';
    signal min_minus2             : unsigned(19 downto 0) := (others => '0');
    signal in_pulse, acc_r, load : std_logic := '0';
    signal cnt_p1                 : unsigned(63 downto 0) := unsigned(COUNTER_INIT) + 1;
    signal remaining_zero, min_minus2_zero : std_logic := '0';
    signal remaining, width          : unsigned(19 downto 0) := (others => '0');
    signal since_edge, since   : unsigned(31 downto 0) := (others => '0');
    -- since_edge + 1 and + 2, kept up to date with it (counter load without addition)
    signal df_p1                  : unsigned(32 downto 0) := to_unsigned(1, 33);
    signal df_p2                  : unsigned(32 downto 0) := to_unsigned(2, 33);
    signal cond_missing            : std_logic := '0';
    signal edge, latch            : unsigned(63 downto 0) := (others => '0');
    signal prev_lo                : unsigned(31 downto 0) := (others => '0');
    signal prev_ok                : std_logic := '0';
    signal seen, missing, err_coll : std_logic := '0';
    signal period, pmin, pmax    : unsigned(31 downto 0) := (others => '0');
    signal perr                   : unsigned(31 downto 0) := (others => '0');
    signal first                : std_logic := '1';
    signal p1_v, p2_v, p3_v       : std_logic := '0';
    signal p1_per                 : unsigned(31 downto 0) := (others => '0');
    signal p1_ts, p2_ts, p3_ts    : unsigned(63 downto 0) := (others => '0');
    signal p2_diff                : signed(32 downto 0) := (others => '0');
    signal p2_per                 : unsigned(31 downto 0) := (others => '0');
    signal p2_below, p2_above         : std_logic := '0';
    signal p3_dev               : unsigned(32 downto 0) := (others => '0');
    signal p4_err                 : std_logic := '0';
    signal p4_ts                  : unsigned(63 downto 0) := (others => '0');
    signal p4_arg                 : std_logic_vector(15 downto 0) := (others => '0');

    -- ADC overflow
    signal ovf_prev               : std_logic := '0';
    signal ovf_duration, ovf_cnt     : unsigned(31 downto 0) := (others => '0');
    signal ovf_sat                : std_logic := '0';      -- ovf_duration = 0xFFFFFFFF

    -- evt_in inputs: synchronisation, pending registers, 64-entry FIFO
    type evt_s_t   is array (0 to 2) of std_logic_vector(8 downto 0);
    type evt_ts_t  is array (0 to 8) of unsigned(63 downto 0);
    type evt_mem_t is array (0 to 63) of std_logic_vector(68 downto 0);  -- edge, input(4), ts(64)
    signal evt_s                  : evt_s_t := (others => (others => '0'));
    attribute ASYNC_REG of evt_s : signal is "TRUE";
    signal evt_pend_v, evt_pend_f   : std_logic_vector(8 downto 0) := (others => '0');
    signal evt_pend_ts             : evt_ts_t := (others => (others => '0'));
    signal evt_mem                : evt_mem_t := (others => (others => '0'));
    attribute ram_style of evt_mem : signal is "distributed";
    signal evt_we                 : std_logic := '0';
    signal evt_wa                 : unsigned(5 downto 0) := (others => '0');
    signal evt_wd, evt_head       : std_logic_vector(68 downto 0) := (others => '0');
    signal evt_w, evt_r           : unsigned(5 downto 0) := (others => '0');
    signal evt_level                : unsigned(6 downto 0) := (others => '0');
    signal evt_drop              : std_logic := '0';
    signal evt_p_v, evt_sel_v     : std_logic := '0';
    signal evt_sel_i              : natural range 0 to 8 := 0;
    signal evt_p_d                : std_logic_vector(68 downto 0) := (others => '0');

    -- Log: pending register per channel, 1024-entry FIFO of 96 bits in BRAM
    signal pend_v                  : std_logic_vector(N_CHANNELS - 1 downto 0) := (others => '0');
    signal pend_ts                 : ts_t := (others => (others => '0'));
    signal pend_code               : code_t := (others => (others => '0'));
    signal pend_arg                : arg_t := (others => (others => '0'));
    signal sel_v                  : std_logic := '0';
    signal sel_i                  : natural range 0 to N_CHANNELS - 1 := 0;
    type log_mem_t is array (0 to 1023) of std_logic_vector(95 downto 0);
    signal log_mem                : log_mem_t;
    attribute ram_style of log_mem : signal is "block";
    signal log_we                 : std_logic := '0';
    signal log_wd, log_raw, log_head : std_logic_vector(95 downto 0) := (others => '0');
    signal log_w, log_r, log_wa   : unsigned(9 downto 0) := (others => '0');
    signal log_level                : unsigned(10 downto 0) := (others => '0');
    signal log_lost              : unsigned(31 downto 0) := (others => '0');
    signal log_drop              : std_logic := '0';
    signal lg_p_v, lg_p_info      : std_logic := '0';
    signal lg_p_mask            : std_logic := '0';
    signal mcs_arm_r              : std_logic := '0';
    signal lg_p_d                 : std_logic_vector(95 downto 0) := (others => '0');
    signal mx_v                   : std_logic := '0';
    signal mx_i                   : natural range 0 to N_CHANNELS - 1 := 0;
    type mxq_t is array (0 to 3) of std_logic_vector(87 downto 0);
    signal mx_q                   : mxq_t := (others => (others => '0'));
    signal colv_r                 : std_logic_vector(N_CHANNELS - 1 downto 0) := (others => '0');
    signal pdec_r                 : std_logic := '0';
    signal lost_r               : unsigned(3 downto 0) := (others => '0');

    -- MCS gate
    signal gpio_s                 : std_logic_vector(2 downto 0) := (others => '0');
    attribute ASYNC_REG of pps_s, gpio_s : signal is "TRUE";
    signal arm_q, arm_req, seen_high : std_logic := '0';
    signal sync_cnt               : unsigned(15 downto 0) := (others => '0');
    signal sync_ts                : unsigned(63 downto 0) := (others => '0');
    signal gate                  : std_logic;
begin
    ---------------------------------------------------------------------------------------------
    counter <= std_logic_vector(count);

    -- MCS gate: combinational path from pps_in to sync_out, no register
    gate    <= (pps_in xor pol) and arm_q;
    sync_out <= ps_sync_gpio when sync_src = "00" else gate;
    sync_oe  <= '0' when sync_src = "10" else '1';
    sync_mon <= '0' when sync_src = "10" else
                ps_sync_gpio when sync_src = "00" else gate;

    ---------------------------------------------------------------------------------------------
    -- Identity. DNA_PORT clocked by s_axi_aclk (100 MHz, maximum frequency of DNA_PORT);
    -- READ loads the shift register (DOUT = bit 56), each SHIFT presents the next bit.
    dna_port_i : DNA_PORT
        generic map (SIM_DNA_VALUE => SIM_DNA)
        port map (CLK => s_axi_aclk, DIN => '0', READ => dna_read, SHIFT => dna_shift, DOUT => dna_dout);

    usr_access_i : USR_ACCESSE2
        port map (CFGCLK => open, DATA => usr_data, DATAVALID => open);

    identity : process (s_axi_aclk)
    begin
        if rising_edge(s_axi_aclk) then
            hash_r <= usr_data;                          -- constant after configuration
            -- pragma translate_off
            hash_r <= SIM_HASH;                          -- USR_ACCESSE2 has no value in simulation
            -- pragma translate_on
            dna_read  <= '0';
            dna_shift <= '0';
            if s_axi_aresetn = '0' then
                dna_state <= D_READ;
                dna_ok   <= '0';
            else
                case dna_state is
                    when D_READ =>
                        dna_read <= '1';
                        dna_state <= D_LOAD;
                    when D_LOAD =>
                        dna_shift <= '1';
                        dna_n     <= 0;
                        dna_state  <= D_SHIFT;
                    when D_SHIFT =>
                        dna_sr <= dna_sr(55 downto 0) & dna_dout;
                        if dna_n = 56 then
                            dna_ok   <= '1';
                            dna_state <= D_DONE;
                        else
                            dna_shift <= '1';
                            dna_n     <= dna_n + 1;
                        end if;
                    when D_DONE =>
                        null;
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------------------------
    -- AXI-Lite bridge (s_axi_aclk domain)
    s_axi_awready <= awready_r;
    s_axi_wready  <= wready_r;
    s_axi_arready <= arready_r;
    s_axi_bvalid  <= bvalid_r;
    s_axi_bresp   <= bresp_r;
    s_axi_rvalid  <= rvalid_r;
    s_axi_rresp   <= rresp_r;
    s_axi_rdata   <= rdata_r;

    axi : process (s_axi_aclk)
        procedure respond(err_flag : boolean) is
            variable resp : std_logic_vector(1 downto 0);
        begin
            resp := "00";
            if err_flag then
                resp := "10";                         -- SLVERR
            end if;
            if req_wr = '1' then
                bvalid_r <= '1';
                bresp_r  <= resp;
            else
                rvalid_r <= '1';
                rresp_r  <= resp;
                if err_flag then
                    rdata_r <= x"DEADBEEF";
                else
                    rdata_r <= resp_dat;
                end if;
            end if;
            a_state <= A_RESPONSE;
        end procedure;
    begin
        if rising_edge(s_axi_aclk) then
            ack_s     <= ack_s(0) & ack_t;
            awready_r <= '0';
            wready_r  <= '0';
            arready_r <= '0';
            if s_axi_aresetn = '0' then
                a_state   <= A_IDLE;
                bvalid_r <= '0';
                rvalid_r <= '0';
            else
                case a_state is
                    when A_IDLE =>
                        if s_axi_awvalid = '1' and s_axi_wvalid = '1' then
                            awready_r <= '1';
                            wready_r  <= '1';
                            req_adr   <= s_axi_awaddr(11 downto 2);
                            req_dat   <= s_axi_wdata;
                            req_wr   <= '1';
                            a_state    <= A_START;
                        elsif s_axi_arvalid = '1' then
                            arready_r <= '1';
                            req_adr   <= s_axi_araddr(11 downto 2);
                            req_wr   <= '0';
                            -- identity served by the bridge, without going through the l_clk domain
                            case to_integer(unsigned(s_axi_araddr(11 downto 2))) is
                                when R_DNA_LO | R_DNA_HI | R_HASH => a_state <= A_IDENT;
                                when others                       => a_state <= A_START;
                            end case;
                        end if;
                    when A_START =>
                        if ack_s(1) /= req_t then
                            respond(true);          -- previous transaction still pending
                        else
                            req_t     <= not req_t;
                            timer <= 0;
                            a_state    <= A_WAIT;
                        end if;
                    when A_WAIT =>
                        if ack_s(1) = req_t then
                            respond(false);
                        elsif timer = TIMEOUT_AXI then
                            respond(true);          -- l_clk missing
                        else
                            timer <= timer + 1;
                        end if;
                    when A_IDENT =>
                        rvalid_r <= '1';
                        rresp_r  <= "00";
                        case to_integer(unsigned(req_adr)) is
                            when R_DNA_LO => rdata_r <= dna_sr(31 downto 0);
                            when R_DNA_HI => rdata_r <= dna_ok & "000000" & dna_sr(56 downto 32);
                            when others   => rdata_r <= hash_r;
                        end case;
                        a_state <= A_RESPONSE;
                    when A_RESPONSE =>
                        if bvalid_r = '1' and s_axi_bready = '1' then
                            bvalid_r <= '0';
                            a_state   <= A_IDLE;
                        end if;
                        if rvalid_r = '1' and s_axi_rready = '1' then
                            rvalid_r <= '0';
                            a_state   <= A_IDLE;
                        end if;
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------------------------
    -- Memories
    log_ram : process (l_clk)
    begin
        if rising_edge(l_clk) then
            if log_we = '1' then
                log_mem(to_integer(log_wa)) <= log_wd;
            end if;
            log_raw <= log_mem(to_integer(log_r));     -- BRAM output
            log_head <= log_raw;                        -- BRAM output register
        end if;
    end process;

    evt_ram : process (l_clk)
    begin
        if rising_edge(l_clk) then
            if evt_we = '1' then
                evt_mem(to_integer(evt_wa)) <= evt_wd;
            end if;
            evt_head <= evt_mem(to_integer(evt_r));
        end if;
    end process;

    ---------------------------------------------------------------------------------------------
    -- Core, l_clk domain. Each function is split into short stages to meet 4 ns:
    -- PPS (detection, then action the next cycle), period (3 stages), log and evt_in
    -- (selection of a pending register, then write), losses (2 stages), read (2 stages).
    core : process (l_clk)
        variable ev_v      : std_logic_vector(N_CHANNELS - 1 downto 0);
        variable ev_ts     : ts_t;
        variable ev_code   : code_t;
        variable ev_arg    : arg_t;
        variable adr       : natural range 0 to 1023;
        variable d         : std_logic_vector(31 downto 0);
        variable stats_rst, log_rst, evt_pop, log_pop : boolean;
        variable v_src     : std_logic_vector(1 downto 0);
        variable v_arm_src : std_logic;
        variable c         : natural range 0 to N_CHANNELS - 1;
        variable tc        : natural range 0 to N_CHANNELS - 1;
        variable e, te     : natural range 0 to 8;
        variable found    : boolean;
        variable push, pop : boolean;
        variable colv      : std_logic_vector(N_CHANNELS - 1 downto 0);
        variable loss_dec : std_logic;
        variable sum     : unsigned(3 downto 0);
        variable src       : natural range 0 to 31;
        variable hi        : natural range 0 to 15;
        variable e88       : std_logic_vector(87 downto 0);

        -- Value of a register on read (no side effect)
        impure function value(i : natural) return std_logic_vector is
            variable v : std_logic_vector(31 downto 0) := (others => '0');
        begin
            case i is
                when R_ID        => v := ID_VAL;
                when R_CTRL      => v(0) := arm_pend; v(1) := pol;
                when R_STATUS    => v(0) := seen; v(1) := missing; v(2) := arm_pend; v(3) := err_coll;
                -- 64-bit pairs: reading the low word latches the high word of the same pair
                when R_CNT_LO    => v := std_logic_vector(count(31 downto 0));
                when R_LATCH_LO  => v := std_logic_vector(latch(31 downto 0));
                when R_TAI_LO    => v := std_logic_vector(tai(31 downto 0));
                when R_SYNC_TS_LO=> v := std_logic_vector(sync_ts(31 downto 0));
                when R_EVT_TS_LO => v := evt_head(31 downto 0);
                when R_LOG_TS_LO => v := log_head(31 downto 0);
                when R_CNT_HI     => v := h_cnt;
                when R_LATCH_HI   => v := h_latch;
                when R_TAI_HI     => v := h_tai;
                when R_SYNC_TS_HI => v := h_sync;
                when R_EVT_TS_HI  => v := h_evt;
                when R_LOG_TS_HI  => v := h_log;
                when R_PERIOD    => v := std_logic_vector(period);
                when R_PMIN      => v := std_logic_vector(pmin);
                when R_PMAX      => v := std_logic_vector(pmax);
                when R_EXP_FS    => v := std_logic_vector(exp_fs);
                when R_PERR      => v := std_logic_vector(perr);
                when R_TOL       => v := std_logic_vector(tol);
                when R_EVT_STAT  => v(6 downto 0) := std_logic_vector(evt_level); v(31) := evt_drop;
                when R_EVT_SRC   => v(3 downto 0) := evt_head(67 downto 64); v(8) := evt_head(68);
                when R_OVF       => v := std_logic_vector(ovf_cnt);
                when R_LOG_CTRL  => v(0) := log_en;
                when R_LOG_MASK  => v := log_mask;
                when R_LOG_STAT  => v(10 downto 0) := std_logic_vector(log_level);
                                    if log_level = 0 then v(16) := '1'; end if;
                                    v(17) := log_drop;
                when R_LOG_ENTRY => v := log_head(95 downto 64);
                when R_LOG_LOST  => v := std_logic_vector(log_lost);
                when R_SYNC_CTRL => v(1 downto 0) := sync_src; v(4) := arm_src; v(12) := close_mode;
                when R_SYNC_STAT => v(0) := arm_q or arm_req; v(31 downto 16) := std_logic_vector(sync_cnt);
                when R_MIN_WIDTH => v := std_logic_vector(min_width);
                when others      => null;
            end case;
            return v;
        end function;

        procedure post(k : natural; ts : unsigned(63 downto 0); code : std_logic_vector(7 downto 0);
                         arg : std_logic_vector(15 downto 0)) is
        begin
            ev_v(k)    := '1';
            ev_ts(k)   := ts;
            ev_code(k) := code;
            ev_arg(k)  := arg;
        end procedure;
    begin
        if rising_edge(l_clk) then
            ev_v      := (others => '0');
            ev_ts     := (others => (others => '0'));
            ev_code   := (others => (others => '0'));
            ev_arg    := (others => (others => '0'));
            stats_rst := false;
            log_rst   := false;
            evt_pop   := false;
            log_pop   := false;
            mcs_arm_r <= '0';
            log_we    <= '0';
            evt_we    <= '0';
            log_pop_r <= '0';
            evt_pop_r <= '0';

            -------------------------------------------------------------------------------------
            -- Bridge: one request per toggle of req_t; a write is applied in the cycle of the
            -- request, a read in two stages (multiplexer, then answer)
            req_s     <= req_s(1 downto 0) & req_t;
            cmd_rd   <= '0';
            cmd_wr   <= '0';
            rd_g     <= '0';
            rd_2     <= '0';
            v_src     := sync_src;
            v_arm_src := arm_src;
            if req_s(2) /= req_seen and cmd_rd = '0' and rd_g = '0' and rd_2 = '0' and cmd_wr = '0' then
                req_seen <= req_s(2);
                if req_wr = '1' then
                    cmd_wr <= '1';                    -- decoding the next cycle
                else
                    cmd_rd <= '1';
                end if;
            end if;
            if cmd_wr = '1' then
                adr := to_integer(unsigned(req_adr));
                d   := req_dat;
                case adr is
                    when R_CTRL =>
                        if d(0) = '1' then
                            arm_pend <= '1';
                        end if;
                        pol       <= d(1);
                        stats_rst := d(2) = '1';
                    when R_EXP_FS =>
                        exp_fs       <= unsigned(d);
                        miss_threshold <= unsigned(d) + shift_right(unsigned(d), 1);
                    when R_TOL       => tol <= unsigned(d);
                    when R_TAI_LO    => tai_pend(31 downto 0)  <= unsigned(d); tai_loaded <= '1';
                    when R_TAI_HI    => tai_pend(63 downto 32) <= unsigned(d); tai_loaded <= '1';
                    when R_EVT_SRC   => evt_pop_r <= '1';
                    when R_LOG_CTRL  =>
                        log_en  <= d(0);
                        log_rst := d(1) = '1';
                    when R_LOG_MASK  => log_mask <= d;
                    when R_LOG_POP   => log_pop_r <= '1';
                    when R_LOG_INJ   => post(CHANNEL_PS, count, d(23 downto 16), d(15 downto 0));
                    when R_SYNC_CTRL =>
                        sync_src   <= d(1 downto 0);
                        arm_src    <= d(4);
                        close_mode <= d(12);
                        mcs_arm_r  <= d(8);                -- arming by register the next cycle
                    when R_MIN_WIDTH => min_width <= unsigned(d);
                    when others => null;
                end case;
                ack_t <= req_seen;
            end if;
            -- Read in three stages: one register per group of 8, then the group, then the answer.
            -- Reading a low word latches the high word of the same pair.
            if cmd_rd = '1' then
                case to_integer(unsigned(req_adr)) is
                    when R_CNT_LO     => h_cnt   <= std_logic_vector(count(63 downto 32));
                    when R_LATCH_LO   => h_latch <= std_logic_vector(latch(63 downto 32));
                    when R_TAI_LO     => h_tai   <= std_logic_vector(tai(63 downto 32));
                    when R_SYNC_TS_LO => h_sync  <= std_logic_vector(sync_ts(63 downto 32));
                    when R_EVT_TS_LO  => h_evt   <= evt_head(63 downto 32);
                    when R_LOG_TS_LO  => h_log   <= log_head(63 downto 32);
                    when others       => null;
                end case;
                for g in 0 to 4 loop
                    rd_grp(g) <= value(g * 8 + to_integer(unsigned(req_adr(2 downto 0))));
                end loop;
                rd_g <= '1';
            end if;
            if rd_g = '1' then
                if req_adr(9 downto 6) = "0000" and unsigned(req_adr(5 downto 3)) <= 4 then
                    rd_r <= rd_grp(to_integer(unsigned(req_adr(5 downto 3))));
                else
                    rd_r <= (others => '0');
                end if;
                rd_2 <= '1';
            end if;
            if rd_2 = '1' then
                resp_dat <= rd_r;
                ack_t   <= req_seen;
            end if;

            -------------------------------------------------------------------------------------
            -- PPS: edge detection, width filtering, action the next cycle (acc_r)
            min_small  <= '1' when min_width <= 1 else '0';
            min_minus2_zero <= '1' when min_width = 2 else '0';
            if min_width(31 downto 20) /= 0 then
                min_minus2 <= (others => '1');           -- minimum width limited to 2^20 cycles
            else
                min_minus2 <= resize(min_width - 2, 20);
            end if;
            pps_s      <= pps_s(1 downto 0) & (pps_in xor pol);
            acc_r      <= '0';
            load    <= '0';
            if pps_s(1) = '1' and pps_s(2) = '0' then
                since_edge <= (others => '0');
                df_p1        <= to_unsigned(1, 33);
                df_p2        <= to_unsigned(2, 33);
                edge         <= count;
                width         <= to_unsigned(1, 20);
                if min_small = '1' then
                    acc_r   <= '1';
                    load <= arm_pend;
                    in_pulse  <= '0';
                else
                    in_pulse      <= '1';
                    remaining     <= min_minus2;
                    remaining_zero <= min_minus2_zero;
                end if;
            else
                if adc_valid = '1' then
                    since_edge <= since_edge + 1;
                    df_p1        <= df_p1 + 1;
                    df_p2        <= df_p2 + 1;
                end if;
                if in_pulse = '1' then
                    if pps_s(1) = '0' then
                        in_pulse <= '0';
                        post(6, count, C_PPS_GLITCH, sat16(width));
                    elsif remaining_zero = '1' then
                        in_pulse  <= '0';
                        acc_r   <= '1';
                        load <= arm_pend;
                    else
                        remaining     <= remaining - 1;
                        remaining_zero <= '1' when remaining = 1 else '0';
                        width        <= width + 1;
                    end if;
                end if;
            end if;

            tai_p1 <= tai + 1;
            if acc_r = '1' then
                seen <= '1';
                if missing = '1' then
                    missing <= '0';
                    post(1, edge, C_PPS_BACK, x"0000");
                end if;
                if tai_loaded = '1' then
                    tai        <= tai_pend;
                    tai_loaded <= '0';
                else
                    tai <= tai_p1;                         -- tai changes only once per second
                end if;
                if load = '1' then
                    arm_pend <= '0';
                    latch    <= (others => '0');
                    prev_lo  <= (others => '0');
                    prev_ok  <= '1';
                    post(0, (others => '0'), C_ARMED, x"0000");
                else
                    latch   <= edge;
                    prev_lo <= edge(31 downto 0);
                    p1_per  <= edge(31 downto 0) - prev_lo;
                    p1_ts   <= edge;
                    p1_v    <= prev_ok;
                    prev_ok <= '1';
                end if;
                since <= since_edge;
            elsif adc_valid = '1' then
                since <= since + 1;
            end if;

            -- Counter: restarts from the number of samples seen since the edge when armed.
            -- COUNTER + 1 precomputed; adc_valid is never high two cycles in a row. Sums with
            -- since_edge kept up to date separately (df_p1, df_p2), no addition at load time
            cnt_p1 <= count + 1;
            if load = '1' then
                if adc_valid = '1' then
                    count <= resize(df_p1, 64);
                    cnt_p1   <= resize(df_p2, 64);
                else
                    count <= resize(since_edge, 64);
                    cnt_p1   <= resize(df_p1, 64);
                end if;
            elsif adc_valid = '1' then
                count <= cnt_p1;
            end if;

            -- PPS missing: no edge accepted during 1.5 expected periods
            if acc_r = '1' then
                cond_missing <= '0';
            elsif since > miss_threshold then
                cond_missing <= '1';
            else
                cond_missing <= '0';
            end if;
            if cond_missing = '1' and seen = '1' and missing = '0' and acc_r = '0' then
                missing <= '1';
                post(7, count, C_PPS_LOST, x"0000");
            end if;

            -- Period: deviation from the expected fs (3 stages)
            p2_v <= '0';
            p3_v <= '0';
            if p1_v = '1' then
                p1_v    <= '0';
                period <= p1_per;
                p2_diff <= signed('0' & p1_per) - signed('0' & exp_fs);
                p2_ts   <= p1_ts;
                p2_v    <= '1';
                p2_per  <= p1_per;
                p2_below  <= '1' when p1_per < pmin else '0';
                p2_above  <= '1' when p1_per > pmax else '0';
            end if;
            if p2_v = '1' then
                if first = '1' then
                    pmin    <= p2_per;
                    pmax    <= p2_per;
                    first <= '0';
                else
                    if p2_below = '1' then
                        pmin <= p2_per;
                    end if;
                    if p2_above = '1' then
                        pmax <= p2_per;
                    end if;
                end if;
                p3_dev <= unsigned(abs(p2_diff));
                p3_ts    <= p2_ts;
                p3_v     <= '1';
            end if;
            p4_ts  <= p3_ts;
            p4_arg <= x"FFFF" when p3_dev(32 downto 16) /= 0 else std_logic_vector(p3_dev(15 downto 0));
            p4_err <= '1' when p3_v = '1' and p3_dev > ('0' & tol) else '0';
            if p4_err = '1' then
                perr     <= perr + 1;
                err_coll <= '1';
                post(2, p4_ts, C_PERIOD_ERR, p4_arg);
            end if;

            -------------------------------------------------------------------------------------
            -- ADC FIFO overflow
            ovf_prev <= adc_ovf;
            if adc_ovf = '1' and ovf_prev = '0' then
                ovf_cnt   <= ovf_cnt + 1;
                ovf_duration <= to_unsigned(1, 32);
                ovf_sat   <= '0';
                post(3, count, C_OVF_START, x"0000");
            elsif adc_ovf = '1' then
                -- saturation by flag (set when reaching 0xFFFFFFFF): CE without a 32-bit comparison
                if ovf_sat = '0' then
                    ovf_duration <= ovf_duration + 1;
                    ovf_sat   <= '1' when ovf_duration = x"FFFFFFFE" else '0';
                end if;
            elsif ovf_prev = '1' then
                post(3, count, C_OVF_END, sat16(ovf_duration));
            end if;

            -------------------------------------------------------------------------------------
            -- WTE events, timestamped by the WTE
            for i in 0 to 3 loop
                if wte_evt_v(i) = '1' then
                    post(CHANNEL_WTE + i, unsigned(wte_evt_ts(64 * i + 63 downto 64 * i)),
                           wte_evt_code(8 * i + 7 downto 8 * i), wte_evt_arg(16 * i + 15 downto 16 * i));
                end if;
            end loop;

            -------------------------------------------------------------------------------------
            -- rx_bf events, timestamped by rx_bf
            for i in 0 to 1 loop
                if rxb_evt_v(i) = '1' then
                    post(CHANNEL_RXB + i, unsigned(rxb_evt_ts(64 * i + 63 downto 64 * i)),
                           rxb_evt_code(8 * i + 7 downto 8 * i), rxb_evt_arg(16 * i + 15 downto 16 * i));
                end if;
            end loop;

            -------------------------------------------------------------------------------------
            -- MCS gate. An arming requested while PPS is high waits for its falling edge: the
            -- gate never opens in the middle of a pulse (partial SYNC_IN pulse).
            gpio_s <= gpio_s(1 downto 0) & ps_sync_gpio;
            if v_src = "01" and arm_q = '0' and arm_req = '0' and
               ((v_arm_src = '0' and gpio_s(1) = '1' and gpio_s(2) = '0') or (v_arm_src = '1' and mcs_arm_r = '1')) then
                arm_req <= '1';
                post(4, count, C_SYNC_ARMED, x"0000");
            elsif arm_req = '1' then
                if v_src /= "01" then
                    arm_req <= '0';
                elsif pps_s(1) = '0' then
                    arm_req <= '0';
                    arm_q   <= '1';
                    seen_high <= '0';
                end if;
            elsif arm_q = '1' then
                if pps_s(1) = '1' and pps_s(2) = '0' then
                    sync_cnt <= sync_cnt + 1;
                    sync_ts  <= count;
                    seen_high  <= '1';
                    post(5, count, C_SYNC_PULSE, std_logic_vector(sync_cnt + 1));
                    if close_mode = '1' then
                        arm_q <= '0';
                    end if;
                elsif seen_high = '1' and pps_s(1) = '0' then
                    arm_q <= '0';
                end if;
                if v_src /= "01" then
                    arm_q <= '0';
                end if;
            end if;

            -------------------------------------------------------------------------------------
            -- evt_in inputs: selection of a pending register (fixed priority), then write.
            -- An edge is taken only if the register of its input is free, otherwise it is lost.
            evt_s <= (evt_in, evt_s(0), evt_s(1));
            found := false;
            te     := 0;
            for k in 0 to 8 loop
                if evt_sel_v = '0' and not found and evt_pend_v(k) = '1' then
                    found := true;
                    te     := k;
                end if;
            end loop;
            if found then
                evt_sel_v <= '1';
                evt_sel_i <= te;
            end if;
            evt_p_v <= '0';
            if evt_sel_v = '1' then
                evt_sel_v              <= '0';
                evt_p_v                <= '1';
                evt_p_d                <= evt_pend_f(evt_sel_i) & std_logic_vector(to_unsigned(evt_sel_i, 4))
                                          & std_logic_vector(evt_pend_ts(evt_sel_i));
                evt_pend_v(evt_sel_i)   <= '0';
            end if;
            for k in 0 to 8 loop
                if evt_s(1)(k) /= evt_s(2)(k) then
                    if evt_pend_v(k) = '1' then
                        evt_drop <= '1';
                    else
                        evt_pend_v(k)  <= '1';
                        evt_pend_f(k)  <= evt_s(1)(k);
                        evt_pend_ts(k) <= count;
                    end if;
                end if;
            end loop;
            push := false;
            if evt_p_v = '1' then
                if evt_level = 64 then
                    evt_drop <= '1';
                else
                    evt_we <= '1';
                    evt_wa <= evt_w;
                    evt_wd <= evt_p_d;
                    push   := true;
                end if;
            end if;
            pop := evt_pop_r = '1' and evt_level > 0;
            if push then
                evt_w <= evt_w + 1;
            end if;
            if pop then
                evt_r <= evt_r + 1;
            end if;
            if push and not pop then
                evt_level <= evt_level + 1;
            elsif pop and not push then
                evt_level <= evt_level - 1;
            end if;

            -------------------------------------------------------------------------------------
            -- Log: selection of a channel by fixed priority (lowest number first), then
            -- copy in two cycles, then write decision
            found := false;
            tc     := 0;
            for k in 0 to N_CHANNELS - 1 loop
                if sel_v = '0' and not found and pend_v(k) = '1' then
                    found := true;
                    tc     := k;
                end if;
            end loop;
            -- Stage 1: choice of a channel, reserved until it is copied
            if found then
                sel_v <= '1';
                sel_i <= tc;
            end if;
            -- Stage 2: read of the chosen channel by quarters (channels 0 to 3, 4 to 7, 8 to 11, 12 and
            -- above: 15 channels), then release of its pending register; stage 3: choice of the quarter
            mx_v <= '0';
            if sel_v = '1' then
                sel_v        <= '0';
                mx_v         <= '1';
                mx_i         <= sel_i;
                for q in 0 to 3 loop
                    hi := 4 * q + sel_i mod 4;
                    if hi > N_CHANNELS - 1 then
                        hi := N_CHANNELS - 1;
                    end if;
                    mx_q(q) <= pend_code(hi) & pend_arg(hi) & std_logic_vector(pend_ts(hi));
                end loop;
                pend_v(sel_i) <= '0';
            end if;
            lg_p_v <= '0';
            if mx_v = '1' then
                if mx_i = CHANNEL_PS then
                    src := 15;
                elsif mx_i >= CHANNEL_RXB then
                    src := 4;
                elsif mx_i >= CHANNEL_WTE then
                    src := 3;
                else
                    src := 0;
                end if;
                e88 := mx_q(mx_i / 4);
                lg_p_v    <= '1';
                lg_p_info <= not e88(87);
                lg_p_mask <= not e88(87) and log_mask(src);
                lg_p_d    <= std_logic_vector(to_unsigned(src, 8)) & e88;
            end if;
            colv := (others => '0');
            for k in 0 to N_CHANNELS - 1 loop
                if ev_v(k) = '1' then
                    if pend_v(k) = '1' then
                        colv(k) := '1';                          -- pending register busy
                    else
                        pend_v(k)    <= '1';
                        pend_ts(k)   <= ev_ts(k);
                        pend_code(k) <= ev_code(k);
                        pend_arg(k)  <= ev_arg(k);
                    end if;
                end if;
            end loop;
            push      := false;
            loss_dec := '0';
            if lg_p_v = '1' then
                if log_en = '0' or lg_p_mask = '1' then
                    null;                                        -- disabled or masked
                elsif log_full = '1' or (lg_p_info = '1' and log_reserved = '1') then
                    loss_dec := '1';                            -- full, or reserve for errors
                else
                    log_we <= '1';
                    log_wa <= log_w;
                    log_wd <= lg_p_d;
                    push   := true;
                end if;
            end if;
            pop := log_pop_r = '1' and log_nonempty = '1';
            log_full   <= '1' when log_level = 1024 else '0';
            log_reserved <= '1' when log_level >= 768 else '0';
            log_nonempty <= '1' when log_level /= 0 else '0';
            if push then
                log_w <= log_w + 1;
            end if;
            if pop then
                log_r <= log_r + 1;
            end if;
            if push /= pop then                          -- +1 or -1 with a single adder
                if push then
                    log_level <= log_level + 1;
                else
                    log_level <= log_level + "11111111111";
                end if;
            end if;

            -- Losses: counted over two stages
            colv_r  <= colv;
            pdec_r  <= loss_dec;
            sum   := (others => '0');
            for k in 0 to N_CHANNELS - 1 loop
                if colv_r(k) = '1' then
                    sum := sum + 1;
                end if;
            end loop;
            if pdec_r = '1' then
                sum := sum + 1;
            end if;
            lost_r <= sum;
            if lost_r /= 0 then
                log_lost <= log_lost + lost_r;
                log_drop <= '1';
            end if;

            -------------------------------------------------------------------------------------
            -- Resets
            if stats_rst then
                pmin      <= (others => '0');
                pmax      <= (others => '0');
                perr      <= (others => '0');
                first   <= '1';
                err_coll  <= '0';
                ovf_cnt   <= (others => '0');
                evt_drop <= '0';
            end if;
            if log_rst then
                if push then
                    log_r <= log_w + 1;
                else
                    log_r <= log_w;
                end if;
                log_level   <= (others => '0');
                log_lost <= (others => '0');
                log_drop <= '0';
                lost_r  <= (others => '0');
                colv_r    <= (others => '0');
                pdec_r    <= '0';
                pend_v     <= (others => '0');
                lg_p_v    <= '0';
                mx_v      <= '0';
                sel_v     <= '0';
            end if;
        end if;
    end process;
end architecture;
