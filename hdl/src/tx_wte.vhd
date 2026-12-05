-- TX Waveform & Timing Engine (WTE): burst sequencer with a chain per TX channel.
-- Queue of 64 burst descriptors (t_start, number of pulses, PRI and PW tables, waveform slot, amplitude,
-- channels, pilot, chaining); PRI and PW tables of 1024 words; 16 waveform slots: CW, linear tx_chirp,
-- Barker 13, table of 32 k samples per channel, DMA stream re-aligned on a marker; additive pilot; 8 RF
-- outputs with programmable source, polarity, advance and delay; pulse-duration and duty-cycle watchdogs;
-- cut by the sys_safety block; counters; events to the sys_timebase log (one entry per burst). Inserted between
-- axi_ad9361_dac_fifo and axi_ad9361 (bypass mode: ADI DMA stream unchanged), optional marking of RX1
-- (CAP_TAG).
--
-- Chain per TX channel: complex weight, integer delay (delay_int), polyphase fractional delay
-- (delay_frac + t_frac, 64 phases) and short equalizer (complex FIR with 8 coefficients). 16 channel sets
-- (weight, delay_int, delay_frac of TX1 and TX2), chosen by the descriptor, which also carries t_frac. The
-- RF outputs of the TX1 and TX2 envelopes are shifted by the integer delay of their channel.
--
-- Time: a TX sample is dated by COUNTER at the dac_valid cycle where it enters the output register. The
-- scheduler decides sample m = COUNTER + LEAD + AV, AV = 256 samples before it is sent: the RF outputs can
-- thus rise up to 255 samples before the pulse. The decisions go through a delay line of 256 words. It
-- takes 4 l_clk cycles per sample (2R2T).
--
-- Chain per channel (after the pilot): weight, then a ring of 256 samples (a sample sent at date n is
-- written at n + delay_int, the ring is read then cleared at each date), then dsp_polyphase_delay and
-- dsp_fir_equalizer. LEAD compensates their latency and the group delay of the polyphase filter (7 samples):
-- with zero delay, a sample keeps the same timestamp as without the chain.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;

entity tx_wte is
    generic (
        TIMEOUT_AXI : positive := 1024);                  -- AXI cycles before giving up
    port (
        l_clk         : in  std_logic;
        counter       : in  std_logic_vector(63 downto 0);
        -- DAC path: dac_valid of axi_ad9361, reads of the DMA FIFO, DMA data, to axi_ad9361
        dac_valid     : in  std_logic;
        fifo_valid    : out std_logic;
        dma_i0        : in  std_logic_vector(15 downto 0);
        dma_q0        : in  std_logic_vector(15 downto 0);
        dma_i1        : in  std_logic_vector(15 downto 0);
        dma_q1        : in  std_logic_vector(15 downto 0);
        dac_i0        : out std_logic_vector(15 downto 0);
        dac_q0        : out std_logic_vector(15 downto 0);
        dac_i1        : out std_logic_vector(15 downto 0);
        dac_q1        : out std_logic_vector(15 downto 0);
        -- ADC path, RX1: replaced by the counter if CAP_TAG
        adc_i0_in     : in  std_logic_vector(15 downto 0);
        adc_q0_in     : in  std_logic_vector(15 downto 0);
        adc_i0_out    : out std_logic_vector(15 downto 0);
        adc_q0_out    : out std_logic_vector(15 downto 0);
        -- RF outputs (before the gate of the sys_safety block), cut and events coming from sys_safety
        rf_out        : out std_logic_vector(7 downto 0);
        safe_in       : in  std_logic := '0';
        safe_evt_t    : in  std_logic_vector(3 downto 0) := (others => '0');
        -- Events to the log: 4 channels
        evt_v         : out std_logic_vector(3 downto 0);
        evt_code      : out std_logic_vector(31 downto 0);
        evt_arg       : out std_logic_vector(63 downto 0);
        evt_ts        : out std_logic_vector(255 downto 0);
        tx_active      : out std_logic;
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

architecture rtl of tx_wte is
    constant ID_VAL : std_logic_vector(31 downto 0) := x"57540300";
    constant LEAD   : natural := 27;             -- samples between the read of the delay line and the transmission
    constant GD     : natural := 7;              -- group delay of the polyphase filter (phase 0)
    constant AV     : natural := 256;            -- advance of the scheduler (delay line)
    constant ADVANCE : natural := LEAD + AV + 2;  -- minimum advance of t_start over COUNTER when written
    constant BLANK_N : natural := 2 * AV + 1;    -- blanking: delay line, rings and histories cleared

    -- Register indexes (offset / 4)
    constant R_ID        : natural := 16#00#;
    constant R_CTRL      : natural := 16#01#;
    constant R_STATUS    : natural := 16#02#;
    constant R_WDG_MAX   : natural := 16#03#;
    constant R_START_LO  : natural := 16#04#;
    constant R_START_HI  : natural := 16#05#;
    constant R_NPULSES   : natural := 16#06#;
    constant R_PRI_TAB   : natural := 16#07#;
    constant R_PW_TAB    : natural := 16#08#;
    constant R_WF        : natural := 16#09#;
    constant R_AMP       : natural := 16#0A#;
    constant R_PUSH      : natural := 16#0B#;
    constant R_LAST_ID   : natural := 16#0C#;
    constant R_ACCEPTED  : natural := 16#0D#;
    constant R_EXECUTED  : natural := 16#0E#;
    constant R_FLUSHED   : natural := 16#0F#;
    constant R_LATE      : natural := 16#10#;
    constant R_FULL      : natural := 16#11#;
    constant R_WDG_TRIPS : natural := 16#12#;
    constant R_LEVEL     : natural := 16#13#;
    constant R_MAX       : natural := 16#14#;
    constant R_ADVANCE    : natural := 16#15#;
    constant R_PULSES    : natural := 16#16#;
    constant R_UNDERRUN  : natural := 16#17#;
    constant R_DUTY_TRIPS: natural := 16#18#;
    constant R_DUTY_MAX  : natural := 16#19#;
    constant R_DUTY_RATE : natural := 16#1A#;
    constant R_DUTY_LEVEL: natural := 16#1B#;
    constant R_PIL_INC   : natural := 16#1C#;
    constant R_PIL_GAIN  : natural := 16#1D#;
    constant R_DMA_MARK  : natural := 16#1E#;
    constant R_TAB_ADDR  : natural := 16#1F#;
    constant R_TAB_DATA  : natural := 16#20#;
    constant R_RF_DIRECT : natural := 16#21#;
    constant R_RF_STATE  : natural := 16#22#;
    constant R_RF_CFG    : natural := 16#28#;         -- 0x28 to 0x2F: RF_CFG_0 to RF_CFG_7
    -- 0x40 to 0x7F: slots; 0x80 to 0xBF: channel sets; 0xC0 to 0xDF: equalizers

    -- Log codes, source 3 (bit 7 = error)
    constant C_TX_START : std_logic_vector(7 downto 0) := x"01";
    constant C_TX_STOP  : std_logic_vector(7 downto 0) := x"02";
    constant C_LATE     : std_logic_vector(7 downto 0) := x"81";
    constant C_FULL     : std_logic_vector(7 downto 0) := x"82";
    constant C_WATCHDOG : std_logic_vector(7 downto 0) := x"83";
    constant C_DUTY     : std_logic_vector(7 downto 0) := x"84";
    constant C_UNDERRUN : std_logic_vector(7 downto 0) := x"85";
    type safety_codes_t is array (0 to 3) of std_logic_vector(7 downto 0);
    constant C_SAFETY   : safety_codes_t := (x"86", x"87", x"88", x"89");   -- ILK, ESTOP, HPA_WDG, LCLK

    -- Waveform types (word 0 of a slot, bits 2:0)
    constant T_CW     : std_logic_vector(2 downto 0) := "000";
    constant T_CHIRP  : std_logic_vector(2 downto 0) := "001";
    constant T_BARKER : std_logic_vector(2 downto 0) := "010";
    constant T_TABLE  : std_logic_vector(2 downto 0) := "011";
    constant T_DMA    : std_logic_vector(2 downto 0) := "100";
    constant BARKER13 : std_logic_vector(0 to 12) := "1111100110101";

    function inc_sat(v : unsigned(31 downto 0)) return unsigned is
    begin
        if v = x"FFFFFFFF" then
            return v;
        end if;
        return v + 1;
    end function;

    -- Saturated increment, saturation detected in the previous cycle (full)
    function inc_si(v : unsigned(31 downto 0); full : std_logic) return unsigned is
    begin
        if full = '1' then
            return v;
        end if;
        return v + 1;
    end function;

    -- Effective integer delay of a channel: delay_int (7:0) + carry of delay_frac (13:8) + t_frac, saturated
    function de_eff(r : std_logic_vector(31 downto 0); tf : std_logic_vector(5 downto 0)) return unsigned is
        variable fs : unsigned(6 downto 0);
        variable de : unsigned(8 downto 0);
    begin
        fs := resize(unsigned(r(13 downto 8)), 7) + resize(unsigned(tf), 7);
        de := resize(unsigned(r(7 downto 0)), 9) + resize(fs(6 downto 6), 9);
        if de(8) = '1' then
            de := to_unsigned(255, 9);
        end if;
        return de;
    end function;

    function de_sat(di : unsigned(7 downto 0); c : std_logic) return unsigned is
        variable de : unsigned(8 downto 0);
    begin
        de := resize(di, 9) + resize(unsigned'(0 => c), 9);
        if de(8) = '1' then
            de := to_unsigned(255, 9);
        end if;
        return de;
    end function;

    -- AXI bridge (s_axi_aclk domain)
    type axi_state_t is (A_IDLE, A_START, A_WAIT, A_RESPONSE);
    signal a_state     : axi_state_t := A_IDLE;
    signal req_t      : std_logic := '0';
    signal ack_s      : std_logic_vector(1 downto 0) := "00";
    signal req_adr    : std_logic_vector(9 downto 0) := (others => '0');
    signal req_dat    : std_logic_vector(31 downto 0) := (others => '0');
    signal clr_dec    : std_logic := '0';                  -- request = write of CTRL with bit 4
    signal req_wr    : std_logic := '0';
    signal timer  : natural range 0 to TIMEOUT_AXI := 0;
    signal awready_r, wready_r, arready_r, bvalid_r, rvalid_r : std_logic := '0';
    signal bresp_r, rresp_r : std_logic_vector(1 downto 0) := "00";
    signal rdata_r    : std_logic_vector(31 downto 0) := (others => '0');

    -- Bridge, l_clk side
    signal req_s      : std_logic_vector(2 downto 0) := (others => '0');
    signal req_seen     : std_logic := '0';
    signal ack_t      : std_logic := '0';
    signal resp_dat    : std_logic_vector(31 downto 0) := (others => '0');
    signal cmd_rd, cmd_wr, rd_g, rd_2 : std_logic := '0';
    type grp_t is array (0 to 7) of std_logic_vector(31 downto 0);
    signal rd_grp     : grp_t := (others => (others => '0'));
    signal rd_r, slot_rd : std_logic_vector(31 downto 0) := (others => '0');

    attribute ASYNC_REG : string;
    attribute ASYNC_REG of ack_s, req_s : signal is "TRUE";
    attribute ram_style : string;

    -- Configuration
    signal mode, cap_tag          : std_logic := '0';
    signal wdg_max                : unsigned(31 downto 0) := to_unsigned(1_562_500, 32);
    signal duty_max               : unsigned(31 downto 0) := (others => '0');
    signal duty_rate              : unsigned(16 downto 0) := (others => '0');
    signal pil_inc                : signed(31 downto 0) := (others => '0');
    signal pil_gain               : signed(15 downto 0) := (others => '0');
    signal dma_mark               : std_logic_vector(31 downto 0) := x"80008000";
    signal tab_sel                : std_logic_vector(1 downto 0) := "00";
    signal tab_adr                : unsigned(14 downto 0) := (others => '0');
    signal rf_direct              : std_logic_vector(7 downto 0) := (others => '0');
    type rf_cfg_t is array (0 to 7) of std_logic_vector(23 downto 0);
    signal rf_cfg                 : rf_cfg_t := (others => (others => '0'));

    -- Descriptor being prepared
    signal p_start                : unsigned(63 downto 0) := (others => '0');
    signal p_npulses              : std_logic_vector(31 downto 0) := (others => '0');
    signal p_pri, p_pw            : std_logic_vector(19 downto 0) := (others => '0');   -- length-1 & base
    signal p_slot                 : std_logic_vector(3 downto 0) := (others => '0');
    signal p_mask                 : std_logic_vector(1 downto 0) := "00";
    signal p_pil, p_chain         : std_logic := '0';
    signal p_amp                  : std_logic_vector(15 downto 0) := (others => '0');
    signal p_cset                  : std_logic_vector(3 downto 0) := (others => '0');
    signal p_tf                   : std_logic_vector(5 downto 0) := (others => '0');

    -- PRI and PW tables: port A written by AXI or read when a descriptor is written, port B read
    -- by the scheduler
    type tab1k_t is array (0 to 1023) of std_logic_vector(31 downto 0);
    signal pri_mem, pw_mem        : tab1k_t := (others => (others => '0'));
    attribute ram_style of pri_mem, pw_mem : signal is "block";
    signal pa_pri, pa_pw          : std_logic_vector(31 downto 0) := (others => '0');
    signal pb_adr_pri, pb_adr_pw  : unsigned(9 downto 0) := (others => '0');
    signal pri_nx, pw_nx          : std_logic_vector(31 downto 0) := (others => '0');
    signal pri_nx_m1, pw_nx_m1    : unsigned(31 downto 0) := (others => '0');
    signal pw_nx_nz               : std_logic := '0';

    -- Waveform slots: 16 x 4 words in distributed memory
    type slot_t is array (0 to 15) of std_logic_vector(31 downto 0);
    type slots_t is array (0 to 3) of slot_t;
    signal slots                  : slots_t := (others => (others => (others => '0')));
    attribute ram_style of slots : signal is "distributed";
    -- Channel sets: 16 x 4 words (TX1 weight, TX1 delay, TX2 weight, TX2 delay); weight 0x7FFF + 0j and
    -- zero delay at start-up. Two copies: scheduler (and AXI read-back), data path
    constant CSET0 : slots_t := (0 => (others => x"7FFF0000"), 1 => (others => x"00000000"),
                                2 => (others => x"7FFF0000"), 3 => (others => x"00000000"));
    signal csets_o, csets_d         : slots_t := CSET0;
    attribute ram_style of csets_o, csets_d : signal is "distributed";
    signal jx_k                   : natural range 0 to 15 := 0;
    signal jx_d                   : std_logic_vector(31 downto 0) := (others => '0');
    signal jx_ww                  : std_logic_vector(3 downto 0) := (others => '0');
    -- Equalizers: 2 channels x 8 complex Q1.17 coefficients, identity at start-up (c0 = 131 071)
    type eqc_t is array (0 to 15) of coef_t;                 -- index: channel x 8 + coefficient
    function eq_init return eqc_t is
        variable v : eqc_t := (others => (others => '0'));
    begin
        v(0) := to_signed(131071, COEF_W);
        v(8) := to_signed(131071, COEF_W);
        return v;
    end function;
    signal eq_i                   : eqc_t := eq_init;
    signal eq_q                   : eqc_t := (others => (others => '0'));
    signal eq_rd                  : std_logic_vector(31 downto 0) := (others => '0');
    signal eq_ix                  : unsigned(4 downto 0) := (others => '0');

    -- Waveform table (tx_waveform_table, 32 k), write pending until the next ce
    signal tf_we                  : std_logic := '0';
    signal tf_wa                  : unsigned(14 downto 0) := (others => '0');
    signal tf_wi, tf_wq           : sample_t := (others => '0');
    signal tf_ack                 : std_logic := '0';

    -- Queue of 64 descriptors (see D_W)
    constant D_W : natural := 251;
    type queue_t is array (0 to 63) of std_logic_vector(D_W - 1 downto 0);
    signal fmem                   : queue_t := (others => (others => '0'));
    attribute ram_style of fmem : signal is "distributed";
    signal f_w, f_r               : unsigned(5 downto 0) := (others => '0');
    signal f_level, f_max           : unsigned(6 downto 0) := (others => '0');
    signal head                   : std_logic_vector(D_W - 1 downto 0) := (others => '0');
    signal head_v                 : std_logic := '0';
    -- Precomputed values of the head
    signal th_pri_m1, th_pw_m1, th_np_m1 : unsigned(31 downto 0) := (others => '0');
    signal th_pw_nz               : std_logic := '0';
    signal th_jpri, th_jpw        : unsigned(9 downto 0) := (others => '0');

    -- Write of a descriptor (4 stages, decision in cycle s2) and flush
    signal psh_v, psh_b, psh_c, psh_pend, psh_ok, f_full : std_logic := '0';
    signal psh_sat                : std_logic := '0';
    signal psh_d                  : std_logic_vector(D_W - 1 downto 0) := (others => '0');
    signal psh_lim, psh_ts        : unsigned(63 downto 0) := (others => '0');
    signal pb_lo, pa_lo           : unsigned(32 downto 0) := (others => '0');
    signal pb_hgt, pb_heq         : std_logic := '0';
    signal pa_hi                  : unsigned(31 downto 0) := (others => '0');
    signal flush_pend, cut_pend   : std_logic := '0';
    signal last_id                : unsigned(15 downto 0) := (others => '0');
    signal id_p1                  : unsigned(15 downto 0) := to_unsigned(1, 16);
    signal cnt_r                  : unsigned(63 downto 0) := (others => '0');
    signal cav_lo                 : unsigned(32 downto 0) := (others => '0');      -- cnt_r + ADVANCE, low
    signal cav_hi, cav_hi_p1      : unsigned(31 downto 0) := (others => '0');      -- high of cnt_r, + 1
    signal np_m1                  : unsigned(31 downto 0) := (others => '1');

    -- Counters and latched flags
    signal n_acc, n_exe, n_flu    : unsigned(31 downto 0) := (others => '0');
    signal flu_1, flu_v           : unsigned(31 downto 0) := (others => '0');
    signal flu_high               : std_logic := '0';
    signal n_late, n_full, n_wdg  : unsigned(31 downto 0) := (others => '0');
    signal n_pulses, n_und, n_duty : unsigned(31 downto 0) := (others => '0');
    signal st_late, st_full, st_wdg, st_und, st_duty : std_logic := '0';
    signal pl_acc, pl_exe, pl_late, pl_full, pl_wdg, pl_pul, pl_und, pl_duty : std_logic := '0';

    -- Scheduler: one pass per dac_valid, decision for m = COUNTER + LEAD + AV
    signal s1, s2, s3, s4         : std_logic := '0';
    signal t0, n_dec              : unsigned(63 downto 0) := (others => '0');
    signal hd_lo                  : unsigned(32 downto 0) := (others => '0');
    signal hd_hi                  : unsigned(31 downto 0) := (others => '0');
    signal hh_gt, hh_eq           : std_logic := '0';
    signal h_ge, h_eq, h_seen, h_sat : std_logic := '0';
    signal active                  : std_logic := '0';
    signal c_pri, c_pw            : unsigned(31 downto 0) := (others => '0');
    signal d_pri, d_pw            : unsigned(31 downto 0) := (others => '0');
    signal z_pri, z_pw, z_rest    : std_logic := '0';
    signal n_rest                 : unsigned(31 downto 0) := (others => '0');
    signal j_pri, j_pw            : unsigned(9 downto 0) := (others => '0');
    signal j_pri_nx, j_pw_nx      : unsigned(9 downto 0) := (others => '0');
    signal b_end, b_next, b_cont, pop_c, flush_s3 : std_logic := '0';
    signal rf_cut, ok_req, fmax_gt : std_logic := '0';
    signal gs_c, ts_w, ts_d, gn_c, tn_w, tn_d, gc_c, tc_w, tc_d : std_logic := '0';
    signal n_rest_m1              : unsigned(31 downto 0) := (others => '0');
    signal k_tab, k_dma, k_neg    : std_logic := '0';
    signal pa_pri_r, pa_pw_r      : std_logic_vector(31 downto 0) := (others => '0');
    signal pa_pri_m1, pa_pw_m1    : std_logic_vector(31 downto 0) := (others => '0');
    signal pa_pw_z                : std_logic := '0';
    signal sn_f                   : unsigned(47 downto 0) := (others => '0');
    type slot_r_t is array (0 to 3) of std_logic_vector(31 downto 0);
    signal slot_r                 : slot_r_t := (others => (others => '0'));
    signal cset_r                  : slot_r_t := (others => (others => '0'));
    signal cset_rd                 : std_logic_vector(31 downto 0) := (others => '0');
    signal pri_nx_d, pw_nx_d      : unsigned(31 downto 0) := (others => '0');
    signal pw_nx_z                : std_logic := '0';
    signal sl_ww                  : std_logic_vector(3 downto 0) := (others => '0');
    signal sent_p1                : unsigned(31 downto 0) := (others => '0');
    signal sent                   : unsigned(31 downto 0) := (others => '0');
    signal c_wdg, wdg_zero         : std_logic := '0';
    signal cur_id                 : std_logic_vector(15 downto 0) := (others => '0');
    signal cur_slot               : std_logic_vector(3 downto 0) := (others => '0');
    signal cur_mask               : std_logic_vector(1 downto 0) := "00";
    signal cur_pil, cur_chain     : std_logic := '0';
    signal cur_amp                : std_logic_vector(15 downto 0) := (others => '0');
    signal cur_set                : std_logic_vector(3 downto 0) := (others => '0');
    signal cur_tf                 : std_logic_vector(5 downto 0) := (others => '0');
    signal cur_pri_b, cur_pw_b    : unsigned(9 downto 0) := (others => '0');
    signal cur_pri_l, cur_pw_l    : unsigned(9 downto 0) := (others => '0');
    -- Duty cycle: leaky bucket of 48 bits (32 integer, 16 fractional)
    signal bucket                   : unsigned(47 downto 0) := (others => '0');
    signal s_g                    : unsigned(47 downto 0) := (others => '0');
    signal s_ng                   : signed(48 downto 0) := (others => '0');
    signal sg_lo                  : unsigned(24 downto 0) := (others => '0');
    signal sn_lo                  : signed(25 downto 0) := (others => '0');
    signal delta_g                : unsigned(16 downto 0) := (others => '0');
    signal lim_hi                 : signed(24 downto 0) := (others => '0');
    signal lim_lo                 : unsigned(23 downto 0) := (others => '0');
    signal ko_hi, eq_hi, ko_lo    : std_logic := '0';
    signal dm1                    : signed(32 downto 0) := (others => '0');
    signal duty_ko                : std_logic := '0';
    -- Decisions of s4 applied the next cycle (counters, log)
    signal f_start, f_late, f_undc, f_wdg, f_duty, f_stop, f_pul, f_flu : std_logic := '0';
    signal r_arg, r_id_s, r_id_c, r_id_w : std_logic_vector(15 downto 0) := (others => '0');
    signal n_flu_new              : unsigned(31 downto 0) := (others => '0');
    signal f_empty, f_empty2, und_inc : std_logic := '0';
    signal level_empty                : unsigned(6 downto 0) := (others => '0');
    signal psh_wr, psh_fl, psh_lt : std_logic := '0';
    signal psh_arg                : std_logic_vector(15 downto 0) := (others => '0');
    signal und_post               : std_logic := '0';
    signal pri_nx_r, pw_nx_r      : std_logic_vector(31 downto 0) := (others => '0');
    type hadr_t is array (0 to 7) of unsigned(7 downto 0);
    signal h_adr                  : hadr_t := (others => (others => '0'));

    -- Delay line of 256 decisions: burst, gate, pulse start, channels, slot,
    -- amplitude, pilot, burst start, descriptor number, channel set, t_frac
    constant L_W : natural := 53;
    type row_t is array (0 to 255) of std_logic_vector(L_W - 1 downto 0);
    signal row                  : row_t := (others => (others => '0'));
    attribute ram_style of row : signal is "block";
    signal row_q, row_q2, lw_d : std_logic_vector(L_W - 1 downto 0) := (others => '0');
    signal bl_a, rf_bl            : std_logic := '0';
    signal lw_a                   : unsigned(7 downto 0) := (others => '0');
    signal lw_e                   : std_logic_vector(3 downto 0) := (others => '0');
    signal blank                  : unsigned(9 downto 0) := (others => '0');
    signal safe_s                 : std_logic_vector(2 downto 0) := (others => '0');
    attribute ASYNC_REG of safe_s : signal is "TRUE";
    signal n_out, n_cut, nc0 : unsigned(63 downto 0) := (others => '0');
    -- n_cut = t0 + 2 in two halves: low bits when t0 is loaded, choice of the high half in s3
    signal nc_lo, ncl0            : unsigned(32 downto 0) := (others => '0');
    signal nch_p1                 : unsigned(31 downto 0) := (others => '0');
    -- immediate cut at the output (the channel chain holds LEAD samples), transmission in progress
    signal cz                     : unsigned(5 downto 0) := (others => '0');
    signal occ                    : unsigned(9 downto 0) := (others => '0');
    signal occ_s, occ_c, occ_g    : std_logic := '0';

    -- RF outputs: history of 256 samples (burst, RX window) per output, and histories of
    -- 512 samples of the TX1 and TX2 envelopes, written at the transmission date (m + integer delay of
    -- the channel) and cleared after their last read
    type hist_t is array (0 to 255) of std_logic_vector(1 downto 0);
    type hists_t is array (0 to 7) of hist_t;
    signal hist                   : hists_t := (others => (others => (others => '0')));
    attribute ram_style of hist : signal is "distributed";
    -- (one memory per output and per channel, in a generate: an array of arrays is not inferred)
    signal he1_q, he2_q           : std_logic_vector(7 downto 0) := (others => '0');
    type hq_t is array (0 to 7) of std_logic_vector(3 downto 0);
    signal hq                     : hq_t := (others => (others => '0'));
    type hadr9_t is array (0 to 7) of unsigned(8 downto 0);
    signal h_adr9, h_av9          : hadr9_t := (others => (others => '0'));
    signal t9, n9                 : unsigned(8 downto 0) := (others => '0');
    signal nd_lo, ns_lo           : unsigned(32 downto 0) := (others => '0');
    -- write of the envelopes: set and t_frac of the decision, integer delays of both channels
    signal jr_t1, jr_t2           : std_logic_vector(31 downto 0) := (others => '0');
    signal fs_t1, fs_t2           : unsigned(6 downto 0) := (others => '0');
    signal di_t1, di_t2           : unsigned(7 downto 0) := (others => '0');
    signal de_c1, de_c2, de_t1, de_t2 : unsigned(8 downto 0) := (others => '0');
    signal ea_c1, ea_c2, ea_t1, ea_t2 : unsigned(8 downto 0) := (others => '0');
    signal he_a1, he_a2           : unsigned(8 downto 0) := (others => '0');
    signal he_d, he_w1, he_w2     : std_logic := '0';

    type hold_t is array (0 to 7) of unsigned(8 downto 0);
    signal hold, rf_ha            : hold_t := (others => (others => '0'));
    signal rf_s4                  : std_logic_vector(7 downto 0) := (others => '0');
    type rf_pipe_t is array (1 to LEAD - 2) of std_logic_vector(7 downto 0);
    signal rf_pipe                : rf_pipe_t := (others => (others => '0'));
    signal rf_r                   : std_logic_vector(7 downto 0) := (others => '0');

    -- Data path: sp(k) = s4 delayed by k cycles
    signal sp                     : std_logic_vector(1 to 24) := (others => '0');
    type info_t is record
        g     : std_logic;                                -- sample sent
        burst   : std_logic;
        mask  : std_logic_vector(1 downto 0);
        typ   : std_logic_vector(2 downto 0);
        sign_v : std_logic;                                -- Barker: 1 = negative
        finished   : std_logic_vector(1 downto 0);             -- table finished, per channel
        dmaok : std_logic;
        pil   : std_logic;
        amp   : signed(15 downto 0);
        cset   : std_logic_vector(3 downto 0);
        tf    : std_logic_vector(5 downto 0);
        bl    : std_logic;                                -- sample blanked (cut)
    end record;
    constant INFO0 : info_t := ('0', '0', "00", "000", '0', "00", '0', '0', (others => '0'), "0000", "000000", '0');
    signal ia, ib, i1, i2, i3, i4, i5, i6 : info_t := INFO0;
    signal a_st, a_db, pn_rst     : std_logic := '0';
    signal a_w0, a_w1, a_w2, a_w3 : std_logic_vector(31 downto 0) := (others => '0');
    signal a_r0, a_r1, a_r2, a_r3 : std_logic_vector(31 downto 0) := (others => '0');
    signal sl_a                   : std_logic_vector(3 downto 0) := (others => '0');
    signal sl_k                   : natural range 0 to 15 := 0;
    signal sl_d                   : std_logic_vector(31 downto 0) := (others => '0');
    signal ch_ni, ch_nq           : sample_t := (others => '0');
    signal n_dec_b                : unsigned(7 downto 0) := (others => '0');
    type tjv_t is array (0 to 1) of unsigned(14 downto 0);
    signal tj_eq                  : std_logic_vector(1 downto 0) := "00";
    signal tj_ra                  : tjv_t := (others => (others => '0'));
    signal bk_l1                  : unsigned(15 downto 0) := (others => '0');
    signal bk_z                   : std_logic := '0';
    signal pl_flu                 : std_logic := '0';
    signal a_n                    : unsigned(63 downto 0) := (others => '0');
    signal a_id                   : std_logic_vector(15 downto 0) := (others => '0');
    -- Generators
    signal ch_ce, ch_start        : std_logic := '0';
    signal ch_freq, ch_slope      : signed(31 downto 0) := (others => '0');
    signal ch_i, ch_q             : sample_t;
    signal ch_v                   : std_logic;
    signal ch_hi, ch_hq           : sample_t := (others => '0');
    signal pn_i, pn_q             : sample_t;
    signal pn_v                   : std_logic;
    signal pn_hi, pn_hq           : sample_t := (others => '0');
    signal tf_ra0, tf_ra1         : unsigned(14 downto 0) := (others => '0');
    signal tf_y0i, tf_y0q, tf_y1i, tf_y1q : sample_t;
    signal tf_v                   : std_logic;
    signal bk_cnt                 : unsigned(15 downto 0) := (others => '0');
    signal bk_idx                 : natural range 0 to 12 := 0;
    type tj_t is array (0 to 1) of unsigned(14 downto 0);
    signal tj                     : tj_t := (others => (others => '0'));
    signal t_end                   : std_logic_vector(1 downto 0) := "00";
    -- DMA
    signal rd_en, got, search, ready, found, dma_ok, auto_al, und_seen : std_logic := '0';
    signal dm_i0, dm_q0, dm_i1, dm_q1 : sample_t := (others => '0');
    -- Collection, product, pilot
    signal c_i0, c_q0, c_i1, c_q1 : sample_t := (others => '0');
    signal c_pi, c_pq, d_pi, d_pq, e_pi, e_pq : sample_t := (others => '0');
    signal c_amp                  : signed(15 downto 0) := (others => '0');
    signal m_i0, m_q0, m_i1, m_q1 : signed(31 downto 0) := (others => '0');
    signal r_i0, r_q0, r_i1, r_q1 : sample_t := (others => '0');
    signal g_pil1, g_pil2         : signed(15 downto 0) := (others => '0');
    signal pa_ce                  : std_logic := '0';
    signal y_i0, y_q0, y_i1, y_q1 : sample_t;
    signal y_v0, y_v1             : std_logic;
    -- The basic blocks keep their hierarchy (no register merging between blocks)
    attribute dont_touch : string;
    attribute max_fanout : integer;
    attribute max_fanout of cmd_wr, f_r, f_w, psh_wr, a_st, s1, s2, s3, s4, lw_a, flush_s3, pop_c, ok_req : signal is 16;
    signal res_i0, res_q0, res_i1, res_q1 : std_logic_vector(15 downto 0) := (others => '0');
    signal out_i0, out_q0, out_i1, out_q1 : std_logic_vector(15 downto 0) := (others => '0');
    signal out_g                  : std_logic := '0';

    -- Chain per channel. v0: pilot output (res) and set read; v1: weight, integer delay, phase;
    -- product (dsp_complex_mult); ring: write at n + d, read then clear at n;
    -- dsp_polyphase_delay; dsp_fir_equalizer; output at the next dac_valid
    type v2s_t is array (0 to 1) of sample_t;
    type v2u8_t is array (0 to 1) of unsigned(7 downto 0);
    type v2u6_t is array (0 to 1) of unsigned(5 downto 0);
    type v2w_t is array (0 to 1) of std_logic_vector(31 downto 0);
    type v2c_t is array (0 to 1) of coef_t;
    signal v1                     : std_logic := '0';
    signal jv_w, jv_r             : v2w_t := (others => (others => '0'));
    signal vx_i, vx_q             : v2s_t := (others => (others => '0'));
    signal vg                     : std_logic_vector(1 downto 0) := "00";
    signal v_bl                   : std_logic := '0';
    signal vw_i, vw_q             : v2s_t := (others => (others => '0'));
    signal vd                     : v2u8_t := (others => (others => '0'));
    signal v1_tf                  : std_logic_vector(5 downto 0) := (others => '0');
    signal v2                     : std_logic := '0';
    type v2u7_t is array (0 to 1) of unsigned(6 downto 0);
    signal v_fs                   : v2u7_t := (others => (others => '0'));
    signal v_di                   : v2u8_t := (others => (others => '0'));
    signal vp                     : v2u6_t := (others => (others => '0'));
    signal mw_i, mw_q             : v2s_t;
    signal mw_v0, mw_v1           : std_logic;
    -- information of the sample, delayed like the product (12-cycle line)
    type minfo_t is record
        g  : std_logic_vector(1 downto 0);
        bl : std_logic;
        d  : v2u8_t;
        p  : v2u6_t;
    end record;
    constant MINFO0 : minfo_t := ("00", '0', (others => (others => '0')), (others => (others => '0')));
    type mpipe_t is array (1 to 12) of minfo_t;
    signal mp                     : mpipe_t := (others => MINFO0);
    -- rings: I (31:16), Q (15:0), phase (37:32), present (38)
    type ring_t is array (0 to 255) of std_logic_vector(38 downto 0);
    signal ann0, ann1             : ring_t := (others => (others => '0'));
    attribute ram_style of ann0, ann1 : signal is "block";
    signal an_n                   : unsigned(7 downto 0) := (others => '0');
    signal an_e, an_l, an_x, an_y : std_logic := '0';
    signal an_bl2                 : std_logic := '0';
    type v2a_t is array (0 to 1) of unsigned(7 downto 0);
    signal an_wa                  : v2a_t := (others => (others => '0'));
    type v2d_t is array (0 to 1) of std_logic_vector(38 downto 0);
    signal an_wd, an_q, an_q2     : v2d_t := (others => (others => '0'));
    signal an_we                  : std_logic_vector(1 downto 0) := "00";
    signal an_bl                  : std_logic := '0';
    -- polyphase filter: phase kept between two pulses
    signal fr_ce                  : std_logic := '0';
    signal fr_i, fr_q             : v2s_t := (others => (others => '0'));
    signal fr_p                   : v2u6_t := (others => (others => '0'));
    signal fy_i, fy_q             : v2s_t;
    signal fy_v0, fy_v1           : std_logic;
    -- equalizers: one coefficient refreshed at each sample
    signal eq_ad                  : unsigned(2 downto 0) := (others => '0');
    signal eq_ci, eq_cq           : v2c_t := (others => (others => '0'));
    signal ey_i, ey_q             : v2s_t;
    signal ey_v0, ey_v1           : std_logic;
    -- output gate: blanking and envelope, delayed by the latency of both filters (cycles) and
    -- by the group delay (samples)
    constant LAT_FR : natural := 16;
    constant LAT_EQ : natural := 16;
    constant BLD_N  : natural := LAT_FR + LAT_EQ + 1 + 4 * GD;
    signal bld                    : std_logic_vector(1 to BLD_N) := (others => '0');
    signal gd_d                   : std_logic_vector(1 to BLD_N) := (others => '0');
    signal res2_i0, res2_q0, res2_i1, res2_q1 : std_logic_vector(15 downto 0) := (others => '0');
    signal res2_g                 : std_logic := '0';

    -- Events
    signal ev_v                   : std_logic_vector(3 downto 0) := (others => '0');
    signal ev_code                : std_logic_vector(31 downto 0) := (others => '0');
    signal ev_arg                 : std_logic_vector(63 downto 0) := (others => '0');
    signal ev_ts                  : std_logic_vector(255 downto 0) := (others => '0');
    type sev_s_t is array (0 to 2) of std_logic_vector(3 downto 0);
    signal sev_s                  : sev_s_t := (others => (others => '0'));
    attribute ASYNC_REG of sev_s : signal is "TRUE";
    signal sev_pend               : std_logic_vector(3 downto 0) := (others => '0');
    signal sev_gap                : unsigned(1 downto 0) := (others => '0');
    attribute max_fanout of v1, an_n, an_wa, he_a1, he_a2, he_w1, he_w2, t9, n9, ch_ce : signal is 16;
    attribute dont_touch of tx_chirp, pilot_nco, waveforms, pilot0, pilot1, weight0, weight1, delay0, delay1,
                           eq0, eq1 : label is "true";
begin
    ---------------------------------------------------------------------------------------------
    -- Outputs: bypass = ADI DMA stream, combinational; RX1 marked by the counter if CAP_TAG
    dac_i0 <= dma_i0 when mode = '0' else out_i0;
    dac_q0 <= dma_q0 when mode = '0' else out_q0;
    dac_i1 <= dma_i1 when mode = '0' else out_i1;
    dac_q1 <= dma_q1 when mode = '0' else out_q1;
    fifo_valid <= dac_valid when mode = '0' else dac_valid and rd_en;
    adc_i0_out <= counter(15 downto 0)  when cap_tag = '1' else adc_i0_in;
    adc_q0_out <= counter(31 downto 16) when cap_tag = '1' else adc_q0_in;
    rf_out   <= rf_r;
    evt_v    <= ev_v;
    evt_code <= ev_code;
    evt_arg  <= ev_arg;
    evt_ts   <= ev_ts;
    tx_active <= out_g;

    chirp : entity work.tx_chirp
        port map (clk => l_clk, ce => ch_ce, start => ch_start, phase_init => (others => '0'),
                  freq_init => ch_freq, slope => ch_slope, y_i => ch_i, y_q => ch_q, dout_valid => ch_v);
    pilot_nco : entity work.tx_nco
        port map (clk => l_clk, ce => ch_ce, rst_phase => pn_rst, phase_inc => pil_inc,
                  cos_o => pn_i, sin_o => pn_q, dout_valid => pn_v);
    waveforms : entity work.tx_waveform_table
        generic map (ADDR_W => 15)
        port map (clk => l_clk, ce => ch_ce, wr_en => tf_we, wr_addr => tf_wa, wr_i => tf_wi, wr_q => tf_wq,
                  rd_addr0 => tf_ra0, rd_addr1 => tf_ra1, y0_i => tf_y0i, y0_q => tf_y0q,
                  y1_i => tf_y1i, y1_q => tf_y1q, dout_valid => tf_v);
    pilot0 : entity work.tx_additive_pilot
        port map (clk => l_clk, ce => pa_ce, d_i => r_i0, d_q => r_q0, p_i => e_pi, p_q => e_pq,
                  gain => g_pil2, y_i => y_i0, y_q => y_q0, dout_valid => y_v0);
    pilot1 : entity work.tx_additive_pilot
        port map (clk => l_clk, ce => pa_ce, d_i => r_i1, d_q => r_q1, p_i => e_pi, p_q => e_pq,
                  gain => g_pil2, y_i => y_i1, y_q => y_q1, dout_valid => y_v1);
    weight0 : entity work.dsp_complex_mult
        port map (clk => l_clk, ce => v2, a_i => vx_i(0), a_q => vx_q(0), w_i => vw_i(0), w_q => vw_q(0),
                  y_i => mw_i(0), y_q => mw_q(0), dout_valid => mw_v0);
    weight1 : entity work.dsp_complex_mult
        port map (clk => l_clk, ce => v2, a_i => vx_i(1), a_q => vx_q(1), w_i => vw_i(1), w_q => vw_q(1),
                  y_i => mw_i(1), y_q => mw_q(1), dout_valid => mw_v1);
    delay0 : entity work.dsp_polyphase_delay
        port map (clk => l_clk, ce => fr_ce, phase_sel => fr_p(0), d_i => fr_i(0), d_q => fr_q(0),
                  y_i => fy_i(0), y_q => fy_q(0), dout_valid => fy_v0);
    delay1 : entity work.dsp_polyphase_delay
        port map (clk => l_clk, ce => fr_ce, phase_sel => fr_p(1), d_i => fr_i(1), d_q => fr_q(1),
                  y_i => fy_i(1), y_q => fy_q(1), dout_valid => fy_v1);
    eq0 : entity work.dsp_fir_equalizer
        port map (clk => l_clk, ce => fy_v0, c_we => '1', c_addr => eq_ad, c_i => eq_ci(0), c_q => eq_cq(0),
                  d_i => fy_i(0), d_q => fy_q(0), y_i => ey_i(0), y_q => ey_q(0), dout_valid => ey_v0);
    eq1 : entity work.dsp_fir_equalizer
        port map (clk => l_clk, ce => fy_v0, c_we => '1', c_addr => eq_ad, c_i => eq_ci(1), c_q => eq_cq(1),
                  d_i => fy_i(1), d_q => fy_q(1), y_i => ey_i(1), y_q => ey_q(1), dout_valid => ey_v1);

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
                            a_state    <= A_START;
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
    -- Memories inferred outside the main process
    tables : process (l_clk)
    begin
        if rising_edge(l_clk) then
            -- port A: write by TAB_DATA or read of the first entry of a descriptor
            if cmd_wr = '1' and to_integer(unsigned(req_adr)) = R_TAB_DATA and tab_sel = "01" then
                pri_mem(to_integer(tab_adr(9 downto 0))) <= req_dat;
            end if;
            if cmd_wr = '1' and to_integer(unsigned(req_adr)) = R_TAB_DATA and tab_sel = "10" then
                pw_mem(to_integer(tab_adr(9 downto 0))) <= req_dat;
            end if;
            pa_pri <= pri_mem(to_integer(unsigned(p_pri(9 downto 0))));
            pa_pw  <= pw_mem(to_integer(unsigned(p_pw(9 downto 0))));
            pa_pri_r <= pa_pri;                    -- address stable well before PUSH
            pa_pw_r  <= pa_pw;
            pa_pri_m1 <= std_logic_vector(unsigned(pa_pri_r) - 1);
            pa_pw_z   <= '1' when pa_pw_r = x"00000000" else '0';
            if pa_pw_r = x"00000000" then
                pa_pw_m1 <= (others => '0');
            else
                pa_pw_m1 <= std_logic_vector(unsigned(pa_pw_r) - 1);
            end if;
            -- port B: entry of the next pulse
            pri_nx <= pri_mem(to_integer(pb_adr_pri));
            pw_nx  <= pw_mem(to_integer(pb_adr_pw));
            pri_nx_r <= pri_nx;
            pw_nx_r  <= pw_nx;
            -- delay line and RF output history: read in s2 (old value),
            -- write in the cycle that follows the decision
            if s2 = '1' then
                row_q <= row(to_integer(n_dec(7 downto 0)));
            end if;
            if s3 = '1' then
                row_q2 <= row_q;
            end if;
            if sp(1) = '1' then
                row(to_integer(lw_a)) <= lw_d;
                for k in 0 to 7 loop
                    hist(k)(to_integer(lw_a)) <= lw_e(3 downto 2);
                end loop;
            end if;
            -- channel rings: write at n + d (cycle an_e), read (an_l) then clear (an_x) at n;
            -- single write port driven by registers (BRAM)
            if an_we(0) = '1' then
                ann0(to_integer(an_wa(0))) <= an_wd(0);
            end if;
            if an_we(1) = '1' then
                ann1(to_integer(an_wa(1))) <= an_wd(1);
            end if;
            if an_l = '1' then
                an_q(0) <= ann0(to_integer(an_n));
                an_q(1) <= ann1(to_integer(an_n));
            end if;
        end if;
    end process;

    -- Histories of the TX1, TX2 envelopes (512 samples per RF output): clear of date
    -- n = m - AV after its read, write at the transmission date m + integer delay of the channel; single
    -- write port driven by registers, synchronous read at n + advance
    henv : for k in 0 to 7 generate
        type henv_t is array (0 to 511) of std_logic;
        signal h1, h2 : henv_t := (others => '0');
        attribute ram_style of h1, h2 : signal is "distributed";
    begin
        process (l_clk)
        begin
            if rising_edge(l_clk) then
                if he_w1 = '1' then
                    h1(to_integer(he_a1)) <= he_d;
                end if;
                if he_w2 = '1' then
                    h2(to_integer(he_a2)) <= he_d;
                end if;
                he1_q(k) <= h1(to_integer(h_adr9(k)));
                he2_q(k) <= h2(to_integer(h_adr9(k)));
            end if;
        end process;
    end generate;

    ---------------------------------------------------------------------------------------------
    -- Core, l_clk domain
    core : process (l_clk)
        variable adr       : natural range 0 to 1023;
        variable d         : std_logic_vector(31 downto 0);
        variable clr       : boolean;
        variable push, pop : boolean;
        variable flushing    : boolean;
        variable a, g, st  : std_logic;
        variable tw, td    : std_logic;
        variable finished       : boolean;
        variable cut    : boolean;
        variable begins   : boolean;
        variable db        : std_logic;
        variable arg       : std_logic_vector(15 downto 0);
        variable v_mask    : std_logic_vector(1 downto 0);
        variable v_slot    : std_logic_vector(3 downto 0);
        variable v_amp     : std_logic_vector(15 downto 0);
        variable v_pil     : std_logic;
        variable v_id      : std_logic_vector(15 downto 0);
        variable v_cset     : std_logic_vector(3 downto 0);
        variable v_tf      : std_logic_vector(5 downto 0);
        variable fs        : unsigned(6 downto 0);
        variable de        : unsigned(8 downto 0);
        variable x, ok     : std_logic;
        variable src       : natural range 0 to 7;
        variable ha        : unsigned(8 downto 0);
        variable lq        : std_logic_vector(L_W - 1 downto 0);
        variable vi        : info_t;
        variable typ       : std_logic_vector(2 downto 0);
        variable si, sq    : sample_t;
        variable found_v  : std_logic;
        variable taken      : boolean;
        variable h_eq_c    : boolean;

        impure function value(i : natural) return std_logic_vector is
            variable v : std_logic_vector(31 downto 0) := (others => '0');
        begin
            case i is
                when R_ID         => v := ID_VAL;
                when R_CTRL       => v(0) := mode; v(1) := cap_tag;
                when R_STATUS     => v(0) := active;
                                     if f_level = 0 then v(1) := '1'; end if;
                                     if f_level = 64 then v(2) := '1'; end if;
                                     v(3) := out_g; v(4) := ready; v(5) := search; v(6) := safe_s(1);
                                     if blank /= 0 then v(7) := '1'; end if;
                                     v(8) := st_late; v(9) := st_full; v(10) := st_wdg;
                                     v(11) := st_und; v(12) := st_duty;
                when R_WDG_MAX    => v := std_logic_vector(wdg_max);
                when R_START_LO   => v := std_logic_vector(p_start(31 downto 0));
                when R_START_HI   => v := std_logic_vector(p_start(63 downto 32));
                when R_NPULSES    => v := p_npulses;
                when R_PRI_TAB    => v(9 downto 0) := p_pri(9 downto 0); v(25 downto 16) := p_pri(19 downto 10);
                when R_PW_TAB     => v(9 downto 0) := p_pw(9 downto 0); v(25 downto 16) := p_pw(19 downto 10);
                when R_WF         => v(3 downto 0) := p_slot; v(11 downto 8) := p_cset; v(17 downto 16) := p_mask;
                                     v(20) := p_pil; v(24) := p_chain; v(31 downto 26) := p_tf;
                when R_AMP        => v(15 downto 0) := p_amp;
                when R_LAST_ID    => v(15 downto 0) := std_logic_vector(last_id);
                when R_ACCEPTED   => v := std_logic_vector(n_acc);
                when R_EXECUTED   => v := std_logic_vector(n_exe);
                when R_FLUSHED    => v := std_logic_vector(n_flu);
                when R_LATE       => v := std_logic_vector(n_late);
                when R_FULL       => v := std_logic_vector(n_full);
                when R_WDG_TRIPS  => v := std_logic_vector(n_wdg);
                when R_LEVEL      => v(6 downto 0) := std_logic_vector(f_level);
                when R_MAX        => v(6 downto 0) := std_logic_vector(f_max);
                when R_ADVANCE     => v := std_logic_vector(to_unsigned(ADVANCE, 32));
                when R_PULSES     => v := std_logic_vector(n_pulses);
                when R_UNDERRUN   => v := std_logic_vector(n_und);
                when R_DUTY_TRIPS => v := std_logic_vector(n_duty);
                when R_DUTY_MAX   => v := std_logic_vector(duty_max);
                when R_DUTY_RATE  => v(16 downto 0) := std_logic_vector(duty_rate);
                when R_DUTY_LEVEL => v := std_logic_vector(bucket(47 downto 16));
                when R_PIL_INC    => v := std_logic_vector(pil_inc);
                when R_PIL_GAIN   => v(15 downto 0) := std_logic_vector(pil_gain);
                when R_DMA_MARK   => v := dma_mark;
                when R_TAB_ADDR   => v(14 downto 0) := std_logic_vector(tab_adr); v(17 downto 16) := tab_sel;
                when R_RF_DIRECT  => v(7 downto 0) := rf_direct;
                when R_RF_STATE   => v(7 downto 0) := rf_r;
                when R_RF_CFG to R_RF_CFG + 7 => v(23 downto 0) := rf_cfg(i - R_RF_CFG);
                when others       => null;
            end case;
            return v;
        end function;

        procedure post(k : natural; ts : unsigned(63 downto 0); code : std_logic_vector(7 downto 0);
                         arg : std_logic_vector(15 downto 0)) is
        begin
            ev_v(k)                             <= '1';
            ev_ts(64 * k + 63 downto 64 * k)    <= std_logic_vector(ts);
            ev_code(8 * k + 7 downto 8 * k)     <= code;
            ev_arg(16 * k + 15 downto 16 * k)   <= arg;
        end procedure;

        -- next j in a table of length l + 1
        function following(j, l : unsigned(9 downto 0)) return unsigned is
        begin
            if j = l then
                return to_unsigned(0, 10);
            end if;
            return j + 1;
        end function;
    begin
        if rising_edge(l_clk) then
            clr    := false;
            push   := false;
            pop    := false;
            flushing := false;
            ev_v   <= (others => '0');

            -------------------------------------------------------------------------------------
            -- Bridge: a write is applied in the cycle of the request (TAB_DATA to the waveform table:
            -- acknowledged once written), a read in three stages
            req_s   <= req_s(1 downto 0) & req_t;
            cmd_rd <= '0';
            cmd_wr <= '0';
            rd_g   <= '0';
            rd_2   <= '0';
            psh_v   <= '0';
            psh_b   <= '0';
            if req_s(2) /= req_seen and cmd_rd = '0' and rd_g = '0' and rd_2 = '0' and cmd_wr = '0'
               and tf_we = '0' then
                req_seen <= req_s(2);
                if req_wr = '1' then
                    cmd_wr <= '1';
                else
                    cmd_rd <= '1';
                end if;
            end if;
            -- counter reset: write of CTRL bit 4, decoded one cycle before cmd_wr (address and
            -- data of the request stable until the acknowledgement)
            clr_dec <= '1' when to_integer(unsigned(req_adr)) = R_CTRL and req_dat(4) = '1' else '0';
            clr := cmd_wr = '1' and clr_dec = '1';
            if cmd_wr = '1' then
                adr := to_integer(unsigned(req_adr));
                d   := req_dat;
                ack_t <= req_seen;
                case adr is
                    when R_CTRL =>
                        mode    <= d(0);
                        cap_tag <= d(1);
                        if d(5) = '1' then
                            flush_pend   <= '1';
                            cut_pend <= '1';
                        end if;
                        if d(6) = '1' then
                            search <= '1';
                            ready    <= '0';
                        end if;
                        if d(7) = '1' then
                            st_duty <= '0';                  -- acknowledgement of the duty cycle
                        end if;
                    when R_WDG_MAX   => wdg_max <= unsigned(d);
                    when R_START_LO  => p_start(31 downto 0)  <= unsigned(d);
                    when R_START_HI  => p_start(63 downto 32) <= unsigned(d);
                    when R_NPULSES   => p_npulses <= d;
                    when R_PRI_TAB   => p_pri <= d(25 downto 16) & d(9 downto 0);
                    when R_PW_TAB    => p_pw  <= d(25 downto 16) & d(9 downto 0);
                    when R_WF        => p_slot <= d(3 downto 0); p_cset <= d(11 downto 8);
                                        p_mask <= d(17 downto 16); p_pil <= d(20); p_chain <= d(24);
                                        p_tf <= d(31 downto 26);
                    when R_AMP       => p_amp <= d(15 downto 0);
                    when R_PUSH      =>
                        -- Stage 1: limit COUNTER + ADVANCE; port A of the tables read (first entry)
                        psh_v     <= '1';
                        -- cnt_r + ADVANCE, precomputed in two halves (counter registered locally)
                        if cav_lo(32) = '1' then
                            psh_lim <= cav_hi_p1 & cav_lo(31 downto 0);
                        else
                            psh_lim <= cav_hi & cav_lo(31 downto 0);
                        end if;
                        psh_ts    <= cnt_r;
                        -- bits 240 and 223:160 written in stage 2 (PW - 1, PRI - 1, PW not zero), left here
                        psh_d(250 downto 241) <= p_tf & p_cset;
                        psh_d(239 downto 224) <= std_logic_vector(id_p1);
                        psh_d(159 downto 0)   <= p_amp & p_chain
                                     & p_pil & p_mask & p_slot & p_pw(19 downto 10) & p_pw(9 downto 0)
                                     & p_pri(19 downto 10) & p_pri(9 downto 0)
                                     & std_logic_vector(np_m1) & std_logic_vector(p_start);
                    when R_DUTY_MAX  => duty_max <= unsigned(d);
                    when R_DUTY_RATE =>
                        if unsigned(d) > 65536 then
                            duty_rate <= to_unsigned(65536, 17);
                        else
                            duty_rate <= unsigned(d(16 downto 0));
                        end if;
                    when R_PIL_INC   => pil_inc <= signed(d);
                    when R_PIL_GAIN  => pil_gain <= signed(d(15 downto 0));
                    when R_DMA_MARK  => dma_mark <= d;
                    when R_TAB_ADDR  => tab_adr <= unsigned(d(14 downto 0)); tab_sel <= d(17 downto 16);
                    when R_TAB_DATA  =>
                        if tab_sel = "00" then
                            tf_we <= '1';                    -- written at the next ce, then acknowledged
                            tf_wa <= tab_adr;
                            tf_wi <= signed(d(31 downto 16));
                            tf_wq <= signed(d(15 downto 0));
                            ack_t <= ack_t;
                        end if;
                        if tab_sel = "00" then
                            tab_adr <= tab_adr + 1;
                        else
                            tab_adr <= "00000" & (tab_adr(9 downto 0) + 1);
                        end if;
                    when R_RF_DIRECT => rf_direct <= d(7 downto 0);
                    when R_RF_CFG to R_RF_CFG + 7 => rf_cfg(adr - R_RF_CFG) <= d(23 downto 0);
                    when 16#40# to 16#7F# =>
                        sl_k  <= (adr / 4) mod 16;
                        sl_d  <= d;
                    when 16#80# to 16#BF# =>
                        jx_k  <= (adr / 4) mod 16;
                        jx_d  <= d;
                    when 16#C0# to 16#DF# =>
                        if adr mod 2 = 0 then
                            eq_i((adr - 16#C0#) / 2) <= signed(d(17 downto 0));
                        else
                            eq_q((adr - 16#C0#) / 2) <= signed(d(17 downto 0));
                        end if;
                    when others => null;
                end case;
            end if;
            for w in 0 to 3 loop
                if sl_ww(w) = '1' then
                    slots(w)(sl_k) <= sl_d;
                end if;
            end loop;
            sl_ww <= (others => '0');
            if cmd_wr = '1' and req_adr(9 downto 6) = "0001" then
                sl_ww(to_integer(unsigned(req_adr(1 downto 0)))) <= '1';
            end if;
            for w in 0 to 3 loop
                if jx_ww(w) = '1' then
                    csets_o(w)(jx_k) <= jx_d;
                    csets_d(w)(jx_k) <= jx_d;
                end if;
            end loop;
            jx_ww <= (others => '0');
            if cmd_wr = '1' and req_adr(9 downto 6) = "0010" then
                jx_ww(to_integer(unsigned(req_adr(1 downto 0)))) <= '1';
            end if;
            -- Write of the waveform table: done in the cycle where ce is present
            if tf_we = '1' and ch_ce = '1' then
                tf_we <= '0';
                ack_t <= req_seen;
            end if;
            -- read groups computed at each cycle (req_adr stable during the transaction)
            for g in 0 to 7 loop
                rd_grp(g) <= value(g * 8 + to_integer(unsigned(req_adr(2 downto 0))));
            end loop;
            for w in 0 to 3 loop
                slot_r(w) <= slots(w)(to_integer(unsigned(req_adr(5 downto 2))));
            end loop;
            slot_rd <= slot_r(to_integer(unsigned(req_adr(1 downto 0))));
            for w in 0 to 3 loop
                cset_r(w) <= csets_o(w)(to_integer(unsigned(req_adr(5 downto 2))));
            end loop;
            cset_rd <= cset_r(to_integer(unsigned(req_adr(1 downto 0))));
            eq_ix <= unsigned(req_adr(4 downto 0));             -- registered index (req_adr stable)
            if eq_ix(0) = '0' then
                eq_rd <= std_logic_vector(resize(eq_i(to_integer(eq_ix(4 downto 1))), 32));
            else
                eq_rd <= std_logic_vector(resize(eq_q(to_integer(eq_ix(4 downto 1))), 32));
            end if;
            if cmd_rd = '1' then
                rd_g <= '1';
            end if;
            if rd_g = '1' then
                if req_adr(9 downto 6) = "0000" then
                    rd_r <= rd_grp(to_integer(unsigned(req_adr(5 downto 3))));
                elsif req_adr(9 downto 6) = "0001" then
                    rd_r <= slot_rd;
                elsif req_adr(9 downto 6) = "0010" then
                    rd_r <= cset_rd;
                elsif req_adr(9 downto 5) = "00110" then
                    rd_r <= eq_rd;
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
            -- Scheduler: t0 = COUNTER at the dac_valid cycle; decision for m = t0 + LEAD + AV
            s1 <= '0';
            s2 <= '0';
            s3 <= '0';
            s4 <= '0';
            he_w1 <= '0';
            he_w2 <= '0';
            if dac_valid = '1' then
                t0 <= unsigned(counter);
                t9 <= unsigned(counter(8 downto 0));        -- copy for the envelope histories
                nd_lo <= ('0' & unsigned(counter(31 downto 0))) + (LEAD + AV);   -- n_dec in two halves
                ns_lo <= ('0' & unsigned(counter(31 downto 0))) + LEAD;          -- n_out = n_dec - AV
                nc_lo <= ('0' & unsigned(counter(31 downto 0))) + 2;
                s1 <= '1';
            end if;
            if s1 = '1' then
                n_dec   <= (t0(63 downto 32) + resize(nd_lo(32 downto 32), 32)) & nd_lo(31 downto 0);
                n_dec_b <= t0(7 downto 0) + to_unsigned((LEAD + AV) mod 256, 8);
                n9      <= t9 + to_unsigned((LEAD + AV) mod 512, 9);
                for k in 0 to 7 loop
                    h_adr9(k) <= t9 + h_av9(k);
                end loop;
                s2    <= '1';
            end if;
            if s2 = '1' then
                hd_lo  <= ('0' & n_dec(31 downto 0)) - ('0' & unsigned(head(31 downto 0)));
                hd_hi  <= n_dec(63 downto 32) - unsigned(head(63 downto 32));
                hh_gt  <= '1' when n_dec(63 downto 32) > unsigned(head(63 downto 32)) else '0';
                hh_eq  <= '1' when n_dec(63 downto 32) = unsigned(head(63 downto 32)) else '0';
                h_seen   <= head_v;
                c_wdg  <= '1' when sent >= wdg_max else '0';
                wdg_zero <= '1' when wdg_max = 0 else '0';
                z_pri  <= '1' when c_pri = 0 else '0';
                z_pw   <= '1' when c_pw = 0 else '0';
                z_rest <= '1' when n_rest = 0 else '0';
                d_pri  <= c_pri - 1;
                d_pw   <= c_pw - 1;
                n_out <= (t0(63 downto 32) + resize(ns_lo(32 downto 32), 32)) & ns_lo(31 downto 0);
                nc0      <= t0;
                ncl0     <= nc_lo;
                nch_p1   <= t0(63 downto 32) + 1;
                for k in 0 to 7 loop
                    h_adr(k) <= n_dec_b + unsigned(rf_cfg(k)(15 downto 8));
                end loop;
                s3     <= '1';
            end if;
            if s3 = '1' then
                -- first sample cut at the output: nc0 + 2
                if ncl0(32) = '1' then
                    n_cut <= nch_p1 & ncl0(31 downto 0);
                else
                    n_cut <= nc0(63 downto 32) & ncl0(31 downto 0);
                end if;
                h_ge   <= hh_gt or (hh_eq and not hd_lo(32));
                h_eq   <= '1' when hh_eq = '1' and hd_lo(31 downto 0) = 0 else '0';
                h_eq_c := hh_eq = '1' and hd_lo(31 downto 0) = 0;
                h_sat  <= '1' when not ((hd_hi = 0 and hd_lo(32) = '0') or (hd_hi = 1 and hd_lo(32) = '1'))
                                   or hd_lo(31 downto 16) /= 0 else '0';
                b_end  <= active and z_pri and z_rest;
                b_next <= active and z_pri and not z_rest;
                b_cont <= active and not z_pri;
                flush_s3 <= flush_pend;
                -- gate and triggers, per case
                gs_c <= th_pw_nz;
                ts_w <= th_pw_nz and wdg_zero;
                ts_d <= th_pw_nz and not wdg_zero and duty_ko;
                gn_c <= pw_nx_nz;
                tn_w <= pw_nx_nz and wdg_zero;
                tn_d <= pw_nx_nz and not wdg_zero and duty_ko;
                gc_c <= not z_pw;
                tc_w <= not z_pw and c_wdg;
                tc_d <= not z_pw and not c_wdg and duty_ko;
                ok_req <= '1' when h_eq_c and st_duty = '0' and safe_s(1) = '0' else '0';
                pop_c  <= (not active or (z_pri and z_rest)) and h_seen
                          and (hh_gt or (hh_eq and not hd_lo(32)));
                s4     <= '1';
            end if;
            -- Computations without validation: their inputs only change in s4 or the next cycle
            -- Bucket: halves of 24 bits over two cycles (inputs stable from s4 + 1 to the next s4)
            sg_lo  <= ('0' & bucket(23 downto 0)) + resize(delta_g, 25);
            sn_lo  <= signed(resize(bucket(23 downto 0), 26)) - signed(resize(duty_rate, 26));
            s_g    <= (bucket(47 downto 24) + unsigned(std_logic_vector'(x"00000" & "000" & sg_lo(24)))) & sg_lo(23 downto 0);
            s_ng   <= (signed('0' & std_logic_vector(bucket(47 downto 24))) + resize(sn_lo(25 downto 24), 25))
                      & sn_lo(23 downto 0);
            delta_g <= to_unsigned(65536, 17) - duty_rate;
            if s_ng < 0 then
                sn_f <= (others => '0');
            else
                sn_f <= unsigned(s_ng(47 downto 0));
            end if;
            -- cut if bucket + 1 > DUTY_MAX, i.e. bucket > (DUTY_MAX - 1) << 16 (signed limit)
            dm1    <= signed('0' & std_logic_vector(duty_max)) - 1;
            lim_hi <= dm1(32 downto 8);
            lim_lo <= unsigned(dm1(7 downto 0)) & x"0000";
            ko_hi  <= '1' when signed('0' & std_logic_vector(bucket(47 downto 24))) > lim_hi else '0';
            eq_hi  <= '1' when signed('0' & std_logic_vector(bucket(47 downto 24))) = lim_hi else '0';
            ko_lo  <= '1' when bucket(23 downto 0) > lim_lo else '0';
            duty_ko <= ko_hi or (eq_hi and ko_lo);
            flu_high <= '1' when n_flu(31 downto 7) = (31 downto 7 => '1') else '0';
            pl_flu   <= '1' when n_flu = x"FFFFFFFF" else '0';
            flu_1    <= inc_si(n_flu, pl_flu);
            if flu_high = '1' then
                flu_v <= (others => '1');
            else
                flu_v <= n_flu + level_empty;           -- valid one cycle after s4
            end if;
            rf_bl <= '1' when blank /= 0 else '0';
            rf_cut <= cut_pend or safe_s(1) or rf_bl;
            j_pri_nx <= following(j_pri, cur_pri_l);
            j_pw_nx  <= following(j_pw, cur_pw_l);
            sent_p1  <= sent + 1;
            n_rest_m1 <= n_rest - 1;
            for k in 0 to 7 loop
                h_av9(k) <= to_unsigned((LEAD + 2 * AV) mod 512, 9) + resize(unsigned(rf_cfg(k)(15 downto 8)), 9);
                rf_ha(k) <= resize(unsigned(rf_cfg(k)(15 downto 8)), 9) + resize(unsigned(rf_cfg(k)(23 downto 16)), 9);
            end loop;
            -- RF output histories: read at n + advance (old value if advance = 0)
            for k in 0 to 7 loop
                hq(k) <= hist(k)(to_integer(h_adr(k))) & he2_q(k) & he1_q(k);
            end loop;
            -- integer delays of both channels for the envelope writes: set of the current burst and
            -- set of the queue head read and computed in advance, chosen at the decision (s4). Writes:
            -- clear of date n (s3, after its read), envelope at m + delay (sp(1)), before the
            -- read of the next pass (s2)
            -- (current burst: delays of the queue head stored in the cycle after its start)
            jr_t1 <= csets_o(1)(to_integer(unsigned(head(244 downto 241))));
            jr_t2 <= csets_o(3)(to_integer(unsigned(head(244 downto 241))));
            fs_t1 <= resize(unsigned(jr_t1(13 downto 8)), 7) + resize(unsigned(head(250 downto 245)), 7);
            fs_t2 <= resize(unsigned(jr_t2(13 downto 8)), 7) + resize(unsigned(head(250 downto 245)), 7);
            di_t1 <= unsigned(jr_t1(7 downto 0));
            di_t2 <= unsigned(jr_t2(7 downto 0));
            de_t1 <= de_sat(di_t1, fs_t1(6));
            de_t2 <= de_sat(di_t2, fs_t2(6));
            if s2 = '1' then
                he_a1 <= n9 xor to_unsigned(AV, 9);                  -- clear of date n (s3)
                he_a2 <= n9 xor to_unsigned(AV, 9);
                he_d  <= '0';
                he_w1 <= '1';
                he_w2 <= '1';
                ea_c1 <= n9 + de_c1;                  -- candidate transmission dates
                ea_c2 <= n9 + de_c2;
                ea_t1 <= n9 + de_t1;
                ea_t2 <= n9 + de_t2;
            end if;
            safe_s <= safe_s(1 downto 0) & safe_in;
            if safe_s(1) = '1' and safe_s(2) = '0' then
                cut_pend <= '1';
                flush_pend   <= '1';
            end if;
            occ_s   <= '0';
            f_start <= '0';
            f_late  <= '0';
            f_undc  <= '0';
            f_wdg   <= '0';
            f_duty  <= '0';
            f_stop  <= '0';
            f_pul   <= '0';
            f_flu   <= '0';
            f_empty   <= '0';
            if s4 = '1' then
                a       := active;
                g       := '0';
                st      := '0';
                tw      := '0';
                td      := '0';
                finished     := false;
                begins := false;
                cut  := cut_pend = '1';
                v_mask  := cur_mask;
                v_slot  := cur_slot;
                v_amp   := cur_amp;
                v_pil   := cur_pil;
                v_id    := cur_id;
                v_cset   := cur_set;
                v_tf    := cur_tf;
                -- Three cases prepared in s3 (gate and watchdog triggers): pulse in
                -- progress, next pulse, start of a burst
                if flush_s3 = '1' then
                    -- Flush: applied in the decision cycle, instead of the decision; the transmission
                    -- already decided is blanked (see below)
                    flushing := true;
                    a := '0';
                elsif a = '1' then
                    if b_cont = '1' then
                        c_pri <= d_pri;
                        if gc_c = '1' then
                            c_pw <= d_pw;
                        end if;
                        g  := gc_c;
                        tw := tc_w;
                        td := tc_d;
                    elsif b_next = '1' then
                        st     := '1';                        -- next pulse
                        c_pri  <= pri_nx_m1;
                        c_pw   <= pw_nx_m1;
                        n_rest <= n_rest_m1;
                        j_pri  <= j_pri_nx;
                        j_pw   <= j_pw_nx;
                        f_pul  <= '1';
                        g  := gn_c;
                        tw := tn_w;
                        td := tn_d;
                    else
                        a   := '0';                           -- normal end of the burst
                        finished := true;
                    end if;
                end if;
                if pop_c = '1' and not flushing then
                    pop := true;
                    if ok_req = '1' then
                        -- Start of a burst
                        a       := '1';
                        st      := '1';
                        begins := true;
                        g       := gs_c;
                        tw      := ts_w;
                        td      := ts_d;
                        c_pri   <= th_pri_m1;
                        c_pw    <= th_pw_m1;
                        n_rest  <= th_np_m1;
                        j_pri   <= th_jpri;
                        j_pw    <= th_jpw;
                        v_mask  := head(141 downto 140);
                        v_slot  := head(139 downto 136);
                        v_amp   := head(159 downto 144);
                        v_pil   := head(142);
                        v_id    := head(239 downto 224);
                        v_cset   := head(244 downto 241);
                        v_tf    := head(250 downto 245);
                        cur_set   <= head(244 downto 241);
                        cur_tf    <= head(250 downto 245);
                        cur_mask  <= head(141 downto 140);
                        cur_slot  <= head(139 downto 136);
                        cur_amp   <= head(159 downto 144);
                        cur_pil   <= head(142);
                        cur_chain <= head(143);
                        cur_id    <= head(239 downto 224);
                        cur_pri_b <= unsigned(head(105 downto 96));
                        cur_pri_l <= unsigned(head(115 downto 106));
                        cur_pw_b  <= unsigned(head(125 downto 116));
                        cur_pw_l  <= unsigned(head(135 downto 126));
                        f_start   <= '1';
                        f_pul     <= '1';
                        r_id_s    <= head(239 downto 224);
                    else
                        -- Time passed at the head of the queue (or start forbidden): descriptor removed
                        f_late    <= '1';
                        f_flu     <= '1';
                        n_flu_new <= flu_1;
                        arg := std_logic_vector(hd_lo(15 downto 0));
                        if h_sat = '1' then
                            arg := x"FFFF";
                        end if;
                        r_arg <= arg;
                    end if;
                elsif finished and cur_chain = '1' and h_seen = '0' then
                    f_undc <= '1';
                    r_id_c <= cur_id;
                end if;
                -- Watchdogs: pulse duration, then duty cycle
                if tw = '1' then
                    g := '0';
                    a := '0';
                    f_wdg  <= '1';
                    r_id_w <= v_id;
                elsif td = '1' then
                    -- the queue is flushed at the next pass (no start possible, st_duty set)
                    g := '0';
                    a := '0';
                    flush_pend <= '1';
                    f_duty   <= '1';
                    st_duty  <= '1';
                    r_id_w   <= v_id;
                    if begins then
                        f_start   <= '0';                -- never sent: counted in EVT_FLUSHED
                        f_pul     <= '0';
                        f_flu     <= '1';
                        n_flu_new <= flu_1;
                    end if;
                end if;
                active <= a;
                -- sent since the start of the pulse (the gate is contiguous within a pulse)
                if st = '1' then
                    sent <= to_unsigned(1, 32);
                else
                    sent <= sent_p1;
                end if;
                if g = '1' then
                    bucket <= s_g;
                else
                    bucket <= sn_f;
                end if;
                -- Decision written (the next cycle) into the delay line and into the history of the
                -- RF outputs
                db := '0';
                if begins then
                    db := '1';
                end if;
                lw_a <= n_dec(7 downto 0);
                lw_d <= v_tf & v_cset & v_id & db & v_pil & v_amp & v_slot & v_mask & st & g & a;
                -- envelopes at the transmission date m + integer delay, written the next cycle (sp(1))
                he_d  <= '1';
                he_w1 <= g and v_mask(0);
                he_w2 <= g and v_mask(1);
                if begins then
                    he_a1 <= ea_t1;
                    he_a2 <= ea_t2;
                else
                    he_a1 <= ea_c1;
                    he_a2 <= ea_c2;
                end if;
                lw_e <= (a and not g) & a & (g and v_mask(1)) & (g and v_mask(0));

                -- Immediate cut (flush, sys_safety): the delay line is blanked for BLANK_N samples
                -- (rings and histories cleared too), TX_STOP dated on the first sample cut at the output
                -- (gate cz) if a transmission was in progress, decided or still in the chain (occ)
                bl_a <= '0';
                if cut then
                    cut_pend <= '0';
                    blank <= to_unsigned(BLANK_N, 10);
                    bl_a  <= '1';
                    if active = '1' or occ /= 0 then
                        f_stop <= '1';
                        r_id_c <= cur_id;
                    end if;
                elsif safe_s(1) = '1' then
                    blank <= to_unsigned(BLANK_N, 10);
                    bl_a  <= '1';
                elsif blank /= 0 then
                    blank <= blank - 1;
                    if blank /= 1 then
                        bl_a <= '1';
                    end if;
                end if;
                if flushing then
                    f_empty   <= '1';
                    level_empty <= f_level;
                end if;
                -- output gate: samples already in the channel chain set to 0 from the
                -- next dac_valid, until the blanking of the delay line reaches the output
                if cut or safe_s(1) = '1' then
                    cz <= to_unsigned(LEAD + 2, 6);
                elsif cz /= 0 then
                    cz <= cz - 1;
                end if;
                -- transmission possible in the chain: decision sent less than AV + LEAD + 263 ago (occ, updated
                -- the next cycle)
                occ_c <= '0';
                occ_g <= g;
                if cut then
                    occ_c <= '1';
                end if;
                occ_s <= '1';

                -- RF outputs of sample n = m - AV: source, advance (shifted read), delay
                -- (hold), cut
                for k in 0 to 7 loop
                    src := to_integer(unsigned(rf_cfg(k)(2 downto 0)));
                    case src is
                        when 1      => x := hq(k)(0);
                        when 2      => x := hq(k)(1);
                        when 3      => x := hq(k)(0) or hq(k)(1);
                        when 4      => x := hq(k)(2);
                        when 5      => x := hq(k)(3);
                        when others => x := '0';
                    end case;
                    ha := rf_ha(k);
                    if rf_cut = '1' then
                        x := '0';
                        hold(k) <= (others => '0');
                    elsif x = '1' then
                        hold(k) <= ha;
                    elsif hold(k) /= 0 then
                        hold(k) <= hold(k) - 1;
                    end if;
                    if hold(k) /= 0 and rf_cut = '0' then
                        x := '1';
                    end if;
                    rf_s4(k) <= x;
                end loop;
            end if;

            -- transmission possible in the chain, updated in the cycle after the decision
            if occ_s = '1' then
                if occ_c = '1' then
                    occ <= (others => '0');                -- the cut also clears the chain
                elsif occ_g = '1' then
                    occ <= to_unsigned(AV + LEAD + 263, 10);
                elsif occ /= 0 then
                    occ <= occ - 1;
                end if;
            end if;

            -- Decisions of s4: counters and log the next cycle (n_dec, n_out still valid)
            if f_start = '1' then
                de_c1 <= de_t1;                         -- delays of the burst that started (head still in place)
                de_c2 <= de_t2;
                n_exe <= inc_si(n_exe, pl_exe);
                post(0, n_dec, C_TX_START, r_id_s);
            end if;
            if f_pul = '1' then
                n_pulses <= inc_si(n_pulses, pl_pul);
            end if;
            if f_flu = '1' then
                n_flu <= n_flu_new;
            end if;
            f_empty2 <= f_empty;
            if f_empty2 = '1' then
                n_flu <= flu_v;                         -- flu_v follows level_empty by one cycle
            end if;
            if und_inc = '1' then
                n_und  <= inc_si(n_und, pl_und);
                st_und <= '1';
            end if;
            und_inc <= '0';
            if f_late = '1' then
                n_late  <= inc_si(n_late, pl_late);
                st_late <= '1';
                post(2, n_dec, C_LATE, r_arg);
            end if;
            if f_undc = '1' then
                n_und  <= inc_si(n_und, pl_und);
                st_und <= '1';
                post(2, n_dec, C_UNDERRUN, r_id_c);
            end if;
            if f_wdg = '1' then
                n_wdg  <= inc_si(n_wdg, pl_wdg);
                st_wdg <= '1';
                post(1, n_dec, C_WATCHDOG, r_id_w);
            end if;
            if f_duty = '1' then
                n_duty <= inc_si(n_duty, pl_duty);
                post(1, n_dec, C_DUTY, r_id_w);
            end if;
            if f_stop = '1' then
                post(1, n_cut, C_TX_STOP, r_id_c);
            end if;

            -- RF outputs: aligned on the data (LEAD - 1 passes), direct control, polarity
            if dac_valid = '1' then
                rf_pipe(1) <= rf_s4;
                for p in 2 to LEAD - 2 loop
                    rf_pipe(p) <= rf_pipe(p - 1);
                end loop;
                for k in 0 to 7 loop
                    case to_integer(unsigned(rf_cfg(k)(2 downto 0))) is
                        when 1 to 5 => x := rf_pipe(LEAD - 2)(k);
                        when 6      => x := rf_direct(k);
                        when others => x := '0';
                    end case;
                    rf_r(k) <= x xor rf_cfg(k)(3);
                end loop;
            end if;

            -- Write of a descriptor: stage 2, comparisons by halves; first entry of the tables
            if psh_v = '1' then
                pb_lo  <= ('0' & unsigned(psh_d(31 downto 0))) - ('0' & psh_lim(31 downto 0));
                pb_hgt <= '1' when unsigned(psh_d(63 downto 32)) > psh_lim(63 downto 32) else '0';
                pb_heq <= '1' when unsigned(psh_d(63 downto 32)) = psh_lim(63 downto 32) else '0';
                pa_lo  <= ('0' & psh_lim(31 downto 0)) - ('0' & unsigned(psh_d(31 downto 0)));
                pa_hi  <= psh_lim(63 downto 32) - unsigned(psh_d(63 downto 32));
                -- first pulse: PRI - 1, PW - 1 (0 if PW = 0) and PW not zero, ready for the head
                psh_d(223 downto 160) <= pa_pw_m1 & pa_pri_m1;
                psh_d(240) <= not pa_pw_z;
                psh_b  <= '1';
            end if;
            psh_c <= '0';
            if psh_b = '1' then
                psh_ok <= pb_hgt or (pb_heq and not pb_lo(32));
                psh_sat <= '1' when not ((pa_hi = 0 and pa_lo(32) = '0') or (pa_hi = 1 and pa_lo(32) = '1'))
                                    or pa_lo(31 downto 16) /= 0 else '0';
                psh_c   <= '1';
            end if;
            -- Stage 4: decision in cycle s2 only (stable queue)
            f_full <= '1' when f_level = 64 else '0';
            fmax_gt <= '1' when f_level > f_max else '0';
            if fmax_gt = '1' then
                f_max <= f_level;                         -- maximum tracked two cycles later
            end if;
            cnt_r   <= unsigned(counter);
            cav_lo    <= ('0' & unsigned(counter(31 downto 0))) + ADVANCE;
            cav_hi    <= unsigned(counter(63 downto 32));
            cav_hi_p1 <= unsigned(counter(63 downto 32)) + 1;
            id_p1   <= last_id + 1;                     -- precomputations of the descriptor write
            np_m1   <= unsigned(p_npulses) - 1;
            pl_acc  <= '1' when n_acc = x"FFFFFFFF" else '0';
            pl_exe  <= '1' when n_exe = x"FFFFFFFF" else '0';
            pl_late <= '1' when n_late = x"FFFFFFFF" else '0';
            pl_full <= '1' when n_full = x"FFFFFFFF" else '0';
            pl_wdg  <= '1' when n_wdg = x"FFFFFFFF" else '0';
            pl_pul  <= '1' when n_pulses = x"FFFFFFFF" else '0';
            pl_und  <= '1' when n_und = x"FFFFFFFF" else '0';
            pl_duty <= '1' when n_duty = x"FFFFFFFF" else '0';
            psh_wr <= '0';
            psh_fl <= '0';
            psh_lt <= '0';
            if psh_c = '1' or psh_pend = '1' then
                if s2 = '0' then
                    psh_pend <= '1';
                else
                    psh_pend <= '0';
                    if f_full = '1' then
                        psh_fl <= '1';
                    elsif psh_ok = '0' then
                        psh_lt <= '1';
                        psh_arg <= std_logic_vector(pa_lo(15 downto 0));
                        if psh_sat = '1' then
                            psh_arg <= x"FFFF";
                        end if;
                    else
                        psh_wr <= '1';
                    end if;
                end if;
            end if;
            -- Stage 5 (s3): effect of the decision
            if psh_fl = '1' then
                n_full  <= inc_si(n_full, pl_full);
                st_full <= '1';
                post(3, psh_ts, C_FULL, x"0000");
            end if;
            if psh_lt = '1' then
                n_late  <= inc_si(n_late, pl_late);
                st_late <= '1';
                post(2, psh_ts, C_LATE, psh_arg);
            end if;
            if psh_wr = '1' then
                push    := true;
                fmem(to_integer(f_w)) <= psh_d;
                n_acc   <= inc_si(n_acc, pl_acc);
                last_id <= last_id + 1;
            end if;

            -- Queue level
            if flushing then
                flush_pend <= '0';
                f_r      <= f_w;
                f_level    <= (others => '0');
            else
                if push then
                    f_w <= f_w + 1;
                end if;
                if pop then
                    f_r <= f_r + 1;
                end if;
                if push and not pop then
                    f_level <= f_level + 1;
                elsif pop and not push then
                    f_level <= f_level - 1;
                end if;
            end if;
            -- Queue head and precomputed values (stable well before the next decision)
            head   <= fmem(to_integer(f_r));
            head_v <= '1' when f_level /= 0 else '0';
            th_pri_m1 <= unsigned(head(191 downto 160));
            th_pw_m1  <= unsigned(head(223 downto 192));
            th_pw_nz  <= head(240);
            th_np_m1  <= unsigned(head(95 downto 64));
            th_jpri   <= (others => '0');
            if head(115 downto 106) /= "0000000000" then
                th_jpri <= to_unsigned(1, 10);
            end if;
            th_jpw    <= (others => '0');
            if head(135 downto 126) /= "0000000000" then
                th_jpw <= to_unsigned(1, 10);
            end if;
            -- Entry of the next pulse (port B), then values minus one
            pb_adr_pri <= cur_pri_b + j_pri;
            pb_adr_pw  <= cur_pw_b + j_pw;
            pri_nx_d   <= unsigned(pri_nx_r) - 1;
            pw_nx_d    <= unsigned(pw_nx_r) - 1;
            pw_nx_z    <= '1' when pw_nx_r = x"00000000" else '0';
            pri_nx_m1  <= pri_nx_d;
            pw_nx_m1   <= pw_nx_d;
            if pw_nx_z = '1' then
                pw_nx_m1 <= (others => '0');            -- PW = 0: no transmission
            end if;
            pw_nx_nz   <= not pw_nx_z;

            -------------------------------------------------------------------------------------
            -- Data path. sp(k): s4 delayed by k cycles. sp(1): decision read from the delay
            -- line and slot parameters; sp(3): generator inputs and DMA read
            -- (at the next dac_valid); sp(12): collection; sp(13) product; sp(14) rounding; pilot;
            -- res at the dac_valid cycle that follows the pilot output
            sp <= s4 & sp(1 to 23);
            ch_ce <= '0';
            -- slot parameters read at each cycle (row_q2 stable from s3 to s3)
            sl_a <= row_q2(8 downto 5);
            a_r0 <= slots(0)(to_integer(unsigned(sl_a)));
            a_r1 <= slots(1)(to_integer(unsigned(sl_a)));
            a_r2 <= slots(2)(to_integer(unsigned(sl_a)));
            a_r3 <= slots(3)(to_integer(unsigned(sl_a)));
            a_w0 <= a_r0;
            a_w1 <= a_r1;
            a_w2 <= a_r2;
            a_w3 <= a_r3;
            if sp(1) = '1' then
                lq := row_q2;
                if bl_a = '1' then
                    lq := (others => '0');
                end if;
                ia.burst  <= lq(0);
                ia.g    <= lq(1);
                a_st    <= lq(2);
                ia.mask <= lq(4 downto 3);
                ia.amp  <= signed(lq(24 downto 9));
                ia.pil  <= lq(25);
                ia.cset  <= lq(46 downto 43);
                ia.tf   <= lq(52 downto 47);
                ia.bl   <= bl_a;
                a_db    <= lq(26);
                a_id    <= lq(42 downto 27);
                a_n     <= n_out;
            end if;
            -- Search for the DMA marker: data read at the previous dac_valid
            if got = '1' and search = '1' and dma_i0 & dma_q0 = dma_mark then
                found <= '1';
            end if;
            got <= dac_valid and rd_en and mode;
            -- Precomputations of stage B (a_r and tj stable)
            if sp(2) = '1' then
                bk_l1 <= unsigned(a_r2(15 downto 0)) - 1;
                tj_ra(0) <= unsigned(a_r2(14 downto 0)) + tj(0);
                tj_ra(1) <= unsigned(a_r3(14 downto 0)) + tj(1);
                tj_eq(0) <= '1' when tj(0) = unsigned(a_r2(29 downto 15)) else '0';
                tj_eq(1) <= '1' when tj(1) = unsigned(a_r3(29 downto 15)) else '0';
            end if;
            bk_z <= '1' when bk_cnt = 0 else '0';
            if sp(3) = '1' then
                vi  := ia;
                typ := a_w0(2 downto 0);
                vi.typ := typ;
                ch_ce    <= '1';
                ch_start <= a_st;
                pn_rst   <= a_db;
                ch_freq  <= signed(a_w1);
                if typ = T_CHIRP then
                    ch_slope <= signed(a_w2);
                else
                    ch_slope <= (others => '0');
                end if;
                -- Barker 13: chip of a_w2(15:0) samples
                if a_st = '1' then
                    bk_idx <= 0;
                    bk_cnt <= bk_l1;
                    vi.sign_v := not BARKER13(0);
                else
                    if bk_z = '1' then
                        bk_cnt <= bk_l1;
                        if bk_idx = 12 then
                            bk_idx <= 0;
                            vi.sign_v := not BARKER13(0);
                        else
                            bk_idx <= bk_idx + 1;
                            vi.sign_v := not BARKER13(bk_idx + 1);
                        end if;
                    else
                        bk_cnt <= bk_cnt - 1;
                        vi.sign_v := not BARKER13(bk_idx);
                    end if;
                end if;
                -- Table: address = start + j, j wrapped or stopped at the end of the table
                for v in 0 to 1 loop
                    if v = 0 then
                        d := a_w2;
                    else
                        d := a_w3;
                    end if;
                    if a_st = '1' then
                        tj(v) <= to_unsigned(1, 15);
                        t_end(v) <= '0';
                        vi.finished(v) := '0';
                        if d(29 downto 15) = (29 downto 15 => '0') then
                            tj(v) <= (others => '0');
                            t_end(v) <= not d(31);
                        end if;
                        if v = 0 then
                            tf_ra0 <= unsigned(d(14 downto 0));
                        else
                            tf_ra1 <= unsigned(d(14 downto 0));
                        end if;
                    else
                        vi.finished(v) := t_end(v);
                        if v = 0 then
                            tf_ra0 <= tj_ra(0);
                        else
                            tf_ra1 <= tj_ra(1);
                        end if;
                        if tj_eq(v) = '1' then
                            tj(v) <= (others => '0');
                            if d(31) = '0' then
                                t_end(v) <= '1';
                            end if;
                        else
                            tj(v) <= tj(v) + 1;
                        end if;
                    end if;
                end loop;
                -- DMA: pulse sent if the stream is re-aligned (or without re-alignment); search of the
                -- marker outside transmission
                found_v := found;
                found   <= '0';
                ok := dma_ok;
                if found_v = '1' then
                    search <= '0';
                    ready    <= '1';
                end if;
                if typ = T_DMA and ia.g = '1' and a_st = '1' then
                    auto_al <= a_w0(8);
                    if a_w0(8) = '0' or ready = '1' or found_v = '1' then
                        ok := '1';
                        ready <= '0';
                    else
                        ok := '0';
                        und_post <= not und_seen;
                        und_inc  <= '1';
                        und_seen   <= '1';
                    end if;
                end if;
                if ia.burst = '0' then
                    und_seen <= '0';
                end if;
                dma_ok   <= ok;
                vi.dmaok := ok;
                if typ = T_DMA and ia.g = '1' then
                    rd_en <= ok;
                elsif (search = '1' and found_v = '0') or (auto_al = '1' and ready = '0' and found_v = '0') then
                    rd_en   <= '1';
                    search <= '1';
                else
                    rd_en <= '0';
                end if;
                if mode = '0' then
                    ready <= '0';
                end if;
                ib <= vi;
            end if;
            if sp(4) = '1' then
                if und_post = '1' then
                    post(2, a_n, C_UNDERRUN, a_id);
                end if;
                und_post <= '0';
            end if;
            -- Generator outputs, kept until the collection
            if ch_v = '1' then
                ch_hi <= ch_i;
                ch_hq <= ch_q;
                ch_ni <= -ch_i;
                ch_nq <= -ch_q;
            end if;
            if pn_v = '1' then
                pn_hi <= pn_i;
                pn_hq <= pn_q;
            end if;
            if sp(8) = '1' then
                dm_i0 <= signed(dma_i0);
                dm_q0 <= signed(dma_q0);
                dm_i1 <= signed(dma_i1);
                dm_q1 <= signed(dma_q1);
            end if;
            if sp(7) = '1' then
                i1 <= ib;
            end if;
            if sp(11) = '1' then
                i2    <= i1;
                k_tab <= '1' when i1.typ = T_TABLE else '0';
                k_dma <= '1' when i1.typ = T_DMA else '0';
                k_neg <= '1' when i1.typ = T_BARKER and i1.sign_v = '1' else '0';
            end if;
            -- Collection: source of each channel according to the type
            if sp(12) = '1' then
                si := ch_hi;
                sq := ch_hq;
                if k_neg = '1' then
                    si := ch_ni;
                    sq := ch_nq;
                end if;
                if k_tab = '1' then
                    c_i0 <= tf_y0i; c_q0 <= tf_y0q; c_i1 <= tf_y1i; c_q1 <= tf_y1q;
                    if i2.finished(0) = '1' then c_i0 <= (others => '0'); c_q0 <= (others => '0'); end if;
                    if i2.finished(1) = '1' then c_i1 <= (others => '0'); c_q1 <= (others => '0'); end if;
                elsif k_dma = '1' then
                    c_i0 <= dm_i0; c_q0 <= dm_q0; c_i1 <= dm_i1; c_q1 <= dm_q1;
                    if i2.dmaok = '0' then
                        c_i0 <= (others => '0'); c_q0 <= (others => '0');
                        c_i1 <= (others => '0'); c_q1 <= (others => '0');
                    end if;
                else
                    c_i0 <= si; c_q0 <= sq; c_i1 <= si; c_q1 <= sq;
                end if;
                c_pi  <= pn_hi;
                c_pq  <= pn_hq;
                c_amp <= i2.amp;
                i3    <= i2;
            end if;
            -- Product by the amplitude, rounding; pilot delayed by as much, zero gain outside the pilot
            m_i0 <= c_i0 * c_amp;
            m_q0 <= c_q0 * c_amp;
            m_i1 <= c_i1 * c_amp;
            m_q1 <= c_q1 * c_amp;
            r_i0 <= round_sat(m_i0, 15);
            r_q0 <= round_sat(m_q0, 15);
            r_i1 <= round_sat(m_i1, 15);
            r_q1 <= round_sat(m_q1, 15);
            d_pi <= c_pi;
            d_pq <= c_pq;
            e_pi <= d_pi;
            e_pq <= d_pq;
            if i3.pil = '1' then
                g_pil1 <= pil_gain;
            else
                g_pil1 <= (others => '0');
            end if;
            g_pil2 <= g_pil1;
            pa_ce  <= sp(13);
            if sp(15) = '1' then
                i4 <= i3;
            end if;
            if sp(19) = '1' then
                i5 <= i4;
            end if;
            if sp(23) = '1' then
                i6 <= i5;
            end if;
            -- Channels and gate, in the cycle where the pilot outputs the sample (v0), channel set read
            v1 <= y_v0;
            if y_v0 = '1' then
                jv_w(0) <= csets_d(0)(to_integer(unsigned(i6.cset)));
                jv_r(0) <= csets_d(1)(to_integer(unsigned(i6.cset)));
                jv_w(1) <= csets_d(2)(to_integer(unsigned(i6.cset)));
                jv_r(1) <= csets_d(3)(to_integer(unsigned(i6.cset)));
                vg(0)   <= i6.g and i6.mask(0);
                vg(1)   <= i6.g and i6.mask(1);
                v_bl    <= i6.bl;
                v1_tf   <= i6.tf;
                res_i0 <= (others => '0');
                res_q0 <= (others => '0');
                res_i1 <= (others => '0');
                res_q1 <= (others => '0');
                if i6.g = '1' and i6.mask(0) = '1' then
                    res_i0 <= std_logic_vector(y_i0);
                    res_q0 <= std_logic_vector(y_q0);
                end if;
                if i6.g = '1' and i6.mask(1) = '1' then
                    res_i1 <= std_logic_vector(y_i1);
                    res_q1 <= std_logic_vector(y_q1);
                end if;
            end if;
            -- v1: weight, integer delay (with the carry of delay_frac + t_frac), filter phase
            v2 <= v1;
            if v1 = '1' then
                vx_i(0) <= signed(res_i0);
                vx_q(0) <= signed(res_q0);
                vx_i(1) <= signed(res_i1);
                vx_q(1) <= signed(res_q1);
                for k in 0 to 1 loop
                    vw_i(k) <= signed(jv_w(k)(31 downto 16));
                    vw_q(k) <= signed(jv_w(k)(15 downto 0));
                    fs := resize(unsigned(jv_r(k)(13 downto 8)), 7) + resize(unsigned(v1_tf), 7);
                    v_fs(k) <= fs;
                    v_di(k) <= unsigned(jv_r(k)(7 downto 0));
                    mp(1).p(k) <= fs(5 downto 0);
                end loop;
                mp(1).g  <= vg;
                mp(1).bl <= v_bl;
            end if;
            for k in 2 to 12 loop
                mp(k) <= mp(k - 1);
            end loop;
            if v2 = '1' then                            -- integer delay, one cycle after the phase
                for k in 0 to 1 loop
                    de := de_sat(v_di(k), v_fs(k)(6));
                    mp(2).d(k) <= de(7 downto 0);
                end loop;
            end if;
            -- Rings: product written at n + d (cycle an_e), read at n (an_l), cleared at n (an_x)
            an_e <= '0';
            an_l <= an_e;
            an_x <= an_l;
            an_y <= an_x;
            if an_x = '1' then                          -- BRAM output register
                an_q2  <= an_q;
                an_bl2 <= an_bl;
            end if;
            an_we <= "00";
            if mw_v0 = '1' then
                for k in 0 to 1 loop
                    an_wa(k) <= an_n + mp(11).d(k);
                    an_wd(k) <= '1' & std_logic_vector(mp(11).p(k)) & std_logic_vector(mw_i(k))
                                & std_logic_vector(mw_q(k));
                    an_we(k) <= mp(11).g(k);
                end loop;
                an_bl <= mp(11).bl;
                an_e  <= '1';
            end if;
            if an_l = '1' then                          -- clear of date n, after its read
                for k in 0 to 1 loop
                    an_wa(k) <= an_n;
                    an_wd(k) <= (others => '0');
                    an_we(k) <= '1';
                end loop;
            end if;
            fr_ce <= '0';
            if an_x = '1' then
                an_n <= an_n + 1;
            end if;
            if an_y = '1' then
                for k in 0 to 1 loop
                    if an_q2(k)(38) = '1' and an_bl2 = '0' then
                        fr_i(k) <= signed(an_q2(k)(31 downto 16));
                        fr_q(k) <= signed(an_q2(k)(15 downto 0));
                    else
                        fr_i(k) <= (others => '0');
                        fr_q(k) <= (others => '0');
                    end if;
                    if an_q2(k)(38) = '1' then
                        fr_p(k) <= unsigned(an_q2(k)(37 downto 32));   -- kept outside a pulse
                    end if;
                end loop;
                fr_ce <= '1';
            end if;
            -- blanking and envelope of the sample, delayed until the equalizer output
            bld  <= (an_y and an_bl2) & bld(1 to BLD_N - 1);
            gd_d <= (an_y and not an_bl2 and (an_q2(0)(38) or an_q2(1)(38))) & gd_d(1 to BLD_N - 1);
            -- Equalizers: coefficient eq_ad refreshed at each sample
            if fy_v0 = '1' then
                eq_ad <= eq_ad + 1;
            end if;
            for k in 0 to 1 loop
                eq_ci(k) <= eq_i(8 * k + to_integer(eq_ad));
                eq_cq(k) <= eq_q(8 * k + to_integer(eq_ad));
            end loop;
            if ey_v0 = '1' then
                res2_i0 <= std_logic_vector(ey_i(0));
                res2_q0 <= std_logic_vector(ey_q(0));
                res2_i1 <= std_logic_vector(ey_i(1));
                res2_q1 <= std_logic_vector(ey_q(1));
                res2_g  <= gd_d(BLD_N);
                if bld(BLD_N) = '1' then
                    res2_i0 <= (others => '0');
                    res2_q0 <= (others => '0');
                    res2_i1 <= (others => '0');
                    res2_q1 <= (others => '0');
                    res2_g  <= '0';
                end if;
            end if;
            if dac_valid = '1' then
                out_i0 <= res2_i0;
                out_q0 <= res2_q0;
                out_i1 <= res2_i1;
                out_q1 <= res2_q1;
                out_g  <= res2_g;
                if cz /= 0 then
                    out_i0 <= (others => '0');
                    out_q0 <= (others => '0');
                    out_i1 <= (others => '0');
                    out_q1 <= (others => '0');
                    out_g  <= '0';
                end if;
            end if;

            -------------------------------------------------------------------------------------
            -- Events of the sys_safety block (toggle bits): at most one per pass, four passes
            -- apart, dated when they reach the l_clk domain
            sev_s <= (safe_evt_t, sev_s(0), sev_s(1));
            for k in 0 to 3 loop
                if sev_s(1)(k) /= sev_s(2)(k) then
                    sev_pend(k) <= '1';
                end if;
            end loop;
            if s1 = '1' then
                if sev_gap /= 0 then
                    sev_gap <= sev_gap - 1;
                else
                    taken := false;
                    for k in 0 to 3 loop
                        if sev_pend(k) = '1' and not taken then
                            taken := true;
                            sev_pend(k) <= '0';
                            sev_gap     <= "11";
                            post(3, unsigned(counter), C_SAFETY(k), x"0000");
                        end if;
                    end loop;
                end if;
            end if;

            -------------------------------------------------------------------------------------
            -- Reset of the counters and latched flags (st_duty: acknowledgement only)
            if clr then
                n_acc   <= (others => '0');
                n_exe   <= (others => '0');
                n_flu   <= (others => '0');
                n_late  <= (others => '0');
                n_full  <= (others => '0');
                n_wdg   <= (others => '0');
                n_pulses <= (others => '0');
                n_und   <= (others => '0');
                n_duty  <= (others => '0');
                f_max   <= f_level;
                st_late <= '0';
                st_full <= '0';
                st_wdg  <= '0';
                st_und  <= '0';
            end if;
        end if;
    end process;
end architecture;
