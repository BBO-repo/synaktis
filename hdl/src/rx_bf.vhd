-- rx_bf: local RX beam, RX windows, decimation and M1 / M2 / M3 outputs. Inserted between axi_ad9361 (RX1
-- after the WTE marking) and util_ad9361_adc_fifo; a second stream (beam, M3) goes to a second DMA.
-- Transparent mode (CTRL bit 0 = 0): ADI stream unchanged, combinational.
--
-- Chain, one sample per adc_valid (4 l_clk cycles):
--   per-channel correction (CAL registers, G12): weight (dsp_complex_mult), integer delay 0 to 15,
--   fractional delay (dsp_polyphase_delay), equalizer (dsp_fir_equalizer);
--   beam: per channel, weight and delay (0 to 255 + 63/64) of the window's set, half-sum of the 2 channels;
--   M2 / M3 channels: corrected, or raw (raw_cal = 0), delayed to stay aligned with the beam;
--   x1 / x2 / x4 decimation (rx_decimator), phases aligned on COUNTER;
--   windows: queue of 16 descriptors; only the samples of the windows go out, each window preceded by a
--   4-word header (id, flags, t_open); 32-element output FIFO per stream, drained one element per
--   adc_valid.
-- Date of an output sample: date (COUNTER) of the matching input sample, group delays compensated (with
-- neutral correction and beam, the raw channel at date e equals the input at date e).
-- Input parameters of a window (set, raw_cal, rx_mask): applied from date t_open - K_IN.
-- Log (source 4 of sys_timebase): channel 0 MODE_CHANGE, channel 1 errors. Snapshot memory of 8 192 beam
-- samples.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;

entity rx_bf is
    generic (
        TIMEOUT_AXI : positive := 1024);                  -- AXI cycles before giving up
    port (
        l_clk         : in  std_logic;
        counter       : in  std_logic_vector(63 downto 0);
        -- ADC channels of axi_ad9361 (RX1 after the WTE marking)
        adc_valid     : in  std_logic;
        adc_i0        : in  std_logic_vector(15 downto 0);
        adc_q0        : in  std_logic_vector(15 downto 0);
        adc_i1        : in  std_logic_vector(15 downto 0);
        adc_q1        : in  std_logic_vector(15 downto 0);
        -- To util_ad9361_adc_fifo (din_valid_0..3, din_data_0..3)
        fifo_valid    : out std_logic;
        fifo_i0       : out std_logic_vector(15 downto 0);
        fifo_q0       : out std_logic_vector(15 downto 0);
        fifo_i1       : out std_logic_vector(15 downto 0);
        fifo_q1       : out std_logic_vector(15 downto 0);
        -- Beam (M3) to the second DMA, overflow of its FIFO
        bf_valid      : out std_logic;
        bf_i          : out std_logic_vector(15 downto 0);
        bf_q          : out std_logic_vector(15 downto 0);
        bf_ovf        : in  std_logic := '0';
        -- Events to the log: 2 channels
        evt_v         : out std_logic_vector(1 downto 0);
        evt_code      : out std_logic_vector(15 downto 0);
        evt_arg       : out std_logic_vector(31 downto 0);
        evt_ts        : out std_logic_vector(127 downto 0);
        s_axi_aclk    : in  std_logic;
        s_axi_aresetn : in  std_logic;
        s_axi_awaddr  : in  std_logic_vector(15 downto 0);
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
        s_axi_araddr  : in  std_logic_vector(15 downto 0);
        s_axi_arprot  : in  std_logic_vector(2 downto 0);
        s_axi_arvalid : in  std_logic;
        s_axi_arready : out std_logic;
        s_axi_rdata   : out std_logic_vector(31 downto 0);
        s_axi_rresp   : out std_logic_vector(1 downto 0);
        s_axi_rvalid  : out std_logic;
        s_axi_rready  : in  std_logic);
end entity;

architecture rtl of rx_bf is
    constant ID_VAL : std_logic_vector(31 downto 0) := x"52420100";
    constant K_IN   : natural := 320;            -- input parameters applied at t_open - K_IN
    constant ADVANCE : natural := K_IN + 24;      -- minimum advance of t_open over COUNTER when written
    constant LG     : natural := 41;             -- date of the x1 output = input date at cycle g0 - LG
    constant KD     : natural := 19;             -- index of the rx_decimator input = input date - KD
    constant R0     : natural := 2;              -- reset phase of the half-band stages (index mod 4)
    -- Delays (cycles) of the input parameters up to their stage: load of the beam weights,
    -- integer delay, filter phase, raw / corrected choice
    constant TP_W   : natural := 40;
    constant TP_D   : natural := 50;
    constant TP_P   : natural := 53;
    constant TP_S   : natural := 71;
    constant TP_N   : natural := 72;
    constant TY     : natural := 14;             -- corrected channels: y(n - 7) at the beam cycle
    constant TX     : natural := 32;             -- raw channels: x(n - 14) at the beam cycle

    -- Register indexes (offset / 4)
    constant R_ID        : natural := 16#00#;
    constant R_CTRL      : natural := 16#01#;
    constant R_STATUS    : natural := 16#02#;
    constant R_ADVANCE    : natural := 16#03#;
    constant R_OPEN_LO   : natural := 16#04#;
    constant R_OPEN_HI   : natural := 16#05#;
    constant R_DURATION  : natural := 16#06#;
    constant R_FLAGS     : natural := 16#07#;
    constant R_PUSH      : natural := 16#08#;
    -- 0x09 to 0x1F: read only (see value)
    constant R_CAL       : natural := 16#20#;    -- 0x20 to 0x23: CAL_W1, CAL_D1, CAL_W2, CAL_D2
    -- 0x40 to 0x7F: beam sets; 0x80 to 0x9F: equalizers; 0x2000 to 0x3FFF: snapshot

    -- Log codes, source 4 (bit 7 = error)
    constant C_MODE  : std_logic_vector(7 downto 0) := x"01";
    constant C_LATE  : std_logic_vector(7 downto 0) := x"81";
    constant C_FULL  : std_logic_vector(7 downto 0) := x"82";
    constant C_OVF   : std_logic_vector(7 downto 0) := x"83";
    constant C_BAD   : std_logic_vector(7 downto 0) := x"84";

    type nat3_t is array (0 to 3) of natural;
    constant GD_R   : nat3_t := (0, 2, 16, 0);   -- group delay of the decimation, per ratio
    constant DEC_R  : nat3_t := (1, 2, 4, 1);
    constant ADV_R  : nat3_t := (4, 2, 4, 4);    -- header armed ADV samples before t_open

    function inc_sat(v : unsigned(31 downto 0)) return unsigned is
    begin
        if v = x"FFFFFFFF" then
            return v;
        end if;
        return v + 1;
    end function;

    function bit_of(c : boolean) return std_logic is
    begin
        if c then
            return '1';
        end if;
        return '0';
    end function;

    -- AXI bridge (s_axi_aclk domain), the one of tx_wte with 16 address bits
    type axi_state_t is (A_IDLE, A_START, A_WAIT, A_RESPONSE);
    signal a_state     : axi_state_t := A_IDLE;
    signal req_t      : std_logic := '0';
    signal ack_s      : std_logic_vector(1 downto 0) := "00";
    signal req_adr    : std_logic_vector(13 downto 0) := (others => '0');
    signal req_dat    : std_logic_vector(31 downto 0) := (others => '0');
    signal req_wr    : std_logic := '0';
    signal timer  : natural range 0 to TIMEOUT_AXI := 0;
    signal awready_r, wready_r, arready_r, bvalid_r, rvalid_r : std_logic := '0';
    signal bresp_r, rresp_r : std_logic_vector(1 downto 0) := "00";
    signal rdata_r    : std_logic_vector(31 downto 0) := (others => '0');
    signal req_s      : std_logic_vector(2 downto 0) := (others => '0');
    signal req_seen     : std_logic := '0';
    signal ack_t      : std_logic := '0';
    signal resp_dat    : std_logic_vector(31 downto 0) := (others => '0');
    signal cmd_rd, cmd_wr, rd_g, rd_2 : std_logic := '0';
    type grp_t is array (0 to 3) of std_logic_vector(31 downto 0);
    signal rd_grp     : grp_t := (others => (others => '0'));
    signal rd_r, set_rd, eq_rd, snap_q, snap_q2 : std_logic_vector(31 downto 0) := (others => '0');
    attribute ASYNC_REG : string;
    attribute ASYNC_REG of ack_s, req_s : signal is "TRUE";
    attribute dont_touch : string;
    attribute dont_touch of req_adr, req_dat, req_wr, req_t : signal is "true";   -- names for the constraints
    attribute ram_style : string;
    attribute max_fanout : integer;

    -- Configuration
    signal mode, pattern             : std_logic := '0';
    type v2w_t is array (0 to 1) of std_logic_vector(31 downto 0);
    signal cal_w                  : v2w_t := (others => x"7FFF0000");
    signal cal_d                  : v2w_t := (others => (others => '0'));
    -- Beam sets: 16 x 4 words (RX1 weight, RX1 delay, RX2 weight, RX2 delay); three read
    -- copies: AXI read-back, weights, delays
    type set_t is array (0 to 15) of std_logic_vector(31 downto 0);
    type sets_t is array (0 to 3) of set_t;
    function sets_init return sets_t is
        variable j : sets_t;
    begin
        for k in 0 to 15 loop
            j(0)(k) := x"7FFF0000"; j(1)(k) := (others => '0');
            j(2)(k) := x"7FFF0000"; j(3)(k) := (others => '0');
        end loop;
        return j;
    end function;
    signal sets_o, sets_w, sets_d : sets_t := sets_init;
    signal jx_k                   : natural range 0 to 15 := 0;
    signal jx_d                   : std_logic_vector(31 downto 0) := (others => '0');
    signal jx_ww                  : std_logic_vector(3 downto 0) := (others => '0');
    -- Equalizers: 2 channels x 8 complex Q1.17 coefficients, identity at start-up
    type eqr_t is array (0 to 15) of coef_t;
    function eq_init return eqr_t is
        variable e : eqr_t := (others => (others => '0'));
    begin
        e(0) := to_signed(131071, COEF_W);
        e(8) := to_signed(131071, COEF_W);
        return e;
    end function;
    signal eq_i                   : eqr_t := eq_init;
    signal eq_q                   : eqr_t := (others => (others => '0'));
    signal eq_wk                  : natural range 0 to 15 := 0;
    signal eq_wd                  : coef_t := (others => '0');
    signal eq_wi, eq_wq           : std_logic := '0';

    -- Descriptor being prepared, and write (3 stages)
    signal p_open                 : unsigned(63 downto 0) := (others => '0');
    signal p_dur                  : unsigned(31 downto 0) := (others => '0');
    signal p_flags                : std_logic_vector(11 downto 0) := (others => '0');
    signal cnt_r                  : unsigned(63 downto 0) := (others => '0');
    signal psh_a, psh_b           : std_logic := '0';
    signal psh_lim                : unsigned(63 downto 0) := (others => '0');
    signal psh_ts                 : unsigned(63 downto 0) := (others => '0');
    signal psh_lt, psh_bad        : std_logic := '0';
    signal lt_hi, eq_hi, lt_lo    : std_logic := '0';
    signal bad_a, bad_p           : std_logic := '0';      -- bad_p: precomputed validity
    -- Queue: t_open (63:0), duration (95:64), flags (107:96), id (123:108)
    constant QW : natural := 124;
    type queue_t is array (0 to 15) of std_logic_vector(QW - 1 downto 0);
    signal fil                    : queue_t := (others => (others => '0'));
    attribute ram_style of fil : signal is "distributed";
    signal wp, rp_o, rp_i         : unsigned(4 downto 0) := (others => '0');   -- pointers modulo 32
    signal last_id                : unsigned(15 downto 0) := (others => '0');
    signal f_level                  : unsigned(4 downto 0) := (others => '0');
    signal f_full                : std_logic := '0';      -- f_level = 16, registered with it

    -- Counters and latched flags

    signal st_late, st_full, st_ovf, st_bad : std_logic := '0';
    signal flush_pend               : std_logic := '0';
    -- counters: increments requested by the core (0 to 2 per cycle), applied the next cycle; a
    -- counter stops at 2^32 - 4 at the earliest (saturation tested one cycle before)
    type inc_t is array (0 to 9) of natural range 0 to 2;
    signal inc_r                  : inc_t := (others => 0);
    signal clr_r, flush_r           : std_logic := '0';
    signal level_r                  : unsigned(4 downto 0) := (others => '0');
    type ctr_t is array (0 to 9) of unsigned(31 downto 0);
    signal ctr                    : ctr_t := (others => (others => '0'));
    signal full                  : std_logic_vector(0 to 9) := (others => '0');

    -- Input: t0 = sample x(n) in the input registers, d_in = its date
    signal t0                     : std_logic := '0';
    signal d_in                   : unsigned(63 downto 0) := (others => '0');
    type v2s_t is array (0 to 1) of sample_t;
    signal x_i, x_q               : v2s_t := (others => (others => '0'));
    -- Input parameters (set 6:3, rx_mask 2:1, raw_cal 0) and their delay line
    signal p_in                   : std_logic_vector(6 downto 0) := "0000111";
    type pline_t is array (1 to TP_N) of std_logic_vector(6 downto 0);
    signal pl                     : pline_t := (others => "0000111");
    -- Input head: switch date t_open - K_IN
    signal fc                     : unsigned(1 downto 0) := (others => '0');
    signal ie_q                   : std_logic_vector(QW - 1 downto 0) := (others => '0');
    signal ie_ok, ie_v            : std_logic := '0';
    signal ie_p                   : unsigned(4 downto 0) := (others => '0');
    signal ie_lo                  : signed(33 downto 0) := (others => '0');
    signal ie_sw                  : unsigned(63 downto 0) := (others => '0');
    signal ie_fl                  : std_logic_vector(11 downto 0) := (others => '0');
    signal ie_ge_hi, ie_eq_hi, ie_ge_lo, ie_c : std_logic := '0';

    -- Per-channel correction
    signal mc_i, mc_q             : v2s_t;
    signal mc_v0, mc_v1           : std_logic;
    type sr16_t is array (0 to 15) of sample_t;
    type v2sr_t is array (0 to 1) of sr16_t;
    signal sr_i, sr_q             : v2sr_t := (others => (others => (others => '0')));
    signal pc_i, pc_q             : v2s_t := (others => (others => '0'));
    signal mc_r, pc_ce            : std_logic := '0';
    type v2u6_t is array (0 to 1) of unsigned(5 downto 0);
    signal cal_p                  : v2u6_t := (others => (others => '0'));
    signal fc_i, fc_q             : v2s_t;
    signal fc_v0, fc_v1           : std_logic;
    signal eq_ad                  : unsigned(2 downto 0) := (others => '0');
    type v2c_t is array (0 to 1) of coef_t;
    signal eq_ci, eq_cq           : v2c_t := (others => (others => '0'));
    signal y_i, y_q               : v2s_t;
    signal y_v0, y_v1             : std_logic;

    -- Beam
    signal wb_i, wb_q             : v2s_t := (others => (others => '0'));
    signal wr_w                   : v2w_t := (others => (others => '0'));
    signal wr_m                   : std_logic_vector(0 to 1) := "11";
    signal jw_i, jd_i, jp_i       : unsigned(3 downto 0) := (others => '0');   -- set read (registered indexes)
    signal mb_i, mb_q             : v2s_t;
    signal mb_v0, mb_v1           : std_logic;
    type ring_t is array (0 to 255) of std_logic_vector(31 downto 0);
    signal ann0, ann1             : ring_t := (others => (others => '0'));
    attribute ram_style of ann0, ann1 : signal is "block";
    signal an_w                   : unsigned(7 downto 0) := (others => '0');
    signal an_ra                  : unsigned(7 downto 0) := (others => '0');
    type v2u8_t is array (0 to 1) of unsigned(7 downto 0);
    signal an_d                   : v2u8_t := (others => (others => '0'));
    signal an_ra0, an_ra1         : unsigned(7 downto 0) := (others => '0');
    signal an_wd0, an_wd1         : std_logic_vector(31 downto 0) := (others => '0');
    signal an_we, an_r1, an_r2     : std_logic := '0';
    signal an_q0, an_q1           : std_logic_vector(31 downto 0) := (others => '0');
    signal pb_ce                  : std_logic := '0';
    signal pb_i, pb_q             : v2s_t := (others => (others => '0'));
    signal pb_p                   : v2u6_t := (others => (others => '0'));
    signal ub_i, ub_q             : v2s_t;
    signal ub_v0, ub_v1           : std_logic;
    signal bm_i, bm_q             : sample_t := (others => '0');
    signal bm_v, ub_v             : std_logic := '0';
    signal ubs_i, ubs_q           : signed(16 downto 0) := (others => '0');
    -- Alignment of the channels on the beam
    type sl_t is array (natural range <>) of std_logic_vector(63 downto 0);
    signal yd                     : sl_t(0 to TY) := (others => (others => '0'));
    signal xd                     : sl_t(0 to TX) := (others => (others => '0'));

    -- Decimation
    signal dv_d                   : std_logic_vector(63 downto 0) := (others => '0');
    signal db_d                   : std_logic_vector(31 downto 0) := (others => '0');
    signal d_ce, d_rst            : std_logic := '0';
    signal dv0, dv1, dv2          : std_logic_vector(63 downto 0);
    signal db0, db1, db2          : std_logic_vector(31 downto 0);
    signal dv_v1, dv_v2, dv_ok    : std_logic;
    signal db_v1, db_v2, db_ok    : std_logic;

    -- Gate: g(k) = rx_decimator output delayed by k cycles; decision in g(5)
    signal g                      : std_logic_vector(1 to 5) := (others => '0');
    signal o_v0, o_v1, o_v2       : std_logic_vector(63 downto 0) := (others => '0');
    signal o_b0, o_b1, o_b2       : std_logic_vector(31 downto 0) := (others => '0');
    signal o_ok1, o_ok2           : std_logic := '0';
    signal dg                     : unsigned(63 downto 0) := (others => '0');
    signal dgh_m1                 : unsigned(31 downto 0) := (others => '0');   -- high half of dg - 1
    signal e_lo                   : unsigned(32 downto 0) := (others => '0');
    signal e_g                    : unsigned(63 downto 0) := (others => '0');
    -- Output head (precomputed at each 4-cycle frame)
    signal hq                     : std_logic_vector(QW - 1 downto 0) := (others => '0');
    signal h_ok, hd_v             : std_logic := '0';
    signal h_p                    : unsigned(4 downto 0) := (others => '0');
    signal h_arm_lo, h_open_lo, h_cl_lo, h_cc_lo, h_cl_s : signed(34 downto 0) := (others => '0');
    signal h_s1, h_s2, w_s1, w_s2 : std_logic := '0';                          -- x2, x4 ratio (head, window)
    signal k_open, k_arm, k_cl, w_kcc : signed(5 downto 0) := (others => '0');
    signal hq2                    : std_logic_vector(QW - 1 downto 0) := (others => '0');
    signal rp_oc                  : unsigned(4 downto 0) := (others => '0');
    signal pattern_g                 : std_logic := '0';
    signal set_r                  : grp_t := (others => (others => '0'));
    -- test pattern dates per ratio (g3), low half
    type em_t is array (0 to 2) of unsigned(31 downto 0);
    signal em                     : em_t := (others => (others => '0'));
    signal hd_arm, hd_open, hd_cl, hd_cc : unsigned(63 downto 0) := (others => '0');
    signal hd_q                   : std_logic_vector(QW - 1 downto 0) := (others => '0');
    -- Comparisons (g3), by halves then combined in g4
    -- comparisons of E (g3, by 16-bit quarters; g4, on 64 bits): 0 arming of the head, 1 opening
    -- of the head, 2 closing of the window, 3 closing of a continuous window
    type cq_t is array (0 to 3) of std_logic_vector(0 to 3);
    signal cq_gt, cq_eq           : cq_t := (others => (others => '0'));
    signal c_gt, c_eq             : std_logic_vector(0 to 3) := (others => '0');
    signal cmp_hv                 : std_logic := '0';
    -- decisions of g4, applied in g5
    signal dq_v, dq_open, dq_dat, dq_close, dq_free, dq_ret, dq_arm : std_logic := '0';
    -- candidate elements (g3): 0 current window, 1 head
    type ca_t is array (0 to 1) of std_logic_vector(63 downto 0);
    type cb_t is array (0 to 1) of std_logic_vector(31 downto 0);
    signal c_a                    : ca_t := (others => (others => '0'));
    signal c_b                    : cb_t := (others => (others => '0'));
    signal c_ok                   : std_logic_vector(0 to 1) := "00";
    signal h_cont                 : std_logic := '0';
    -- Current window
    signal w_act, w_cont          : std_logic := '0';
    signal w_mode, w_ratio        : std_logic_vector(1 downto 0) := "00";
    signal w_cl                   : unsigned(63 downto 0) := (others => '0');
    signal w_last                 : std_logic_vector(1 downto 0) := "00";
    signal armed                  : std_logic := '0';
    signal seq                    : unsigned(15 downto 0) := (others => '0');
    -- Header: 4 words to write before the first data of the window
    type hdr_t is array (0 to 3) of std_logic_vector(31 downto 0);
    signal hdr                    : hdr_t := (others => (others => '0'));   -- shifted at each word written
    signal hdr_n                  : unsigned(2 downto 0) := (others => '0');   -- remaining words
    signal hdr_b                  : std_logic := '0';                          -- also to the beam

    -- Output FIFOs: A (4 components, util_ad9361_adc_fifo), B (beam, second DMA)
    type fa_t is array (0 to 31) of std_logic_vector(63 downto 0);
    type fb_t is array (0 to 31) of std_logic_vector(31 downto 0);
    signal fa                     : fa_t := (others => (others => '0'));
    signal fb                     : fb_t := (others => (others => '0'));
    attribute ram_style of fa, fb : signal is "distributed";
    signal fa_wa, fa_ra, fb_wa, fb_ra : unsigned(4 downto 0) := (others => '0');
    signal fa_n, fb_n             : unsigned(5 downto 0) := (others => '0');
    signal da_we, db_we           : std_logic := '0';                         -- data decided in g4
    signal da_d                   : std_logic_vector(63 downto 0) := (others => '0');
    signal db_dd                  : std_logic_vector(31 downto 0) := (others => '0');
    signal out_v, outb_v          : std_logic := '0';
    signal out_d                  : std_logic_vector(63 downto 0) := (others => '0');
    signal outb_d                 : std_logic_vector(31 downto 0) := (others => '0');
    signal ovf_s, ovf2_p          : std_logic := '0';
    signal ovf_ar, ovf_br         : std_logic := '0';

    -- Snapshot: 8 192 beam samples of the first window opened after arming
    type snap_t is array (0 to 8191) of std_logic_vector(31 downto 0);
    signal snap                   : snap_t := (others => (others => '0'));
    attribute ram_style of snap : signal is "block";
    signal sn_arm, sn_act, sn_done : std_logic := '0';
    signal sn_n                   : unsigned(13 downto 0) := (others => '0');
    signal sn_we                  : std_logic := '0';
    signal sn_wa                  : unsigned(12 downto 0) := (others => '0');
    signal sn_wd                  : std_logic_vector(31 downto 0) := (others => '0');
    signal sn_t                   : unsigned(63 downto 0) := (others => '0');
    signal sn_id                  : std_logic_vector(15 downto 0) := (others => '0');

    -- Events
    signal ev_v                   : std_logic_vector(1 downto 0) := (others => '0');
    signal ev_code                : std_logic_vector(15 downto 0) := (others => '0');
    signal ev_arg                 : std_logic_vector(31 downto 0) := (others => '0');
    signal ev_ts                  : std_logic_vector(127 downto 0) := (others => '0');
    type erc_t is array (0 to 2) of std_logic_vector(7 downto 0);
    type era_t is array (0 to 2) of std_logic_vector(15 downto 0);
    signal erq_v                  : std_logic_vector(0 to 2) := (others => '0');   -- gate, overflows, write
    signal erq_c                  : erc_t := (others => (others => '0'));
    signal erq_a                  : era_t := (others => (others => '0'));
    signal id_p1                  : unsigned(15 downto 0) := to_unsigned(1, 16);

    attribute max_fanout of t0, cmd_wr, g, mc_r, pc_ce, pb_ce, d_ce, jx_k, jx_d, jx_ww, dq_v, dq_dat,
                            dq_open, dq_arm, rp_oc, wp, h_s1, h_s2, w_s1, w_s2, pattern_g, jw_i, jd_i, jp_i,
                            fc : signal is 16;
    attribute dont_touch of cmul0, cmul1, cpoly0, cpoly1, cegal0, cegal1, bmul0, bmul1, bpoly0, bpoly1,
                           decv, decb : label is "true";

    -- high half: carry (bits 34:32 of the low half, signed)
    function hi_k(t : unsigned(63 downto 0); lo : signed(34 downto 0)) return unsigned is
    begin
        return unsigned(signed(t(63 downto 32)) + resize(lo(34 downto 32), 32));
    end function;
begin
    ---------------------------------------------------------------------------------------------
    -- Outputs: transparent = ADI stream, combinational
    fifo_valid <= adc_valid when mode = '0' else out_v;
    fifo_i0    <= adc_i0 when mode = '0' else out_d(15 downto 0);
    fifo_q0    <= adc_q0 when mode = '0' else out_d(31 downto 16);
    fifo_i1    <= adc_i1 when mode = '0' else out_d(47 downto 32);
    fifo_q1    <= adc_q1 when mode = '0' else out_d(63 downto 48);
    bf_valid   <= outb_v;
    bf_i       <= outb_d(15 downto 0);
    bf_q       <= outb_d(31 downto 16);
    evt_v      <= ev_v;
    evt_code   <= ev_code;
    evt_arg    <= ev_arg;
    evt_ts     <= ev_ts;

    cmul0 : entity work.dsp_complex_mult
        port map (clk => l_clk, ce => t0, a_i => x_i(0), a_q => x_q(0),
                  w_i => signed(cal_w(0)(31 downto 16)), w_q => signed(cal_w(0)(15 downto 0)),
                  y_i => mc_i(0), y_q => mc_q(0), dout_valid => mc_v0);
    cmul1 : entity work.dsp_complex_mult
        port map (clk => l_clk, ce => t0, a_i => x_i(1), a_q => x_q(1),
                  w_i => signed(cal_w(1)(31 downto 16)), w_q => signed(cal_w(1)(15 downto 0)),
                  y_i => mc_i(1), y_q => mc_q(1), dout_valid => mc_v1);
    cpoly0 : entity work.dsp_polyphase_delay
        port map (clk => l_clk, ce => pc_ce, phase_sel => cal_p(0), d_i => pc_i(0), d_q => pc_q(0),
                  y_i => fc_i(0), y_q => fc_q(0), dout_valid => fc_v0);
    cpoly1 : entity work.dsp_polyphase_delay
        port map (clk => l_clk, ce => pc_ce, phase_sel => cal_p(1), d_i => pc_i(1), d_q => pc_q(1),
                  y_i => fc_i(1), y_q => fc_q(1), dout_valid => fc_v1);
    cegal0 : entity work.dsp_fir_equalizer
        port map (clk => l_clk, ce => fc_v0, c_we => '1', c_addr => eq_ad, c_i => eq_ci(0), c_q => eq_cq(0),
                  d_i => fc_i(0), d_q => fc_q(0), y_i => y_i(0), y_q => y_q(0), dout_valid => y_v0);
    cegal1 : entity work.dsp_fir_equalizer
        port map (clk => l_clk, ce => fc_v0, c_we => '1', c_addr => eq_ad, c_i => eq_ci(1), c_q => eq_cq(1),
                  d_i => fc_i(1), d_q => fc_q(1), y_i => y_i(1), y_q => y_q(1), dout_valid => y_v1);
    bmul0 : entity work.dsp_complex_mult
        port map (clk => l_clk, ce => y_v0, a_i => y_i(0), a_q => y_q(0), w_i => wb_i(0), w_q => wb_q(0),
                  y_i => mb_i(0), y_q => mb_q(0), dout_valid => mb_v0);
    bmul1 : entity work.dsp_complex_mult
        port map (clk => l_clk, ce => y_v0, a_i => y_i(1), a_q => y_q(1), w_i => wb_i(1), w_q => wb_q(1),
                  y_i => mb_i(1), y_q => mb_q(1), dout_valid => mb_v1);
    bpoly0 : entity work.dsp_polyphase_delay
        port map (clk => l_clk, ce => pb_ce, phase_sel => pb_p(0), d_i => pb_i(0), d_q => pb_q(0),
                  y_i => ub_i(0), y_q => ub_q(0), dout_valid => ub_v0);
    bpoly1 : entity work.dsp_polyphase_delay
        port map (clk => l_clk, ce => pb_ce, phase_sel => pb_p(1), d_i => pb_i(1), d_q => pb_q(1),
                  y_i => ub_i(1), y_q => ub_q(1), dout_valid => ub_v1);
    decv : entity work.rx_decimator
        generic map (NR => 4)
        port map (clk => l_clk, ce => d_ce, rst => d_rst, d => dv_d, y0 => dv0, y1 => dv1, y2 => dv2,
                  v1 => dv_v1, v2 => dv_v2, dout_valid => dv_ok);
    decb : entity work.rx_decimator
        generic map (NR => 2)
        port map (clk => l_clk, ce => d_ce, rst => d_rst, d => db_d, y0 => db0, y1 => db1, y2 => db2,
                  v1 => db_v1, v2 => db_v2, dout_valid => db_ok);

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
                            req_adr   <= s_axi_awaddr(15 downto 2);
                            req_dat   <= s_axi_wdata;
                            req_wr   <= '1';
                            a_state    <= A_START;
                        elsif s_axi_arvalid = '1' then
                            arready_r <= '1';
                            req_adr   <= s_axi_araddr(15 downto 2);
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
    memories : process (l_clk)
    begin
        if rising_edge(l_clk) then
            -- beam rings: write of date n, read of n - d the next cycle
            if an_we = '1' then
                ann0(to_integer(an_w)) <= an_wd0;
                ann1(to_integer(an_w)) <= an_wd1;
            end if;
            an_q0 <= ann0(to_integer(an_ra0));
            an_q1 <= ann1(to_integer(an_ra1));
            -- snapshot: written by the gate, read by the bridge
            if sn_we = '1' then
                snap(to_integer(sn_wa)) <= sn_wd;
            end if;
            snap_q <= snap(to_integer(unsigned(req_adr(12 downto 0))));
            snap_q2 <= snap_q;
        end if;
    end process;

    ---------------------------------------------------------------------------------------------
    -- Counters: 0 EVT_ACCEPTED, 1 EVT_DONE, 2 EVT_FLUSHED, 3 EVT_LATE, 4 EVT_FULL, 5 EVT_BAD, 6 OVF_FIFO,
    -- 7 OVF_DMA2, 8 ITEMS_A, 9 ITEMS_B (8 and 9 not saturated)
    counters : process (l_clk)
    begin
        if rising_edge(l_clk) then
            for k in 0 to 9 loop
                full(k) <= bit_of(ctr(k)(31 downto 2) = (31 downto 2 => '1') and k < 8);
                if clr_r = '1' then
                    ctr(k) <= (others => '0');
                elsif k = 2 and flush_r = '1' then
                    ctr(k) <= ctr(k) + resize(level_r, 32);
                elsif full(k) = '0' then
                    ctr(k) <= ctr(k) + inc_r(k);
                end if;
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------------------------
    -- Core, l_clk domain
    core : process (l_clk)
        variable adr     : natural;
        variable d       : std_logic_vector(31 downto 0);
        variable clr     : boolean;
        variable cmp4    : std_logic_vector(0 to 3);   -- arm =, arm >, open =, open > (head)
        variable x       : unsigned(15 downto 0);
        variable c_cl, c_cc : boolean;
        variable ok_r    : std_logic;
        variable dat     : boolean;
        variable opening   : boolean;
        variable free   : boolean;
        variable closed, delay : boolean;
        variable fl      : std_logic_vector(11 downto 0);
        variable r       : natural range 0 to 3;
        variable it_a    : std_logic_vector(63 downto 0);
        variable it_b    : std_logic_vector(31 downto 0);
        variable m       : std_logic_vector(1 downto 0);
        variable rp_inc  : boolean;
        variable a_push, a_pop, b_push, b_pop : boolean;
        variable a_d     : std_logic_vector(63 downto 0);
        variable b_d     : std_logic_vector(31 downto 0);
        variable ovf_a, ovf_b : boolean;
        variable inc_k   : inc_t;

        impure function value(k : natural) return std_logic_vector is
            variable v : std_logic_vector(31 downto 0) := (others => '0');
        begin
            case k is
                when 16#00# => v := ID_VAL;
                when 16#01# => v(0) := mode; v(1) := pattern;
                when 16#02# => v(0) := w_act; v(1) := bit_of(f_level = 0); v(2) := bit_of(f_level = 16);
                               v(3) := sn_done; v(4) := sn_arm or sn_act; v(5) := armed;
                               v(8) := st_late; v(9) := st_full; v(10) := st_ovf; v(11) := st_bad;
                when 16#03# => v := std_logic_vector(to_unsigned(ADVANCE, 32));
                when 16#04# => v := std_logic_vector(p_open(31 downto 0));
                when 16#05# => v := std_logic_vector(p_open(63 downto 32));
                when 16#06# => v := std_logic_vector(p_dur);
                when 16#07# => v(11 downto 0) := p_flags;
                when 16#09# => v(15 downto 0) := std_logic_vector(last_id);
                when 16#0A# => v := std_logic_vector(ctr(0));
                when 16#0B# => v := std_logic_vector(ctr(1));
                when 16#0C# => v := std_logic_vector(ctr(2));
                when 16#0D# => v := std_logic_vector(ctr(3));
                when 16#0E# => v := std_logic_vector(ctr(4));
                when 16#0F# => v := std_logic_vector(ctr(5));
                when 16#10# => v(4 downto 0) := std_logic_vector(f_level);
                when 16#11# => v := std_logic_vector(ctr(6));
                when 16#12# => v := std_logic_vector(ctr(7));
                when 16#13# => v := std_logic_vector(ctr(8));
                when 16#14# => v := std_logic_vector(ctr(9));
                when 16#15# => v := std_logic_vector(sn_t(31 downto 0));
                when 16#16# => v := std_logic_vector(sn_t(63 downto 32));
                when 16#17# => v(13 downto 0) := std_logic_vector(sn_n); v(31 downto 16) := sn_id;
                when 16#18# => v(1 downto 0) := w_last; v(3 downto 2) := w_ratio;
                               v(31 downto 16) := std_logic_vector(seq);
                when 16#20# => v := cal_w(0);
                when 16#21# => v(13 downto 0) := cal_d(0)(13 downto 0);
                when 16#22# => v := cal_w(1);
                when 16#23# => v(13 downto 0) := cal_d(1)(13 downto 0);
                when others => null;
            end case;
            return v;
        end function;
    begin
        if rising_edge(l_clk) then
            clr    := false;
            inc_k  := (others => 0);
            cnt_r  <= unsigned(counter);
            ev_v   <= (others => '0');

            -------------------------------------------------------------------------------------
            -- Bridge: a write is applied in the cycle of the request, a read in three stages
            req_s   <= req_s(1 downto 0) & req_t;
            cmd_rd <= '0';
            cmd_wr <= '0';
            rd_g   <= '0';
            rd_2   <= '0';
            psh_a   <= '0';
            eq_wi   <= '0';
            eq_wq   <= '0';
            if req_s(2) /= req_seen and cmd_rd = '0' and rd_g = '0' and rd_2 = '0' and cmd_wr = '0' then
                req_seen <= req_s(2);
                if req_wr = '1' then
                    cmd_wr <= '1';
                else
                    cmd_rd <= '1';
                end if;
            end if;
            if cmd_wr = '1' then
                adr := to_integer(unsigned(req_adr));
                d   := req_dat;
                ack_t <= req_seen;
                case adr is
                    when R_CTRL =>
                        mode <= d(0);
                        pattern <= d(1);
                        clr  := d(4) = '1';
                        if d(5) = '1' then
                            flush_pend <= '1';
                        end if;
                        if d(6) = '1' then
                            sn_arm  <= '1';
                            sn_done <= '0';
                        end if;
                    when R_OPEN_LO  => p_open(31 downto 0)  <= unsigned(d);
                    when R_OPEN_HI  => p_open(63 downto 32) <= unsigned(d);
                    when R_DURATION => p_dur <= unsigned(d);
                    when R_FLAGS    => p_flags <= d(11 downto 0);
                    when R_PUSH     =>
                        psh_a   <= '1';
                        psh_lim <= cnt_r + ADVANCE;
                        psh_ts  <= cnt_r;
                    when R_CAL to R_CAL + 3 =>
                        if adr mod 2 = 0 then
                            cal_w(adr / 2 mod 2) <= d;
                        else
                            cal_d(adr / 2 mod 2) <= d;
                        end if;
                    when 16#40# to 16#7F# =>
                        jx_k <= (adr / 4) mod 16;
                        jx_d <= d;
                    when 16#80# to 16#9F# =>
                        eq_wk <= (adr - 16#80#) / 2;
                        eq_wd <= signed(d(17 downto 0));
                        eq_wi <= bit_of(adr mod 2 = 0);
                        eq_wq <= bit_of(adr mod 2 = 1);
                    when others => null;
                end case;
            end if;
            if eq_wi = '1' then
                eq_i(eq_wk) <= eq_wd;
            end if;
            if eq_wq = '1' then
                eq_q(eq_wk) <= eq_wd;
            end if;
            for w in 0 to 3 loop
                if jx_ww(w) = '1' then
                    sets_o(w)(jx_k) <= jx_d;
                    sets_w(w)(jx_k) <= jx_d;
                    sets_d(w)(jx_k) <= jx_d;
                end if;
            end loop;
            jx_ww <= (others => '0');
            if cmd_wr = '1' and req_adr(13 downto 6) = "00000001" then
                jx_ww(to_integer(unsigned(req_adr(1 downto 0)))) <= '1';
            end if;
            for k in 0 to 1 loop
                cal_p(k) <= unsigned(cal_d(k)(13 downto 8));
            end loop;
            -- read groups (req_adr stable during the transaction)
            for gr in 0 to 3 loop
                rd_grp(gr) <= value(gr * 16 + to_integer(unsigned(req_adr(3 downto 0))));
            end loop;
            for w in 0 to 3 loop
                set_r(w) <= sets_o(w)(to_integer(unsigned(req_adr(5 downto 2))));
            end loop;
            set_rd <= set_r(to_integer(unsigned(req_adr(1 downto 0))));
            if req_adr(0) = '0' then
                eq_rd <= std_logic_vector(resize(eq_i(to_integer(unsigned(req_adr(4 downto 1)))), 32));
            else
                eq_rd <= std_logic_vector(resize(eq_q(to_integer(unsigned(req_adr(4 downto 1)))), 32));
            end if;
            if cmd_rd = '1' then
                rd_g <= '1';
            end if;
            if rd_g = '1' then
                if req_adr(13) = '1' then
                    rd_r <= snap_q2;
                elsif req_adr(12 downto 6) = "0000000" then
                    rd_r <= rd_grp(to_integer(unsigned(req_adr(5 downto 4))));
                elsif req_adr(12 downto 6) = "0000001" then
                    rd_r <= set_rd;
                elsif req_adr(12 downto 5) = "00000100" then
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
            -- Write of a descriptor: stage A, comparisons by halves and validity; stage B,
            -- decision
            psh_b <= psh_a;
            if psh_a = '1' then
                lt_hi <= bit_of(p_open(63 downto 32) < psh_lim(63 downto 32));
                eq_hi <= bit_of(p_open(63 downto 32) = psh_lim(63 downto 32));
                lt_lo <= bit_of(p_open(31 downto 0) < psh_lim(31 downto 0));
                bad_a <= bad_p;
            end if;
            -- validity of the descriptor being prepared, recomputed every cycle: FLAGS, T_OPEN and
            -- DURATION are written by requests earlier than the PUSH one (several cycles before)
            r := to_integer(unsigned(p_flags(3 downto 2)));
            bad_p <= '0';
            if p_flags(1 downto 0) = "00" or p_flags(3 downto 2) = "11" then
                bad_p <= '1';                                   -- invalid mode or ratio
            elsif (r = 1 and (p_open(0) = '1' or p_dur(0) = '1')) or
                  (r = 2 and (p_open(1 downto 0) /= "00" or p_dur(1 downto 0) /= "00")) then
                bad_p <= '1';                                   -- t_open or duration not multiples
            elsif p_dur /= 0 and p_dur < 4 * DEC_R(r) then
                bad_p <= '1';                                   -- fewer than 4 output samples
            end if;

            -------------------------------------------------------------------------------------
            -- Input: x(n) and its date; delay line of the input parameters
            t0 <= adc_valid;
            if adc_valid = '1' then
                x_i(0) <= signed(adc_i0); x_q(0) <= signed(adc_q0);
                x_i(1) <= signed(adc_i1); x_q(1) <= signed(adc_q1);
                d_in   <= cnt_r;                       -- registered COUNTER: same value in the adc_valid cycle
            end if;
            pl <= p_in & pl(1 to TP_N - 1);

            -- Input head, recomputed at each 4-cycle frame: t_sw = t_open - K_IN
            fc <= fc + 1;
            case fc is
                when "00" =>
                    ie_q  <= fil(to_integer(rp_i(3 downto 0)));
                    ie_p  <= rp_i;
                    ie_ok <= bit_of(rp_i /= wp);
                when "01" =>
                    ie_lo <= signed(resize(unsigned(ie_q(31 downto 0)), 34)) - K_IN;
                when "10" =>
                    ie_sw(31 downto 0)  <= unsigned(ie_lo(31 downto 0));
                    ie_sw(63 downto 32) <= unsigned(signed(ie_q(63 downto 32)) + resize(ie_lo(33 downto 32), 32));
                    ie_fl <= ie_q(107 downto 96);
                when others =>
                    ie_v <= ie_ok and bit_of(ie_p = rp_i);
            end case;
            -- parameter switch: d_in >= t_sw, compared in t0, applied the next cycle
            ie_c <= '0';
            if t0 = '1' and ie_v = '1' then
                ie_ge_hi <= bit_of(d_in(63 downto 32) > ie_sw(63 downto 32));
                ie_eq_hi <= bit_of(d_in(63 downto 32) = ie_sw(63 downto 32));
                ie_ge_lo <= bit_of(d_in(31 downto 0) >= ie_sw(31 downto 0));
                ie_c     <= '1';
            end if;
            if ie_c = '1' and ie_v = '1' and (ie_ge_hi = '1' or (ie_eq_hi = '1' and ie_ge_lo = '1')) then
                p_in <= ie_fl(11 downto 8) & ie_fl(6 downto 5) & ie_fl(4);
                rp_i <= rp_i + 1;
                ie_v <= '0';
            end if;

            -------------------------------------------------------------------------------------
            -- Correction: weight (cmul), integer delay (shift register), polyphase, equalizer
            mc_r <= mc_v0;
            if mc_v0 = '1' then
                for k in 0 to 1 loop
                    sr_i(k) <= mc_i(k) & sr_i(k)(0 to 14);
                    sr_q(k) <= mc_q(k) & sr_q(k)(0 to 14);
                end loop;
            end if;
            pc_ce <= mc_r;
            if mc_r = '1' then
                for k in 0 to 1 loop
                    pc_i(k) <= sr_i(k)(to_integer(unsigned(cal_d(k)(3 downto 0))));
                    pc_q(k) <= sr_q(k)(to_integer(unsigned(cal_d(k)(3 downto 0))));
                end loop;
            end if;
            if fc_v0 = '1' then
                eq_ad <= eq_ad + 1;
            end if;
            for k in 0 to 1 loop
                eq_ci(k) <= eq_i(8 * k + to_integer(eq_ad));
                eq_cq(k) <= eq_q(8 * k + to_integer(eq_ad));
            end loop;

            -------------------------------------------------------------------------------------
            -- Beam: weight of the set (masked channel: 0), ring, polyphase, half-sum
            jw_i <= unsigned(pl(TP_W - 2)(6 downto 3));
            jd_i <= unsigned(pl(TP_D - 1)(6 downto 3));
            jp_i <= unsigned(pl(TP_P - 1)(6 downto 3));
            for k in 0 to 1 loop
                wr_w(k) <= sets_w(2 * k)(to_integer(jw_i));
                wr_m(k) <= pl(TP_W - 1)(1 + k);
                if wr_m(k) = '1' then
                    wb_i(k) <= signed(wr_w(k)(31 downto 16));
                    wb_q(k) <= signed(wr_w(k)(15 downto 0));
                else
                    wb_i(k) <= (others => '0');
                    wb_q(k) <= (others => '0');
                end if;
                an_d(k)  <= unsigned(sets_d(2 * k + 1)(to_integer(jd_i))(7 downto 0));
                pb_p(k)  <= unsigned(sets_d(2 * k + 1)(to_integer(jp_i))(13 downto 8));
            end loop;
            an_we <= mb_v0;
            an_wd0 <= std_logic_vector(mb_i(0)) & std_logic_vector(mb_q(0));
            an_wd1 <= std_logic_vector(mb_i(1)) & std_logic_vector(mb_q(1));
            an_r1 <= an_we;
            an_r2 <= an_r1;
            if an_we = '1' then
                an_ra0 <= an_w - an_d(0);
                an_ra1 <= an_w - an_d(1);
                an_w   <= an_w + 1;
            end if;
            pb_ce <= an_r2;
            if an_r2 = '1' then
                pb_i(0) <= signed(an_q0(31 downto 16)); pb_q(0) <= signed(an_q0(15 downto 0));
                pb_i(1) <= signed(an_q1(31 downto 16)); pb_q(1) <= signed(an_q1(15 downto 0));
            end if;
            -- half-sum over two cycles: (a + b + 1) then shift, i.e. half_sum(a, b)
            ub_v <= ub_v0;
            if ub_v0 = '1' then
                ubs_i <= resize(ub_i(0), 17) + resize(ub_i(1), 17) + 1;
                ubs_q <= resize(ub_q(0), 17) + resize(ub_q(1), 17) + 1;
            end if;
            bm_v <= ub_v;
            if ub_v = '1' then
                bm_i <= ubs_i(16 downto 1);
                bm_q <= ubs_q(16 downto 1);
            end if;
            -- channels aligned on the beam
            if y_v0 = '1' then
                yd(0) <= std_logic_vector(y_q(1)) & std_logic_vector(y_i(1)) & std_logic_vector(y_q(0))
                         & std_logic_vector(y_i(0));
                yd(1 to TY) <= yd(0 to TY - 1);
            end if;
            if t0 = '1' then
                xd(0) <= std_logic_vector(x_q(1)) & std_logic_vector(x_i(1)) & std_logic_vector(x_q(0))
                         & std_logic_vector(x_i(0));
                xd(1 to TX) <= xd(0 to TX - 1);
            end if;

            -------------------------------------------------------------------------------------
            -- Decimation input: raw or corrected channels, beam; phase aligned on the index
            d_ce <= bm_v;
            if bm_v = '1' then
                if pl(TP_S)(0) = '1' then
                    dv_d <= yd(TY);
                else
                    dv_d <= xd(TX);
                end if;
                db_d  <= std_logic_vector(bm_q) & std_logic_vector(bm_i);
                d_rst <= bit_of((d_in(1 downto 0) - to_unsigned(KD mod 4, 2)) = to_unsigned(R0, 2));
            end if;

            -------------------------------------------------------------------------------------
            -- Output head, recomputed at each frame: gate dates (E) of arming, opening,
            -- closing (finite window) and closing of the current window if it is continuous
            rp_oc <= rp_o;
            case fc is
                when "00" =>
                    hq   <= fil(to_integer(rp_oc(3 downto 0)));
                    h_p  <= rp_oc;
                    h_ok <= bit_of(rp_oc /= wp);
                when "01" =>
                    -- constants of the head's ratio, sum t_open + duration
                    r := to_integer(unsigned(hq(99 downto 98)));
                    k_open <= to_signed(GD_R(r), 6);
                    k_arm  <= to_signed(GD_R(r) - ADV_R(r), 6);
                    k_cl   <= to_signed(GD_R(r) - DEC_R(r), 6);
                    h_cl_s <= signed(resize(unsigned(hq(31 downto 0)), 35)) + signed(resize(unsigned(hq(95 downto 64)), 35));
                    hq2    <= hq;
                when "10" =>
                    h_open_lo <= signed(resize(unsigned(hq2(31 downto 0)), 35)) + resize(k_open, 35);
                    h_arm_lo  <= signed(resize(unsigned(hq2(31 downto 0)), 35)) + resize(k_arm, 35);
                    h_cl_lo   <= h_cl_s + resize(k_cl, 35);
                    h_cc_lo   <= signed(resize(unsigned(hq2(31 downto 0)), 35)) + resize(w_kcc, 35);
                when others =>
                    -- high halves, head ready (all its dates change in the same cycle as hd_v)
                    hd_open <= hi_k(unsigned(hq2(63 downto 0)), h_open_lo) & unsigned(h_open_lo(31 downto 0));
                    hd_arm  <= hi_k(unsigned(hq2(63 downto 0)), h_arm_lo) & unsigned(h_arm_lo(31 downto 0));
                    hd_cc   <= hi_k(unsigned(hq2(63 downto 0)), h_cc_lo) & unsigned(h_cc_lo(31 downto 0));
                    hd_cl   <= hi_k(unsigned(hq2(63 downto 0)), h_cl_lo) & unsigned(h_cl_lo(31 downto 0));
                    hd_q    <= hq2;
                    h_s1    <= bit_of(hq2(99 downto 98) = "01");
                    h_s2    <= bit_of(hq2(99 downto 98) = "10");
                    hd_v    <= h_ok and bit_of(h_p = rp_o);
            end case;

            -------------------------------------------------------------------------------------
            -- Gate. g0 = rx_decimator output: samples and input date; g1, g2: date E of the
            -- x1 output; g3: comparisons by quarters, candidate elements; g4: 64-bit comparisons;
            -- g5: decisions; g6: effects
            g <= dv_ok & g(1 to 4);
            -- rx_decimator outputs: stable for 4 cycles, copied without validation (ready from g1 to g4)
            o_v0 <= dv0; o_v1 <= dv1; o_v2 <= dv2;
            o_b0 <= db0; o_b1 <= db1; o_b2 <= db2;
            o_ok1 <= dv_v1; o_ok2 <= dv_v2;
            if dv_ok = '1' then
                dg <= d_in;
            end if;
            if g(1) = '1' then
                e_lo   <= ('0' & dg(31 downto 0)) - LG;
                dgh_m1 <= dg(63 downto 32) - 1;         -- borrow of e_lo applied in g2 by selection
            end if;
            pattern_g <= pattern;
            if g(2) = '1' then
                if e_lo(32) = '1' then
                    e_g <= dgh_m1 & e_lo(31 downto 0);
                else
                    e_g <= dg(63 downto 32) & e_lo(31 downto 0);
                end if;
                for k in 0 to 2 loop
                    em(k) <= e_lo(31 downto 0) - GD_R(k);
                end loop;
            end if;
            if g(3) = '1' then
                -- 0: arming of the head, 1: opening of the head, 2: closing of the window,
                -- 3: closing of a continuous window
                -- comparisons by 16-bit quarters (greater, equal), combined in g4
                for q in 0 to 3 loop
                    for i in 0 to 3 loop
                        case i is
                            when 0      => x := hd_arm(16 * q + 15 downto 16 * q);
                            when 1      => x := hd_open(16 * q + 15 downto 16 * q);
                            when 2      => x := w_cl(16 * q + 15 downto 16 * q);
                            when others => x := hd_cc(16 * q + 15 downto 16 * q);
                        end case;
                        cq_gt(i)(q) <= bit_of(e_g(16 * q + 15 downto 16 * q) > x);
                        cq_eq(i)(q) <= bit_of(e_g(16 * q + 15 downto 16 * q) = x);
                    end loop;
                end loop;
                cmp_hv <= hd_v;
                -- candidate elements of the current window and of the head (ratio, test pattern), precomputed
                for c in 0 to 1 loop
                    if (c = 0 and w_s1 = '1') or (c = 1 and h_s1 = '1') then
                        it_a := o_v1; it_b := o_b1; ok_r := o_ok1; r := 1;
                    elsif (c = 0 and w_s2 = '1') or (c = 1 and h_s2 = '1') then
                        it_a := o_v2; it_b := o_b2; ok_r := o_ok2; r := 2;
                    else
                        it_a := o_v0; it_b := o_b0; ok_r := '1'; r := 0;
                    end if;
                    if pattern_g = '1' then
                        it_b  := std_logic_vector(em(r));
                        it_a  := it_b & it_b;
                    end if;
                    c_a(c)  <= it_a;
                    c_b(c)  <= it_b;
                    c_ok(c) <= ok_r;
                end loop;
                h_cont <= bit_of(unsigned(hd_q(95 downto 64)) = 0);
            end if;

            -- g4: 64-bit comparisons, from the quarters (strictly greater, equal)
            if g(4) = '1' then
                for i in 0 to 3 loop
                    c_gt(i) <= cq_gt(i)(3) or (cq_eq(i)(3) and (cq_gt(i)(2) or (cq_eq(i)(2) and
                               (cq_gt(i)(1) or (cq_eq(i)(1) and cq_gt(i)(0))))));
                    c_eq(i) <= cq_eq(i)(3) and cq_eq(i)(2) and cq_eq(i)(1) and cq_eq(i)(0);
                end loop;
            end if;

            -- g5: decisions (opening, data, closing, late removal, header arming)
            dq_v <= '0';
            if g(5) = '1' and flush_pend = '0' then
                cmp4(0) := c_eq(0);                       -- arming: date reached
                cmp4(1) := c_gt(0);                       --         passed
                cmp4(2) := c_eq(1);                       -- opening: date reached
                cmp4(3) := c_gt(1);                       --          passed
                c_cl := c_gt(2) = '1' or c_eq(2) = '1';
                c_cc := c_gt(3) = '1' or c_eq(3) = '1';
                -- opening: head armed, opening date reached on a sample of its ratio
                opening := cmp_hv = '1' and hd_v = '1' and armed = '1' and cmp4(2) = '1' and c_ok(1) = '1';
                dat   := opening or (w_act = '1' and c_ok(0) = '1');
                -- closing after the last data
                closed := not opening and w_act = '1' and c_ok(0) = '1' and
                         ((c_cl and w_cont = '0') or (w_cont = '1' and cmp_hv = '1' and hd_v = '1' and c_cc));
                free := (w_act = '0' and not opening) or closed;
                delay := not opening and cmp_hv = '1' and hd_v = '1' and
                          ((armed = '0' and cmp4(1) = '1') or (armed = '1' and cmp4(3) = '1'));
                dq_v     <= '1';
                dq_open <= bit_of(opening);
                dq_dat   <= bit_of(dat);
                dq_close <= bit_of(closed);
                dq_free <= bit_of(free);
                dq_ret   <= bit_of(delay);
                dq_arm   <= bit_of(not opening and not delay and cmp_hv = '1' and hd_v = '1' and armed = '0'
                                   and cmp4(0) = '1' and free);
            end if;

            -- g6: effects of the decisions (state visible before the comparisons of the next pass, in g3)
            da_we <= '0';
            db_we <= '0';
            sn_we <= '0';
            erq_v <= (others => '0');
            rp_inc := false;
            if dq_v = '1' then
                if dq_open = '1' then
                    fl := hd_q(107 downto 96);
                    m  := fl(1 downto 0);
                    it_a := c_a(1); it_b := c_b(1);
                    w_act   <= '1';
                    w_cont  <= h_cont;
                    w_mode  <= m;
                    w_ratio <= fl(3 downto 2);
                    w_s1    <= bit_of(fl(3 downto 2) = "01");
                    w_s2    <= bit_of(fl(3 downto 2) = "10");
                    w_kcc   <= to_signed(GD_R(to_integer(unsigned(fl(3 downto 2)))) - DEC_R(to_integer(unsigned(fl(3 downto 2)))), 6);
                    w_cl    <= hd_cl;
                    w_last  <= m;
                    armed   <= '0';
                    hd_v    <= '0';
                    rp_inc  := true;
                    inc_k(1) := inc_k(1) + 1;
                    seq     <= seq + 1;
                    if m /= w_last then
                        ev_v(0) <= '1';
                        ev_code(7 downto 0) <= C_MODE;
                        ev_arg(15 downto 0) <= x"00" & "00" & fl(3 downto 2) & "00" & m;
                        ev_ts(63 downto 0)  <= hd_q(63 downto 0);
                    end if;
                    if sn_arm = '1' then
                        sn_arm <= '0';
                        sn_act <= '1';
                        sn_t   <= unsigned(hd_q(63 downto 0));
                        sn_id  <= hd_q(123 downto 108);
                    end if;
                else
                    m := w_mode;
                    it_a := c_a(0); it_b := c_b(0);
                end if;
                if dq_dat = '1' then
                    if m = "01" then
                        da_d <= x"00000000" & it_b;
                    else
                        da_d <= it_a;
                    end if;
                    db_dd <= it_b;
                    da_we <= '1';
                    db_we <= bit_of(m = "11");
                    sn_wd <= it_b(15 downto 0) & it_b(31 downto 16);       -- I on 31:16, Q on 15:0
                    if dq_open = '1' and sn_arm = '1' then
                        sn_we <= '1';
                        sn_wa <= (others => '0');
                        sn_n  <= to_unsigned(1, 14);
                    elsif sn_act = '1' then
                        sn_we <= '1';
                        sn_wa <= sn_n(12 downto 0);
                        sn_n  <= sn_n + 1;
                        if sn_n = 8191 then
                            sn_act  <= '0';
                            sn_done <= '1';
                        end if;
                    end if;
                end if;
                if dq_close = '1' then
                    w_act <= '0';
                end if;
                if dq_free = '1' and sn_act = '1' and dq_open = '0' then
                    sn_act  <= '0';
                    sn_done <= '1';
                end if;
                -- head: late removal, header arming
                if dq_ret = '1' then
                    rp_inc := true;
                    hd_v   <= '0';
                    armed  <= '0';
                    hdr_n  <= (others => '0');
                    inc_k(3) := inc_k(3) + 1;
                    inc_k(2) := inc_k(2) + 1;
                    st_late <= '1';
                    erq_v(0) <= '1';
                    erq_c(0) <= C_LATE;
                    erq_a(0) <= hd_q(123 downto 108);
                elsif dq_arm = '1' then
                    fl := hd_q(107 downto 96);
                    armed  <= '1';
                    hdr(0) <= x"5257" & hd_q(123 downto 108);
                    hdr(1) <= std_logic_vector(seq) & "000" & pattern & fl(11 downto 8) & h_cont & fl(6 downto 0);
                    hdr(2) <= hd_q(31 downto 0);
                    hdr(3) <= hd_q(63 downto 32);
                    hdr_n  <= to_unsigned(4, 3);
                    hdr_b  <= bit_of(fl(1 downto 0) = "11");
                end if;
            end if;

            -------------------------------------------------------------------------------------
            -- Output FIFO: one write per cycle (decided data, otherwise header word), one read
            -- per adc_valid
            a_push := false; b_push := false;
            a_pop  := false; b_pop  := false;
            ovf_a  := false; ovf_b  := false;
            if da_we = '1' then
                a_push := true; a_d := da_d;
                b_push := db_we = '1'; b_d := db_dd;
            elsif hdr_n /= 0 then
                a_d := hdr(0) & hdr(0);
                -- components: I0 = bits 15:0, Q0 = 31:16, I1 = 47:32, Q1 = 63:48
                a_push := true;
                b_push := hdr_b = '1'; b_d := hdr(0);
                hdr(0 to 2) <= hdr(1 to 3);
                hdr_n <= hdr_n - 1;
            end if;
            if a_push then
                if fa_n = 32 then
                    ovf_a := true;
                else
                    fa(to_integer(fa_wa)) <= a_d;
                    fa_wa <= fa_wa + 1;
                end if;
            end if;
            if b_push then
                if fb_n = 32 then
                    ovf_b := true;
                else
                    fb(to_integer(fb_wa)) <= b_d;
                    fb_wa <= fb_wa + 1;
                end if;
            end if;
            out_v  <= '0';
            outb_v <= '0';
            if adc_valid = '1' and fa_n /= 0 then
                a_pop := true;
                out_v <= '1';
                out_d <= fa(to_integer(fa_ra));
                fa_ra <= fa_ra + 1;
                inc_k(8) := 1;
            end if;
            if adc_valid = '1' and fb_n /= 0 then
                b_pop := true;
                outb_v <= '1';
                outb_d <= fb(to_integer(fb_ra));
                fb_ra <= fb_ra + 1;
                inc_k(9) := 1;
            end if;
            if a_push and not ovf_a and not a_pop then
                fa_n <= fa_n + 1;
            elsif a_pop and not (a_push and not ovf_a) then
                fa_n <= fa_n - 1;
            end if;
            if b_push and not ovf_b and not b_pop then
                fb_n <= fb_n + 1;
            elsif b_pop and not (b_push and not ovf_b) then
                fb_n <= fb_n - 1;
            end if;
            -- overflows: of our FIFOs, and of the second DMA's FIFO (edge of bf_ovf)
            ovf2_p <= bf_ovf;
            if ovf_a or ovf_b then
                inc_k(6) := inc_k(6) + 1;
                st_ovf <= '1';
            end if;
            if bf_ovf = '1' and ovf2_p = '0' then
                inc_k(7) := inc_k(7) + 1;
                st_ovf <= '1';
            end if;
            ovf_ar <= bit_of(ovf_a);
            ovf_br <= bit_of(ovf_b);
            if (ovf_ar = '1' or ovf_br = '1') and ovf_s = '0' then
                erq_v(1) <= '1';
                erq_c(1) <= C_OVF;
                erq_a(1) <= x"000" & '0' & '0' & ovf_br & ovf_ar;
            elsif bf_ovf = '1' and ovf2_p = '0' then
                erq_v(1) <= '1';
                erq_c(1) <= C_OVF;
                erq_a(1) <= x"0004";
            end if;
            -- at most one OVF entry per window
            if ovf_ar = '1' or ovf_br = '1' then
                ovf_s <= '1';
            end if;
            if g(4) = '1' and armed = '1' then
                ovf_s <= '0';
            end if;

            -------------------------------------------------------------------------------------
            -- Write of a descriptor, stage B: decision (queue full, invalid, late)
            if psh_b = '1' then
                if f_full = '1' then
                    inc_k(4) := inc_k(4) + 1;
                    st_full <= '1';
                    erq_v(2) <= '1'; erq_c(2) <= C_FULL; erq_a(2) <= (others => '0');
                elsif bad_a = '1' then
                    inc_k(5) := inc_k(5) + 1;
                    st_bad <= '1';
                    erq_v(2) <= '1'; erq_c(2) <= C_BAD; erq_a(2) <= x"0" & p_flags;
                elsif lt_hi = '1' or (eq_hi = '1' and lt_lo = '1') then
                    inc_k(3) := inc_k(3) + 1;
                    st_late <= '1';
                    erq_v(2) <= '1'; erq_c(2) <= C_LATE; erq_a(2) <= std_logic_vector(id_p1);
                else
                    fil(to_integer(wp(3 downto 0))) <= std_logic_vector(id_p1) & p_flags
                                                        & std_logic_vector(p_dur) & std_logic_vector(p_open);
                    wp      <= wp + 1;
                    last_id <= id_p1;
                    inc_k(0) := inc_k(0) + 1;
                end if;
            end if;
            -- errors: one request per source (gate, overflows, write), registered, then one entry
            -- per cycle at most, in this priority order (a collision loses the lowest priority)
            for k in 2 downto 0 loop
                if erq_v(k) = '1' then
                    ev_v(1) <= '1';
                    ev_code(15 downto 8) <= erq_c(k);
                    ev_arg(31 downto 16) <= erq_a(k);
                    ev_ts(127 downto 64) <= std_logic_vector(cnt_r);
                end if;
            end loop;


            -- output pointer; the input pointer does not stay behind
            if rp_inc then
                rp_o <= rp_o + 1;
                if rp_i = rp_o then
                    rp_i <= rp_o + 1;
                    ie_v <= '0';
                end if;
            end if;
            f_level   <= wp - rp_o;
            f_full <= bit_of(wp - rp_o = 16);
            id_p1 <= last_id + 1;

            -- Flush: queue, current window, pending header
            flush_r <= '0';
            level_r <= f_level;
            if flush_pend = '1' then
                flush_pend <= '0';
                flush_r    <= '1';
                rp_o   <= wp;
                rp_i   <= wp;
                hd_v   <= '0';
                ie_v   <= '0';
                w_act  <= '0';
                armed  <= '0';
                hdr_n  <= (others => '0');
                if sn_act = '1' then
                    sn_act  <= '0';
                    sn_done <= '1';
                end if;
            end if;

            if clr then
                st_late <= '0'; st_full <= '0'; st_ovf <= '0'; st_bad <= '0';
            end if;
            clr_r <= bit_of(clr);
            inc_r <= inc_k;
        end if;
    end process;
end architecture;
