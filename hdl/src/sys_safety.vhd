-- Safety block: forces the 8 RF outputs to their safe level, without depending on l_clk. AXI-Lite clock
-- domain. Causes: loss of l_clk (activity detector), interlock ilk_ok = 0, emergency stop estop_n = 0,
-- manual forcing; HPA watchdog for the outputs of HPA_MASK. Causes stay latched until the PS clears them,
-- and only once they have gone. The gate is combinational, after the last l_clk register of the WTE.
-- Reports the cut to the WTE (safe_out) and its events through toggle bits (safe_evt_t: ILK, ESTOP,
-- HPA_WDG, LCLK), which the WTE timestamps and logs.
-- Interlock and emergency stop are filtered: an input at stop forces the RF outputs at once, but the
-- latched cause, safe_out (WTE cut) and the logged event are only set after IN_FILTER continuous AXI
-- cycles at stop (1 ms at start-up; 0: no filter). A short break of a wire only lowers the outputs while
-- it lasts, without flushing the WTE queue or putting the node in SAFE. ID 0x53460101.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity sys_safety is
    generic (
        LCLK_TIMEOUT : positive := 500;                   -- AXI cycles without l_clk activity: loss
        HPA_INIT     : natural  := 100_000_000;           -- HPA_TIMEOUT at start-up, in AXI cycles (1 s)
        FILTER_INIT  : natural  := 100_000);              -- IN_FILTER at start-up, in AXI cycles (1 ms)
    port (
        l_clk         : in  std_logic;
        rf_in         : in  std_logic_vector(7 downto 0);   -- RF outputs of the WTE (l_clk registers)
        rf_out        : out std_logic_vector(7 downto 0);   -- to the pins
        ilk_ok        : in  std_logic;
        estop_n       : in  std_logic;
        gpi_spare     : in  std_logic;
        evt_in        : in  std_logic_vector(8 downto 0);   -- read-back of the Pmod loop (JD: 7:0)
        safe_out      : out std_logic;
        safe_evt_t    : out std_logic_vector(3 downto 0);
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

architecture rtl of sys_safety is
    constant ID_VAL   : std_logic_vector(31 downto 0) := x"53460101";
    constant KEY_ARM1 : std_logic_vector(31 downto 0) := x"41524D31";   -- "ARM1"
    constant KEY_ARM2 : std_logic_vector(31 downto 0) := x"41524D32";   -- "ARM2"

    -- Register indexes (offset / 4)
    constant R_ID         : natural := 16#00#;
    constant R_SAFE_LEVEL : natural := 16#01#;
    constant R_FORCE      : natural := 16#02#;
    constant R_STATUS     : natural := 16#03#;
    constant R_CLEAR      : natural := 16#04#;
    constant R_CTRL       : natural := 16#05#;
    constant R_HPA_KICK   : natural := 16#06#;
    constant R_HPA_TO     : natural := 16#07#;
    constant R_HPA_ARM    : natural := 16#08#;
    constant R_HPA_MASK   : natural := 16#09#;
    constant R_LCLK_ST    : natural := 16#0A#;
    constant R_LCLK_CLR   : natural := 16#0B#;
    constant R_LCLK_TO    : natural := 16#0C#;
    constant R_HPA_CNT    : natural := 16#0D#;
    constant R_IN_FILTER  : natural := 16#0E#;

    -- Activity detector: l_clk divided by 32 in its own domain
    signal div              : unsigned(4 downto 0) := (others => '0');
    signal lclk_t           : std_logic := '0';
    signal lt_s             : std_logic_vector(2 downto 0) := (others => '0');
    signal quiet            : natural range 0 to LCLK_TIMEOUT := 0;
    signal lclk_lost            : std_logic := '0';

    -- Synchronised inputs
    signal ilk_s, estop_s       : std_logic_vector(1 downto 0) := (others => '1');   -- no trip at start-up
    signal gpi_s                : std_logic_vector(1 downto 0) := (others => '0');
    type evt_s_t is array (0 to 1) of std_logic_vector(7 downto 0);
    signal evt_s            : evt_s_t := (others => (others => '0'));
    attribute ASYNC_REG : string;
    attribute ASYNC_REG of lt_s, ilk_s, estop_s, gpi_s, evt_s : signal is "TRUE";

    -- Registers
    signal safe_level       : std_logic_vector(7 downto 0) := (others => '0');
    signal rf_force         : std_logic_vector(7 downto 0) := (others => '1');
    signal hpa_mask         : std_logic_vector(7 downto 0) := x"20";
    signal manual           : std_logic := '0';
    signal hpa_to           : unsigned(31 downto 0) := to_unsigned(HPA_INIT, 32);
    signal hpa_cnt          : unsigned(31 downto 0) := (others => '0');
    signal hpa_ok, arm1     : std_logic := '0';
    signal c_ilk, c_estop, c_hpa, c_lclk : std_logic := '0';
    -- Interlock and emergency stop filter: continuous AXI cycles at stop
    signal in_filter        : unsigned(31 downto 0) := to_unsigned(FILTER_INIT, 32);
    signal n_ilk, n_estop   : unsigned(31 downto 0) := (others => '0');
    signal force_p          : std_logic := '1';
    signal f_out            : std_logic_vector(7 downto 0) := (others => '1');
    signal ev_t             : std_logic_vector(3 downto 0) := (others => '0');

    -- AXI
    signal awready_r, wready_r, arready_r, bvalid_r, rvalid_r : std_logic := '0';
    signal rdata_r          : std_logic_vector(31 downto 0) := (others => '0');
begin
    s_axi_awready <= awready_r;
    s_axi_wready  <= wready_r;
    s_axi_arready <= arready_r;
    s_axi_bvalid  <= bvalid_r;
    s_axi_bresp   <= "00";
    s_axi_rvalid  <= rvalid_r;
    s_axi_rresp   <= "00";
    s_axi_rdata   <= rdata_r;

    -- Gate: combinational, after the last l_clk register; f_out is a register of the AXI domain
    gate : for k in 0 to 7 generate
        rf_out(k) <= safe_level(k) when f_out(k) = '1' else rf_in(k);
    end generate;
    safe_out   <= force_p;
    safe_evt_t <= ev_t;

    divider : process (l_clk)
    begin
        if rising_edge(l_clk) then
            div    <= div + 1;
            lclk_t <= div(4);
        end if;
    end process;

    process (s_axi_aclk)
        variable adr  : natural range 0 to 1023;
        variable d, v : std_logic_vector(31 downto 0);
        variable wr  : boolean;
    begin
        if rising_edge(s_axi_aclk) then
            -- l_clk activity
            lt_s <= lt_s(1 downto 0) & lclk_t;
            if lt_s(2) /= lt_s(1) then
                quiet <= 0;
                lclk_lost <= '0';
            elsif quiet = LCLK_TIMEOUT then
                lclk_lost <= '1';
            else
                quiet <= quiet + 1;
            end if;
            ilk_s   <= ilk_s(0) & ilk_ok;
            estop_s <= estop_s(0) & estop_n;
            gpi_s   <= gpi_s(0) & gpi_spare;
            evt_s   <= (evt_in(7 downto 0), evt_s(0));

            -- Latched causes: interlock and emergency stop after IN_FILTER continuous cycles at stop
            if ilk_s(1) = '1' then
                n_ilk <= (others => '0');
            elsif n_ilk < in_filter then
                n_ilk <= n_ilk + 1;
            elsif c_ilk = '0' then
                c_ilk <= '1';
                ev_t(0) <= not ev_t(0);
            end if;
            if estop_s(1) = '1' then
                n_estop <= (others => '0');
            elsif n_estop < in_filter then
                n_estop <= n_estop + 1;
            elsif c_estop = '0' then
                c_estop <= '1';
                ev_t(1) <= not ev_t(1);
            end if;
            if lclk_lost = '1' and c_lclk = '0' then
                c_lclk <= '1';
                ev_t(3) <= not ev_t(3);
            end if;
            -- HPA watchdog
            if hpa_ok = '1' then
                if hpa_cnt = 0 then
                    hpa_ok <= '0';
                    c_hpa  <= '1';
                    ev_t(2) <= not ev_t(2);
                else
                    hpa_cnt <= hpa_cnt - 1;
                end if;
            end if;

            -- AXI-Lite bus: one transaction at a time
            awready_r <= '0';
            wready_r  <= '0';
            arready_r <= '0';
            wr := false;
            if s_axi_aresetn = '0' then
                bvalid_r <= '0';
                rvalid_r <= '0';
            else
                if bvalid_r = '1' and s_axi_bready = '1' then
                    bvalid_r <= '0';
                end if;
                if rvalid_r = '1' and s_axi_rready = '1' then
                    rvalid_r <= '0';
                end if;
                if bvalid_r = '0' and awready_r = '0' and s_axi_awvalid = '1' and s_axi_wvalid = '1' then
                    awready_r <= '1';
                    wready_r  <= '1';
                    bvalid_r  <= '1';
                    wr := true;
                elsif rvalid_r = '0' and arready_r = '0' and s_axi_arvalid = '1' then
                    arready_r <= '1';
                    rvalid_r  <= '1';
                    adr := to_integer(unsigned(s_axi_araddr(11 downto 2)));
                    v   := (others => '0');
                    case adr is
                        when R_ID         => v := ID_VAL;
                        when R_SAFE_LEVEL => v(7 downto 0) := safe_level;
                        when R_FORCE      => v(7 downto 0) := rf_force;
                        when R_STATUS     => v(0) := ilk_s(1); v(1) := estop_s(1); v(2) := gpi_s(1);
                                             v(3) := not lclk_lost; v(4) := c_ilk; v(5) := c_estop;
                                             v(6) := c_hpa; v(7) := c_lclk; v(8) := manual;
                                             v(9) := force_p; v(10) := hpa_ok; v(11) := arm1;
                                             for k in 0 to 7 loop
                                                 if f_out(k) = '1' then
                                                     v(16 + k) := safe_level(k);
                                                 else
                                                     v(16 + k) := rf_in(k);
                                                 end if;
                                             end loop;
                                             v(31 downto 24) := evt_s(1);
                        when R_CTRL       => v(0) := manual;
                        when R_HPA_TO     => v := std_logic_vector(hpa_to);
                        when R_HPA_MASK   => v(7 downto 0) := hpa_mask;
                        when R_LCLK_ST    => v(0) := lclk_lost; v(1) := c_lclk; v(15 downto 8) := evt_s(1);
                        when R_LCLK_TO    => v := std_logic_vector(to_unsigned(LCLK_TIMEOUT, 32));
                        when R_HPA_CNT    => v := std_logic_vector(hpa_cnt);
                        when R_IN_FILTER  => v := std_logic_vector(in_filter);
                        when others       => null;
                    end case;
                    rdata_r <= v;
                end if;
            end if;
            if wr then
                adr := to_integer(unsigned(s_axi_awaddr(11 downto 2)));
                d   := s_axi_wdata;
                if adr /= R_HPA_ARM then
                    arm1 <= '0';
                end if;
                case adr is
                    when R_SAFE_LEVEL => safe_level <= d(7 downto 0);
                    when R_FORCE      => rf_force <= d(7 downto 0);
                    when R_CLEAR      =>
                        -- a cause is cleared only if it has gone
                        if d(4) = '1' and ilk_s(1) = '1' then
                            c_ilk <= '0';
                        end if;
                        if d(5) = '1' and estop_s(1) = '1' then
                            c_estop <= '0';
                        end if;
                        if d(6) = '1' then
                            c_hpa <= '0';
                        end if;
                        if d(7) = '1' and lclk_lost = '0' then
                            c_lclk <= '0';
                        end if;
                    when R_CTRL       => manual <= d(0);
                    when R_HPA_KICK   =>
                        if hpa_ok = '1' then
                            hpa_cnt <= hpa_to;
                        end if;
                    when R_HPA_TO     => hpa_to <= unsigned(d);
                    when R_HPA_ARM    =>
                        -- HPA re-arm: ARM1 then ARM2, with no other write in between
                        if d = KEY_ARM1 then
                            arm1 <= '1';
                        elsif d = KEY_ARM2 and arm1 = '1' then
                            arm1    <= '0';
                            hpa_ok  <= '1';
                            c_hpa   <= '0';
                            hpa_cnt <= hpa_to;
                        else
                            arm1 <= '0';
                        end if;
                    when R_HPA_MASK   => hpa_mask <= d(7 downto 0);
                    when R_LCLK_CLR   =>
                        if lclk_lost = '0' then
                            c_lclk <= '0';
                        end if;
                    when R_IN_FILTER  => in_filter <= unsigned(d);
                    when others       => null;
                end case;
            end if;

            -- Forcing: main cause (on RF_OUT_FORCE) or HPA not armed (on HPA_MASK). The outputs follow the
            -- inputs at stop at once; safe_out (WTE cut) only follows the set (filtered) causes
            force_p <= c_ilk or c_estop or c_lclk or manual or lclk_lost;
            for k in 0 to 7 loop
                f_out(k) <= ((c_ilk or c_estop or c_lclk or manual or not ilk_s(1) or not estop_s(1) or lclk_lost)
                             and rf_force(k)) or (not hpa_ok and hpa_mask(k));
            end loop;
        end if;
    end process;
end architecture;
