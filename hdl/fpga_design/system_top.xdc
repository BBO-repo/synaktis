# Constraints of our own design, added to the ADI ones (ADI's system_constr.xdc is not modified).
# Pmod pins in LVCMOS33 (3.3 V banks, independent of VADJ), as in the ZedBoard master XDC.

# PPS, SYNC_IN read-back, timestamped inputs
set_property -dict {PACKAGE_PIN W12 IOSTANDARD LVCMOS33} [get_ports pps_in]        ; # JB1
set_property -dict {PACKAGE_PIN V12 IOSTANDARD LVCMOS33} [get_ports sync_mon]      ; # JB7
set_property -dict {PACKAGE_PIN W10 IOSTANDARD LVCMOS33} [get_ports {evt_in[8]}]   ; # JB8
set_property -dict {PACKAGE_PIN V7  IOSTANDARD LVCMOS33} [get_ports {evt_in[0]}]   ; # JD1 (JD1_P)
set_property -dict {PACKAGE_PIN W7  IOSTANDARD LVCMOS33} [get_ports {evt_in[1]}]   ; # JD2 (JD1_N)
set_property -dict {PACKAGE_PIN V5  IOSTANDARD LVCMOS33} [get_ports {evt_in[2]}]   ; # JD3 (JD2_P)
set_property -dict {PACKAGE_PIN V4  IOSTANDARD LVCMOS33} [get_ports {evt_in[3]}]   ; # JD4 (JD2_N)
set_property -dict {PACKAGE_PIN W6  IOSTANDARD LVCMOS33} [get_ports {evt_in[4]}]   ; # JD7 (JD3_P)
set_property -dict {PACKAGE_PIN W5  IOSTANDARD LVCMOS33} [get_ports {evt_in[5]}]   ; # JD8 (JD3_N)
set_property -dict {PACKAGE_PIN U6  IOSTANDARD LVCMOS33} [get_ports {evt_in[6]}]   ; # JD9 (JD4_P)
set_property -dict {PACKAGE_PIN U5  IOSTANDARD LVCMOS33} [get_ports {evt_in[7]}]   ; # JD10 (JD4_N)
set_property PULLDOWN true [get_ports {evt_in[*]}]

# MCS gate: combinational path from JB1 to SYNC_IN (G16) and its read-back (JB7). The two pins are at
# opposite ends of the FPGA (about 12 ns measured): 15 ns, below the 25 ns of the 40 MHz reference.
set_max_delay -datapath_only 15.000 -from [get_ports pps_in] -to [get_ports {gpio_sync sync_mon}]

# AXI-Lite bridge of the timebase: buses held stable during the clock domain crossing. On the AXI side,
# address and data are stable 10 ns before the request, then three synchronisation flip-flops.
set_max_delay -datapath_only 12.000 \
    -from [get_cells -hierarchical -filter {NAME =~ *timebase*/req_t_reg || NAME =~ *timebase*/req_adr_reg* || NAME =~ *timebase*/req_dat_reg* || NAME =~ *timebase*/req_wr_reg}] \
    -to [get_clocks rx_clk]
set_max_delay -datapath_only 4.000 \
    -from [get_cells -hierarchical -filter {NAME =~ *timebase*/resp_dat_reg* || NAME =~ *timebase*/ack_t_reg}] \
    -to [get_clocks clk_fpga_0]

# AXI-Lite bridge of the WTE, same rules as the timebase one
set_max_delay -datapath_only 12.000 \
    -from [get_cells -hierarchical -filter {NAME =~ *i_wte/req_t_reg || NAME =~ *i_wte/req_adr_reg* || NAME =~ *i_wte/req_dat_reg* || NAME =~ *i_wte/req_wr_reg}] \
    -to [get_clocks rx_clk]
set_max_delay -datapath_only 4.000 \
    -from [get_cells -hierarchical -filter {NAME =~ *i_wte/resp_dat_reg* || NAME =~ *i_wte/ack_t_reg}] \
    -to [get_clocks clk_fpga_0]

# Safety inputs (pull-down: a cut wire means stop) and generic RF outputs
set_property -dict {PACKAGE_PIN W11 IOSTANDARD LVCMOS33 PULLDOWN true} [get_ports ilk_ok]     ; # JB2
set_property -dict {PACKAGE_PIN V10 IOSTANDARD LVCMOS33 PULLDOWN true} [get_ports estop_n]    ; # JB3
set_property -dict {PACKAGE_PIN W8  IOSTANDARD LVCMOS33 PULLDOWN true} [get_ports gpi_spare]  ; # JB4
set_property -dict {PACKAGE_PIN AB7 IOSTANDARD LVCMOS33} [get_ports {rf_out[0]}]   ; # JC1 (JC1_P), pa_en1
set_property -dict {PACKAGE_PIN AB6 IOSTANDARD LVCMOS33} [get_ports {rf_out[1]}]   ; # JC2 (JC1_N), pa_en2
set_property -dict {PACKAGE_PIN Y4  IOSTANDARD LVCMOS33} [get_ports {rf_out[2]}]   ; # JC3 (JC2_P), tr_sw1
set_property -dict {PACKAGE_PIN AA4 IOSTANDARD LVCMOS33} [get_ports {rf_out[3]}]   ; # JC4 (JC2_N), tr_sw2
set_property -dict {PACKAGE_PIN R6  IOSTANDARD LVCMOS33} [get_ports {rf_out[4]}]   ; # JC7 (JC3_P), sw_cal
set_property -dict {PACKAGE_PIN T6  IOSTANDARD LVCMOS33} [get_ports {rf_out[5]}]   ; # JC8 (JC3_N), hpa_en
set_property -dict {PACKAGE_PIN T4  IOSTANDARD LVCMOS33} [get_ports {rf_out[6]}]   ; # JC9 (JC4_P), spare
set_property -dict {PACKAGE_PIN U4  IOSTANDARD LVCMOS33} [get_ports {rf_out[7]}]   ; # JC10 (JC4_N), spare

# Clock domain crossings of the safety block and of the WTE (2- or 3-flip-flop synchronisers)
# - l_clk activity (l_clk/32 toggle) to the AXI domain; RF outputs of the WTE read back by SAFETY_STATUS
set_max_delay -datapath_only 4.000 \
    -from [get_cells -hierarchical -filter {NAME =~ *i_safety/lclk_t_reg || NAME =~ *i_wte/rf_r_reg*}] \
    -to [get_clocks clk_fpga_0]
# - safety cut and events to the WTE (l_clk domain)
set_max_delay -datapath_only 4.000 \
    -from [get_cells -hierarchical -filter {NAME =~ *i_safety/force_p_reg || NAME =~ *i_safety/ev_t_reg*}] \
    -to [get_clocks rx_clk]

# AXI-Lite bridge of rx_bf, same rules as the timebase one (req_adr also addresses the snapshot read)
set_max_delay -datapath_only 12.000 \
    -from [get_cells -hierarchical -filter {NAME =~ *i_rx_bf/req_t_reg || NAME =~ *i_rx_bf/req_adr_reg* || NAME =~ *i_rx_bf/req_dat_reg* || NAME =~ *i_rx_bf/req_wr_reg}] \
    -to [get_clocks rx_clk]
set_max_delay -datapath_only 4.000 \
    -from [get_cells -hierarchical -filter {NAME =~ *i_rx_bf/resp_dat_reg* || NAME =~ *i_rx_bf/ack_t_reg}] \
    -to [get_clocks clk_fpga_0]
