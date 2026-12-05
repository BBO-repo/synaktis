###############################################################################
## Copyright (C) 2014-2023 Analog Devices, Inc. All rights reserved.
### SPDX short identifier: ADIBSD
## First part: ADI's projects/fmcomms2/zed/system_bd.tcl (sysid build time frozen at 0).
## Second part: our own blocks of hdl/src (timebase, waveform and timing engine, receive beamformer, safety).
###############################################################################

source $ad_hdl_dir/projects/common/zed/zed_system_bd.tcl
source ../common/fmcomms2_bd.tcl
source $ad_hdl_dir/projects/scripts/adi_pd.tcl

#system ID
ad_ip_parameter axi_sysid_0 CONFIG.ROM_ADDR_BITS 9
ad_ip_parameter rom_sys_0 CONFIG.PATH_TO_FILE "$mem_init_sys_file_path/mem_init_sys.txt"
ad_ip_parameter rom_sys_0 CONFIG.ROM_ADDR_BITS 9

# ADI writes the build time (clock seconds) into the sysid ROM, which changes the design at every build;
# frozen at 0 here, so that the same sources and strategy give the same placement
rename clock _clock_adi
proc clock {args} { if {$args eq "seconds"} { return 0 }; return [_clock_adi {*}$args] }
sysid_gen_sys_init_file
rename clock {}
rename _clock_adi clock

ad_ip_parameter axi_ad9361 CONFIG.ADC_INIT_DELAY 23

ad_ip_parameter axi_ad9361 CONFIG.TDD_DISABLE 1

###############################################################################
## Our own blocks of hdl/src. This folder is copied next to ADI's zed/ (external/adi-hdl/projects/fmcomms2/zed_synaktis):
## the block sources are taken from hdl/src of the repository, two levels above external/adi-hdl.
###############################################################################
set synaktis_src [file normalize $ad_hdl_dir/../../hdl/src]

# DDS and IQ correction of the ADI DAC core removed (unused: transmission by the WTE or the DMA,
# DATA_SEL = dma); about 4,500 LUTs, 7,000 registers and 16 DSPs given back to placement, to meet 4 ns
ad_ip_parameter axi_ad9361 CONFIG.DAC_DDS_DISABLE 1
ad_ip_parameter axi_ad9361 CONFIG.DAC_IQCORRECTION_DISABLE 1

# Timebase, at 0x43C00000 (sys_timebase: DNA and BUILD_HASH served by the AXI bridge, readable without l_clk)
add_files -norecurse -fileset sources_1 [list $synaktis_src/sys_timebase.vhd $synaktis_src/sys_timebase_bd.v]
set_property file_type {VHDL 2008} [get_files $synaktis_src/sys_timebase.vhd]
update_compile_order -fileset sources_1
create_bd_cell -type module -reference sys_timebase_bd timebase

connect_bd_net [get_bd_pins axi_ad9361/l_clk] [get_bd_pins timebase/l_clk]
connect_bd_net [get_bd_pins axi_ad9361/adc_valid_i0] [get_bd_pins timebase/adc_valid]
connect_bd_net [get_bd_pins util_ad9361_adc_fifo/din_ovf] [get_bd_pins timebase/adc_ovf]

create_bd_port -dir I pps_in
create_bd_port -dir I -from 8 -to 0 evt_in
create_bd_port -dir I ps_sync_gpio
create_bd_port -dir O sync_out
create_bd_port -dir O sync_oe
create_bd_port -dir O sync_mon
connect_bd_net [get_bd_ports pps_in] [get_bd_pins timebase/pps_in]
connect_bd_net [get_bd_ports evt_in] [get_bd_pins timebase/evt_in]
connect_bd_net [get_bd_ports ps_sync_gpio] [get_bd_pins timebase/ps_sync_gpio]
connect_bd_net [get_bd_pins timebase/sync_out] [get_bd_ports sync_out]
connect_bd_net [get_bd_pins timebase/sync_oe] [get_bd_ports sync_oe]
connect_bd_net [get_bd_pins timebase/sync_mon] [get_bd_ports sync_mon]

ad_cpu_interconnect 0x43C00000 timebase

# WTE (tx_wte: waveforms and per-channel chain: weight, integer delay, fractional delay
# dsp_polyphase_delay, equalizer dsp_fir_equalizer), at 0x43C10000, between axi_ad9361_dac_fifo and axi_ad9361;
# it also drives the DAC FIFO read (dout_valid) to start the DMA stream at t_start; marks RX1 before
# util_ad9361_adc_fifo. The direct ADI links are deleted, then rebuilt through the WTE.
set synaktis_vhdl [list $synaktis_src/dsp_fixed_point_pkg.vhd $synaktis_src/tx_sine_table_pkg.vhd \
    $synaktis_src/tx_nco.vhd $synaktis_src/tx_chirp.vhd $synaktis_src/tx_waveform_table.vhd \
    $synaktis_src/tx_additive_pilot.vhd $synaktis_src/dsp_complex_mult.vhd \
    $synaktis_src/dsp_fir16_pkg.vhd $synaktis_src/dsp_fir16_shared.vhd $synaktis_src/dsp_polyphase_coef_pkg.vhd \
    $synaktis_src/dsp_polyphase_delay.vhd $synaktis_src/dsp_fir_equalizer.vhd $synaktis_src/tx_wte.vhd \
    $synaktis_src/sys_safety.vhd $synaktis_src/rx_half_band_coef_pkg.vhd $synaktis_src/rx_half_band.vhd \
    $synaktis_src/rx_decimator.vhd $synaktis_src/rx_bf.vhd]
add_files -norecurse -fileset sources_1 [concat $synaktis_vhdl [list $synaktis_src/tx_wte_bd.v \
    $synaktis_src/sys_safety_bd.v $synaktis_src/rx_bf_bd.v]]
set_property file_type {VHDL 2008} [get_files $synaktis_vhdl]
update_compile_order -fileset sources_1
create_bd_cell -type module -reference tx_wte_bd wte

connect_bd_net [get_bd_pins axi_ad9361/l_clk] [get_bd_pins wte/l_clk]
connect_bd_net [get_bd_pins timebase/counter] [get_bd_pins wte/counter]

foreach {fifo wte_in wte_out core} {
    dout_data_0 dma_i0 dac_i0 dac_data_i0
    dout_data_1 dma_q0 dac_q0 dac_data_q0
    dout_data_2 dma_i1 dac_i1 dac_data_i1
    dout_data_3 dma_q1 dac_q1 dac_data_q1
} {
    delete_bd_objs [get_bd_nets -of_objects [get_bd_pins axi_ad9361/$core]]
    connect_bd_net [get_bd_pins axi_ad9361_dac_fifo/$fifo] [get_bd_pins wte/$wte_in]
    connect_bd_net [get_bd_pins wte/$wte_out] [get_bd_pins axi_ad9361/$core]
}
# DAC FIFO read: dac_valid from the core to the WTE, fifo_valid from the WTE to the 4 FIFO channels
foreach v {0 1 2 3} {
    delete_bd_objs [get_bd_nets -of_objects [get_bd_pins axi_ad9361_dac_fifo/dout_valid_$v]]
}
connect_bd_net [get_bd_pins axi_ad9361/dac_valid_i0] [get_bd_pins wte/dac_valid]
foreach v {0 1 2 3} {
    connect_bd_net [get_bd_pins wte/fifo_valid] [get_bd_pins axi_ad9361_dac_fifo/dout_valid_$v]
}
foreach {core wte_in wte_out fifo} {
    adc_data_i0 adc_i0_in adc_i0_out din_data_0
    adc_data_q0 adc_q0_in adc_q0_out din_data_1
} {
    delete_bd_objs [get_bd_nets -of_objects [get_bd_pins axi_ad9361/$core]]
    connect_bd_net [get_bd_pins axi_ad9361/$core] [get_bd_pins wte/$wte_in]
    connect_bd_net [get_bd_pins wte/$wte_out] [get_bd_pins util_ad9361_adc_fifo/$fifo]
}

foreach p {evt_v evt_code evt_arg evt_ts} {
    connect_bd_net [get_bd_pins wte/$p] [get_bd_pins timebase/wte_$p]
}

ad_cpu_interconnect 0x43C10000 wte

# Safety block, at 0x43C40000, AXI domain (sys_safety: interlock and emergency stop filter); gate of the RF
# outputs after the WTE, safety inputs, read-back of the Pmod loop (evt_in, shared with the timebase)
create_bd_cell -type module -reference sys_safety_bd safety
connect_bd_net [get_bd_pins axi_ad9361/l_clk] [get_bd_pins safety/l_clk]
connect_bd_net [get_bd_pins wte/rf_out] [get_bd_pins safety/rf_in]
connect_bd_net [get_bd_pins safety/safe_out] [get_bd_pins wte/safe_in]
connect_bd_net [get_bd_pins safety/safe_evt_t] [get_bd_pins wte/safe_evt_t]
connect_bd_net [get_bd_ports evt_in] [get_bd_pins safety/evt_in]
create_bd_port -dir I ilk_ok
create_bd_port -dir I estop_n
create_bd_port -dir I gpi_spare
create_bd_port -dir O -from 7 -to 0 rf_out
connect_bd_net [get_bd_ports ilk_ok] [get_bd_pins safety/ilk_ok]
connect_bd_net [get_bd_ports estop_n] [get_bd_pins safety/estop_n]
connect_bd_net [get_bd_ports gpi_spare] [get_bd_pins safety/gpi_spare]
connect_bd_net [get_bd_pins safety/rf_out] [get_bd_ports rf_out]

ad_cpu_interconnect 0x43C40000 safety

# rx_bf, at 0x43C20000 (registers and snapshot, 64 KiB), between axi_ad9361 (RX1 after the WTE marking)
# and util_ad9361_adc_fifo: data and din_valid of the 4 channels; the enables stay ADI's.
# Beam (M3) to a second DMA: util_wfifo (l_clk -> divclk) + util_cpack2 + axi_dmac at 0x7C440000,
# port HP3, like the ADI ADC path.
create_bd_cell -type module -reference rx_bf_bd rx_bf
connect_bd_net [get_bd_pins axi_ad9361/l_clk] [get_bd_pins rx_bf/l_clk]
connect_bd_net [get_bd_pins timebase/counter] [get_bd_pins rx_bf/counter]
connect_bd_net [get_bd_pins axi_ad9361/adc_valid_i0] [get_bd_pins rx_bf/adc_valid]
disconnect_bd_net [get_bd_nets -of_objects [get_bd_pins util_ad9361_adc_fifo/din_valid_0]] \
    [get_bd_pins util_ad9361_adc_fifo/din_valid_0]
foreach v {1 2 3} {
    delete_bd_objs [get_bd_nets -of_objects [get_bd_pins util_ad9361_adc_fifo/din_valid_$v]]
}
foreach v {0 1 2 3} {
    connect_bd_net [get_bd_pins rx_bf/fifo_valid] [get_bd_pins util_ad9361_adc_fifo/din_valid_$v]
}
foreach {src rxb_in rxb_out fifo} {
    wte/adc_i0_out         adc_i0 fifo_i0 din_data_0
    wte/adc_q0_out         adc_q0 fifo_q0 din_data_1
    axi_ad9361/adc_data_i1 adc_i1 fifo_i1 din_data_2
    axi_ad9361/adc_data_q1 adc_q1 fifo_q1 din_data_3
} {
    delete_bd_objs [get_bd_nets -of_objects [get_bd_pins util_ad9361_adc_fifo/$fifo]]
    connect_bd_net [get_bd_pins $src] [get_bd_pins rx_bf/$rxb_in]
    connect_bd_net [get_bd_pins rx_bf/$rxb_out] [get_bd_pins util_ad9361_adc_fifo/$fifo]
}
foreach p {evt_v evt_code evt_arg evt_ts} {
    connect_bd_net [get_bd_pins rx_bf/$p] [get_bd_pins timebase/rxb_$p]
}

ad_ip_instance xlconstant rx_bf_one
ad_ip_parameter rx_bf_one CONFIG.CONST_VAL 1
ad_ip_parameter rx_bf_one CONFIG.CONST_WIDTH 1

ad_ip_instance util_wfifo rx_bf_fifo
ad_ip_parameter rx_bf_fifo CONFIG.NUM_OF_CHANNELS 2
ad_ip_parameter rx_bf_fifo CONFIG.DIN_ADDRESS_WIDTH 4
ad_ip_parameter rx_bf_fifo CONFIG.DIN_DATA_WIDTH 16
ad_ip_parameter rx_bf_fifo CONFIG.DOUT_DATA_WIDTH 16
ad_connect axi_ad9361/l_clk rx_bf_fifo/din_clk
ad_connect axi_ad9361/rst rx_bf_fifo/din_rst
ad_connect util_ad9361_divclk/clk_out rx_bf_fifo/dout_clk
ad_connect util_ad9361_divclk_reset/peripheral_aresetn rx_bf_fifo/dout_rstn
ad_connect rx_bf_one/dout rx_bf_fifo/din_enable_0
ad_connect rx_bf_one/dout rx_bf_fifo/din_enable_1
ad_connect rx_bf/bf_valid rx_bf_fifo/din_valid_0
ad_connect rx_bf/bf_valid rx_bf_fifo/din_valid_1
ad_connect rx_bf/bf_i rx_bf_fifo/din_data_0
ad_connect rx_bf/bf_q rx_bf_fifo/din_data_1
ad_connect rx_bf_fifo/din_ovf rx_bf/bf_ovf

ad_ip_instance util_cpack2 rx_bf_pack { \
  NUM_OF_CHANNELS 2 \
  SAMPLE_DATA_WIDTH 16 \
}
ad_connect util_ad9361_divclk/clk_out rx_bf_pack/clk
ad_connect util_ad9361_divclk_reset/peripheral_reset rx_bf_pack/reset
ad_connect rx_bf_fifo/dout_valid_0 rx_bf_pack/fifo_wr_en
ad_connect rx_bf_pack/fifo_wr_overflow rx_bf_fifo/dout_ovf
for {set i 0} {$i < 2} {incr i} {
  ad_connect rx_bf_fifo/dout_enable_$i rx_bf_pack/enable_$i
  ad_connect rx_bf_fifo/dout_data_$i rx_bf_pack/fifo_wr_data_$i
}

ad_ip_instance axi_dmac rx_bf_dma
ad_ip_parameter rx_bf_dma CONFIG.DMA_TYPE_SRC 2
ad_ip_parameter rx_bf_dma CONFIG.DMA_TYPE_DEST 0
ad_ip_parameter rx_bf_dma CONFIG.CYCLIC 0
ad_ip_parameter rx_bf_dma CONFIG.SYNC_TRANSFER_START 1
ad_ip_parameter rx_bf_dma CONFIG.AXI_SLICE_SRC 0
ad_ip_parameter rx_bf_dma CONFIG.AXI_SLICE_DEST 0
ad_ip_parameter rx_bf_dma CONFIG.DMA_2D_TRANSFER 0
ad_ip_parameter rx_bf_dma CONFIG.DMA_SG_TRANSFER 0
ad_ip_parameter rx_bf_dma CONFIG.DMA_DATA_WIDTH_SRC 32
ad_ip_parameter rx_bf_dma CONFIG.DMA_DATA_WIDTH_DEST 64
ad_ip_parameter rx_bf_dma CONFIG.CACHE_COHERENT 0
ad_connect util_ad9361_divclk/clk_out rx_bf_dma/fifo_wr_clk
ad_connect rx_bf_pack/packed_fifo_wr rx_bf_dma/fifo_wr
ad_connect rx_bf_pack/packed_sync rx_bf_dma/sync
ad_connect $sys_cpu_resetn rx_bf_dma/m_dest_axi_aresetn

ad_cpu_interconnect 0x43C20000 rx_bf
ad_cpu_interconnect 0x7C440000 rx_bf_dma
ad_mem_hp3_interconnect $sys_cpu_clk sys_ps7/S_AXI_HP3
ad_mem_hp3_interconnect $sys_cpu_clk rx_bf_dma/m_dest_axi
