###############################################################################
## Copyright (C) 2014-2023, 2025 Analog Devices, Inc. All rights reserved.
### SPDX short identifier: ADIBSD
## Derived from ADI's projects/fmcomms2/zed/system_project.tcl for SYNAKTIS: project name, SYNAKTIS top
## and constraints, ADI's constraints taken from zed/, implementation strategy.
###############################################################################

source ../../../scripts/adi_env.tcl
source $ad_hdl_dir/projects/scripts/adi_project_xilinx.tcl
source $ad_hdl_dir/projects/scripts/adi_board.tcl
set ADI_POST_ROUTE_SCRIPT [file normalize $ad_hdl_dir/projects/scripts/auto_timing_fix_xilinx.tcl]
set BOARD_NAME zed

adi_project synaktis_${BOARD_NAME}
adi_project_files synaktis_${BOARD_NAME} [list \
  "system_top.v" \
  "$ad_hdl_dir/projects/fmcomms2/zed/system_constr.xdc" \
  "system_top.xdc" \
  "$ad_hdl_dir/library/common/ad_iobuf.v" \
  "$ad_hdl_dir/projects/common/${BOARD_NAME}/${BOARD_NAME}_system_constr.xdc" ]

## Strategy that meets timing at 4 ns (placement is deterministic for a given strategy)
set_property strategy Performance_NetDelay_high [get_runs impl_1]

adi_project_run synaktis_${BOARD_NAME}
source $ad_hdl_dir/library/axi_ad9361/axi_ad9361_delay.tcl
