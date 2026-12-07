# Bitstream of the PPS generator for the Zybo Z7-20 (non-project mode).
# usage, from the repository folder: vivado -mode batch -nojournal -nolog -source bench/pps_gen/build.tcl
# outputs: build/pps_gen/pps_gen.bit, timing.rpt, utilization.rpt
set here [file dirname [file normalize [info script]]]
set out [file normalize build/pps_gen]
file mkdir $out
read_vhdl -vhdl2008 $here/pps_gen.vhd
read_xdc $here/pps_gen.xdc
synth_design -top pps_gen -part xc7z020clg400-1
opt_design
place_design
route_design
report_timing_summary -file $out/timing.rpt
report_utilization -file $out/utilization.rpt
write_bitstream -force $out/pps_gen.bit
puts "PPS_GEN_BIT $out/pps_gen.bit"
