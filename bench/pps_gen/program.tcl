# Programs the Zybo with build/pps_gen/pps_gen.bit through JTAG (the programming is lost when the Zybo is powered off).
# usage, from the repository folder: vivado -mode batch -nojournal -nolog -source bench/pps_gen/program.tcl [-tclargs <pattern>]
# Without argument: lists the JTAG targets. With a pattern: programs the Zybo on the matching target.
set bit [file normalize build/pps_gen/pps_gen.bit]
open_hw_manager
connect_hw_server
if {[catch {get_hw_targets} targets]} {
    puts "ERROR: no JTAG target. Check the USB cable, the power of the Zybo and its connection to the VM."
    exit 1
}
foreach t $targets { puts "target: $t" }
if {[llength $argv] == 0} {
    puts "Run again with -tclargs <pattern> to program the target of the Zybo."
    exit 0
}
if {[catch {get_hw_targets *[lindex $argv 0]*} chosen]} {
    set chosen {}
}
if {[llength $chosen] != 1} {
    puts "ERROR: the pattern must match exactly one target ([llength $chosen] found)."
    exit 1
}
open_hw_target $chosen
set fpga [lindex [get_hw_devices xc7z020*] 0]
current_hw_device $fpga
set_property PROGRAM.FILE $bit $fpga
program_hw_devices $fpga
puts "programmed: $chosen"
close_hw_target
