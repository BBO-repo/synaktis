# Rewrites the bitstream of impl_1 with BUILD_HASH in USR_ACCESS (read by the timebase at 0x60). The routed
# design is reopened as is: only the USR_ACCESS word of the bitstream changes, not the placement or routing.
#
# usage, in the project folder:
#   vivado -mode batch -nojournal -nolog -source write_bitstream_hash.tcl -tclargs HASH OUTPUT
#     HASH   8 lowercase hexadecimal digits
#     OUTPUT .bit file written
# output: line "BIT_HASH <hash> <file>"

lassign $argv hash output
if {![regexp {^[0-9a-f]{8}$} $hash]} {
    puts "ERROR: expected a hash of 8 hexadecimal digits, got '$hash'"
    exit 2
}
open_project synaktis_zed.xpr
open_run impl_1
set_property BITSTREAM.CONFIG.USR_ACCESS 0x$hash [current_design]
write_bitstream -force $output
close_project
puts "BIT_HASH $hash $output"
