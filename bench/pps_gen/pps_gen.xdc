# Zybo Z7-20: pins from the Digilent board files (zybo-z7-20, part0_pins.xml)
set_property -dict {PACKAGE_PIN K17 IOSTANDARD LVCMOS33} [get_ports clk]
create_clock -period 8.000 -name sysclk [get_ports clk]
# PPS on Pmod JE1, LED LD0, button BTN0
set_property -dict {PACKAGE_PIN V12 IOSTANDARD LVCMOS33} [get_ports pps]
set_property -dict {PACKAGE_PIN M14 IOSTANDARD LVCMOS33} [get_ports led]
set_property -dict {PACKAGE_PIN K18 IOSTANDARD LVCMOS33} [get_ports btn]
set_false_path -from [get_ports btn]
set_false_path -to [get_ports {pps led}]
