# build_bitstream.tcl - bygger ORB-bitstreamen og laver .bit.bin til fpgautil
#
# Kør fra PowerShell (tager typisk 15-40 min):
#   C:\Vivado_real\2026.1\Vivado\bin\vivado.bat -mode batch -source C:\Users\jeppe\AAU_Local\ORB322\hw\build_bitstream.tcl
#
# Findes hw/build/orb_fpga.xpr ikke, oprettes projektet først med create_project.tcl.
# Resultat: hw/build/orb_fpga.runs/impl_1/orb_system_wrapper.bit.bin

set script_dir [file dirname [file normalize [info script]]]
set xpr [file join $script_dir build orb_fpga.xpr]

if {[file exists $xpr]} {
    open_project $xpr
} else {
    source [file join $script_dir create_project.tcl]
}

# Block design kan være ændret: generér wrapper/output-produkter igen
foreach bd [get_files -quiet *.bd] {
    generate_target all $bd
}
update_compile_order -fileset sources_1

# Byg alt forfra
set jobs 8
reset_run synth_1
launch_runs synth_1 -jobs $jobs
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
    error "Syntese fejlede - se hw/build/orb_fpga.runs/synth_1/runme.log"
}

launch_runs impl_1 -to_step write_bitstream -jobs $jobs
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    error "Implementering fejlede - se hw/build/orb_fpga.runs/impl_1/runme.log"
}

# Timing-tjek (en bitstream med negativ slack kan opføre sig forkert på boardet)
set wns [get_property STATS.WNS [get_runs impl_1]]
puts "Worst negative slack: $wns ns"
if {$wns ne "" && $wns < 0} {
    puts "ADVARSEL: timing er ikke overholdt (WNS < 0)"
}

# .bit -> .bit.bin (det format fpgautil / FPGA manager vil have)
set impl_dir [get_property DIRECTORY [get_runs impl_1]]
cd $impl_dir
set f [open bit.bif w]
puts $f "all:\n{\n  orb_system_wrapper.bit\n}"
close $f
exec bootgen -image bit.bif -arch zynq -process_bitstream bin -w

puts "FÆRDIG: [file join $impl_dir orb_system_wrapper.bit.bin]"
close_project
