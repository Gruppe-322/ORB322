# create_project.tcl - opretter Vivado-projektet ud fra filerne i repoet

# --- 1. Stier ------------------------------------------------------
set script_dir [file dirname [file normalize [info script]]]

set proj_name  "orb_fpga"
set build_dir  [file join $script_dir build]
set src_dir    [file join $script_dir shared_sources]
set sim_dir    [file join $script_dir shared_sims]
set xdc_dir    [file join $script_dir shared_constraints]
set hdmi_dir   [file join $script_dir hdmi]

puts "Script-mappe: $script_dir"

# --- 2. Opret projektet --------------------------------------------
catch {close_project}
create_project $proj_name $build_dir -part xc7z020clg484-1 -force
set_property target_language VHDL [current_project]

# ZedBoard: giver korrekt opsætning af DDR, clock og pins
set zed_board [lindex [lsort [get_board_parts *zedboard*]] end]
if {$zed_board eq ""} {
    puts "ADVARSEL: ZedBoard board-filer ikke fundet"
} else {
    set_property board_part $zed_board [current_project]
    puts "Board: $zed_board"
}

# --- 3. Tilføj filer -----------------------------------------------
set src_files [glob -nocomplain -directory $src_dir *.vhd]
if {[llength $src_files] > 0} { add_files -fileset sources_1 $src_files }

set sim_files [glob -nocomplain -directory $sim_dir *.vhd *.txt]
if {[llength $sim_files] > 0} { add_files -fileset sim_1 $sim_files }

# HDMI output (hw/hdmi/): VHDL for the hdmi_out block and its testbenches.
# hw/hdmi/standalone/ is the HDMI-only design and is NOT added here.
set hdmi_src [glob -nocomplain -directory [file join $hdmi_dir sources] *.vhd]
if {[llength $hdmi_src] > 0} { add_files -fileset sources_1 $hdmi_src }
set hdmi_sim [glob -nocomplain -directory [file join $hdmi_dir sims] *.vhd]
if {[llength $hdmi_sim] > 0} { add_files -fileset sim_1 $hdmi_sim }

# This PS block design uses FCLK_CLK0; CONST.xdc belongs to the old clk/Y9 top.
# hdmi.xdc: pins for the hdmi_out block (part of orb_system.tcl). Without it
# write_bitstream fails (DRC NSTD-1 / UCIO-1) - see hw/hdmi/README.md.
set hdmi_xdc [file join $hdmi_dir constraints hdmi.xdc]
if {[file exists $hdmi_xdc]} { add_files -fileset constrs_1 -norecurse $hdmi_xdc }
update_compile_order -fileset sources_1

# --- 4. Block designs ----------------------------------------------
set bd_dir [file join $script_dir shared_bd]
foreach bd_tcl [glob -nocomplain -directory $bd_dir *.tcl] {
    source $bd_tcl
    set bd_file [get_files [current_bd_design].bd]
    set wrapper [make_wrapper -files $bd_file -top]
    add_files -norecurse $wrapper
    set_property top [file rootname [file tail $wrapper]] [get_filesets sources_1]
}

# --- 5. Afslut -----------------------------------------------------
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1
puts "Projekt klar: [file join $build_dir $proj_name.xpr]"
