# create_project.tcl - opretter Vivado-projektet ud fra filerne i repoet

# --- 1. Stier ------------------------------------------------------
set script_dir [file dirname [file normalize [info script]]]

set proj_name  "orb_fpga"
set build_dir  [file join $script_dir build]
set src_dir    [file join $script_dir shared_sources]
set sim_dir    [file join $script_dir shared_sims]
set xdc_dir    [file join $script_dir shared_constraints]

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

set mem_files [glob -nocomplain -directory [file join $script_dir shared_mem] *.mem]
if {[llength $mem_files] > 0} { add_files -fileset sources_1 $mem_files }

set sim_files [glob -nocomplain -directory $sim_dir *.vhd *.txt]
if {[llength $sim_files] > 0} { add_files -fileset sim_1 $sim_files }

set xdc_files [glob -nocomplain -directory $xdc_dir *.xdc]
if {[llength $xdc_files] > 0} { add_files -fileset constrs_1 $xdc_files }

# --- 4. Block designs ----------------------------------------------
set bd_dir [file join $script_dir shared_bd]
foreach bd_tcl [glob -nocomplain -directory $bd_dir *.tcl] {
    source $bd_tcl
    set bd_file [get_files [current_bd_design].bd]
    set wrapper [make_wrapper -files $bd_file -top]
    add_files -norecurse $wrapper
}

# --- 5. Afslut -----------------------------------------------------
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1
puts "Projekt klar: [file join $build_dir $proj_name.xpr]"