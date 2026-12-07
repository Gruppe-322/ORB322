# create_project.tcl - creates the standalone HDMI Vivado project from the files in the repo
#
# In the Vivado 2026.1 Tcl Console:
#   source C:/path/to/ORB322/hw/hdmi/create_project.tcl
# The project is created in hw/hdmi/build/ (not in Git). Then: Generate Bitstream.

# --- 1. Paths ------------------------------------------------------
set script_dir [file dirname [file normalize [info script]]]

set proj_name  "hdmi_fpga"
set build_dir  [file join $script_dir build]
set src_dir    [file join $script_dir sources]
set sim_dir    [file join $script_dir sims]
set xdc_dir    [file join $script_dir constraints]
set bd_dir     [file join $script_dir bd]

puts "Script folder: $script_dir"

# --- 2. Create the project -----------------------------------------
catch {close_project}

# Board files installed through Vivado's board store. The GUI finds them by
# itself; batch mode (vivado -mode batch) only finds them with this line.
set board_store [file join $::env(APPDATA) Xilinx Vivado [version -short] xhub board_store xilinx_board_store]
if {[file isdirectory $board_store]} { set_param board.repoPaths [list $board_store] }

create_project $proj_name $build_dir -part xc7z020clg484-1 -force
set_property target_language VHDL [current_project]

# ZedBoard: correct setup of DDR, clocks and MIO for the processing system
set zed_board [lindex [lsort [get_board_parts *zedboard*]] end]
if {$zed_board eq ""} {
    puts "WARNING: ZedBoard board files not found"
} else {
    set_property board_part $zed_board [current_project]
    puts "Board: $zed_board"
}

# --- 3. Add files --------------------------------------------------
# The block design uses video_stream_out as a module reference, so the VHDL
# must be in the project before the block design is created.
set src_files [glob -nocomplain -directory $src_dir *.vhd]
if {[llength $src_files] > 0} { add_files -fileset sources_1 $src_files }

set sim_files [glob -nocomplain -directory $sim_dir *.vhd]
if {[llength $sim_files] > 0} { add_files -fileset sim_1 $sim_files }

set xdc_files [glob -nocomplain -directory $xdc_dir *.xdc]
if {[llength $xdc_files] > 0} { add_files -fileset constrs_1 -norecurse $xdc_files }

update_compile_order -fileset sources_1

# --- 4. Block design -----------------------------------------------
foreach bd_tcl [glob -nocomplain -directory $bd_dir *.tcl] {
    source $bd_tcl
    set bd_file [get_files [current_bd_design].bd]
    set wrapper [make_wrapper -files $bd_file -top]
    add_files -norecurse $wrapper
    set_property top [file rootname [file tail $wrapper]] [get_filesets sources_1]
}

# --- 5. Finish -----------------------------------------------------
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1
puts "Project ready: [file join $build_dir $proj_name.xpr]"
