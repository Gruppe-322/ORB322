# Separate feature-matching output project. Does not recreate the ORB project.
set hw_dir [file dirname [file normalize [info script]]]
set build_dir [file join $hw_dir build matching_dma]
create_project matching_dma $build_dir -part xc7z020clg484-1 -force
set_property target_language VHDL [current_project]

set zed_board [lindex [lsort [get_board_parts -quiet *zedboard*]] end]
if {$zed_board ne ""} {
    set_property board_part $zed_board [current_project]
}
add_files -norecurse [glob -directory [file join $hw_dir shared_sources] *.vhd]
update_compile_order -fileset sources_1

# The PS supplies FCLK_CLK0. The external clk/Y9 constraints belong to hot_tob,
# and are deliberately not imported into this PS/DDR block-design project.
source [file join $hw_dir shared_bd matching_dma create_bd.tcl]
matching_dma::create_design $hw_dir

set bd_file [get_files */matching_dma_system.bd]
set wrapper [make_wrapper -files $bd_file -top]
add_files -norecurse $wrapper
set_property top matching_dma_system_wrapper [current_fileset]
update_compile_order -fileset sources_1
puts "MATCHING_DMA_PROJECT_READY: [file join $build_dir matching_dma.xpr]"
