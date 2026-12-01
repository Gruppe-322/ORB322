namespace eval matching_dma {}
source [file join [file dirname [file normalize [info script]]] zedboard_ps7.tcl]

# Add only the matching-owned channel. The caller supplies unused control ports.
proc matching_dma::add_output_channel {hw_dir ps7 dma_control gpio_control clock peripheral_reset interconnect_reset} {
    foreach name {matching_dma matching_gpio matching_top matching_ddr_bus} {
        if {[llength [get_bd_cells -quiet $name]]} { error "Cell $name already exists" }
    }
    set hp1 [get_bd_intf_pins -quiet ${ps7}/S_AXI_HP1]
    if {[llength $hp1] && [llength [get_bd_intf_nets -quiet -of_objects $hp1]]} {
        error "PS HP1 is already occupied; matching will not replace its connection"
    }
    set_property CONFIG.PCW_USE_S_AXI_HP1 {1} [get_bd_cells $ps7]
    set dma [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 matching_dma]
    set_property -dict [list \
        CONFIG.c_include_sg {0} CONFIG.c_include_mm2s {0} CONFIG.c_include_s2mm {1} \
        CONFIG.c_m_axi_s2mm_data_width {32} CONFIG.c_s_axis_s2mm_tdata_width {32} \
        CONFIG.c_sg_length_width {26} \
    ] $dma
    set gpio [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 matching_gpio]
    set_property -dict [list \
        CONFIG.C_IS_DUAL {1} CONFIG.C_ALL_OUTPUTS {1} CONFIG.C_ALL_OUTPUTS_2 {1} \
        CONFIG.C_GPIO_WIDTH {32} CONFIG.C_GPIO2_WIDTH {11} CONFIG.C_DOUT_DEFAULT {0x00000000} CONFIG.C_DOUT_DEFAULT_2 {0x000} \
    ] $gpio
    set bus [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 matching_ddr_bus]
    set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] $bus
    set matcher [create_bd_cell -type module -reference feature_matching_dma_top matching_top]
    set_property CONFIG.TEMPLATE_DIR "[file normalize [file join $hw_dir templates]]/" $matcher
    if {![string equal -nocase [get_property MODE [get_bd_intf_pins matching_top/m_axis]] Master]} {
        error "The matcher must expose an AXI-Stream master for S2MM"
    }
    connect_bd_intf_net $dma_control [get_bd_intf_pins matching_dma/S_AXI_LITE]
    connect_bd_intf_net $gpio_control [get_bd_intf_pins matching_gpio/S_AXI]
    connect_bd_intf_net [get_bd_intf_pins matching_top/m_axis] [get_bd_intf_pins matching_dma/S_AXIS_S2MM]
    connect_bd_intf_net [get_bd_intf_pins matching_dma/M_AXI_S2MM] [get_bd_intf_pins matching_ddr_bus/S00_AXI]
    connect_bd_intf_net [get_bd_intf_pins matching_ddr_bus/M00_AXI] [get_bd_intf_pins ${ps7}/S_AXI_HP1]
    connect_bd_net [get_bd_pins matching_gpio/gpio_io_o] [get_bd_pins matching_top/query_metadata]
    connect_bd_net [get_bd_pins matching_gpio/gpio2_io_o] [get_bd_pins matching_top/scan_control]
    foreach pin [list ${ps7}/S_AXI_HP1_ACLK matching_dma/s_axi_lite_aclk matching_dma/m_axi_s2mm_aclk matching_top/aclk matching_gpio/s_axi_aclk matching_ddr_bus/aclk] {
        connect_bd_net $clock [get_bd_pins $pin]
    }
    connect_bd_net $peripheral_reset [get_bd_pins matching_dma/axi_resetn] [get_bd_pins matching_top/aresetn] [get_bd_pins matching_gpio/s_axi_aresetn]
    connect_bd_net $interconnect_reset [get_bd_pins matching_ddr_bus/aresetn]
    assign_bd_address -offset 0x40420000 -range 0x00010000 \
        -target_address_space [get_bd_addr_spaces ${ps7}/Data] [get_bd_addr_segs matching_dma/S_AXI_LITE/Reg]
    assign_bd_address -offset 0x41220000 -range 0x00010000 \
        -target_address_space [get_bd_addr_spaces ${ps7}/Data] [get_bd_addr_segs matching_gpio/S_AXI/Reg]
    assign_bd_address -offset 0x00000000 -range 0x20000000 \
        -target_address_space [get_bd_addr_spaces matching_dma/Data_S2MM] [get_bd_addr_segs ${ps7}/S_AXI_HP1/HP1_DDR_LOWOCM]
    validate_bd_design
    if {[get_property CONFIG.FREQ_HZ [get_bd_pins matching_top/aclk]] != 100000000} { error "Matching requires the shared 100 MHz FCLK" }
    if {[get_property CONFIG.c_prmry_is_aclk_async $dma] != 0} { error "Matching DMA and stream must share one clock" }
    save_bd_design
}

# A standalone validation/test project, not a replacement for the ORB pipeline.
proc matching_dma::create_design {hw_dir} {
    create_bd_design matching_dma_system
    set ps7 [create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7:5.5 processing_system7_0]
    matching_dma::configure_ps7 $ps7
    set_property -dict [list CONFIG.PCW_USE_M_AXI_GP0 {1} CONFIG.PCW_USE_S_AXI_HP0 {0} CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {100} CONFIG.PCW_FPGA_FCLK0_ENABLE {1}] $ps7
    create_bd_intf_port -mode Master -vlnv xilinx.com:interface:ddrx_rtl:1.0 DDR
    create_bd_intf_port -mode Master -vlnv xilinx.com:display_processing_system7:fixedio_rtl:1.0 FIXED_IO
    connect_bd_intf_net [get_bd_intf_ports DDR] [get_bd_intf_pins processing_system7_0/DDR]
    connect_bd_intf_net [get_bd_intf_ports FIXED_IO] [get_bd_intf_pins processing_system7_0/FIXED_IO]
    set ctrl [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 control_bus]
    set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {2}] $ctrl
    connect_bd_intf_net [get_bd_intf_pins processing_system7_0/M_AXI_GP0] [get_bd_intf_pins control_bus/S00_AXI]
    set reset [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 reset_100m]
    foreach {name value} {constant_zero 0 constant_one 1} {
        set cell [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 $name]
        set_property -dict [list CONFIG.CONST_WIDTH {1} CONFIG.CONST_VAL $value] $cell
    }
    set clock [get_bd_pins processing_system7_0/FCLK_CLK0]
    connect_bd_net $clock [get_bd_pins processing_system7_0/M_AXI_GP0_ACLK] [get_bd_pins control_bus/aclk] [get_bd_pins reset_100m/slowest_sync_clk]
    connect_bd_net [get_bd_pins processing_system7_0/FCLK_RESET0_N] [get_bd_pins reset_100m/ext_reset_in]
    connect_bd_net [get_bd_pins constant_one/dout] [get_bd_pins reset_100m/dcm_locked]
    connect_bd_net [get_bd_pins constant_zero/dout] [get_bd_pins reset_100m/aux_reset_in] [get_bd_pins reset_100m/mb_debug_sys_rst]
    connect_bd_net [get_bd_pins reset_100m/interconnect_aresetn] [get_bd_pins control_bus/aresetn]
    matching_dma::add_output_channel $hw_dir processing_system7_0 \
        [get_bd_intf_pins control_bus/M00_AXI] [get_bd_intf_pins control_bus/M01_AXI] $clock \
        [get_bd_pins reset_100m/peripheral_aresetn] [get_bd_pins reset_100m/interconnect_aresetn]
    if {[get_property CONFIG.C_EXT_RESET_HIGH $reset] != 0} { error "PS FCLK reset polarity must be active low" }
}

# Run explicitly in an open, merged ORB block design. Existing HP0 and old MI
# connections are preserved; no board/DDR preset is reapplied to the existing PS.
proc matching_dma::attach_to_orb {hw_dir {ps7 processing_system7_0} {control_bus axi_smc} {reset_cell rst_ps7_0_100M}} {
    set ctrl [get_bd_cells $control_bus]
    if {![string match xilinx.com:ip:smartconnect:* [get_property VLNV $ctrl]]} { error "Expected the existing GP0 SmartConnect" }
    if {[get_property CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ [get_bd_cells $ps7]] != 100} { error "Existing ORB FCLK must be 100 MHz" }
    if {[llength [get_bd_cells -quiet matching_dma]]} { error "Matching output is already attached" }
    set hp1 [get_bd_intf_pins -quiet ${ps7}/S_AXI_HP1]
    if {[llength $hp1] && [llength [get_bd_intf_nets -quiet -of_objects $hp1]]} { error "Existing HP1 is occupied" }
    set count [get_property CONFIG.NUM_MI $ctrl]
    if {$count > 14} { error "Two unused SmartConnect master interfaces are required" }
    set preserved [dict create]
    foreach pin [concat [list ${ps7}/S_AXI_HP0] [lmap i [lrange {0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15} 0 [expr {$count-1}]] {format {%s/M%02d_AXI} $control_bus $i}]] {
        set intf [get_bd_intf_pins -quiet $pin]
        if {[llength $intf]} { dict set preserved $pin [get_bd_intf_nets -quiet -of_objects $intf] }
    }
    foreach name {template_rom hamming_distance_unit best_distance_unit best_template_selector feature_matching_top matching_dma_out feature_matching_dma_top} {
        set path [file normalize [file join $hw_dir shared_sources ${name}.vhd]]
        if {![llength [get_files -quiet $path]]} { add_files -norecurse $path }
    }
    update_compile_order -fileset sources_1
    set_property CONFIG.NUM_MI [expr {$count+2}] $ctrl
    matching_dma::add_output_channel $hw_dir $ps7 \
        [get_bd_intf_pins [format {%s/M%02d_AXI} $control_bus $count]] \
        [get_bd_intf_pins [format {%s/M%02d_AXI} $control_bus [expr {$count+1}]]] \
        [get_bd_pins ${ps7}/FCLK_CLK0] [get_bd_pins ${reset_cell}/peripheral_aresetn] [get_bd_pins ${reset_cell}/interconnect_aresetn]
    dict for {pin net} $preserved {
        if {[get_bd_intf_nets -quiet -of_objects [get_bd_intf_pins $pin]] ne $net} { error "Existing ORB connection changed: $pin" }
    }
    save_bd_design
}
