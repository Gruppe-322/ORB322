# hdmi_out.tcl - the HDMI output system as one block for a block design.
#
# Creates a hierarchical block "hdmi_out" that holds everything the HDMI picture
# needs: AXI VDMA (reads the picture from DDR), AXI4-Stream Data FIFO (moves it
# from 100 MHz to the pixel clock), video_stream_out (timing +
# RGB -> YCbCr 4:2:2), clocking wizard (pixel clock; video_out sends it, inverted by an ODDR, to the HDMI
# clock pin), reset block for the pixel clock, and AXI IIC (sets up the ADV7511).
#
# Resolution: HDMI_RES below.
#   1080 = 1920 x 1080 @ 60 Hz: pixel clock 148.5 MHz, 64-bit VDMA (2 pixels per
#          beat, because 1 pixel per beat at 100 MHz is too slow for 1080p)
#   720  = 1280 x 720 @ 60 Hz:  pixel clock 74.25 MHz, 32-bit VDMA
# The board programs must use the same size: hdmi_show.sh picture.png 1080p
# (default) or 720p, and WIDTH/HEIGHT in sw/hdmi/orb_hdmi/hdmi.h.
#
# Needs in the project: hw/hdmi/sources/video_stream_out.vhd, video_timing.vhd,
# rgb_to_ycbcr422.vhd (module reference) and hw/hdmi/constraints/hdmi.xdc.
#
# ---------------------------------------------------------------------------
# hw/shared_bd/orb_system.tcl ALREADY contains hdmi_out (1080p), so
# create_project.tcl builds ORB + HDMI without this file. It is only needed
# to add hdmi_out to another block design, or to rebuild it with another
# HDMI_RES (remove hdmi_out from orb_system first). Then, in Tcl Console:
#
#   source C:/path/to/ORB322/hw/hdmi/hdmi_out.tcl
#   add_hdmi_out
#   validate_bd_design
#   save_bd_design
#   write_bd_tcl -force C:/path/to/ORB322/hw/shared_bd/orb_system.tcl
#
# After write_bd_tcl, change CONFIG.TEMPLATE_DIR in orb_system.tcl back to the
# relative path (see hw/hdmi/README.md), or the build only works on your PC.
# ---------------------------------------------------------------------------
#
# What add_hdmi_out connects:
#   processing_system7_0  : S_AXI_HP1 turned on, hdmi_out reads DDR through it
#                           (HP0 stays for the ORB DMA/DataMover)
#   axi_smc               : one more master port -> hdmi_out/S_AXI (registers)
#   FCLK_CLK0 (100 MHz)   : hdmi_out/aclk and S_AXI_HP1_ACLK
#   rst_ps7_0_100M        : peripheral_aresetn -> hdmi_out/aresetn
#   External ports        : hdmi_clk, hdmi_d[15:0], hdmi_hsync, hdmi_vsync,
#                           hdmi_de, hdmi_iic, hdmi_led_locked, hdmi_led_underflow
#                           (pins in hw/hdmi/constraints/hdmi.xdc)
#   Addresses             : VDMA registers 0x43000000, IIC 0x41600000
#                           (what show_png, hdmi_init and adv_input expect)


# Screen resolution: 1080 or 720 (see the top of this file)
set HDMI_RES 1080


# Builds the hierarchy itself. parentCell: "" or "/" for the top level.
proc create_hier_cell_hdmi_out { parentCell nameHier } {

    switch -- $::HDMI_RES {
        1080    { set pixel_mhz 148.500; set pixels_per_beat 2 }
        720     { set pixel_mhz 74.250;  set pixels_per_beat 1 }
        default { error "create_hier_cell_hdmi_out: HDMI_RES must be 1080 or 720, not <$::HDMI_RES>" }
    }
    set stream_bits  [expr {32 * $pixels_per_beat}]
    set stream_bytes [expr {4 * $pixels_per_beat}]
    puts "hdmi_out: $::HDMI_RES p, pixel clock $pixel_mhz MHz, $stream_bits-bit VDMA stream"

    if { $parentCell eq "" } { set parentCell / }
    set parentObj [get_bd_cells $parentCell]
    if { $parentObj eq "" } {
        error "create_hier_cell_hdmi_out: cannot find parent cell <$parentCell>"
    }

    set oldCurInst [current_bd_instance .]
    current_bd_instance $parentObj

    set hier_obj [create_bd_cell -type hier $nameHier]
    current_bd_instance $hier_obj

    # ---- Pins on the outside of the block --------------------------------
    # Control registers of the VDMA and the IIC (from the processor, M_AXI_GP0)
    create_bd_intf_pin -mode Slave  -vlnv xilinx.com:interface:aximm_rtl:1.0 S_AXI
    # Picture reads from DDR (to a processor HP port)
    create_bd_intf_pin -mode Master -vlnv xilinx.com:interface:aximm_rtl:1.0 M_AXI_MM2S
    # I2C to the ADV7511
    create_bd_intf_pin -mode Master -vlnv xilinx.com:interface:iic_rtl:1.0 IIC

    create_bd_pin -dir I -type clk aclk          ;# 100 MHz (FCLK_CLK0)
    create_bd_pin -dir I -type rst aresetn       ;# reset for the 100 MHz side
    create_bd_pin -dir O -type clk mem_clk       ;# 150 MHz for the picture reads: drive S_AXI_HP1_ACLK with it

    create_bd_pin -dir O              hdmi_clk   ;# pixel clock, inverted by an ODDR
    create_bd_pin -dir O -from 15 -to 0 hdmi_d   ;# YCbCr 4:2:2 data
    create_bd_pin -dir O              hdmi_hsync
    create_bd_pin -dir O              hdmi_vsync
    create_bd_pin -dir O              hdmi_de
    create_bd_pin -dir O              led_locked    ;# picture aligned
    create_bd_pin -dir O              led_underflow ;# FIFO ran empty once
    create_bd_pin -dir O -type intr   iic_irq       ;# optional, not needed

    # ---- Blocks -----------------------------------------------------------
    # Splits the register bus between the VDMA and the IIC
    set axi_smc_hdmi [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 axi_smc_hdmi]
    set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {2}] $axi_smc_hdmi

    # Reads one picture from DDR over and over (read channel only).
    # 1080p: 64 bits (2 pixels) per beat on both sides. 1080p60 needs about
    # 500 MB/s. The memory side runs at 150 MHz (mem_clk, 1.2 GB/s): at
    # 100 MHz (800 MB/s) the HP port could not keep up reliably, because the
    # AXI3 port splits the VDMA bursts, and ORB shares the DDR. Every miss
    # blanked a frame (picture blinked, LD1 on).
    set axi_vdma [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_vdma:6.3 axi_vdma]
    set_property -dict [list \
        CONFIG.c_include_s2mm {0} \
        CONFIG.c_num_fstores {1} \
        CONFIG.c_m_axi_mm2s_data_width $stream_bits \
        CONFIG.c_m_axis_mm2s_tdata_width $stream_bits \
        CONFIG.c_mm2s_max_burst_length {64} \
        CONFIG.c_mm2s_linebuffer_depth {512} \
    ] $axi_vdma

    # AXI4 (VDMA) -> AXI3 (HP port) conversion
    set mem_intercon [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_interconnect:2.1 mem_intercon]
    set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] $mem_intercon

    # Picture stream: written at 150 MHz (mem_clk), read at the pixel clock
    set stream_fifo [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 stream_fifo]
    set_property -dict [list \
        CONFIG.FIFO_DEPTH {4096} \
        CONFIG.IS_ACLK_ASYNC {1} \
        CONFIG.TDATA_NUM_BYTES $stream_bytes \
    ] $stream_fifo

    # Pixel clock (74.25 or 148.5 MHz). The HDMI clock pin gets it through an
    # ODDR inside video_out (inverted, so the ADV7511 samples in the middle of
    # each pixel, with the same fixed pad delay as the data).
    set clk_wiz [create_bd_cell -type ip -vlnv xilinx.com:ip:clk_wiz:6.0 clk_wiz]
    set_property -dict [list \
        CONFIG.PRIM_SOURCE {No_buffer} \
        CONFIG.PRIM_IN_FREQ {100.000} \
        CONFIG.NUM_OUT_CLKS {1} \
        CONFIG.CLKOUT1_REQUESTED_OUT_FREQ $pixel_mhz \
    ] $clk_wiz

    # Memory-side clock: 100 -> 150 MHz exactly, in its own clocking wizard so
    # the pixel clock above stays exact
    set clk_wiz_mem [create_bd_cell -type ip -vlnv xilinx.com:ip:clk_wiz:6.0 clk_wiz_mem]
    set_property -dict [list \
        CONFIG.PRIM_SOURCE {No_buffer} \
        CONFIG.PRIM_IN_FREQ {100.000} \
        CONFIG.NUM_OUT_CLKS {1} \
        CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {150.000} \
    ] $clk_wiz_mem

    # Reset for the memory side: released when clk_wiz_mem is locked
    set rst_mem [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst_mem]

    # clk_wiz reset is active high, the AXI reset is active low
    set rst_invert [create_bd_cell -type ip -vlnv xilinx.com:ip:util_vector_logic:2.0 rst_invert]
    set_property -dict [list CONFIG.C_OPERATION {not} CONFIG.C_SIZE {1}] $rst_invert

    # Reset for the pixel clock side: released when clk_wiz is locked
    set rst_pixel [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst_pixel]
    set_property CONFIG.C_AUX_RESET_HIGH {0} $rst_pixel
    set const_one  [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 const_one]
    set const_zero [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 const_zero]
    set_property CONFIG.CONST_VAL {0} $const_zero

    # Timing, frame alignment and RGB -> YCbCr 4:2:2 (our VHDL)
    if { [catch {set video_out [create_bd_cell -type module -reference video_stream_out video_out]} errmsg] } {
        current_bd_instance $oldCurInst
        error "Cannot create video_stream_out. Add video_stream_out.vhd, video_timing.vhd and rgb_to_ycbcr422.vhd to the project. ($errmsg)"
    }
    # Set before connecting: PIXELS_PER_BEAT sets the width of s_axis_tdata
    set_property -dict [list \
        CONFIG.RESOLUTION $::HDMI_RES \
        CONFIG.PIXELS_PER_BEAT $pixels_per_beat \
    ] $video_out

    # Sets up the ADV7511 over I2C
    set axi_iic [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_iic:2.1 axi_iic]

    # ---- Bus connections --------------------------------------------------
    connect_bd_intf_net [get_bd_intf_pins S_AXI]                [get_bd_intf_pins axi_smc_hdmi/S00_AXI]
    connect_bd_intf_net [get_bd_intf_pins axi_smc_hdmi/M00_AXI] [get_bd_intf_pins axi_vdma/S_AXI_LITE]
    connect_bd_intf_net [get_bd_intf_pins axi_smc_hdmi/M01_AXI] [get_bd_intf_pins axi_iic/S_AXI]
    connect_bd_intf_net [get_bd_intf_pins axi_vdma/M_AXI_MM2S]  [get_bd_intf_pins mem_intercon/S00_AXI]
    connect_bd_intf_net [get_bd_intf_pins mem_intercon/M00_AXI] [get_bd_intf_pins M_AXI_MM2S]
    connect_bd_intf_net [get_bd_intf_pins axi_vdma/M_AXIS_MM2S] [get_bd_intf_pins stream_fifo/S_AXIS]
    connect_bd_intf_net [get_bd_intf_pins stream_fifo/M_AXIS]   [get_bd_intf_pins video_out/s_axis]
    connect_bd_intf_net [get_bd_intf_pins axi_iic/IIC]          [get_bd_intf_pins IIC]

    # ---- 100 MHz clock and reset (registers) -------------------------------
    connect_bd_net [get_bd_pins aclk] \
        [get_bd_pins axi_smc_hdmi/aclk] \
        [get_bd_pins axi_vdma/s_axi_lite_aclk] \
        [get_bd_pins axi_iic/s_axi_aclk] \
        [get_bd_pins clk_wiz/clk_in1] \
        [get_bd_pins clk_wiz_mem/clk_in1]
    connect_bd_net [get_bd_pins aresetn] \
        [get_bd_pins axi_smc_hdmi/aresetn] \
        [get_bd_pins axi_vdma/axi_resetn] \
        [get_bd_pins axi_iic/s_axi_aresetn] \
        [get_bd_pins rst_mem/ext_reset_in] \
        [get_bd_pins rst_invert/Op1]
    connect_bd_net [get_bd_pins rst_invert/Res] [get_bd_pins clk_wiz/reset] [get_bd_pins clk_wiz_mem/reset]

    # ---- 150 MHz clock and reset (picture reads from DDR) ------------------
    connect_bd_net [get_bd_pins clk_wiz_mem/clk_out1] \
        [get_bd_pins mem_clk] \
        [get_bd_pins rst_mem/slowest_sync_clk] \
        [get_bd_pins axi_vdma/m_axi_mm2s_aclk] \
        [get_bd_pins axi_vdma/m_axis_mm2s_aclk] \
        [get_bd_pins mem_intercon/ACLK] \
        [get_bd_pins mem_intercon/S00_ACLK] \
        [get_bd_pins mem_intercon/M00_ACLK] \
        [get_bd_pins stream_fifo/s_axis_aclk]
    connect_bd_net [get_bd_pins clk_wiz_mem/locked] [get_bd_pins rst_mem/dcm_locked]
    connect_bd_net [get_bd_pins rst_mem/interconnect_aresetn] \
        [get_bd_pins mem_intercon/ARESETN] \
        [get_bd_pins mem_intercon/S00_ARESETN] \
        [get_bd_pins mem_intercon/M00_ARESETN]
    connect_bd_net [get_bd_pins rst_mem/peripheral_aresetn] [get_bd_pins stream_fifo/s_axis_aresetn]

    # ---- Pixel clock and reset --------------------------------------------
    connect_bd_net [get_bd_pins clk_wiz/clk_out1] \
        [get_bd_pins rst_pixel/slowest_sync_clk] \
        [get_bd_pins stream_fifo/m_axis_aclk] \
        [get_bd_pins video_out/pixel_clk]
    connect_bd_net [get_bd_pins video_out/hdmi_clk] [get_bd_pins hdmi_clk]
    connect_bd_net [get_bd_pins clk_wiz/locked]   [get_bd_pins rst_pixel/dcm_locked]
    connect_bd_net [get_bd_pins const_one/dout] \
        [get_bd_pins rst_pixel/ext_reset_in] \
        [get_bd_pins rst_pixel/aux_reset_in]
    connect_bd_net [get_bd_pins const_zero/dout] [get_bd_pins rst_pixel/mb_debug_sys_rst]
    connect_bd_net [get_bd_pins rst_pixel/peripheral_aresetn] [get_bd_pins video_out/resetn]

    # ---- Video outputs ----------------------------------------------------
    connect_bd_net [get_bd_pins video_out/ycbcr_data]   [get_bd_pins hdmi_d]
    connect_bd_net [get_bd_pins video_out/hsync]        [get_bd_pins hdmi_hsync]
    connect_bd_net [get_bd_pins video_out/vsync]        [get_bd_pins hdmi_vsync]
    connect_bd_net [get_bd_pins video_out/video_active] [get_bd_pins hdmi_de]
    connect_bd_net [get_bd_pins video_out/locked]       [get_bd_pins led_locked]
    connect_bd_net [get_bd_pins video_out/underflow]    [get_bd_pins led_underflow]
    connect_bd_net [get_bd_pins axi_iic/iic2intc_irpt]  [get_bd_pins iic_irq]

    current_bd_instance $oldCurInst
    return $hier_obj
}


# Adds hdmi_out to the open block design and connects it to the processor.
# The default cell names are the ones in orb_system.
proc add_hdmi_out { {ps processing_system7_0} {smc axi_smc} {rst rst_ps7_0_100M} {name hdmi_out} } {

    foreach c [list $ps $smc $rst] {
        if { [get_bd_cells -quiet /$c] eq "" } { error "add_hdmi_out: no cell named <$c> in the block design" }
    }
    if { [get_bd_cells -quiet /$name] ne "" } { error "add_hdmi_out: <$name> is already in the block design" }

    # HP1 for the picture reads, so HDMI and ORB don't share one memory port
    set_property CONFIG.PCW_USE_S_AXI_HP1 {1} [get_bd_cells /$ps]

    create_hier_cell_hdmi_out / $name

    # Register access: one more master port on the existing SmartConnect
    set n [get_property CONFIG.NUM_MI [get_bd_cells /$smc]]
    set_property CONFIG.NUM_MI [expr {$n + 1}] [get_bd_cells /$smc]
    connect_bd_intf_net [get_bd_intf_pins /$smc/M[format %02d $n]_AXI] [get_bd_intf_pins /$name/S_AXI]

    # Picture reads
    connect_bd_intf_net [get_bd_intf_pins /$name/M_AXI_MM2S] [get_bd_intf_pins /$ps/S_AXI_HP1]

    # Clock and reset (joins the existing nets)
    connect_bd_net [get_bd_pins /$ps/FCLK_CLK0] [get_bd_pins /$name/aclk]
    # HP1 runs at hdmi_out's 150 MHz memory clock (enough bandwidth for 1080p)
    connect_bd_net [get_bd_pins /$name/mem_clk] [get_bd_pins /$ps/S_AXI_HP1_ACLK]
    connect_bd_net [get_bd_pins /$rst/peripheral_aresetn] [get_bd_pins /$name/aresetn]

    # External ports (names must match hw/hdmi/constraints/hdmi.xdc)
    create_bd_port -dir O hdmi_clk
    create_bd_port -dir O -from 15 -to 0 hdmi_d
    create_bd_port -dir O hdmi_hsync
    create_bd_port -dir O hdmi_vsync
    create_bd_port -dir O hdmi_de
    create_bd_port -dir O hdmi_led_locked
    create_bd_port -dir O hdmi_led_underflow
    create_bd_intf_port -mode Master -vlnv xilinx.com:interface:iic_rtl:1.0 hdmi_iic

    connect_bd_net [get_bd_pins /$name/hdmi_clk]      [get_bd_ports hdmi_clk]
    connect_bd_net [get_bd_pins /$name/hdmi_d]        [get_bd_ports hdmi_d]
    connect_bd_net [get_bd_pins /$name/hdmi_hsync]    [get_bd_ports hdmi_hsync]
    connect_bd_net [get_bd_pins /$name/hdmi_vsync]    [get_bd_ports hdmi_vsync]
    connect_bd_net [get_bd_pins /$name/hdmi_de]       [get_bd_ports hdmi_de]
    connect_bd_net [get_bd_pins /$name/led_locked]    [get_bd_ports hdmi_led_locked]
    connect_bd_net [get_bd_pins /$name/led_underflow] [get_bd_ports hdmi_led_underflow]
    connect_bd_intf_net [get_bd_intf_pins /$name/IIC] [get_bd_intf_ports hdmi_iic]

    # Addresses: the same as the standalone HDMI design, so the board
    # programs (show_png, hdmi_init, adv_input) work unchanged
    set ps_data [get_bd_addr_spaces /$ps/Data]
    assign_bd_address -offset 0x43000000 -range 0x00010000 -target_address_space $ps_data \
        [get_bd_addr_segs /$name/axi_vdma/S_AXI_LITE/Reg] -force
    assign_bd_address -offset 0x41600000 -range 0x00010000 -target_address_space $ps_data \
        [get_bd_addr_segs /$name/axi_iic/S_AXI/Reg] -force
    assign_bd_address -offset 0x00000000 -range 0x20000000 \
        -target_address_space [get_bd_addr_spaces /$name/axi_vdma/Data_MM2S] \
        [get_bd_addr_segs /$ps/S_AXI_HP1/HP1_DDR_LOWOCM] -force

    puts "hdmi_out added. Now run: validate_bd_design; save_bd_design"
}
