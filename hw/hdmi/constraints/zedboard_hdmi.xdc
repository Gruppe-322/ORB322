
# ============================================================
# ZedBoard HDMI output - Bank 33
# ============================================================

# HDMI pixel clock
set_property PACKAGE_PIN W18 [get_ports {hdmi_pixel_clk}]
set_property IOSTANDARD LVCMOS33 [get_ports {hdmi_pixel_clk}]

# HDMI data bus: 16-bit YCbCr 4:2:2
set_property PACKAGE_PIN Y13  [get_ports {ycbcr_data_0[0]}]
set_property PACKAGE_PIN AA13 [get_ports {ycbcr_data_0[1]}]
set_property PACKAGE_PIN AA14 [get_ports {ycbcr_data_0[2]}]
set_property PACKAGE_PIN Y14  [get_ports {ycbcr_data_0[3]}]
set_property PACKAGE_PIN AB15 [get_ports {ycbcr_data_0[4]}]
set_property PACKAGE_PIN AB16 [get_ports {ycbcr_data_0[5]}]
set_property PACKAGE_PIN AA16 [get_ports {ycbcr_data_0[6]}]
set_property PACKAGE_PIN AB17 [get_ports {ycbcr_data_0[7]}]
set_property PACKAGE_PIN AA17 [get_ports {ycbcr_data_0[8]}]
set_property PACKAGE_PIN Y15  [get_ports {ycbcr_data_0[9]}]
set_property PACKAGE_PIN W13  [get_ports {ycbcr_data_0[10]}]
set_property PACKAGE_PIN W15  [get_ports {ycbcr_data_0[11]}]
set_property PACKAGE_PIN V15  [get_ports {ycbcr_data_0[12]}]
set_property PACKAGE_PIN U17  [get_ports {ycbcr_data_0[13]}]
set_property PACKAGE_PIN V14  [get_ports {ycbcr_data_0[14]}]
set_property PACKAGE_PIN V13  [get_ports {ycbcr_data_0[15]}]

set_property IOSTANDARD LVCMOS33 [get_ports {ycbcr_data_0[*]}]

# Horizontal sync
set_property PACKAGE_PIN V17 [get_ports {hsync_1}]
set_property IOSTANDARD LVCMOS33 [get_ports {hsync_1}]

# Vertical sync
set_property PACKAGE_PIN W17 [get_ports {vsync_1}]
set_property IOSTANDARD LVCMOS33 [get_ports {vsync_1}]

# Data enable (active video)
set_property PACKAGE_PIN U16 [get_ports {video_active_1}]
set_property IOSTANDARD LVCMOS33 [get_ports {video_active_1}]

# HDMI I2C
set_property PACKAGE_PIN AA18 [get_ports {iic_rtl_scl_io}]
set_property PACKAGE_PIN Y16  [get_ports {iic_rtl_sda_io}]

set_property IOSTANDARD LVCMOS33 [get_ports {iic_rtl_scl_io}]
set_property IOSTANDARD LVCMOS33 [get_ports {iic_rtl_sda_io}]

set_property PULLUP true [get_ports {iic_rtl_scl_io iic_rtl_sda_io}]

# Status LEDs: LD0 = video locked, LD1 = underflow
set_property PACKAGE_PIN T22 [get_ports led_locked]
set_property PACKAGE_PIN T21 [get_ports led_underflow]
set_property IOSTANDARD LVCMOS33 [get_ports {led_locked led_underflow}]
# LEDs have no timing requirements
set_false_path -to [get_ports {led_locked led_underflow}]
