
# ============================================================
# ZedBoard HDMI output (hdmi_out block, see hw/hdmi/hdmi_out.tcl) - Bank 33
# ============================================================

# HDMI pixel clock
set_property PACKAGE_PIN W18 [get_ports {hdmi_clk}]
set_property IOSTANDARD LVCMOS33 [get_ports {hdmi_clk}]

# HDMI data bus: 16-bit YCbCr 4:2:2
set_property PACKAGE_PIN Y13  [get_ports {hdmi_d[0]}]
set_property PACKAGE_PIN AA13 [get_ports {hdmi_d[1]}]
set_property PACKAGE_PIN AA14 [get_ports {hdmi_d[2]}]
set_property PACKAGE_PIN Y14  [get_ports {hdmi_d[3]}]
set_property PACKAGE_PIN AB15 [get_ports {hdmi_d[4]}]
set_property PACKAGE_PIN AB16 [get_ports {hdmi_d[5]}]
set_property PACKAGE_PIN AA16 [get_ports {hdmi_d[6]}]
set_property PACKAGE_PIN AB17 [get_ports {hdmi_d[7]}]
set_property PACKAGE_PIN AA17 [get_ports {hdmi_d[8]}]
set_property PACKAGE_PIN Y15  [get_ports {hdmi_d[9]}]
set_property PACKAGE_PIN W13  [get_ports {hdmi_d[10]}]
set_property PACKAGE_PIN W15  [get_ports {hdmi_d[11]}]
set_property PACKAGE_PIN V15  [get_ports {hdmi_d[12]}]
set_property PACKAGE_PIN U17  [get_ports {hdmi_d[13]}]
set_property PACKAGE_PIN V14  [get_ports {hdmi_d[14]}]
set_property PACKAGE_PIN V13  [get_ports {hdmi_d[15]}]

set_property IOSTANDARD LVCMOS33 [get_ports {hdmi_d[*]}]

# Horizontal sync
set_property PACKAGE_PIN V17 [get_ports {hdmi_hsync}]
set_property IOSTANDARD LVCMOS33 [get_ports {hdmi_hsync}]

# Vertical sync
set_property PACKAGE_PIN W17 [get_ports {hdmi_vsync}]
set_property IOSTANDARD LVCMOS33 [get_ports {hdmi_vsync}]

# Data enable (active video)
set_property PACKAGE_PIN U16 [get_ports {hdmi_de}]
set_property IOSTANDARD LVCMOS33 [get_ports {hdmi_de}]

# Put the last register of data, syncs and DE in the I/O pad itself, so all
# 19 signals leave the FPGA with the same delay (matters at 148.5 MHz / 1080p)
set_property IOB TRUE [get_ports {hdmi_d[*] hdmi_hsync hdmi_vsync hdmi_de}]

# HDMI I2C
set_property PACKAGE_PIN AA18 [get_ports {hdmi_iic_scl_io}]
set_property PACKAGE_PIN Y16  [get_ports {hdmi_iic_sda_io}]

set_property IOSTANDARD LVCMOS33 [get_ports {hdmi_iic_scl_io}]
set_property IOSTANDARD LVCMOS33 [get_ports {hdmi_iic_sda_io}]

set_property PULLUP true [get_ports {hdmi_iic_scl_io hdmi_iic_sda_io}]

# Status LEDs: LD0 = video locked, LD1 = underflow
set_property PACKAGE_PIN T22 [get_ports hdmi_led_locked]
set_property PACKAGE_PIN T21 [get_ports hdmi_led_underflow]
set_property IOSTANDARD LVCMOS33 [get_ports {hdmi_led_locked hdmi_led_underflow}]
# LEDs have no timing requirements
set_false_path -to [get_ports {hdmi_led_locked hdmi_led_underflow}]
