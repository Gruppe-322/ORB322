-- (c) Copyright 1986-2022 Xilinx, Inc. All Rights Reserved.
-- (c) Copyright 2022-2026 Advanced Micro Devices, Inc. All rights reserved.
-- 
-- This file contains confidential and proprietary information
-- of AMD and is protected under U.S. and international copyright
-- and other intellectual property laws.
-- 
-- DISCLAIMER
-- This disclaimer is not a license and does not grant any
-- rights to the materials distributed herewith. Except as
-- otherwise provided in a valid license issued to you by
-- AMD, and to the maximum extent permitted by applicable
-- law: (1) THESE MATERIALS ARE MADE AVAILABLE "AS IS" AND
-- WITH ALL FAULTS, AND AMD HEREBY DISCLAIMS ALL WARRANTIES
-- AND CONDITIONS, EXPRESS, IMPLIED, OR STATUTORY, INCLUDING
-- BUT NOT LIMITED TO WARRANTIES OF MERCHANTABILITY, NON-
-- INFRINGEMENT, OR FITNESS FOR ANY PARTICULAR PURPOSE; and
-- (2) AMD shall not be liable (whether in contract or tort,
-- including negligence, or under any other theory of
-- liability) for any loss or damage of any kind or nature
-- related to, arising under or in connection with these
-- materials, including for any direct, or any indirect,
-- special, incidental, or consequential loss or damage
-- (including loss of data, profits, goodwill, or any type of
-- loss or damage suffered as a result of any action brought
-- by a third party) even if such damage or loss was
-- reasonably foreseeable or AMD had been advised of the
-- possibility of the same.
-- 
-- CRITICAL APPLICATIONS
-- AMD products are not designed or intended to be fail-
-- safe, or for use in any application requiring fail-safe
-- performance, such as life-support or safety devices or
-- systems, Class III medical devices, nuclear facilities,
-- applications related to the deployment of airbags, or any
-- other applications that could lead to death, personal
-- injury, or severe property or environmental damage
-- (individually and collectively, "Critical
-- Applications"). Customer assumes the sole risk and
-- liability of any use of AMD products in Critical
-- Applications, subject only to applicable laws and
-- regulations governing limitations on product liability.
-- 
-- THIS COPYRIGHT NOTICE AND DISCLAIMER MUST BE RETAINED AS
-- PART OF THIS FILE AT ALL TIMES.
-- 
-- DO NOT MODIFY THIS FILE.

-- IP VLNV: xilinx.com:module_ref:patch_reader:1.0
-- IP Revision: 1

LIBRARY ieee;
USE ieee.std_logic_1164.ALL;
USE ieee.numeric_std.ALL;

ENTITY orb_system_patch_reader_0_0 IS
  PORT (
    aclk : IN STD_LOGIC;
    aresetn : IN STD_LOGIC;
    s_axis_kp_tdata : IN STD_LOGIC_VECTOR(31 DOWNTO 0);
    s_axis_kp_tvalid : IN STD_LOGIC;
    s_axis_kp_tready : OUT STD_LOGIC;
    m_axis_cmd_tdata : OUT STD_LOGIC_VECTOR(71 DOWNTO 0);
    m_axis_cmd_tvalid : OUT STD_LOGIC;
    m_axis_cmd_tready : IN STD_LOGIC;
    s_axis_sts_tdata : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
    s_axis_sts_tvalid : IN STD_LOGIC;
    s_axis_sts_tready : OUT STD_LOGIC;
    m_axis_kp_tdata : OUT STD_LOGIC_VECTOR(31 DOWNTO 0);
    m_axis_kp_tvalid : OUT STD_LOGIC;
    m_axis_kp_tready : IN STD_LOGIC
  );
END orb_system_patch_reader_0_0;

ARCHITECTURE orb_system_patch_reader_0_0_arch OF orb_system_patch_reader_0_0 IS
  ATTRIBUTE DowngradeIPIdentifiedWarnings : STRING;
  ATTRIBUTE DowngradeIPIdentifiedWarnings OF orb_system_patch_reader_0_0_arch: ARCHITECTURE IS "yes";
  COMPONENT patch_reader IS
    PORT (
      aclk : IN STD_LOGIC;
      aresetn : IN STD_LOGIC;
      s_axis_kp_tdata : IN STD_LOGIC_VECTOR(31 DOWNTO 0);
      s_axis_kp_tvalid : IN STD_LOGIC;
      s_axis_kp_tready : OUT STD_LOGIC;
      m_axis_cmd_tdata : OUT STD_LOGIC_VECTOR(71 DOWNTO 0);
      m_axis_cmd_tvalid : OUT STD_LOGIC;
      m_axis_cmd_tready : IN STD_LOGIC;
      s_axis_sts_tdata : IN STD_LOGIC_VECTOR(7 DOWNTO 0);
      s_axis_sts_tvalid : IN STD_LOGIC;
      s_axis_sts_tready : OUT STD_LOGIC;
      m_axis_kp_tdata : OUT STD_LOGIC_VECTOR(31 DOWNTO 0);
      m_axis_kp_tvalid : OUT STD_LOGIC;
      m_axis_kp_tready : IN STD_LOGIC
    );
  END COMPONENT patch_reader;
  ATTRIBUTE X_CORE_INFO : STRING;
  ATTRIBUTE X_CORE_INFO OF orb_system_patch_reader_0_0_arch: ARCHITECTURE IS "patch_reader,Vivado 2026.1";
  ATTRIBUTE CHECK_LICENSE_TYPE : STRING;
  ATTRIBUTE CHECK_LICENSE_TYPE OF orb_system_patch_reader_0_0_arch : ARCHITECTURE IS "orb_system_patch_reader_0_0,patch_reader,{}";
  ATTRIBUTE CORE_GENERATION_INFO : STRING;
  ATTRIBUTE CORE_GENERATION_INFO OF orb_system_patch_reader_0_0_arch: ARCHITECTURE IS "orb_system_patch_reader_0_0,patch_reader,{x_ipProduct=Vivado 2026.1,x_ipVendor=xilinx.com,x_ipLibrary=module_ref,x_ipName=patch_reader,x_ipVersion=1.0,x_ipCoreRevision=1,x_ipLanguage=VHDL,x_ipSimLanguage=MIXED}";
  ATTRIBUTE IP_DEFINITION_SOURCE : STRING;
  ATTRIBUTE IP_DEFINITION_SOURCE OF orb_system_patch_reader_0_0_arch: ARCHITECTURE IS "module_ref";
  ATTRIBUTE X_INTERFACE_INFO : STRING;
  ATTRIBUTE X_INTERFACE_MODE : STRING;
  ATTRIBUTE X_INTERFACE_PARAMETER : STRING;
  ATTRIBUTE X_INTERFACE_INFO OF aclk: SIGNAL IS "xilinx.com:signal:clock:1.0 aclk CLK";
  ATTRIBUTE X_INTERFACE_MODE OF aclk: SIGNAL IS "slave aclk";
  ATTRIBUTE X_INTERFACE_PARAMETER OF aclk: SIGNAL IS "XIL_INTERFACENAME aclk, ASSOCIATED_BUSIF m_axis_cmd:m_axis_kp:s_axis_kp:s_axis_sts, ASSOCIATED_RESET aresetn, FREQ_HZ 100000000, FREQ_TOLERANCE_HZ 0, PHASE 0.0, CLK_DOMAIN orb_system_processing_system7_0_0_FCLK_CLK0, INSERT_VIP 0";
  ATTRIBUTE X_INTERFACE_INFO OF aresetn: SIGNAL IS "xilinx.com:signal:reset:1.0 aresetn RST";
  ATTRIBUTE X_INTERFACE_MODE OF aresetn: SIGNAL IS "slave aresetn";
  ATTRIBUTE X_INTERFACE_PARAMETER OF aresetn: SIGNAL IS "XIL_INTERFACENAME aresetn, POLARITY ACTIVE_LOW, INSERT_VIP 0";
  ATTRIBUTE X_INTERFACE_INFO OF m_axis_cmd_tdata: SIGNAL IS "xilinx.com:interface:axis:1.0 m_axis_cmd TDATA";
  ATTRIBUTE X_INTERFACE_MODE OF m_axis_cmd_tdata: SIGNAL IS "master m_axis_cmd";
  ATTRIBUTE X_INTERFACE_PARAMETER OF m_axis_cmd_tdata: SIGNAL IS "XIL_INTERFACENAME m_axis_cmd, TDATA_NUM_BYTES 9, TDEST_WIDTH 0, TID_WIDTH 0, TUSER_WIDTH 0, HAS_TREADY 1, HAS_TSTRB 0, HAS_TKEEP 0, HAS_TLAST 0, FREQ_HZ 100000000, PHASE 0.0, CLK_DOMAIN orb_system_processing_system7_0_0_FCLK_CLK0, LAYERED_METADATA undef, INSERT_VIP 0";
  ATTRIBUTE X_INTERFACE_INFO OF m_axis_cmd_tready: SIGNAL IS "xilinx.com:interface:axis:1.0 m_axis_cmd TREADY";
  ATTRIBUTE X_INTERFACE_INFO OF m_axis_cmd_tvalid: SIGNAL IS "xilinx.com:interface:axis:1.0 m_axis_cmd TVALID";
  ATTRIBUTE X_INTERFACE_INFO OF m_axis_kp_tdata: SIGNAL IS "xilinx.com:interface:axis:1.0 m_axis_kp TDATA";
  ATTRIBUTE X_INTERFACE_MODE OF m_axis_kp_tdata: SIGNAL IS "master m_axis_kp";
  ATTRIBUTE X_INTERFACE_PARAMETER OF m_axis_kp_tdata: SIGNAL IS "XIL_INTERFACENAME m_axis_kp, TDATA_NUM_BYTES 4, TDEST_WIDTH 0, TID_WIDTH 0, TUSER_WIDTH 0, HAS_TREADY 1, HAS_TSTRB 0, HAS_TKEEP 0, HAS_TLAST 0, FREQ_HZ 100000000, PHASE 0.0, CLK_DOMAIN orb_system_processing_system7_0_0_FCLK_CLK0, LAYERED_METADATA undef, INSERT_VIP 0";
  ATTRIBUTE X_INTERFACE_INFO OF m_axis_kp_tready: SIGNAL IS "xilinx.com:interface:axis:1.0 m_axis_kp TREADY";
  ATTRIBUTE X_INTERFACE_INFO OF m_axis_kp_tvalid: SIGNAL IS "xilinx.com:interface:axis:1.0 m_axis_kp TVALID";
  ATTRIBUTE X_INTERFACE_INFO OF s_axis_kp_tdata: SIGNAL IS "xilinx.com:interface:axis:1.0 s_axis_kp TDATA";
  ATTRIBUTE X_INTERFACE_MODE OF s_axis_kp_tdata: SIGNAL IS "slave s_axis_kp";
  ATTRIBUTE X_INTERFACE_PARAMETER OF s_axis_kp_tdata: SIGNAL IS "XIL_INTERFACENAME s_axis_kp, TDATA_NUM_BYTES 4, TDEST_WIDTH 0, TID_WIDTH 0, TUSER_WIDTH 0, HAS_TREADY 1, HAS_TSTRB 0, HAS_TKEEP 0, HAS_TLAST 0, FREQ_HZ 100000000, PHASE 0.0, CLK_DOMAIN orb_system_processing_system7_0_0_FCLK_CLK0, LAYERED_METADATA undef, INSERT_VIP 0";
  ATTRIBUTE X_INTERFACE_INFO OF s_axis_kp_tready: SIGNAL IS "xilinx.com:interface:axis:1.0 s_axis_kp TREADY";
  ATTRIBUTE X_INTERFACE_INFO OF s_axis_kp_tvalid: SIGNAL IS "xilinx.com:interface:axis:1.0 s_axis_kp TVALID";
  ATTRIBUTE X_INTERFACE_INFO OF s_axis_sts_tdata: SIGNAL IS "xilinx.com:interface:axis:1.0 s_axis_sts TDATA";
  ATTRIBUTE X_INTERFACE_MODE OF s_axis_sts_tdata: SIGNAL IS "slave s_axis_sts";
  ATTRIBUTE X_INTERFACE_PARAMETER OF s_axis_sts_tdata: SIGNAL IS "XIL_INTERFACENAME s_axis_sts, TDATA_NUM_BYTES 1, TDEST_WIDTH 0, TID_WIDTH 0, TUSER_WIDTH 0, HAS_TREADY 1, HAS_TSTRB 0, HAS_TKEEP 0, HAS_TLAST 0, FREQ_HZ 100000000, PHASE 0.0, CLK_DOMAIN orb_system_processing_system7_0_0_FCLK_CLK0, LAYERED_METADATA undef, INSERT_VIP 0";
  ATTRIBUTE X_INTERFACE_INFO OF s_axis_sts_tready: SIGNAL IS "xilinx.com:interface:axis:1.0 s_axis_sts TREADY";
  ATTRIBUTE X_INTERFACE_INFO OF s_axis_sts_tvalid: SIGNAL IS "xilinx.com:interface:axis:1.0 s_axis_sts TVALID";
BEGIN
  U0 : patch_reader
    PORT MAP (
      aclk => aclk,
      aresetn => aresetn,
      s_axis_kp_tdata => s_axis_kp_tdata,
      s_axis_kp_tvalid => s_axis_kp_tvalid,
      s_axis_kp_tready => s_axis_kp_tready,
      m_axis_cmd_tdata => m_axis_cmd_tdata,
      m_axis_cmd_tvalid => m_axis_cmd_tvalid,
      m_axis_cmd_tready => m_axis_cmd_tready,
      s_axis_sts_tdata => s_axis_sts_tdata,
      s_axis_sts_tvalid => s_axis_sts_tvalid,
      s_axis_sts_tready => s_axis_sts_tready,
      m_axis_kp_tdata => m_axis_kp_tdata,
      m_axis_kp_tvalid => m_axis_kp_tvalid,
      m_axis_kp_tready => m_axis_kp_tready
    );
END orb_system_patch_reader_0_0_arch;
