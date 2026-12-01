library ieee;
use ieee.std_logic_1164.all;

entity feature_matching_dma_top is
    generic (
        TEMPLATE_DIR : string := "../../../../../templates/"
    );
    port (
        aclk : in std_logic;
        aresetn : in std_logic;
        query_metadata : in std_logic_vector(31 downto 0) := (others => '0');
        scan_control : in std_logic_vector(10 downto 0) := (others => '0');
        m_axis_tdata : out std_logic_vector(31 downto 0);
        m_axis_tkeep : out std_logic_vector(3 downto 0);
        m_axis_tvalid : out std_logic;
        m_axis_tready : in std_logic;
        m_axis_tlast : out std_logic
    );
end entity;

architecture structural of feature_matching_dma_top is
    attribute X_INTERFACE_INFO : string;
    attribute X_INTERFACE_PARAMETER : string;
    attribute X_INTERFACE_INFO of aclk : signal is "xilinx.com:signal:clock:1.0 aclk CLK";
    attribute X_INTERFACE_PARAMETER of aclk : signal is
        "XIL_INTERFACENAME aclk, ASSOCIATED_BUSIF m_axis, ASSOCIATED_RESET aresetn, FREQ_HZ 100000000";
    attribute X_INTERFACE_PARAMETER of aresetn : signal is
        "XIL_INTERFACENAME aresetn, POLARITY ACTIVE_LOW";
    attribute X_INTERFACE_INFO of aresetn : signal is "xilinx.com:signal:reset:1.0 aresetn RST";
    attribute X_INTERFACE_INFO of m_axis_tdata : signal is "xilinx.com:interface:axis:1.0 m_axis TDATA";
    attribute X_INTERFACE_INFO of m_axis_tkeep : signal is "xilinx.com:interface:axis:1.0 m_axis TKEEP";
    attribute X_INTERFACE_INFO of m_axis_tvalid : signal is "xilinx.com:interface:axis:1.0 m_axis TVALID";
    attribute X_INTERFACE_INFO of m_axis_tready : signal is "xilinx.com:interface:axis:1.0 m_axis TREADY";
    attribute X_INTERFACE_INFO of m_axis_tlast : signal is "xilinx.com:interface:axis:1.0 m_axis TLAST";
    signal result_valid, result_ready : std_logic;
    signal distance : std_logic_vector(8 downto 0);
    signal template_id : std_logic_vector(3 downto 0);
    signal descriptor_index : std_logic_vector(9 downto 0);
    signal x, y : std_logic_vector(15 downto 0);
    signal scan_resetn : std_logic;
    signal scan_enable : std_logic;
begin
    scan_enable <= scan_control(0);
    scan_resetn <= aresetn and scan_enable;
    matcher : entity work.feature_matching_top
        generic map (TEMPLATE_DIR => TEMPLATE_DIR)
        port map (
            clk => aclk,
            aresetn => scan_resetn,
            query_index => scan_control(10 downto 1),
            query_x => query_metadata(15 downto 0),
            query_y => query_metadata(31 downto 16),
            global_best_x => x,
            global_best_y => y,
            scan_done => open,
            global_best_distance => distance,
            global_best_template => template_id,
            global_best_index => descriptor_index,
            result_valid => result_valid,
            result_ready => result_ready
        );

    dma_output : entity work.matching_dma_out
        port map (
            aclk => aclk,
            aresetn => scan_resetn,
            result_x => x,
            result_y => y,
            result_valid => result_valid,
            result_ready => result_ready,
            result_template => template_id,
            result_distance => distance,
            result_index => descriptor_index,
            m_axis_tdata => m_axis_tdata,
            m_axis_tkeep => m_axis_tkeep,
            m_axis_tvalid => m_axis_tvalid,
            m_axis_tready => m_axis_tready,
            m_axis_tlast => m_axis_tlast
        );
end architecture;
