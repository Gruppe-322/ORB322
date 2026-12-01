library ieee;
use ieee.std_logic_1164.all;

entity feature_matching_dma_top is
    generic (
        TEMPLATE_DIR : string := "../../../../../templates/"
    );
    port (
        aclk : in std_logic;
        aresetn : in std_logic;
        s_axis_desc_tdata : in std_logic_vector(31 downto 0);
        s_axis_desc_tvalid : in std_logic;
        s_axis_desc_tready : out std_logic;
        s_axis_desc_tlast : in std_logic;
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
        "XIL_INTERFACENAME aclk, ASSOCIATED_BUSIF s_axis_desc:m_axis, ASSOCIATED_RESET aresetn, FREQ_HZ 100000000";
    attribute X_INTERFACE_PARAMETER of aresetn : signal is
        "XIL_INTERFACENAME aresetn, POLARITY ACTIVE_LOW";
    attribute X_INTERFACE_INFO of aresetn : signal is "xilinx.com:signal:reset:1.0 aresetn RST";
    attribute X_INTERFACE_INFO of s_axis_desc_tdata : signal is "xilinx.com:interface:axis:1.0 s_axis_desc TDATA";
    attribute X_INTERFACE_INFO of s_axis_desc_tvalid : signal is "xilinx.com:interface:axis:1.0 s_axis_desc TVALID";
    attribute X_INTERFACE_INFO of s_axis_desc_tready : signal is "xilinx.com:interface:axis:1.0 s_axis_desc TREADY";
    attribute X_INTERFACE_INFO of s_axis_desc_tlast : signal is "xilinx.com:interface:axis:1.0 s_axis_desc TLAST";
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
    signal query_descriptor : std_logic_vector(255 downto 0) := (others => '0');
    signal query_x, query_y : std_logic_vector(15 downto 0) := (others => '0');
    signal query_valid : std_logic := '0';
    signal query_ready : std_logic;
    signal input_ready : std_logic;
    signal word_received, last_word_received, query_accepted : std_logic;
    signal descriptor_word : std_logic_vector(31 downto 0);
    signal word_index : natural range 0 to 8 := 0;
begin
    -- Prototype: accept one nine-word rBRIEF packet, then wait for the matcher.
    input_ready <= query_ready and not query_valid and aresetn;
    s_axis_desc_tready <= input_ready;
    word_received <= s_axis_desc_tvalid and input_ready;
    last_word_received <= word_received when word_index = 8 else '0';
    query_accepted <= query_valid and query_ready;

    -- Arrange the four incoming bytes in the existing ROM-file order.
    descriptor_word <= s_axis_desc_tdata(7 downto 0) &
                       s_axis_desc_tdata(15 downto 8) &
                       s_axis_desc_tdata(23 downto 16) &
                       s_axis_desc_tdata(31 downto 24);

    -- Capture the header and the eight descriptor words.
    receive_data : process(aclk)
    begin
        if rising_edge(aclk) then
            if word_received = '1' then
                case word_index is
                    when 0 =>
                        query_x <= x"0" & s_axis_desc_tdata(11 downto 0);
                        query_y <= x"0" & s_axis_desc_tdata(23 downto 12);
                    when 1 => query_descriptor(255 downto 224) <= descriptor_word;
                    when 2 => query_descriptor(223 downto 192) <= descriptor_word;
                    when 3 => query_descriptor(191 downto 160) <= descriptor_word;
                    when 4 => query_descriptor(159 downto 128) <= descriptor_word;
                    when 5 => query_descriptor(127 downto 96) <= descriptor_word;
                    when 6 => query_descriptor(95 downto 64) <= descriptor_word;
                    when 7 => query_descriptor(63 downto 32) <= descriptor_word;
                    when 8 => query_descriptor(31 downto 0) <= descriptor_word;
                end case;
            end if;
        end if;
    end process;

    -- Advance only when AXI transfers a word.
    count_words : process(aclk)
    begin
        if rising_edge(aclk) then
            if aresetn = '0' then
                word_index <= 0;
            elsif word_received = '1' then
                case word_index is
                    when 8 => word_index <= 0;
                    when others => word_index <= word_index + 1;
                end case;
            end if;
        end if;
    end process;

    -- Hold a complete query until the matcher accepts it.
    hold_query : process(aclk)
    begin
        if rising_edge(aclk) then
            if aresetn = '0' then
                query_valid <= '0';
            elsif query_accepted = '1' then
                query_valid <= '0';
            elsif last_word_received = '1' then
                query_valid <= s_axis_desc_tlast;
            end if;
        end if;
    end process;

    matcher : entity work.feature_matching_top
        generic map (TEMPLATE_DIR => TEMPLATE_DIR)
        port map (
            clk => aclk,
            aresetn => aresetn,
            query_descriptor => query_descriptor,
            query_valid => query_valid,
            query_ready => query_ready,
            query_x => query_x,
            query_y => query_y,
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
            aresetn => aresetn,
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
