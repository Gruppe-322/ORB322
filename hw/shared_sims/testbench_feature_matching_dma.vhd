library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity testbench_feature_matching_dma is
    generic (
        EXPECTED_DISTANCE : natural := 63;
        EXPECTED_TEMPLATE : natural := 4;
        EXPECTED_INDEX : natural := 31;
        EXPECTED_SECOND_DISTANCE : natural := 45;
        EXPECTED_SECOND_TEMPLATE : natural := 2;
        EXPECTED_SECOND_INDEX : natural := 426;
        TEMPLATE_DIR : string := "../../../../../templates/"
    );
end entity;

architecture sim of testbench_feature_matching_dma is
    signal clk : std_logic := '0';
    signal resetn, ready : std_logic := '0';
    signal scan_control : std_logic_vector(10 downto 0) := (others => '0');
    signal metadata : std_logic_vector(31 downto 0) := x"020D09A7";
    signal valid, last : std_logic;
    signal data : std_logic_vector(31 downto 0);
    signal keep : std_logic_vector(3 downto 0);
    type memory_t is array (0 to 4) of std_logic_vector(31 downto 0);
    signal received : memory_t := (others => (others => '0'));
begin
    clk <= not clk after 5 ns;
    dut : entity work.feature_matching_dma_top
        generic map (TEMPLATE_DIR => TEMPLATE_DIR)
        port map (
            aclk => clk, aresetn => resetn,
            query_metadata => metadata, scan_control => scan_control,
            m_axis_tdata => data, m_axis_tkeep => keep,
            m_axis_tvalid => valid, m_axis_tready => ready, m_axis_tlast => last
        );

    stimulus : process
        variable expected_x, expected_y : natural;
        variable expected_distance_value, expected_template_id, expected_index_value : natural;
        procedure tick is
        begin
            wait until rising_edge(clk);
            wait for 1 ns;
        end procedure;
        procedure receive_word(slot, expected : natural; final_word : std_logic) is
        begin
            ready <= '0';
            for stall in 1 to 3 loop
                assert valid = '1' and keep = "1111" and last = final_word
                    report "Incorrect DMA packet framing" severity failure;
                assert unsigned(data) = expected
                    report "Unexpected DMA word at slot " & integer'image(slot) &
                           ": expected " & integer'image(expected) &
                           ", got " & integer'image(to_integer(unsigned(data)))
                    severity failure;
                tick;
            end loop;
            -- Behavioral S2MM sink: record the next accepted 32-bit word.
            received(slot) <= data;
            ready <= '1';
            tick;
        end procedure;
    begin
        -- Both blocks share reset, so a reset also restarts the one-shot scan.
        for trial in 1 to 2 loop
            if trial = 1 then resetn <= '0'; end if;
            scan_control <= (others => '0');
            ready <= '0';
            for cycle in 1 to 3 loop tick; end loop;
            assert valid = '0' report "DMA valid during reset" severity failure;
            resetn <= '1';
            for cycle in 1 to 3 loop
                tick;
                assert valid = '0' report "Scan started before PS RUN" severity failure;
            end loop;
            if trial = 1 then
                metadata <= x"020D09A7";
                scan_control <= "00000000001";
                expected_x := 2471;
                expected_y := 525;
                expected_distance_value := EXPECTED_DISTANCE;
                expected_template_id := EXPECTED_TEMPLATE;
                expected_index_value := EXPECTED_INDEX;
            else
                metadata <= x"064C0886";
                scan_control <= "00000000011";
                expected_x := 2182;
                expected_y := 1612;
                expected_distance_value := EXPECTED_SECOND_DISTANCE;
                expected_template_id := EXPECTED_SECOND_TEMPLATE;
                expected_index_value := EXPECTED_SECOND_INDEX;
            end if;
            for cycle in 1 to 1025 loop
                if cycle = 10 then
                    metadata <= (others => '1');
                    scan_control <= (others => '1');
                end if;
                tick;
                assert valid = '0' report "Packet before final descriptor" severity failure;
            end loop;
            for settle in 1 to 3 loop
                tick;
                exit when valid = '1';
            end loop;
            assert valid = '1' report "Completed result did not reach DMA sender" severity failure;
            receive_word(0, expected_x, '0');
            receive_word(1, expected_y, '0');
            receive_word(2, expected_template_id, '0');
            receive_word(3, expected_distance_value, '0');
            receive_word(4, expected_index_value, '1');
            assert unsigned(received(0)) = expected_x and unsigned(received(1)) = expected_y and
                   unsigned(received(2)) = expected_template_id and
                   unsigned(received(3)) = expected_distance_value and
                   unsigned(received(4)) = expected_index_value
                report "Incorrect 20-byte DMA result record" severity failure;
            for cycle in 1 to 8 loop
                tick;
                assert valid = '0' report "Duplicate DMA result packet" severity failure;
            end loop;
        end loop;
        report "All feature matching DMA tests passed" severity note;
        wait;
    end process;
end architecture;
