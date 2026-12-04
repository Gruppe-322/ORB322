library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity testbench_matching_dma_out is end entity;

architecture sim of testbench_matching_dma_out is
    signal clk : std_logic := '0';
    signal resetn, result_valid, result_ready : std_logic := '0';
    signal x, y : std_logic_vector(15 downto 0) := (others => '0');
    signal template_id : std_logic_vector(3 downto 0) := (others => '0');
    signal distance : std_logic_vector(8 downto 0) := (others => '0');
    signal descriptor_index : std_logic_vector(9 downto 0) := (others => '0');
    signal data : std_logic_vector(31 downto 0);
    signal keep : std_logic_vector(3 downto 0);
    signal valid, last : std_logic;
    signal ready : std_logic := '0';
begin
    clk <= not clk after 5 ns;
    dut : entity work.matching_dma_out
        port map (
            aclk => clk, aresetn => resetn,
            result_valid => result_valid, result_ready => result_ready,
            result_x => x, result_y => y,
            result_template => template_id, result_distance => distance,
            result_index => descriptor_index,
            m_axis_tdata => data, m_axis_tkeep => keep,
            m_axis_tvalid => valid, m_axis_tready => ready, m_axis_tlast => last
        );

    stimulus : process
        procedure tick is
        begin
            wait until rising_edge(clk);
            wait for 1 ns;
        end procedure;
        procedure submit(px, py, t, d, i : natural) is
        begin
            assert result_ready = '1' report "Sender not ready" severity failure;
            x <= std_logic_vector(to_unsigned(px, 16));
            y <= std_logic_vector(to_unsigned(py, 16));
            template_id <= std_logic_vector(to_unsigned(t, 4));
            distance <= std_logic_vector(to_unsigned(d, 9));
            descriptor_index <= std_logic_vector(to_unsigned(i, 10));
            result_valid <= '1';
            tick;
            result_valid <= '0';
            -- The sender must retain the accepted values.
            x <= (others => '0');
            y <= (others => '0');
            template_id <= (others => '0');
            distance <= (others => '0');
            descriptor_index <= (others => '0');
        end procedure;
        procedure receive_word(expected : natural; final_word : std_logic; stalls : natural) is
        begin
            ready <= '0';
            for cycle in 0 to stalls loop
                assert valid = '1' and keep = "1111" and last = final_word
                    report "Incorrect AXI-Stream control or lost valid during stall" severity failure;
                assert unsigned(data) = expected
                    report "Incorrect or unstable AXI-Stream payload" severity failure;
                assert result_ready = '0' report "Accepted another result while busy" severity failure;
                if cycle < stalls then tick; end if;
            end loop;
            ready <= '1';
            tick;
        end procedure;
    begin
        tick;
        assert valid = '0' and result_ready = '0' severity failure;
        resetn <= '1';
        tick;
        submit(2471, 525, 4, 63, 31);
        receive_word(2471, '0', 2);
        receive_word(525, '0', 2);
        receive_word(4, '0', 3);
        receive_word(63, '0', 2);
        receive_word(31, '1', 4);
        for cycle in 1 to 4 loop
            tick;
            assert valid = '0' and result_ready = '1'
                report "Duplicate packet after result was sent" severity failure;
        end loop;

        ready <= '0';
        submit(65535, 65534, 15, 256, 1023);
        receive_word(65535, '0', 1);
        receive_word(65534, '0', 1);
        receive_word(15, '0', 1);
        receive_word(256, '0', 2);
        receive_word(1023, '1', 2);

        ready <= '0';
        submit(1, 2, 2, 17, 100);
        resetn <= '0';
        tick;
        assert valid = '0' and result_ready = '0'
            report "Pending packet was not discarded by reset" severity failure;
        resetn <= '1';
        tick;
        assert valid = '0' and result_ready = '1' severity failure;
        submit(3, 4, 7, 0, 0);
        receive_word(3, '0', 1);
        receive_word(4, '0', 1);
        receive_word(7, '0', 1);
        receive_word(0, '0', 1);
        receive_word(0, '1', 1);
        assert valid = '0' severity failure;
        report "All matching DMA output tests passed" severity note;
        wait;
    end process;
end architecture;
