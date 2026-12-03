library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity testbench_feature_matching_result is
    generic (TEMPLATE_DIR : string := "../../../../../templates/");
end entity;

architecture sim of testbench_feature_matching_result is
    signal clk : std_logic := '0';
    signal resetn, query_valid, query_ready, valid, ready, done : std_logic := '0';
    signal query : std_logic_vector(255 downto 0);
    signal query_address : unsigned(9 downto 0) := (others => '0');
    signal x, y, result_x, result_y : std_logic_vector(15 downto 0);
    signal distance : std_logic_vector(8 downto 0);
    signal template_id : std_logic_vector(3 downto 0);
    signal descriptor_index : std_logic_vector(9 downto 0);
begin
    clk <= not clk after 5 ns;
    query_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "Nordjylland.mem")
        port map (clk => clk, addr => query_address, dout => query);
    dut : entity work.feature_matching_top
        generic map (TEMPLATE_DIR => TEMPLATE_DIR)
        port map (clk => clk, aresetn => resetn,
            query_descriptor => query, query_valid => query_valid, query_ready => query_ready,
            query_x => x, query_y => y, global_best_x => result_x, global_best_y => result_y,
            result_valid => valid, result_ready => ready, scan_done => done,
            global_best_distance => distance, global_best_template => template_id,
            global_best_index => descriptor_index);

    stimulus : process
        procedure tick is
        begin
            wait until rising_edge(clk); wait for 1 ns;
        end procedure;
    begin
        x <= x"FFFF"; y <= x"FFFE";
        tick; tick; resetn <= '1';
        for i in 1 to 5 loop
            tick;
            assert query_ready = '1' and valid = '0' and done = '0'
                report "Matcher ran without a query" severity failure;
        end loop;
        for trial in 0 to 1 loop
            if trial = 1 then
                query_address <= to_unsigned(1, 10); x <= x"001F"; y <= x"0064";
                tick; tick;
            end if;
            query_valid <= '1'; tick; query_valid <= '0';
            x <= (others => '0'); y <= (others => '0');
            -- 1024 ROM reads + 2 clocks distance pipeline + 3 clocks template selection
            for cycle in 1 to 1029 loop
                tick;
                assert valid = '0' and query_ready = '0'
                    report "Scan completed before final ROM address" severity failure;
            end loop;
            tick;
            assert valid = '1' and done = '1' severity failure;
            for stall in 1 to 6 loop
                if trial = 0 then
                    assert unsigned(distance) = 63 and unsigned(template_id) = 4 and
                           unsigned(descriptor_index) = 31 and result_x = x"FFFF" and result_y = x"FFFE"
                        report "ROM query match or latched metadata incorrect" severity failure;
                else
                    assert unsigned(distance) = 45 and unsigned(template_id) = 2 and
                           unsigned(descriptor_index) = 426 and result_x = x"001F" and result_y = x"0064"
                        report "New query did not clear minima or capture data" severity failure;
                end if;
                tick;
                assert valid = '1' report "Result lost under backpressure" severity failure;
            end loop;
            ready <= '1'; tick; ready <= '0';
            assert valid = '0' and query_ready = '1' severity failure;
            tick;
        end loop;
        report "All feature matching result tests passed" severity note;
        wait;
    end process;
end architecture;
