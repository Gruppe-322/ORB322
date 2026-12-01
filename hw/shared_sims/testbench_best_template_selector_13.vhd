library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity testbench_best_template_selector_13 is
end entity testbench_best_template_selector_13;

architecture sim of testbench_best_template_selector_13 is
    signal distances : std_logic_vector(13 * 9 - 1 downto 0) := (others => '1');
    signal indices : std_logic_vector(13 * 10 - 1 downto 0) := (others => '0');
    signal best_distance : std_logic_vector(8 downto 0);
    signal best_template : std_logic_vector(3 downto 0);
    signal best_index : std_logic_vector(9 downto 0);
begin
    uut : entity work.best_template_selector
        generic map (
            TEMPLATE_COUNT => 13,
            TEMPLATE_ID_WIDTH => 4
        )
        port map (
            best_distances => distances,
            best_indices => indices,
            global_best_distance => best_distance,
            global_best_template => best_template,
            global_best_index => best_index
        );

    stimulus : process
        variable test_distances : std_logic_vector(13 * 9 - 1 downto 0);
        variable test_indices : std_logic_vector(13 * 10 - 1 downto 0);
    begin
        test_distances := (others => '1');
        test_indices := (others => '0');
        test_distances(12 * 9 + 8 downto 12 * 9) := std_logic_vector(to_unsigned(3, 9));
        test_indices(12 * 10 + 9 downto 12 * 10) := std_logic_vector(to_unsigned(731, 10));
        distances <= test_distances;
        indices <= test_indices;

        wait for 1 ns;

        assert best_distance = std_logic_vector(to_unsigned(3, 9))
            report "Template 12 winner: incorrect distance"
            severity error;
        assert best_template = std_logic_vector(to_unsigned(12, 4))
            report "Template 12 winner: incorrect template ID"
            severity error;
        assert best_index = std_logic_vector(to_unsigned(731, 10))
            report "Template 12 winner: incorrect descriptor index"
            severity error;

        test_distances(2 * 9 + 8 downto 2 * 9) := std_logic_vector(to_unsigned(3, 9));
        test_indices(2 * 10 + 9 downto 2 * 10) := std_logic_vector(to_unsigned(245, 10));
        distances <= test_distances;
        indices <= test_indices;

        wait for 1 ns;

        assert best_template = std_logic_vector(to_unsigned(2, 4))
            report "Equal distances: should choose lowest template ID"
            severity error;
        assert best_index = std_logic_vector(to_unsigned(245, 10))
            report "Equal distances: incorrect descriptor index"
            severity error;

        report "All 13-template selector tests passed!"
            severity note;
        wait;
    end process;
end architecture sim;
