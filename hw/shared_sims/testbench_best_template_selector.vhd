
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity best_template_selector_tb is
end entity best_template_selector_tb;

architecture sim of best_template_selector_tb is

    signal d0, d1, d2, d3 : std_logic_vector(8 downto 0) := (others => '0');
    signal i0, i1, i2, i3 : std_logic_vector(9 downto 0) := (others => '0');
    signal distances : std_logic_vector(4 * 9 - 1 downto 0);
    signal indices : std_logic_vector(4 * 10 - 1 downto 0);

    signal global_distance : std_logic_vector(8 downto 0);
    signal global_template : std_logic_vector(1 downto 0);
    signal global_index : std_logic_vector(9 downto 0);

begin

    distances <= d3 & d2 & d1 & d0;
    indices <= i3 & i2 & i1 & i0;

    uut : entity work.best_template_selector
        generic map (
            TEMPLATE_COUNT => 4,
            TEMPLATE_ID_WIDTH => 2
        )
        port map (
            best_distances => distances,
            best_indices => indices,

            global_best_distance => global_distance,
            global_best_template => global_template,
            global_best_index => global_index
        );

    stimulus : process
    begin

        ------------------------------------------------
        -- Test 1: Template 3 should win
        ------------------------------------------------

        d0 <= "000100011"; -- 35
        d1 <= "000010101"; -- 21
        d2 <= "000110000"; -- 48
        d3 <= "000010001"; -- 17

        i0 <= std_logic_vector(to_unsigned(127, 10));
        i1 <= std_logic_vector(to_unsigned(864, 10));
        i2 <= std_logic_vector(to_unsigned(302, 10));
        i3 <= std_logic_vector(to_unsigned(591, 10));

        wait for 10 ns;

        assert global_distance = "000010001"
            report "Test 1 FAILED: Incorrect distance"
            severity error;

        assert global_template = "11"
            report "Test 1 FAILED: Incorrect template"
            severity error;

        assert global_index = std_logic_vector(to_unsigned(591, 10))
            report "Test 1 FAILED: Incorrect index"
            severity error;


        ------------------------------------------------
        -- Test 2: Template 0 should win
        ------------------------------------------------

        d0 <= "000000101"; -- 5
        d1 <= "000010110"; -- 22
        d2 <= "000010010"; -- 18
        d3 <= "000101000"; -- 40

        wait for 10 ns;

        assert global_distance = "000000101"
            report "Test 2 FAILED: Incorrect distance"
            severity error;

        assert global_template = "00"
            report "Test 2 FAILED: Incorrect template"
            severity error;

        assert global_index = std_logic_vector(to_unsigned(127, 10))
            report "Test 2 FAILED: Incorrect index"
            severity error;


        ------------------------------------------------
        -- Test 3: Template 1 should win
        ------------------------------------------------

        d0 <= "000010010"; -- 18
        d1 <= "000000111"; -- 7
        d2 <= "000001001"; -- 9
        d3 <= "000101000"; -- 40

        wait for 10 ns;

        assert global_distance = "000000111"
            report "Test 3 FAILED: Incorrect distance"
            severity error;

        assert global_template = "01"
            report "Test 3 FAILED: Incorrect template"
            severity error;

        assert global_index = std_logic_vector(to_unsigned(864, 10))
            report "Test 3 FAILED: Incorrect index"
            severity error;


        ------------------------------------------------
        -- Test 4: Template 2 should win
        ------------------------------------------------

        d0 <= "000010010"; -- 18
        d1 <= "000101000"; -- 40
        d2 <= "000000011"; -- 3
        d3 <= "000010001"; -- 17

        wait for 10 ns;

        assert global_distance = "000000011"
            report "Test 4 FAILED: Incorrect distance"
            severity error;

        assert global_template = "10"
            report "Test 4 FAILED: Incorrect template"
            severity error;

        assert global_index = std_logic_vector(to_unsigned(302, 10))
            report "Test 4 FAILED: Incorrect index"
            severity error;


        ------------------------------------------------
        -- Test 5: Equal distances
        ------------------------------------------------

        d0 <= "000001100"; -- 12
        d1 <= "000001100"; -- 12
        d2 <= "000010011"; -- 19
        d3 <= "000001100"; -- 12

        wait for 10 ns;

        assert global_distance = "000001100"
            report "Test 5 FAILED: Incorrect distance"
            severity error;

        assert global_template = "00"
            report "Test 5 FAILED: Incorrect tie selection"
            severity error;

        assert global_index = std_logic_vector(to_unsigned(127, 10))
            report "Test 5 FAILED: Incorrect index"
            severity error;


        report "All best_template_selector tests passed!"
            severity note;

        wait;

    end process;

end architecture sim;
