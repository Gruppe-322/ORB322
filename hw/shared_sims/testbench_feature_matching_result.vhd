library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity testbench_feature_matching_result is
    generic (
        EXPECTED_DISTANCE : natural := 63;
        EXPECTED_TEMPLATE : natural := 4;
        EXPECTED_INDEX : natural := 31
    );
end entity;

architecture sim of testbench_feature_matching_result is
    type distances_t is array (0 to 1) of std_logic_vector(8 downto 0);
    type templates_t is array (0 to 1) of std_logic_vector(3 downto 0);
    type indices_t is array (0 to 1) of std_logic_vector(9 downto 0);
    type counts_t is array (0 to 1) of natural;

    signal clk : std_logic := '0';
    -- Instance 0 is ready immediately; instance 1 applies backpressure.
    signal ready : std_logic_vector(1 downto 0) := "01";
    signal valid, done : std_logic_vector(1 downto 0);
    signal distances : distances_t;
    signal templates : templates_t;
    signal indices : indices_t;
    signal accepted : counts_t := (others => 0);
begin
    clk <= not clk after 5 ns;

    matchers : for i in 0 to 1 generate
        dut : entity work.hot_tob
            port map (
                clk => clk,
                scan_done => done(i),
                global_best_distance => distances(i),
                global_best_template => templates(i),
                global_best_index => indices(i),
                result_valid => valid(i),
                result_ready => ready(i)
            );
    end generate;

    count_acceptance : process(clk)
    begin
        if rising_edge(clk) then
            for i in 0 to 1 loop
                if valid(i) = '1' and ready(i) = '1' then
                    assert accepted(i) = 0
                        report "Result accepted more than once" severity failure;
                    accepted(i) <= accepted(i) + 1;
                end if;
            end loop;
        end if;
    end process;

    stimulus : process
        procedure tick is
        begin
            wait until rising_edge(clk);
            wait for 1 ns;
        end procedure;

        procedure check_results is
        begin
            for i in 0 to 1 loop
                assert unsigned(distances(i)) = EXPECTED_DISTANCE
                    report "Incorrect or unstable result distance" severity failure;
                assert unsigned(templates(i)) = EXPECTED_TEMPLATE
                    report "Incorrect or unstable template ID" severity failure;
                assert unsigned(indices(i)) = EXPECTED_INDEX
                    report "Incorrect or unstable descriptor index" severity failure;
            end loop;
        end procedure;
    begin
        for cycle in 1 to 1024 loop
            tick;
            assert valid = "00" and done = "00"
                report "Result announced before final descriptor was processed"
                severity failure;
        end loop;

        tick;
        assert valid = "11" and done = "11"
            report "Completed result was not announced" severity failure;
        check_results;

        for cycle in 1 to 5 loop
            tick;
            assert valid = "10" and done = "11"
                report "Valid did not wait for ready or remained high after acceptance"
                severity failure;
            check_results;
        end loop;
        assert accepted(0) = 1 and accepted(1) = 0
            report "Unexpected handoff while applying backpressure" severity failure;

        ready <= "11";
        tick;
        assert valid = "00" and accepted(0) = 1 and accepted(1) = 1
            report "Delayed result was not accepted exactly once" severity failure;

        for phase in 0 to 1 loop
            if phase = 0 then
                ready <= "00";
            else
                ready <= "11";
            end if;
            for cycle in 1 to 3 loop
                tick;
                assert valid = "00" and done = "11"
                    report "Accepted result was re-announced" severity failure;
                assert accepted(0) = 1 and accepted(1) = 1
                    report "Duplicate handoff" severity failure;
                check_results;
            end loop;
        end loop;

        report "All feature matching result tests passed" severity note;
        wait;
    end process;
end architecture;
