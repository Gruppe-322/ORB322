library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity best_template_selector is
    generic (
        TEMPLATE_COUNT : positive := 4;
        TEMPLATE_ID_WIDTH : positive := 2
    );
    port (
        -- Packed arrays: template 0 occupies the least-significant slice.
        best_distances : in std_logic_vector(TEMPLATE_COUNT * 9 - 1 downto 0);
        best_indices : in std_logic_vector(TEMPLATE_COUNT * 10 - 1 downto 0);

        global_best_distance : out std_logic_vector(8 downto 0);
        global_best_template : out std_logic_vector(TEMPLATE_ID_WIDTH - 1 downto 0);
        global_best_index : out std_logic_vector(9 downto 0)
    );
end entity best_template_selector;

architecture rtl of best_template_selector is
    function min_index(distances : std_logic_vector) return natural is
        variable result_index : natural := 0;
        variable candidate_distance : unsigned(8 downto 0);
        variable current_minimum : unsigned(8 downto 0);
    begin
        current_minimum := unsigned(distances(8 downto 0));
        for i in 1 to TEMPLATE_COUNT - 1 loop
            candidate_distance := unsigned(distances(i * 9 + 8 downto i * 9));
            if candidate_distance < current_minimum then
                current_minimum := candidate_distance;
                result_index := i;
            end if;
        end loop;
        return result_index;
    end function;
begin
    process(best_distances, best_indices)
        variable selected_template : natural range 0 to TEMPLATE_COUNT - 1;
    begin
        selected_template := min_index(best_distances);
        global_best_distance <= best_distances(selected_template * 9 + 8 downto selected_template * 9);
        global_best_index <= best_indices(selected_template * 10 + 9 downto selected_template * 10);
        global_best_template <= std_logic_vector(to_unsigned(selected_template, TEMPLATE_ID_WIDTH));
    end process;
end architecture rtl;
