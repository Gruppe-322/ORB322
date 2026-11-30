
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity best_template_selector is
    port (
        -- Best distances from the four template memories
        best_distance0 : in std_logic_vector(8 downto 0);
        best_distance1 : in std_logic_vector(8 downto 0);
        best_distance2 : in std_logic_vector(8 downto 0);
        best_distance3 : in std_logic_vector(8 downto 0);

        -- Corresponding descriptor indices
        best_index0 : in std_logic_vector(9 downto 0);
        best_index1 : in std_logic_vector(9 downto 0);
        best_index2 : in std_logic_vector(9 downto 0);
        best_index3 : in std_logic_vector(9 downto 0);

        -- Overall best result
        global_best_distance : out std_logic_vector(8 downto 0);
        global_best_template : out std_logic_vector(1 downto 0);
        global_best_index : out std_logic_vector(9 downto 0)
    );
end entity best_template_selector;


architecture rtl of best_template_selector is

    type distance_array_t is array (0 to 3) of unsigned(8 downto 0);
    type index_array_t is array (0 to 3) of std_logic_vector(9 downto 0);

    function min_index(distances : distance_array_t) return natural is
        variable result_index : natural := distances'low;
    begin
        for i in distances'range loop
            if distances(i) < distances(result_index) then
                result_index := i;
            end if;
        end loop;
        return result_index;
    end function;

begin

    process(
        best_distance0, best_distance1,
        best_distance2, best_distance3,
        best_index0, best_index1,
        best_index2, best_index3
    )
        variable distances : distance_array_t;
        variable indices : index_array_t;
        variable selected_template : natural range 0 to 3;
    begin
        distances(0) := unsigned(best_distance0);
        distances(1) := unsigned(best_distance1);
        distances(2) := unsigned(best_distance2);
        distances(3) := unsigned(best_distance3);

        indices(0) := best_index0;
        indices(1) := best_index1;
        indices(2) := best_index2;
        indices(3) := best_index3;

        selected_template := min_index(distances);
        global_best_distance <= std_logic_vector(distances(selected_template));
        global_best_index <= indices(selected_template);
        global_best_template <= std_logic_vector(to_unsigned(selected_template, 2));
    end process;

end architecture rtl;
