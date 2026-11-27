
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

begin

    process(
        best_distance0, best_distance1,
        best_distance2, best_distance3,
        best_index0, best_index1,
        best_index2, best_index3
    )

        -- Temporary results from the first comparison level
        variable distance01 : unsigned(8 downto 0);
        variable distance23 : unsigned(8 downto 0);

        variable index01 : std_logic_vector(9 downto 0);
        variable index23 : std_logic_vector(9 downto 0);

        variable template01 : std_logic_vector(1 downto 0);
        variable template23 : std_logic_vector(1 downto 0);

    begin

        ------------------------------------------------
        -- First comparison: Template 0 against 1
        ------------------------------------------------

        if unsigned(best_distance0) <= unsigned(best_distance1) then

            distance01 := unsigned(best_distance0);
            index01 := best_index0;
            template01 := "00";

        else

            distance01 := unsigned(best_distance1);
            index01 := best_index1;
            template01 := "01";

        end if;


        ------------------------------------------------
        -- Second comparison: Template 2 against 3
        ------------------------------------------------

        if unsigned(best_distance2) <= unsigned(best_distance3) then

            distance23 := unsigned(best_distance2);
            index23 := best_index2;
            template23 := "10";

        else

            distance23 := unsigned(best_distance3);
            index23 := best_index3;
            template23 := "11";

        end if;


        ------------------------------------------------
        -- Final comparison: Compare the two winners
        ------------------------------------------------

        if distance01 <= distance23 then

            global_best_distance <= std_logic_vector(distance01);
            global_best_index <= index01;
            global_best_template <= template01;

        else

            global_best_distance <= std_logic_vector(distance23);
            global_best_index <= index23;
            global_best_template <= template23;

        end if;

    end process;

end architecture rtl;
