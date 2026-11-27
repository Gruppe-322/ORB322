library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity best_distance_unit is
    port (
        clk            : in  std_logic;
        enable         : in  std_logic;
        distance_in    : in  unsigned(8 downto 0);
        index_in       : in  unsigned(9 downto 0);
        best_distance  : out std_logic_vector(8 downto 0);
        best_index     : out std_logic_vector(9 downto 0)
        --clear          : in std_logic
    );
end entity best_distance_unit;

architecture rtl of best_distance_unit is
    -- Initialize the best distance register to all 1's, which is the worst
    -- possible distance, for a 10bit hamming distance.
    signal best_distance_reg : unsigned(8 downto 0) := (others => '1');
    signal best_index_reg : unsigned(9 downto 0) := (others => '0');
begin
    best_distance <= std_logic_vector(best_distance_reg);
    best_index <= std_logic_vector(best_index_reg);

    process(clk)
    begin
        if rising_edge(clk) then
        if enable = '1' and distance_in < best_distance_reg then
            
                best_distance_reg <= distance_in;
                best_index_reg <= index_in;
            end if;
        end if;
    end process;
end architecture rtl;
