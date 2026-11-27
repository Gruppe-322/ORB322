library IEEE;
use IEEE.STD_LOGIC_1164.ALL;

entity hot_tob is
    port (
        clk            : in  std_logic;
        nonzero_flags  : out std_logic_vector(3 downto 0);
        scan_done      : out std_logic;
        best_distance0 : out std_logic_vector(8 downto 0);
        best_index0    : out std_logic_vector(9 downto 0);
        best_distance1 : out std_logic_vector(8 downto 0);
        best_index1    : out std_logic_vector(9 downto 0);
        best_distance2 : out std_logic_vector(8 downto 0);
        best_index2    : out std_logic_vector(9 downto 0);
        best_distance3 : out std_logic_vector(8 downto 0);
        best_index3    : out std_logic_vector(9 downto 0)
    );
end entity hot_tob;

architecture Behavioral of hot_tob is
begin
    feature_matching : entity work.feature_matching_top
        port map (
            clk            => clk,
            nonzero_flags  => nonzero_flags,
            scan_done      => scan_done,
            best_distance0 => best_distance0,
            best_index0    => best_index0,
            best_distance1 => best_distance1,
            best_index1    => best_index1,
            best_distance2 => best_distance2,
            best_index2    => best_index2,
            best_distance3 => best_distance3,
            best_index3    => best_index3
        );
end architecture Behavioral;