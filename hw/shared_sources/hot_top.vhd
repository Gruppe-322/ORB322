library IEEE;
use IEEE.STD_LOGIC_1164.ALL;

entity hot_tob is
    port (
        clk                   : in  std_logic;
        scan_done             : out std_logic;
        global_best_distance  : out std_logic_vector(8 downto 0);
        global_best_template  : out std_logic_vector(3 downto 0);
        global_best_index     : out std_logic_vector(9 downto 0);
        result_valid          : out std_logic;
        result_ready          : in  std_logic := '0';
        aresetn               : in  std_logic := '1';
        query_x               : in  std_logic_vector(15 downto 0) := (others => '0');
        query_y               : in  std_logic_vector(15 downto 0) := (others => '0');
        global_best_x         : out std_logic_vector(15 downto 0);
        global_best_y         : out std_logic_vector(15 downto 0)
    );
end entity hot_tob;

architecture Behavioral of hot_tob is
begin
    feature_matching : entity work.feature_matching_top
        port map (
            clk => clk,
            scan_done => scan_done,
            global_best_distance => global_best_distance,
            global_best_template => global_best_template,
            global_best_index => global_best_index,
            result_valid => result_valid,
            result_ready => result_ready,
            aresetn => aresetn,
            query_x => query_x,
            query_y => query_y,
            global_best_x => global_best_x,
            global_best_y => global_best_y
        );
end architecture Behavioral;
