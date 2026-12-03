----------------------------------------------------------------------------------
-- Company: 
-- Engineer: 
-- 
-- Create Date: 11/02/2026 11:56:10 AM
-- Design Name: 
-- Module Name: video_timing_tb - Behavioral
-- Project Name: 
-- Target Devices: 
-- Tool Versions: 
-- Description: 
-- 
-- Dependencies: 
-- 
-- Revision:
-- Revision 0.01 - File Created
-- Additional Comments:
-- 
----------------------------------------------------------------------------------

library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;

entity video_timing_tb is
end video_timing_tb;

architecture Behavioral of video_timing_tb is

    -- Testbench signals
    signal pixel_clk    : STD_LOGIC := '0';
    signal resetn       : STD_LOGIC := '0';

    signal hsync        : STD_LOGIC;
    signal vsync        : STD_LOGIC;
    signal video_active : STD_LOGIC;

    signal pixel_x      : STD_LOGIC_VECTOR(11 downto 0);
    signal pixel_y      : STD_LOGIC_VECTOR(10 downto 0);

    constant CLK_PERIOD : time := 13.468 ns;

begin

    -- Instantiate the design under test
    DUT: entity work.video_timing
        port map (
            pixel_clk    => pixel_clk,
            resetn       => resetn,
            hsync        => hsync,
            vsync        => vsync,
            video_active => video_active,
            pixel_x      => pixel_x,
            pixel_y      => pixel_y
        );

    -- Generate clock
    clock_process: process
    begin
        while true loop
            pixel_clk <= '0';
            wait for CLK_PERIOD / 2;

            pixel_clk <= '1';
            wait for CLK_PERIOD / 2;
        end loop;
    end process;

    -- Generate reset and run simulation
    stimulus_process: process
    begin

        -- Hold reset active
        resetn <= '0';
        wait for 5 * CLK_PERIOD;

        -- Release reset
        resetn <= '1';

        -- Let the design run
        wait for 17 ms;

        -- End simulation
    report "Simulation finished" severity note;
    wait;

    end process;

end Behavioral;

