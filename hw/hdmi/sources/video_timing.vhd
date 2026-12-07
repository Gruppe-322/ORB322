----------------------------------------------------------------------------------
-- Company: 
-- Engineer: 
-- 
-- Create Date: 11/02/2026 11:45:43 AM
-- Design Name: 
-- Module Name: video_timing - Behavioral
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

entity video_timing is
    Port (
        pixel_clk    : in  STD_LOGIC;
        resetn       : in  STD_LOGIC;

        hsync        : out STD_LOGIC;
        vsync        : out STD_LOGIC;
        video_active : out STD_LOGIC;

        pixel_x      : out STD_LOGIC_VECTOR(10 downto 0);
        pixel_y      : out STD_LOGIC_VECTOR(9 downto 0)
    );
end video_timing;


architecture Behavioral of video_timing is

    -- Horizontal timing parameters
    constant H_VISIBLE : integer := 1280;
    constant H_FRONT   : integer := 110;
    constant H_SYNC    : integer := 40;
    constant H_BACK    : integer := 220;
    constant H_TOTAL   : integer := 1650;

    -- Vertical timing parameters
    constant V_VISIBLE : integer := 720;
    constant V_FRONT   : integer := 5;
    constant V_SYNC    : integer := 5;
    constant V_BACK    : integer := 20;
    constant V_TOTAL   : integer := 750;

    -- Pixel position counters
    signal h_count : integer range 0 to H_TOTAL-1 := 0;
    signal v_count : integer range 0 to V_TOTAL-1 := 0;

begin

    -- Horizontal and vertical counters
    process(pixel_clk)
    begin
        if rising_edge(pixel_clk) then

            if resetn = '0' then
                h_count <= 0;
                v_count <= 0;

            else
                if h_count = H_TOTAL-1 then
                    h_count <= 0;

                    if v_count = V_TOTAL-1 then
                        v_count <= 0;
                    else
                        v_count <= v_count + 1;
                    end if;

                else
                    h_count <= h_count + 1;
                end if;
            end if;

        end if;
    end process;


    -- Pixel coordinates
    pixel_x <= std_logic_vector(to_unsigned(h_count, 11));
    pixel_y <= std_logic_vector(to_unsigned(v_count, 10));


    -- Horizontal synchronization (positive polarity)
    hsync <= '1' when
        h_count >= H_VISIBLE + H_FRONT and
        h_count < H_VISIBLE + H_FRONT + H_SYNC
        else '0';


    -- Vertical synchronization (positive polarity)
    vsync <= '1' when
        v_count >= V_VISIBLE + V_FRONT and
        v_count < V_VISIBLE + V_FRONT + V_SYNC
        else '0';


    -- Visible image region
    video_active <= '1' when
        h_count < H_VISIBLE and
        v_count < V_VISIBLE
        else '0';

end Behavioral;
