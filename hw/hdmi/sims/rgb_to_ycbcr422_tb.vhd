----------------------------------------------------------------------------------
-- Company: 
-- Engineer: 
-- 
-- Create Date: 11/03/2026 09:31:49 AM
-- Design Name: 
-- Module Name: rgb_to_ycbcr422_tb - Behavioral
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

entity rgb_to_ycbcr422_tb is
end rgb_to_ycbcr422_tb;

architecture Behavioral of rgb_to_ycbcr422_tb is

    constant CLK_PERIOD : time := 13.468 ns;

    signal pixel_clk : STD_LOGIC := '0';
    signal resetn : STD_LOGIC := '0';

    signal red   : STD_LOGIC_VECTOR(7 downto 0) := (others => '0');
    signal green : STD_LOGIC_VECTOR(7 downto 0) := (others => '0');
    signal blue  : STD_LOGIC_VECTOR(7 downto 0) := (others => '0');

    signal video_active : STD_LOGIC := '0';
    signal hsync_in : STD_LOGIC := '0';
    signal vsync_in : STD_LOGIC := '0';

    signal ycbcr_data : STD_LOGIC_VECTOR(15 downto 0);
    signal video_active_out : STD_LOGIC;
    signal hsync_out : STD_LOGIC;
    signal vsync_out : STD_LOGIC;

begin

    -- Instantiate the converter
    DUT : entity work.rgb_to_ycbcr422
        port map (
            pixel_clk => pixel_clk,
            resetn => resetn,

            red => red,
            green => green,
            blue => blue,

            video_active => video_active,
            hsync_in => hsync_in,
            vsync_in => vsync_in,

            ycbcr_data => ycbcr_data,
            video_active_out => video_active_out,
            hsync_out => hsync_out,
            vsync_out => vsync_out
        );

    -- Generate clock
    clock_process : process
    begin
        pixel_clk <= '0';
        wait for CLK_PERIOD / 2;
        pixel_clk <= '1';
        wait for CLK_PERIOD / 2;
    end process;


    -- Apply test pixels
    stimulus_process : process
    begin

        -- Reset the converter
        resetn <= '0';
        video_active <= '0';

        wait for 5 * CLK_PERIOD;

        resetn <= '1';

        -- ---------------------------------
        -- TEST PAIR 1: BLACK AND WHITE
        -- ---------------------------------

        -- First pixel: BLACK
        wait until falling_edge(pixel_clk);

        red <= x"00";
        green <= x"00";
        blue <= x"00";
        video_active <= '1';

        wait until rising_edge(pixel_clk);
        wait for 1 ns;

        -- Second pixel: WHITE
        wait until falling_edge(pixel_clk);

        red <= x"FF";
        green <= x"FF";
        blue <= x"FF";

        wait until rising_edge(pixel_clk);
        wait for 1 ns;

        -- Expected first word: Cb=128, Y0=16
        assert ycbcr_data = x"8010"
            report "ERROR: First word of black/white pair"
            severity error;

        assert video_active_out = '1'
            report "ERROR: Video active should be high"
            severity error;


        -- ---------------------------------
        -- TEST PAIR 2: RED AND BLUE
        -- ---------------------------------

        -- First pixel: RED
        wait until falling_edge(pixel_clk);

        red <= x"FF";
        green <= x"00";
        blue <= x"00";

        wait until rising_edge(pixel_clk);
        wait for 1 ns;

        -- Expected second word of first pair:
        -- Cr=128, Y1=235
        assert ycbcr_data = x"80EB"
            report "ERROR: Second word of black/white pair"
            severity error;


        -- Second pixel: BLUE
        wait until falling_edge(pixel_clk);

        red <= x"00";
        green <= x"00";
        blue <= x"FF";

        wait until rising_edge(pixel_clk);
        wait for 1 ns;

        -- Expected first word of second pair:
        -- Average Cb=172, Y0=63
        assert ycbcr_data = x"AC3F"
            report "ERROR: First word of red/blue pair"
            severity error;


        -- First blanking clock
        wait until falling_edge(pixel_clk);

        video_active <= '0';
        red <= x"00";
        green <= x"00";
        blue <= x"00";

        wait until rising_edge(pixel_clk);
        wait for 1 ns;

        -- Expected second word of second pair:
        -- Average Cr=180, Y1=32
        assert ycbcr_data = x"B420"
            report "ERROR: Second word of red/blue pair"
            severity error;

        -- Final word must still have data enable
        assert video_active_out = '1'
            report "ERROR: Final pixel word lost data enable"
            severity error;


        -- Next blanking clock
        wait until falling_edge(pixel_clk);

        wait until rising_edge(pixel_clk);
        wait for 1 ns;

        assert video_active_out = '0'
            report "ERROR: Video active did not return low"
            severity error;


        report "All RGB-to-YCbCr 4:2:2 tests completed successfully!"
            severity note;

        wait;

    end process;

end Behavioral;
