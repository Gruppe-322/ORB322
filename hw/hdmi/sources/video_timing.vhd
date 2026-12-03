----------------------------------------------------------------------------------
-- Module Name: video_timing - Behavioral
--
-- Makes the HDMI timing: counts pixels and lines and gives hsync, vsync,
-- video_active and the current pixel position.
--
-- RESOLUTION (generic) picks the video format. Both are 60 Hz with positive
-- sync polarity (CEA-861):
--   720  = 1280 x 720,  pixel clock 74.25 MHz  (default)
--   1080 = 1920 x 1080, pixel clock 148.5 MHz
-- The pixel clock itself comes from the clocking wizard and must match.
--
-- All outputs are registered (one clock after the counters, all together), so
-- the logic that uses them gets a full clock cycle. This matters at 148.5 MHz.
----------------------------------------------------------------------------------

library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;

entity video_timing is
    Generic (
        RESOLUTION : integer := 720     -- 720 or 1080
    );
    Port (
        pixel_clk    : in  STD_LOGIC;
        resetn       : in  STD_LOGIC;

        hsync        : out STD_LOGIC := '0';
        vsync        : out STD_LOGIC := '0';
        video_active : out STD_LOGIC := '0';

        pixel_x      : out STD_LOGIC_VECTOR(11 downto 0) := (others => '0');   -- 0 .. H_TOTAL-1 (max 2199)
        pixel_y      : out STD_LOGIC_VECTOR(10 downto 0) := (others => '0')    -- 0 .. V_TOTAL-1 (max 1124)
    );
end video_timing;


architecture Behavioral of video_timing is

    function pick(hd : boolean; value_1080 : integer; value_720 : integer) return integer is
    begin
        if hd then
            return value_1080;
        else
            return value_720;
        end if;
    end function;

    constant HD : boolean := (RESOLUTION = 1080);

    -- Horizontal timing parameters             1080p   720p
    constant H_VISIBLE : integer := pick(HD,     1920,  1280);
    constant H_FRONT   : integer := pick(HD,       88,   110);
    constant H_SYNC    : integer := pick(HD,       44,    40);
    constant H_BACK    : integer := pick(HD,      148,   220);
    constant H_TOTAL   : integer := H_VISIBLE + H_FRONT + H_SYNC + H_BACK;   -- 2200 / 1650

    -- Vertical timing parameters
    constant V_VISIBLE : integer := pick(HD,     1080,   720);
    constant V_FRONT   : integer := pick(HD,        4,     5);
    constant V_SYNC    : integer := pick(HD,        5,     5);
    constant V_BACK    : integer := pick(HD,       36,    20);
    constant V_TOTAL   : integer := V_VISIBLE + V_FRONT + V_SYNC + V_BACK;   -- 1125 / 750

    -- Pixel position counters
    signal h_count : integer range 0 to H_TOTAL-1 := 0;
    signal v_count : integer range 0 to V_TOTAL-1 := 0;

begin

    assert RESOLUTION = 720 or RESOLUTION = 1080
        report "video_timing: RESOLUTION must be 720 or 1080" severity failure;

    process(pixel_clk)
    begin
        if rising_edge(pixel_clk) then

            if resetn = '0' then
                h_count      <= 0;
                v_count      <= 0;
                hsync        <= '0';
                vsync        <= '0';
                video_active <= '0';
                pixel_x      <= (others => '0');
                pixel_y      <= (others => '0');

            else
                -- Horizontal and vertical counters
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

                -- Pixel coordinates
                pixel_x <= std_logic_vector(to_unsigned(h_count, pixel_x'length));
                pixel_y <= std_logic_vector(to_unsigned(v_count, pixel_y'length));

                -- Horizontal synchronization (positive polarity)
                if h_count >= H_VISIBLE + H_FRONT and h_count < H_VISIBLE + H_FRONT + H_SYNC then
                    hsync <= '1';
                else
                    hsync <= '0';
                end if;

                -- Vertical synchronization (positive polarity)
                if v_count >= V_VISIBLE + V_FRONT and v_count < V_VISIBLE + V_FRONT + V_SYNC then
                    vsync <= '1';
                else
                    vsync <= '0';
                end if;

                -- Visible image region
                if h_count < H_VISIBLE and v_count < V_VISIBLE then
                    video_active <= '1';
                else
                    video_active <= '0';
                end if;
            end if;

        end if;
    end process;

end Behavioral;
