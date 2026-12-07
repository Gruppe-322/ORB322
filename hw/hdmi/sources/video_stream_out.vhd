----------------------------------------------------------------------------------
-- Module Name: video_stream_out - Behavioral
--
-- Replaces Video Timing Controller + AXI4-Stream to Video Out + video_from_stream.
--
-- Takes the picture stream from the VDMA (through an AXI4-Stream Data FIFO
-- with independent clocks, so it already runs on the pixel clock) and plays
-- it out with YOUR OWN video_timing, then converts it with rgb_to_ycbcr422.
--
-- Frame alignment (the part that was going wrong):
--   * The first pixel of every frame (tuser = 1 from the VDMA) must be at the
--     head of the FIFO exactly when video_timing starts a frame (x = 0, y = 0).
--   * Not aligned yet -> throw away stream data until the next tuser = 1 pixel,
--     keep it waiting at the head, and start using it at the next frame start.
--   * Aligned -> take exactly one pixel per active pixel. At every frame start
--     the head must again be a tuser = 1 pixel, otherwise it re-aligns.
--   So a picture can never come out shifted: it is either aligned or black.
--
-- tdata (32 bits, 4 bytes per pixel) uses the Xilinx AXI4-Stream video order:
-- [23:16]=R [15:8]=B [7:0]=G, [31:24] unused
--
-- Needs video_timing.vhd and rgb_to_ycbcr422.vhd in the project.
-- Add to the block design with right-click > Add Module.
----------------------------------------------------------------------------------

library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;

entity video_stream_out is
    Port (
        pixel_clk : in STD_LOGIC;
        resetn    : in STD_LOGIC;

        -- picture stream from the AXI4-Stream Data FIFO (pixel clock domain)
        s_axis_tdata  : in  STD_LOGIC_VECTOR(31 downto 0);   -- 32-bit VDMA stream, [31:24] unused
        s_axis_tuser  : in  STD_LOGIC_VECTOR(0 downto 0);
        s_axis_tlast  : in  STD_LOGIC;
        s_axis_tvalid : in  STD_LOGIC;
        s_axis_tready : out STD_LOGIC;

        -- to the ADV7511 pins (same as before)
        ycbcr_data   : out STD_LOGIC_VECTOR(15 downto 0);
        hsync        : out STD_LOGIC;
        vsync        : out STD_LOGIC;
        video_active : out STD_LOGIC;

        -- status LEDs
        locked    : out STD_LOGIC;   -- picture aligned to the timing
        underflow : out STD_LOGIC    -- stays on after the stream ever ran dry
    );
end video_stream_out;

architecture Behavioral of video_stream_out is

    attribute X_INTERFACE_INFO : string;
    attribute X_INTERFACE_PARAMETER : string;
    attribute X_INTERFACE_INFO of pixel_clk : signal is "xilinx.com:signal:clock:1.0 pixel_clk CLK";
    attribute X_INTERFACE_PARAMETER of pixel_clk : signal is "ASSOCIATED_BUSIF s_axis, ASSOCIATED_RESET resetn";
    attribute X_INTERFACE_INFO of resetn : signal is "xilinx.com:signal:reset:1.0 resetn RST";
    attribute X_INTERFACE_PARAMETER of resetn : signal is "POLARITY ACTIVE_LOW";

    -- from video_timing
    signal t_hsync, t_vsync, t_active : STD_LOGIC;
    signal pixel_x : STD_LOGIC_VECTOR(10 downto 0);
    signal pixel_y : STD_LOGIC_VECTOR(9 downto 0);

    signal frame_start : STD_LOGIC;   -- first active pixel of a frame
    signal head_is_sof : STD_LOGIC;   -- FIFO head is the first pixel of a frame
    signal synced      : STD_LOGIC := '0';
    signal consuming   : STD_LOGIC;   -- this active pixel comes from the stream
    signal dropping    : STD_LOGIC;   -- throwing away data to find a frame start
    signal underflow_r : STD_LOGIC := '0';

    signal red, green, blue : STD_LOGIC_VECTOR(7 downto 0);

begin

    timing_inst : entity work.video_timing
        port map (
            pixel_clk    => pixel_clk,
            resetn       => resetn,
            hsync        => t_hsync,
            vsync        => t_vsync,
            video_active => t_active,
            pixel_x      => pixel_x,
            pixel_y      => pixel_y
        );

    frame_start <= '1' when t_active = '1' and unsigned(pixel_x) = 0 and unsigned(pixel_y) = 0
                   else '0';
    head_is_sof <= s_axis_tvalid and s_axis_tuser(0);

    -- Take a pixel during active video when aligned. At a frame start the
    -- head must be the frame's first pixel (that is also how we become aligned).
    consuming <= t_active and head_is_sof when frame_start = '1' else
                 t_active and synced;

    -- Not aligned: discard everything up to (not including) a first-of-frame pixel.
    dropping <= (not synced) and (not consuming) and s_axis_tvalid and (not s_axis_tuser(0));

    s_axis_tready <= consuming or dropping;

    process(pixel_clk)
    begin
        if rising_edge(pixel_clk) then
            if resetn = '0' then
                synced      <= '0';
                underflow_r <= '0';
            else
                if frame_start = '1' then
                    synced <= head_is_sof;                 -- (re)align at every frame
                elsif synced = '1' and t_active = '1' and s_axis_tvalid = '0' then
                    synced      <= '0';                    -- ran dry: lost alignment
                    underflow_r <= '1';
                end if;
            end if;
        end if;
    end process;

    -- Pixel colour: stream data when consuming valid data, black otherwise
    red   <= s_axis_tdata(23 downto 16) when consuming = '1' and s_axis_tvalid = '1' else (others => '0');
    blue  <= s_axis_tdata(15 downto 8)  when consuming = '1' and s_axis_tvalid = '1' else (others => '0');
    green <= s_axis_tdata(7 downto 0)   when consuming = '1' and s_axis_tvalid = '1' else (others => '0');

    converter_inst : entity work.rgb_to_ycbcr422
        port map (
            pixel_clk        => pixel_clk,
            resetn           => resetn,
            red              => red,
            green            => green,
            blue             => blue,
            video_active     => t_active,
            hsync_in         => t_hsync,
            vsync_in         => t_vsync,
            ycbcr_data       => ycbcr_data,
            video_active_out => video_active,
            hsync_out        => hsync,
            vsync_out        => vsync
        );

    locked    <= synced;
    underflow <= underflow_r;

end Behavioral;
