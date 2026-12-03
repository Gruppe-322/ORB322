----------------------------------------------------------------------------------
-- Module Name: video_stream_out - Behavioral
--
-- Replaces Video Timing Controller + AXI4-Stream to Video Out + video_from_stream.
--
-- Takes the picture stream from the VDMA (through an AXI4-Stream Data FIFO
-- with independent clocks, so it already runs on the pixel clock) and plays
-- it out with YOUR OWN video_timing, then converts it with rgb_to_ycbcr422.
--
-- Generics (set in the block design, see hw/hdmi/hdmi_out.tcl):
--   RESOLUTION      720 (default) or 1080, passed on to video_timing
--   PIXELS_PER_BEAT 1 (default): 32-bit stream, one pixel per beat
--                   2: 64-bit stream, two pixels per beat. Needed for 1080p:
--                   the VDMA runs at 100 MHz, so one pixel per beat gives at
--                   most 100 Mpixel/s, and 1080p60 needs 148.5 Mpixel/s
--                   during each line.
--
-- Frame alignment (the part that was going wrong):
--   * The first pixel of every frame (tuser = 1 from the VDMA) must be at the
--     head of the FIFO exactly when video_timing starts a frame (x = 0, y = 0).
--   * Not aligned yet -> throw away stream data until the next tuser = 1 beat,
--     keep it waiting at the head, and start using it at the next frame start.
--   * Aligned -> take exactly one pixel per active pixel. At every frame start
--     the head must again be a tuser = 1 beat, otherwise it re-aligns.
--   So a picture can never come out shifted: it is either aligned or black.
--   With 2 pixels per beat, a beat is removed from the FIFO after its second
--   pixel. The line width is even, so a beat never spans two lines.
--
-- Each pixel is 32 bits in the Xilinx AXI4-Stream video order:
-- [23:16]=R [15:8]=B [7:0]=G, [31:24] unused. With 2 pixels per beat the first
-- pixel (lower address in memory) is in [31:0], the second in [63:32].
--
-- Needs video_timing.vhd and rgb_to_ycbcr422.vhd in the project.
-- Add to the block design with right-click > Add Module.
----------------------------------------------------------------------------------

library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;
library UNISIM;
use UNISIM.VComponents.all;

entity video_stream_out is
    Generic (
        RESOLUTION      : integer := 720;   -- 720 or 1080
        PIXELS_PER_BEAT : integer := 1      -- 1 (32-bit stream) or 2 (64-bit stream)
    );
    Port (
        pixel_clk : in STD_LOGIC;
        resetn    : in STD_LOGIC;

        -- picture stream from the AXI4-Stream Data FIFO (pixel clock domain)
        s_axis_tdata  : in  STD_LOGIC_VECTOR(32*PIXELS_PER_BEAT-1 downto 0);
        s_axis_tuser  : in  STD_LOGIC_VECTOR(0 downto 0);
        s_axis_tlast  : in  STD_LOGIC;
        s_axis_tvalid : in  STD_LOGIC;
        s_axis_tready : out STD_LOGIC;

        -- to the ADV7511 pins (same as before)
        ycbcr_data   : out STD_LOGIC_VECTOR(15 downto 0);
        hsync        : out STD_LOGIC;
        vsync        : out STD_LOGIC;
        video_active : out STD_LOGIC;
        -- clock for the ADV7511 clock pin: pixel_clk inverted, made by an ODDR in
        -- the I/O pad, so it has the same fixed delay as the data and its rising
        -- edge is in the middle of each pixel (needed at 148.5 MHz / 1080p).
        hdmi_clk     : out STD_LOGIC;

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

    -- from video_timing (registered there)
    signal t_hsync, t_vsync, t_active : STD_LOGIC;
    signal pixel_x : STD_LOGIC_VECTOR(11 downto 0);
    signal pixel_y : STD_LOGIC_VECTOR(10 downto 0);

    signal frame_start  : STD_LOGIC;   -- first active pixel of a frame
    signal head_is_sof  : STD_LOGIC;   -- FIFO head is the first beat of a frame
    signal synced       : STD_LOGIC := '0';
    signal consuming    : STD_LOGIC;   -- this active pixel comes from the stream
    signal dropping     : STD_LOGIC;   -- throwing away data to find a frame start
    signal underflow_r  : STD_LOGIC := '0';

    signal half         : STD_LOGIC := '0';   -- 2 pixels/beat: first pixel of the head beat is used
    signal second_pixel : STD_LOGIC;          -- this pixel is the second one of the head beat
    signal last_of_beat : STD_LOGIC;          -- this pixel is the last one of the head beat
    signal pixel_word   : STD_LOGIC_VECTOR(31 downto 0);

    -- one register stage between the stream and the colour converter
    signal red_r, green_r, blue_r       : STD_LOGIC_VECTOR(7 downto 0) := (others => '0');
    signal active_r, hsync_r, vsync_r   : STD_LOGIC := '0';

begin

    -- Forward the pixel clock to the pin through an ODDR: low after the rising
    -- edge, high after the falling edge = pixel_clk shifted 180 degrees.
    clk_forward : ODDR
        generic map (DDR_CLK_EDGE => "OPPOSITE_EDGE", INIT => '0', SRTYPE => "SYNC")
        port map (Q => hdmi_clk, C => pixel_clk, CE => '1',
                  D1 => '0', D2 => '1', R => '0', S => '0');

    assert PIXELS_PER_BEAT = 1 or PIXELS_PER_BEAT = 2
        report "video_stream_out: PIXELS_PER_BEAT must be 1 or 2" severity failure;

    timing_inst : entity work.video_timing
        generic map (
            RESOLUTION => RESOLUTION
        )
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
    -- head must be the frame's first beat (that is also how we become aligned).
    consuming <= t_active and head_is_sof when frame_start = '1' else
                 t_active and synced;

    -- Not aligned: discard everything up to (not including) a first-of-frame beat.
    dropping <= (not synced) and (not consuming) and s_axis_tvalid and (not s_axis_tuser(0));

    -- Which pixel of the head beat this is. A frame always starts with the
    -- first pixel of a beat.
    one_per_beat : if PIXELS_PER_BEAT = 1 generate
        second_pixel <= '0';
        last_of_beat <= '1';
        pixel_word   <= s_axis_tdata(31 downto 0);
    end generate;

    two_per_beat : if PIXELS_PER_BEAT = 2 generate
        second_pixel <= half and not frame_start;
        last_of_beat <= second_pixel;
        pixel_word   <= s_axis_tdata(63 downto 32) when second_pixel = '1' else
                        s_axis_tdata(31 downto 0);
    end generate;

    -- Remove a beat from the FIFO after its last pixel, or when dropping it
    s_axis_tready <= (consuming and last_of_beat) or dropping;

    process(pixel_clk)
    begin
        if rising_edge(pixel_clk) then
            if resetn = '0' then
                synced      <= '0';
                underflow_r <= '0';
                half        <= '0';
            else
                if frame_start = '1' then
                    synced <= head_is_sof;                 -- (re)align at every frame
                    if PIXELS_PER_BEAT = 2 and head_is_sof = '1' then
                        half <= '1';                       -- first pixel of the beat used
                    else
                        half <= '0';
                    end if;
                elsif synced = '1' and t_active = '1' then
                    if s_axis_tvalid = '0' then
                        synced      <= '0';                -- ran dry: lost alignment
                        underflow_r <= '1';
                        half        <= '0';
                    elsif PIXELS_PER_BEAT = 2 then
                        half <= not half;                  -- next pixel of the beat / next beat
                    end if;
                end if;
            end if;
        end if;
    end process;

    -- Pixel colour: stream data when consuming valid data, black otherwise.
    -- Registered here, so the colour converter's multipliers get a full clock.
    -- hsync, vsync and active are delayed by the same one clock.
    process(pixel_clk)
    begin
        if rising_edge(pixel_clk) then
            if consuming = '1' and s_axis_tvalid = '1' then
                red_r   <= pixel_word(23 downto 16);
                blue_r  <= pixel_word(15 downto 8);
                green_r <= pixel_word(7 downto 0);
            else
                red_r   <= (others => '0');
                blue_r  <= (others => '0');
                green_r <= (others => '0');
            end if;
            active_r <= t_active;
            hsync_r  <= t_hsync;
            vsync_r  <= t_vsync;
        end if;
    end process;

    converter_inst : entity work.rgb_to_ycbcr422
        port map (
            pixel_clk        => pixel_clk,
            resetn           => resetn,
            red              => red_r,
            green            => green_r,
            blue             => blue_r,
            video_active     => active_r,
            hsync_in         => hsync_r,
            vsync_in         => vsync_r,
            ycbcr_data       => ycbcr_data,
            video_active_out => video_active,
            hsync_out        => hsync,
            vsync_out        => vsync
        );

    locked    <= synced;
    underflow <= underflow_r;

end Behavioral;
