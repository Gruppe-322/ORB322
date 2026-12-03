----------------------------------------------------------------------------------
-- Company: 
-- Engineer: 
-- 
-- Create Date: 11/03/2026 09:20:52 AM
-- Design Name: 
-- Module Name: rgb_to_ycbcr422 - Behavioral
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

entity rgb_to_ycbcr422 is
    Port (
        pixel_clk : in STD_LOGIC;
        resetn    : in STD_LOGIC;

        red   : in STD_LOGIC_VECTOR(7 downto 0);
        green : in STD_LOGIC_VECTOR(7 downto 0);
        blue  : in STD_LOGIC_VECTOR(7 downto 0);

        video_active : in STD_LOGIC;
        hsync_in     : in STD_LOGIC;
        vsync_in     : in STD_LOGIC;

        ycbcr_data : out STD_LOGIC_VECTOR(15 downto 0);

        video_active_out : out STD_LOGIC;
        hsync_out        : out STD_LOGIC;
        vsync_out        : out STD_LOGIC
    );
end rgb_to_ycbcr422;


architecture Behavioral of rgb_to_ycbcr422 is

    -- Data types
    subtype product_t is signed(17 downto 0);
    subtype sum_t     is signed(19 downto 0);
    subtype byte_t    is STD_LOGIC_VECTOR(7 downto 0);

    -- Clamp a signed value to the range 0-255.
    function clamp8(value : signed(19 downto 0))
        return byte_t is

        variable temp : integer;

    begin
        temp := to_integer(value);

        if temp < 0 then
            return x"00";

        elsif temp > 255 then
            return x"FF";

        else
            return STD_LOGIC_VECTOR(to_unsigned(temp, 8));
        end if;
    end function;


    ----------------------------------------------------------------
    -- STAGE 1: MULTIPLICATION REGISTERS
    ----------------------------------------------------------------

    signal yr_1, yg_1, yb_1 : product_t;
    signal cbr_1, cbg_1, cbb_1 : product_t;
    signal crr_1, crg_1, crb_1 : product_t;

    signal valid_1 : STD_LOGIC := '0';
    signal first_pixel_1 : STD_LOGIC := '0';

    -- Tracks whether the next active pixel is the first or second
    -- pixel in a pair.
    signal pair_phase : STD_LOGIC := '0';


    ----------------------------------------------------------------
    -- STAGE 2: ADDITION REGISTERS
    ----------------------------------------------------------------

    signal y_sum_2  : sum_t;
    signal cb_sum_2 : sum_t;
    signal cr_sum_2 : sum_t;

    signal valid_2 : STD_LOGIC := '0';
    signal first_pixel_2 : STD_LOGIC := '0';


    ----------------------------------------------------------------
    -- STAGE 3: YCbCr PIXEL REGISTERS
    ----------------------------------------------------------------

    signal y_3  : byte_t;
    signal cb_3 : byte_t;
    signal cr_3 : byte_t;

    signal valid_3 : STD_LOGIC := '0';
    signal first_pixel_3 : STD_LOGIC := '0';


    ----------------------------------------------------------------
    -- SYNC PIPELINE
    ----------------------------------------------------------------

    signal hsync_1, hsync_2, hsync_3, hsync_4 : STD_LOGIC := '0';
    signal vsync_1, vsync_2, vsync_3, vsync_4 : STD_LOGIC := '0';


    ----------------------------------------------------------------
    -- OUTPUT FORMATTING
    ----------------------------------------------------------------

    signal first_y  : byte_t;
    signal first_cb : byte_t;
    signal first_cr : byte_t;

    signal second_word : STD_LOGIC_VECTOR(15 downto 0);

    signal pending_second : STD_LOGIC := '0';


begin


    ----------------------------------------------------------------
    -- MAIN PIPELINE
    ----------------------------------------------------------------

    process(pixel_clk)

        variable shifted_y  : signed(19 downto 0);
        variable shifted_cb : signed(19 downto 0);
        variable shifted_cr : signed(19 downto 0);

        variable cb_average : unsigned(8 downto 0);
        variable cr_average : unsigned(8 downto 0);

    begin

        if rising_edge(pixel_clk) then

            --------------------------------------------------------
            -- RESET
            --------------------------------------------------------

            if resetn = '0' then

                -- Stage 1
                yr_1 <= (others => '0');
                yg_1 <= (others => '0');
                yb_1 <= (others => '0');

                cbr_1 <= (others => '0');
                cbg_1 <= (others => '0');
                cbb_1 <= (others => '0');

                crr_1 <= (others => '0');
                crg_1 <= (others => '0');
                crb_1 <= (others => '0');

                valid_1 <= '0';
                first_pixel_1 <= '0';
                pair_phase <= '0';

                -- Stage 2
                y_sum_2 <= (others => '0');
                cb_sum_2 <= (others => '0');
                cr_sum_2 <= (others => '0');

                valid_2 <= '0';
                first_pixel_2 <= '0';

                -- Stage 3
                y_3 <= (others => '0');
                cb_3 <= (others => '0');
                cr_3 <= (others => '0');

                valid_3 <= '0';
                first_pixel_3 <= '0';

                -- Sync pipeline
                hsync_1 <= '0';
                hsync_2 <= '0';
                hsync_3 <= '0';
                hsync_4 <= '0';

                vsync_1 <= '0';
                vsync_2 <= '0';
                vsync_3 <= '0';
                vsync_4 <= '0';

                -- Output
                first_y <= (others => '0');
                first_cb <= (others => '0');
                first_cr <= (others => '0');

                second_word <= (others => '0');
                pending_second <= '0';

                ycbcr_data <= (others => '0');

                video_active_out <= '0';
                hsync_out <= '0';
                vsync_out <= '0';


            else

                ----------------------------------------------------
                -- SYNC PIPELINE
                ----------------------------------------------------

                hsync_1 <= hsync_in;
                hsync_2 <= hsync_1;
                hsync_3 <= hsync_2;
                hsync_4 <= hsync_3;

                vsync_1 <= vsync_in;
                vsync_2 <= vsync_1;
                vsync_3 <= vsync_2;
                vsync_4 <= vsync_3;

                hsync_out <= hsync_4;
                vsync_out <= vsync_4;


                ----------------------------------------------------
                -- STAGE 1: MULTIPLICATION
                ----------------------------------------------------

                valid_1 <= video_active;

                if video_active = '1' then

                    -- Mark whether this is pixel 0 or pixel 1
                    -- in the current pair.

                    if pair_phase = '0' then

                        first_pixel_1 <= '1';
                        pair_phase <= '1';

                    else

                        first_pixel_1 <= '0';
                        pair_phase <= '0';

                    end if;


                    -- Y coefficients:
                    -- Y = 16 + (47R + 157G + 16B + 128)/256

                    yr_1 <= to_signed(47, 9) *
                            signed('0' & red);

                    yg_1 <= to_signed(157, 9) *
                            signed('0' & green);

                    yb_1 <= to_signed(16, 9) *
                            signed('0' & blue);


                    -- Cb coefficients:
                    -- Cb = 128 + (-26R - 87G + 112B + 128)/256

                    cbr_1 <= to_signed(-26, 9) *
                             signed('0' & red);

                    cbg_1 <= to_signed(-87, 9) *
                             signed('0' & green);

                    cbb_1 <= to_signed(112, 9) *
                             signed('0' & blue);


                    -- Cr coefficients:
                    -- Cr = 128 + (112R - 102G - 10B + 128)/256

                    crr_1 <= to_signed(112, 9) *
                             signed('0' & red);

                    crg_1 <= to_signed(-102, 9) *
                             signed('0' & green);

                    crb_1 <= to_signed(-10, 9) *
                             signed('0' & blue);

                else

                    -- Reset pair alignment during blanking.
                    pair_phase <= '0';
                    first_pixel_1 <= '0';

                end if;


                ----------------------------------------------------
                -- STAGE 2: ADDITION
                ----------------------------------------------------

                valid_2 <= valid_1;
                first_pixel_2 <= first_pixel_1;

                y_sum_2 <=
                    resize(yr_1, 20) +
                    resize(yg_1, 20) +
                    resize(yb_1, 20) +
                    to_signed(128, 20);

                cb_sum_2 <=
                    resize(cbr_1, 20) +
                    resize(cbg_1, 20) +
                    resize(cbb_1, 20) +
                    to_signed(128, 20);

                cr_sum_2 <=
                    resize(crr_1, 20) +
                    resize(crg_1, 20) +
                    resize(crb_1, 20) +
                    to_signed(128, 20);


                ----------------------------------------------------
                -- STAGE 3: SCALING AND CLAMPING
                ----------------------------------------------------

                valid_3 <= valid_2;
                first_pixel_3 <= first_pixel_2;

                -- Division by 256 is implemented as an
                -- arithmetic right shift by eight bits.

                shifted_y  := shift_right(y_sum_2, 8);
                shifted_cb := shift_right(cb_sum_2, 8);
                shifted_cr := shift_right(cr_sum_2, 8);

                -- Apply the limited-range offsets and clamp.

                y_3 <= clamp8(
                    shifted_y + to_signed(16, 20)
                );

                cb_3 <= clamp8(
                    shifted_cb + to_signed(128, 20)
                );

                cr_3 <= clamp8(
                    shifted_cr + to_signed(128, 20)
                );


                ----------------------------------------------------
                -- STAGE 4: OUTPUT FORMATTING
                ----------------------------------------------------

                -- Default: no active output word this cycle.
                video_active_out <= '0';


                -- Output the second word of the previous pair.
                if pending_second = '1' then

                    ycbcr_data <= second_word;
                    video_active_out <= '1';

                    pending_second <= '0';

                end if;


                -- Process the converted pixel.
                if valid_3 = '1' then

                    if first_pixel_3 = '1' then

                        -- Save the first pixel of the pair.
                        first_y <= y_3;
                        first_cb <= cb_3;
                        first_cr <= cr_3;

                    else

                        -- Average the two pixels' chroma values.
                        cb_average :=
                            ('0' & unsigned(first_cb)) +
                            ('0' & unsigned(cb_3));

                        cr_average :=
                            ('0' & unsigned(first_cr)) +
                            ('0' & unsigned(cr_3));

                        cb_average := shift_right(
                            cb_average + to_unsigned(1, 9), 1
                        );

                        cr_average := shift_right(
                            cr_average + to_unsigned(1, 9), 1
                        );


                        -- First output word:
                        -- Cb average followed by first pixel Y.

                        ycbcr_data <=
                            STD_LOGIC_VECTOR(cb_average(7 downto 0)) &
                            first_y;


                        -- Second output word:
                        -- Cr average followed by second pixel Y.

                        second_word <=
                            STD_LOGIC_VECTOR(cr_average(7 downto 0)) &
                            y_3;

                        pending_second <= '1';

                        video_active_out <= '1';

                    end if;

                end if;

            end if;

        end if;

    end process;

end Behavioral;