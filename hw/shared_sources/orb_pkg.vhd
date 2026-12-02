library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package orb_pkg is

  -- Billede
  constant IMG_WIDTH     : integer := 4056;
  constant IMG_HEIGHT    : integer := 3040;
  constant IMG_BASE_ADDR : unsigned(31 downto 0) := x"1F000000";

  -- Udsnit (patch) omkring hvert keypoint
  constant PATCH_SIZE    : integer := 31;
  constant PATCH_HALF    : integer := PATCH_SIZE / 2;   -- 15

  -- Vinkel
  constant N_ANGLE_STEPS : integer := 30;

  -- Keypoint-format (32 bit): [28:24] vinkel, [23:12] y, [11:0] x
  constant COORD_W       : integer := 12;
  constant ANGLE_W       : integer := 5;

end package;