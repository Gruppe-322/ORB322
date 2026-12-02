library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.orb_pkg.all;

entity tb_rbrief is
end entity;

architecture sim of tb_rbrief is

  constant CLK_PERIOD : time := 10 ns;   -- 100 MHz

  signal aclk    : std_logic := '0';
  signal aresetn : std_logic := '0';

  -- Keypoint ind
  signal kp_data     : std_logic_vector(31 downto 0) := (others => '0');
  signal kp_valid    : std_logic := '0';
  signal kp_ready    : std_logic;

  -- Pixels ind
  signal pix_data    : std_logic_vector(7 downto 0) := (others => '0');
  signal pix_valid   : std_logic := '0';
  signal pix_ready   : std_logic;
  signal pix_last    : std_logic := '0';

  -- Resultat ud
  signal desc_data   : std_logic_vector(31 downto 0);
  signal desc_valid  : std_logic;
  signal desc_ready  : std_logic := '1';   -- DMA altid klar
  signal desc_last   : std_logic;

begin

  aclk <= not aclk after CLK_PERIOD / 2;

  dut : entity work.rbrief
    port map (
      aclk               => aclk,
      aresetn            => aresetn,
      s_axis_kp_tdata    => kp_data,
      s_axis_kp_tvalid   => kp_valid,
      s_axis_kp_tready   => kp_ready,
      s_axis_pix_tdata   => pix_data,
      s_axis_pix_tvalid  => pix_valid,
      s_axis_pix_tready  => pix_ready,
      s_axis_pix_tlast   => pix_last,
      m_axis_desc_tdata  => desc_data,
      m_axis_desc_tvalid => desc_valid,
      m_axis_desc_tready => desc_ready,
      m_axis_desc_tlast  => desc_last
    );

  stimulus : process
  begin
    -- Reset i 5 clocks
    aresetn <= '0';
    wait for 5 * CLK_PERIOD;
    aresetn <= '1';
    wait until rising_edge(aclk);

    -- 1. Send keypoint: x = 200, y = 100, vinkel-trin = 0
    kp_data  <= "000"
              & std_logic_vector(to_unsigned(0,   ANGLE_W))
              & std_logic_vector(to_unsigned(100, COORD_W))
              & std_logic_vector(to_unsigned(200, COORD_W));
    kp_valid <= '1';
    wait until rising_edge(aclk) and kp_ready = '1';
    kp_valid <= '0';

    -- 2. Send 31 x 31 pixels, række for række.
    --    Testmønster: pixelværdi = søjle * 8  (venstre mørk, højre lys)
    for row in 0 to PATCH_SIZE - 1 loop
      for col in 0 to PATCH_SIZE - 1 loop
        pix_data  <= std_logic_vector(to_unsigned(col * 8, 8));
        pix_valid <= '1';
        if row = PATCH_SIZE - 1 and col = PATCH_SIZE - 1 then
          pix_last <= '1';
        else
          pix_last <= '0';
        end if;
        wait until rising_edge(aclk) and pix_ready = '1';
      end loop;
    end loop;
    pix_valid <= '0';
    pix_last  <= '0';

    wait;
  end process;

end architecture;