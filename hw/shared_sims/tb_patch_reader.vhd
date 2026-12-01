library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.orb_pkg.all;

entity tb_patch_reader is
end entity;

architecture sim of tb_patch_reader is

  constant CLK_PERIOD : time := 10 ns;   -- 100 MHz

  signal aclk    : std_logic := '0';
  signal aresetn : std_logic := '0';

  -- Keypoint ind
  signal kp_in_data   : std_logic_vector(31 downto 0) := (others => '0');
  signal kp_in_valid  : std_logic := '0';
  signal kp_in_ready  : std_logic;

  -- Kommandoer ud
  signal cmd_data     : std_logic_vector(71 downto 0);
  signal cmd_valid    : std_logic;
  signal cmd_ready    : std_logic := '1';   -- DataMover altid klar

  -- Status ind (bruges ikke)
  signal sts_ready    : std_logic;

  -- Keypoint videre
  signal kp_out_data  : std_logic_vector(31 downto 0);
  signal kp_out_valid : std_logic;
  signal kp_out_ready : std_logic := '1';   -- rBRIEF altid klar

begin

  aclk <= not aclk after CLK_PERIOD / 2;

  dut : entity work.patch_reader
    port map (
      aclk              => aclk,
      aresetn           => aresetn,
      s_axis_kp_tdata   => kp_in_data,
      s_axis_kp_tvalid  => kp_in_valid,
      s_axis_kp_tready  => kp_in_ready,
      m_axis_cmd_tdata  => cmd_data,
      m_axis_cmd_tvalid => cmd_valid,
      m_axis_cmd_tready => cmd_ready,
      s_axis_sts_tdata  => (others => '0'),
      s_axis_sts_tvalid => '0',
      s_axis_sts_tready => sts_ready,
      m_axis_kp_tdata   => kp_out_data,
      m_axis_kp_tvalid  => kp_out_valid,
      m_axis_kp_tready  => kp_out_ready
    );

  stimulus : process
  begin
    -- Reset i 5 clocks
    aresetn <= '0';
    wait for 5 * CLK_PERIOD;
    aresetn <= '1';
    wait until rising_edge(aclk);

    -- Send ét keypoint: x = 200, y = 100, vinkel-trin = 3
    kp_in_data  <= "000"
                 & std_logic_vector(to_unsigned(3,   ANGLE_W))
                 & std_logic_vector(to_unsigned(100, COORD_W))
                 & std_logic_vector(to_unsigned(200, COORD_W));
    kp_in_valid <= '1';

    -- Vent til patch readeren har taget imod det
    wait until rising_edge(aclk) and kp_in_ready = '1';
    kp_in_valid <= '0';

    wait;
  end process;

end architecture;