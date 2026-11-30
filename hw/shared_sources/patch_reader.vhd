library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.orb_pkg.all;

entity patch_reader is
  port (
    aclk    : in  std_logic;
    aresetn : in  std_logic;

    -- Keypoints ind (fra DMA)
    s_axis_kp_tdata    : in  std_logic_vector(31 downto 0);
    s_axis_kp_tvalid   : in  std_logic;
    s_axis_kp_tready   : out std_logic;

    -- Kommandoer ud (til DataMover)
    m_axis_cmd_tdata   : out std_logic_vector(71 downto 0);
    m_axis_cmd_tvalid  : out std_logic;
    m_axis_cmd_tready  : in  std_logic;

    -- Status ind (fra DataMover)
    s_axis_sts_tdata   : in  std_logic_vector(7 downto 0);
    s_axis_sts_tvalid  : in  std_logic;
    s_axis_sts_tready  : out std_logic;

    -- Keypoint videre (til rBRIEF)
    m_axis_kp_tdata    : out std_logic_vector(31 downto 0);
    m_axis_kp_tvalid   : out std_logic;
    m_axis_kp_tready   : in  std_logic
  );
end entity;

architecture rtl of patch_reader is

  type state_t is (IDLE, FORWARD, SEND_CMD);
  signal state        : state_t := IDLE;

  signal keypoint_reg : std_logic_vector(31 downto 0) := (others => '0');
  signal row_addr     : unsigned(31 downto 0) := (others => '0');
  signal row_count    : integer range 0 to PATCH_SIZE - 1 := 0;
  signal last_row     : std_logic;

begin

  s_axis_kp_tready  <= '1' when state = IDLE     else '0';
  m_axis_kp_tvalid  <= '1' when state = FORWARD  else '0';
  m_axis_kp_tdata   <= keypoint_reg;
  m_axis_cmd_tvalid <= '1' when state = SEND_CMD else '0';
  s_axis_sts_tready <= '1';

  last_row <= '1' when row_count = PATCH_SIZE - 1 else '0';

  m_axis_cmd_tdata <=
      x"00"                                          -- 71-64: reserveret + TAG
    & std_logic_vector(row_addr)                     -- 63-32: SADDR
    & '0'                                            -- 31   : DRR
    & last_row                                       -- 30   : EOF
    & "000000"                                       -- 29-24: DSA
    & '1'                                            -- 23   : Type (INCR)
    & std_logic_vector(to_unsigned(PATCH_SIZE, 23)); -- 22-0 : BTT

  process (aclk)
    variable x, y : unsigned(COORD_W - 1 downto 0);
  begin
    if rising_edge(aclk) then
      if aresetn = '0' then
        state     <= IDLE;
        row_count <= 0;
      else
        case state is

          when IDLE =>
            if s_axis_kp_tvalid = '1' then
              keypoint_reg <= s_axis_kp_tdata;
              x := unsigned(s_axis_kp_tdata(11 downto 0));
              y := unsigned(s_axis_kp_tdata(23 downto 12));
                row_addr <= IMG_BASE_ADDR
                          + resize((y - PATCH_HALF) * to_unsigned(IMG_WIDTH, 12), 32)
                          + resize(x - PATCH_HALF, 32);
              row_count <= 0;
              state     <= FORWARD;
            end if;

          when FORWARD =>
            if m_axis_kp_tready = '1' then
              state <= SEND_CMD;
            end if;

          when SEND_CMD =>
            if m_axis_cmd_tready = '1' then
              if row_count = PATCH_SIZE - 1 then
                state <= IDLE;
              else
                row_count <= row_count + 1;
                row_addr <= row_addr + IMG_WIDTH;
              end if;
            end if;

        end case;
      end if;
    end if;
  end process;

end architecture;