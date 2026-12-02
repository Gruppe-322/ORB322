library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.orb_pkg.all;
use work.rBRIEF_pkg.all;

entity rbrief is
  port (
    aclk    : in  std_logic;
    aresetn : in  std_logic;

    -- Keypoint ind (fra patch reader)
    s_axis_kp_tdata     : in  std_logic_vector(31 downto 0);
    s_axis_kp_tvalid    : in  std_logic;
    s_axis_kp_tready    : out std_logic;

    -- Pixels ind (fra DataMover)
    s_axis_pix_tdata    : in  std_logic_vector(7 downto 0);
    s_axis_pix_tvalid   : in  std_logic;
    s_axis_pix_tready   : out std_logic;
    s_axis_pix_tlast    : in  std_logic;

    -- Keypoint + descriptor ud (til DMA)
    m_axis_desc_tdata   : out std_logic_vector(31 downto 0);
    m_axis_desc_tvalid  : out std_logic;
    m_axis_desc_tready  : in  std_logic;
    m_axis_desc_tlast   : out std_logic
  );
end entity;

architecture rtl of rbrief is

  constant PATCH_PIXELS : integer := PATCH_SIZE * PATCH_SIZE;   -- 961
  constant ROM          : rom_t   := build_rom;

  type state_t is (WAIT_KEYPOINT, LOAD_PATCH, COMPARE, SEND_RESULT);
  signal state : state_t := WAIT_KEYPOINT;

  -- Keypoint
  signal keypoint_reg  : std_logic_vector(31 downto 0) := (others => '0');
  signal angle_step    : integer range 0 to N_ANGLE_STEPS - 1;

  -- Udsnittets hukommelse (to ens kopier = to læsninger pr. clock)
  type patch_mem_t is array (0 to PATCH_PIXELS - 1) of unsigned(7 downto 0);
  signal patch_mem_a   : patch_mem_t;
  signal patch_mem_b   : patch_mem_t;
  signal pixel_count   : integer range 0 to PATCH_PIXELS - 1 := 0;
  signal write_pixel   : std_logic;

  -- Sammenligninger (samlebånd i to trin)
  signal test_count    : integer range 0 to N_TESTS - 1 := 0;
  signal lookup_active : std_logic := '0';
  signal rom_word      : rom_word_t := (others => '0');
  signal rom_valid     : std_logic := '0';
  signal rom_test      : integer range 0 to N_TESTS - 1 := 0;
  signal pixel_a       : unsigned(7 downto 0) := (others => '0');
  signal pixel_b       : unsigned(7 downto 0) := (others => '0');
  signal pixel_valid   : std_logic := '0';
  signal pixel_test    : integer range 0 to N_TESTS - 1 := 0;
  signal descriptor    : std_logic_vector(N_TESTS - 1 downto 0) := (others => '0');

  -- Output
  signal word_count    : integer range 0 to 8 := 0;

begin

  ------------------------------------------------------------ udgange
  s_axis_kp_tready   <= '1' when state = WAIT_KEYPOINT else '0';
  s_axis_pix_tready  <= '1' when state = LOAD_PATCH    else '0';
  m_axis_desc_tvalid <= '1' when state = SEND_RESULT   else '0';
  m_axis_desc_tlast  <= '1' when state = SEND_RESULT and word_count = 8 else '0';

  m_axis_desc_tdata  <= keypoint_reg when word_count = 0 else
                        descriptor(32 * word_count - 1 downto 32 * word_count - 32);

  angle_step  <= to_integer(unsigned(keypoint_reg(28 downto 24)));
  write_pixel <= '1' when state = LOAD_PATCH and s_axis_pix_tvalid = '1' else '0';

  ------------------------------------------------------------ tabel-opslag
  rom_lookup : process (aclk)
  begin
    if rising_edge(aclk) then
      rom_word <= ROM(angle_step * N_TESTS + test_count);
    end if;
  end process;

  ------------------------------------------------------------ udsnittets hukommelse
  patch_memory : process (aclk)
  begin
    if rising_edge(aclk) then
      if write_pixel = '1' then
        patch_mem_a(pixel_count) <= unsigned(s_axis_pix_tdata);
        patch_mem_b(pixel_count) <= unsigned(s_axis_pix_tdata);
      end if;
      pixel_a <= patch_mem_a(to_integer(unsigned(rom_word(19 downto 10))));
      pixel_b <= patch_mem_b(to_integer(unsigned(rom_word(9 downto 0))));
    end if;
  end process;

  ------------------------------------------------------------ tilstandsmaskine
  control : process (aclk)
  begin
    if rising_edge(aclk) then
      if aresetn = '0' then
        state         <= WAIT_KEYPOINT;
        pixel_count   <= 0;
        test_count    <= 0;
        lookup_active <= '0';
        rom_valid     <= '0';
        pixel_valid   <= '0';
        word_count    <= 0;
      else

        -- Samlebåndet: flyt testnummer og "gyldig" et trin frem hver clock
        rom_valid   <= lookup_active;
        rom_test    <= test_count;
        pixel_valid <= rom_valid;
        pixel_test  <= rom_test;

        case state is

          when WAIT_KEYPOINT =>
            if s_axis_kp_tvalid = '1' then
              keypoint_reg <= s_axis_kp_tdata;
              pixel_count  <= 0;
              state        <= LOAD_PATCH;
            end if;

          when LOAD_PATCH =>
            if s_axis_pix_tvalid = '1' then
              if pixel_count = PATCH_PIXELS - 1 then
                test_count    <= 0;
                lookup_active <= '1';
                state         <= COMPARE;
              else
                pixel_count <= pixel_count + 1;
              end if;
            end if;

          when COMPARE =>
            -- Start en ny test hver clock
            if lookup_active = '1' then
              if test_count = N_TESTS - 1 then
                lookup_active <= '0';
              else
                test_count <= test_count + 1;
              end if;
            end if;

            -- Afslut en test hver clock
            if pixel_valid = '1' then
              if pixel_a < pixel_b then
                descriptor(pixel_test) <= '1';
              else
                descriptor(pixel_test) <= '0';
              end if;

              if pixel_test = N_TESTS - 1 then
                word_count <= 0;
                state      <= SEND_RESULT;
              end if;
            end if;

          when SEND_RESULT =>
            if m_axis_desc_tready = '1' then
              if word_count = 8 then
                state <= WAIT_KEYPOINT;
              else
                word_count <= word_count + 1;
              end if;
            end if;

        end case;
      end if;
    end if;
  end process;

end architecture;