library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.matcher_pkg.all;

entity matcher is
  port (
    aclk    : in  std_logic;
    aresetn : in  std_logic;

    -- Ind: fra rBRIEF (9 ord pr. keypoint)
    s_axis_desc_tdata   : in  std_logic_vector(31 downto 0);
    s_axis_desc_tvalid  : in  std_logic;
    s_axis_desc_tready  : out std_logic;
    s_axis_desc_tlast   : in  std_logic;

    -- Ud: til DMA (5 ord pr. keypoint)
    m_axis_match_tdata  : out std_logic_vector(31 downto 0);
    m_axis_match_tvalid : out std_logic;
    m_axis_match_tready : in  std_logic;
    m_axis_match_tlast  : out std_logic
  );
end entity;

architecture rtl of matcher is

  ------------------------------------------------------------ templates (ROM)
  -- Fire separate konstanter = fire separate hukommelser, der læses samtidig
  constant TEMPLATE_0 : template_mem_t := read_template(MEM_DIR & "borreholm.mem");
  constant TEMPLATE_1 : template_mem_t := read_template(MEM_DIR & "dory.mem");
  constant TEMPLATE_2 : template_mem_t := read_template(MEM_DIR & "kridtgrav.mem");
  constant TEMPLATE_3 : template_mem_t := read_template(MEM_DIR & "testcenter.mem");

  ------------------------------------------------------------ hjælpetyper
  constant CHUNK_W  : integer := 16;                 -- 1-taller tælles i bidder à 16 bit
  constant N_CHUNKS : integer := DESC_W / CHUNK_W;   -- 16 bidder

  type desc_array_t  is array (0 to N_TEMPLATES - 1) of descriptor_t;
  type chunk_count_t is array (0 to N_CHUNKS - 1) of unsigned(4 downto 0);   -- 0-16
  type chunk_array_t is array (0 to N_TEMPLATES - 1) of chunk_count_t;
  type dist_array_t  is array (0 to N_TEMPLATES - 1) of unsigned(DIST_W - 1 downto 0);
  type index_array_t is array (0 to N_TEMPLATES - 1) of unsigned(INDEX_W - 1 downto 0);

  ------------------------------------------------------------ tilstande
  type state_t is (WAIT_KEYPOINT, LOAD_DESCRIPTOR, SEARCH, SEND_RESULT);
  signal state : state_t := WAIT_KEYPOINT;

  -- Scene-keypoint
  signal keypoint_reg  : std_logic_vector(31 downto 0) := (others => '0');
  signal scene_desc    : descriptor_t := (others => '0');
  signal word_count    : integer range 0 to 7 := 0;

  -- Søgning: samlebånd i 4 trin
  signal read_index    : integer range 0 to N_TEMPLATE_DESC - 1 := 0;
  signal search_active : std_logic := '0';

  signal template_desc : desc_array_t;                          -- trin 1: læst fra ROM
  signal rom_valid     : std_logic := '0';
  signal rom_index     : integer range 0 to N_TEMPLATE_DESC - 1 := 0;

  signal diff_bits     : desc_array_t;                          -- trin 2: XOR
  signal xor_valid     : std_logic := '0';
  signal xor_index     : integer range 0 to N_TEMPLATE_DESC - 1 := 0;

  signal chunk_counts  : chunk_array_t;                         -- trin 3: 1-taller pr. bid
  signal chunk_valid   : std_logic := '0';
  signal chunk_index   : integer range 0 to N_TEMPLATE_DESC - 1 := 0;

  signal distance      : dist_array_t;                          -- trin 4: afstand
  signal dist_valid    : std_logic := '0';
  signal dist_index    : integer range 0 to N_TEMPLATE_DESC - 1 := 0;

  -- Bedste match pr. template
  signal best_dist     : dist_array_t;
  signal best_index    : index_array_t;

  -- Output
  signal out_count     : integer range 0 to N_TEMPLATES := 0;

begin

  ------------------------------------------------------------ udgange
  s_axis_desc_tready  <= '1' when state = WAIT_KEYPOINT or state = LOAD_DESCRIPTOR else '0';
  m_axis_match_tvalid <= '1' when state = SEND_RESULT else '0';
  m_axis_match_tlast  <= '1' when state = SEND_RESULT and out_count = N_TEMPLATES else '0';

  -- Ord 0: keypoint-ordet.  Ord 1-4: [24:16] afstand, [9:0] index
  m_axis_match_tdata <= keypoint_reg when out_count = 0 else
                        "0000000" & std_logic_vector(best_dist(out_count - 1))
                      & "000000"  & std_logic_vector(best_index(out_count - 1));

  ------------------------------------------------------------ trin 1: læs fra de fire ROM'er
  rom_read : process (aclk)
  begin
    if rising_edge(aclk) then
      template_desc(0) <= TEMPLATE_0(read_index);
      template_desc(1) <= TEMPLATE_1(read_index);
      template_desc(2) <= TEMPLATE_2(read_index);
      template_desc(3) <= TEMPLATE_3(read_index);
    end if;
  end process;

  ------------------------------------------------------------ trin 2-4: afstand
  search_pipeline : process (aclk)
    variable n : natural;
    variable s : unsigned(DIST_W - 1 downto 0);
  begin
    if rising_edge(aclk) then
      for t in 0 to N_TEMPLATES - 1 loop

        -- Trin 2: XOR med scenens descriptor (1 = forskellig bit)
        diff_bits(t) <= template_desc(t) xor scene_desc;

        -- Trin 3: tæl 1-taller i hver bid på 16 bit
        for k in 0 to N_CHUNKS - 1 loop
          n := count_ones(diff_bits(t)(CHUNK_W * k + CHUNK_W - 1 downto CHUNK_W * k));
          chunk_counts(t)(k) <= to_unsigned(n, 5);
        end loop;

        -- Trin 4: læg bidderne sammen = Hamming-afstand
        s := (others => '0');
        for k in 0 to N_CHUNKS - 1 loop
          s := s + chunk_counts(t)(k);
        end loop;
        distance(t) <= s;

      end loop;
    end if;
  end process;

  ------------------------------------------------------------ tilstandsmaskine
  control : process (aclk)
  begin
    if rising_edge(aclk) then
      if aresetn = '0' then
        state         <= WAIT_KEYPOINT;
        word_count    <= 0;
        search_active <= '0';
        rom_valid     <= '0';
        xor_valid     <= '0';
        chunk_valid   <= '0';
        dist_valid    <= '0';
        out_count     <= 0;
      else

        -- "Gyldig" og index følger med samlebåndet
        rom_valid   <= search_active;  rom_index   <= read_index;
        xor_valid   <= rom_valid;      xor_index   <= rom_index;
        chunk_valid <= xor_valid;      chunk_index <= xor_index;
        dist_valid  <= chunk_valid;    dist_index  <= chunk_index;

        case state is

          when WAIT_KEYPOINT =>
            if s_axis_desc_tvalid = '1' then
              keypoint_reg <= s_axis_desc_tdata;
              word_count   <= 0;
              state        <= LOAD_DESCRIPTOR;
            end if;

          when LOAD_DESCRIPTOR =>
            if s_axis_desc_tvalid = '1' then
              scene_desc(32 * word_count + 31 downto 32 * word_count) <= s_axis_desc_tdata;
              if word_count = 7 then
                read_index    <= 0;
                search_active <= '1';
                for t in 0 to N_TEMPLATES - 1 loop
                  best_dist(t)  <= (others => '1');      -- 511: større end alle afstande
                  best_index(t) <= (others => '0');
                end loop;
                state <= SEARCH;
              else
                word_count <= word_count + 1;
              end if;
            end if;

          when SEARCH =>
            -- Start en ny template-descriptor hver clock
            if search_active = '1' then
              if read_index = N_TEMPLATE_DESC - 1 then
                search_active <= '0';
              else
                read_index <= read_index + 1;
              end if;
            end if;

            -- Afslut en hver clock: husk den mindste afstand pr. template
            if dist_valid = '1' then
              for t in 0 to N_TEMPLATES - 1 loop
                if distance(t) < best_dist(t) then
                  best_dist(t)  <= distance(t);
                  best_index(t) <= to_unsigned(dist_index, INDEX_W);
                end if;
              end loop;

              if dist_index = N_TEMPLATE_DESC - 1 then
                out_count <= 0;
                state     <= SEND_RESULT;
              end if;
            end if;

          when SEND_RESULT =>
            if m_axis_match_tready = '1' then
              if out_count = N_TEMPLATES then
                state <= WAIT_KEYPOINT;
              else
                out_count <= out_count + 1;
              end if;
            end if;

        end case;
      end if;
    end if;
  end process;

end architecture;