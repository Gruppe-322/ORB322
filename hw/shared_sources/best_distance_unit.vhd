library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity best_distance_unit is
    generic (
        DIST_W    : positive := 9;     -- bits in a distance (9 holds 0..511)
        INDEX_W   : positive := 10;    -- bits in the index (1024 descriptors)
        PAYLOAD_W : positive := 1;     -- bits of extra data stored with the best
        THRESHOLD : natural  := 256    -- largest distance we accept. Legacy generic, this is peformed on PS. Set to max
    );
    port (
        clk           : in  std_logic;
        clear         : in  std_logic := '0';   -- default '0' = "never clear"
        enable        : in  std_logic;
        distance_in   : in  unsigned(DIST_W-1 downto 0);
        index_in      : in  unsigned(INDEX_W-1 downto 0);
        payload_in    : in  std_logic_vector(PAYLOAD_W-1 downto 0) := (others => '0');
        best_distance : out std_logic_vector(DIST_W-1 downto 0);
        best_index    : out std_logic_vector(INDEX_W-1 downto 0);
        best_payload  : out std_logic_vector(PAYLOAD_W-1 downto 0);
        found         : out std_logic           -- '1' once something passed the threshold
    );                                    -- 256 = accept anything for 256-bit descriptors
end entity best_distance_unit;

architecture rtl of best_distance_unit is
    -- The value the best-distance register starts at (and returns to on clear).
    -- Nothing at or below THRESHOLD has been seen yet, so this is "worse than
    -- everything we accept".
    constant START_DIST : unsigned(DIST_W-1 downto 0) :=
        to_unsigned(THRESHOLD + 1, DIST_W);

    -- Initial values apply at FPGA power-up, so no reset signal is needed.
    signal best_distance_reg : unsigned(DIST_W-1 downto 0)         := START_DIST;
    signal best_index_reg    : unsigned(INDEX_W-1 downto 0)        := (others => '0');
    signal best_payload_reg  : std_logic_vector(PAYLOAD_W-1 downto 0) := (others => '0');
    signal found_reg         : std_logic                           := '0';


begin

    -- Checked once at the start of simulation: THRESHOLD+1 must fit in DIST_W bits.
    assert THRESHOLD + 1 < 2**DIST_W
        report "best_distance_unit: THRESHOLD+1 does not fit in DIST_W bits"
        severity failure;

    best_distance <= std_logic_vector(best_distance_reg);
    best_index <= std_logic_vector(best_index_reg);
    best_payload <= best_payload_reg;
    found <= found_reg;

    process(clk)
    begin
        if rising_edge(clk) then

            if clear = '1' then
                -- Back to the starting state. This wins over 'enable'.
                best_distance_reg <= START_DIST;
                best_index_reg    <= (others => '0');
                best_payload_reg  <= (others => '0');
                found_reg         <= '0';

             elsif enable = '1' and distance_in < best_distance_reg then
                -- Strictly better than the best so far (a tie does NOT replace it).
                best_distance_reg <= distance_in;
                best_index_reg    <= index_in;
                best_payload_reg  <= payload_in;
                found_reg         <= '1';

            end if;
        end if;
    end process;
end architecture rtl;
