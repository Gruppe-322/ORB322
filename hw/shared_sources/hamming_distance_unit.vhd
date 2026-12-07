library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity hamming_distance_unit is
    generic (
        DESC_W : positive := 256;        -- descriptor width in bits. If this is changed, the template memories must be re-generated with the new width.
        HAMMING_DIST : positive := 9     -- width of the Hamming distance output needs to be able to count up to DESC_W.
    );

    port (
        clk : in std_logic;              
        descriptor_a : in std_logic_vector(DESC_W - 1 downto 0);
        descriptor_b : in std_logic_vector(DESC_W - 1 downto 0);
        distance : out unsigned(HAMMING_DIST - 1 downto 0)   -- valid ONE CLOCK AFTER the descriptors
    );
end entity hamming_distance_unit;

architecture rtl of hamming_distance_unit is
    -- Refactor hamming distance calculation.
    -- slice_count is a bank of 8 small registers (6 bits each, values 0..32).
    -- It is the "pipeline register": whatever stage 1 computes is held here for one clock
    -- while stage 2 works on it and stage 1 already starts on the next descriptor.
    constant SLICES  : positive := 8;
    constant SLICE_W : positive := DESC_W / SLICES;   -- 32 bits per slice
    type slice_count_t is array (0 to SLICES - 1) of natural range 0 to SLICE_W;
    signal slice_count : slice_count_t := (others => 0);
begin
    assert DESC_W mod SLICES = 0
        report "hamming_distance_unit: DESC_W must be a multiple of 8"
        severity failure;

    -- Refactor hamming distance calculation.
    -- Everything assigned inside "if rising_edge(clk)" becomes
    -- a flip-flop, so slice_count only changes on a clock edge.
    -- The loops become hardware, giving 8 independent 32-bit counters side by side. 
    -- Each one is the old counting loop, just 32 bits deep instead
    -- of 256, so its logic depth is about 3 levels shallower.
    process(clk)
        variable count : natural range 0 to SLICE_W;
    begin
        if rising_edge(clk) then
            for s in 0 to SLICES - 1 loop
                count := 0;
                for index in 0 to SLICE_W - 1 loop
                    if descriptor_a(s * SLICE_W + index) /= descriptor_b(s * SLICE_W + index) then
                        count := count + 1;
                    end if;
                end loop;
                slice_count(s) <= count;
            end loop;
        end if;
    end process;

    -- Counting the hamming distance.
    -- The parentheses matter: the tool builds one adder per "+", following the brackets.
    -- Written as a plain "a+b+c+d+e+f+g+h" it would become a chain 7 adders deep.
    -- Bracketed like this it is a balanced tree only 3 adders deep:
    --      (s0+s1) (s2+s3) (s4+s5) (s6+s7)   level 1
    --         (..+..)         (..+..)        level 2
    --                 (....)                 level 3
    distance <= to_unsigned(
        ((slice_count(0) + slice_count(1)) + (slice_count(2) + slice_count(3))) +
        ((slice_count(4) + slice_count(5)) + (slice_count(6) + slice_count(7))),
        distance'length);
end architecture rtl;
