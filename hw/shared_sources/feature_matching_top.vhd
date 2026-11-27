library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity feature_matching_top is

    port (
        clk : in std_logic;

        -- Status for the descriptor currently read from each ROM
        nonzero_flags : out std_logic_vector(3 downto 0);
        scan_done : out std_logic;
        best_distance0 : out std_logic_vector(8 downto 0);
        best_index0 : out std_logic_vector(9 downto 0);
        best_distance1 : out std_logic_vector(8 downto 0);
        best_index1 : out std_logic_vector(9 downto 0);
        best_distance2 : out std_logic_vector(8 downto 0);
        best_index2 : out std_logic_vector(9 downto 0);
        best_distance3 : out std_logic_vector(8 downto 0);
        best_index3 : out std_logic_vector(9 downto 0)
    );

end entity feature_matching_top;


architecture rtl of feature_matching_top is

    -- Internal wires connecting the memories
    signal descriptor0 : std_logic_vector(255 downto 0);
    signal descriptor1 : std_logic_vector(255 downto 0);
    signal descriptor2 : std_logic_vector(255 downto 0);
    signal descriptor3 : std_logic_vector(255 downto 0);
    type scan_state_t is (SCANNING, DRAINING, FINISHED);
    signal scan_state : scan_state_t := SCANNING;
    signal scan_address : unsigned(9 downto 0) := (others => '0');
    signal read_address : unsigned(9 downto 0) := (others => '0');
    signal read_valid : std_logic := '0';
    signal scan_done_reg : std_logic := '0';
    constant query_descriptor : std_logic_vector(255 downto 0) :=
        "1111010000100000111110000100010001011110011010110101001101001000011100111010011100100101000110000101001011010101010011000001001000111011110101000110000000111000001110000011011110111000010100100101101110001110000100010111110111100001101000110100011010100010";
    subtype hamming_count_t is unsigned(8 downto 0);
    signal best_distance0_reg : hamming_count_t := (others => '1');
    signal best_index0_reg : unsigned(9 downto 0) := (others => '0');
    signal best_distance1_reg : hamming_count_t := (others => '1');
    signal best_index1_reg : unsigned(9 downto 0) := (others => '0');
    signal best_distance2_reg : hamming_count_t := (others => '1');
    signal best_index2_reg : unsigned(9 downto 0) := (others => '0');
    signal best_distance3_reg : hamming_count_t := (others => '1');
    signal best_index3_reg : unsigned(9 downto 0) := (others => '0');
    signal current_distance0 : hamming_count_t;
    signal current_distance1 : hamming_count_t;
    signal current_distance2 : hamming_count_t;
    signal current_distance3 : hamming_count_t;


    -- Returns 1 if any bit in the descriptor is 1
    function has_one(v : std_logic_vector)
        return std_logic is

        variable result : std_logic := '0';

    begin
        for i in v'range loop
            result := result or v(i);
        end loop;

        return result;
    end function;



begin

    ------------------------------------------------
    -- Instantiate the four template memories
    ------------------------------------------------

    templates_inst : entity work.template_store_4

    generic map (
        ADDR_W => 10,

        TEMPLATE0_FILE => "C:/Users/marcu/Desktop/Projects/zedboard-camera-attitude/ORB_FPGA/feature_matching/templates/Egholm.mem",
        TEMPLATE1_FILE => "C:/Users/marcu/Desktop/Projects/zedboard-camera-attitude/ORB_FPGA/feature_matching/templates/Nordjylland.mem",
        TEMPLATE2_FILE => "C:/Users/marcu/Desktop/Projects/zedboard-camera-attitude/ORB_FPGA/feature_matching/templates/Kridt.mem",
        TEMPLATE3_FILE => "C:/Users/marcu/Desktop/Projects/zedboard-camera-attitude/ORB_FPGA/feature_matching/templates/ThatPlaceYouKnow.mem"
    )

    port map (
        clk => clk,
        addr => scan_address,

        descriptor0 => descriptor0,
        descriptor1 => descriptor1,
        descriptor2 => descriptor2,
        descriptor3 => descriptor3
    );

    distance_unit0 : entity work.hamming_distance_unit
        port map (
            descriptor_a => descriptor0,
            descriptor_b => query_descriptor,
            distance => current_distance0
        );

    distance_unit1 : entity work.hamming_distance_unit
        port map (
            descriptor_a => descriptor1,
            descriptor_b => query_descriptor,
            distance => current_distance1
        );

    distance_unit2 : entity work.hamming_distance_unit
        port map (
            descriptor_a => descriptor2,
            descriptor_b => query_descriptor,
            distance => current_distance2
        );

    distance_unit3 : entity work.hamming_distance_unit
        port map (
            descriptor_a => descriptor3,
            descriptor_b => query_descriptor,
            distance => current_distance3
        );

    nonzero_flags(0) <= has_one(descriptor0);
    nonzero_flags(1) <= has_one(descriptor1);
    nonzero_flags(2) <= has_one(descriptor2);
    nonzero_flags(3) <= has_one(descriptor3);

    scan_done <= scan_done_reg;
    best_distance0 <= std_logic_vector(best_distance0_reg);
    best_index0 <= std_logic_vector(best_index0_reg);
    best_distance1 <= std_logic_vector(best_distance1_reg);
    best_index1 <= std_logic_vector(best_index1_reg);
    best_distance2 <= std_logic_vector(best_distance2_reg);
    best_index2 <= std_logic_vector(best_index2_reg);
    best_distance3 <= std_logic_vector(best_distance3_reg);
    best_index3 <= std_logic_vector(best_index3_reg);

    scan_process : process(clk, rst)
    begin
        if rising_edge(clk) then
            -- The ROM data corresponds to the address captured one clock earlier.
            if read_valid = '1' and scan_state /= FINISHED then
                if current_distance0 < best_distance0_reg then
                    best_distance0_reg <= current_distance0;
                    best_index0_reg <= read_address;
                end if;
                if current_distance1 < best_distance1_reg then
                    best_distance1_reg <= current_distance1;
                    best_index1_reg <= read_address;
                end if;
                if current_distance2 < best_distance2_reg then
                    best_distance2_reg <= current_distance2;
                    best_index2_reg <= read_address;
                end if;
                if current_distance3 < best_distance3_reg then
                    best_distance3_reg <= current_distance3;
                    best_index3_reg <= read_address;
                end if;
            end if;

            case scan_state is
                when SCANNING =>
                    read_address <= scan_address;
                    read_valid <= '1';
                    if scan_address = to_unsigned(1023, scan_address'length) then
                        scan_state <= DRAINING;
                    else
                        scan_address <= scan_address + 1;
                    end if;
                when DRAINING =>
                    scan_done_reg <= '1';
                    scan_state <= FINISHED;
                when FINISHED =>
                    null;
            end case;
        end if;
    end process;

end architecture rtl;