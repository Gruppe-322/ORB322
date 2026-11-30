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
        best_index3 : out std_logic_vector(9 downto 0);
        result_valid   : out std_logic;
        query_index_out : out std_logic_vector(9 downto 0)
    );

end entity feature_matching_top;


architecture rtl of feature_matching_top is

    -- Four template ROM outputs
    signal descriptor0 : std_logic_vector(255 downto 0);
    signal descriptor1 : std_logic_vector(255 downto 0);
    signal descriptor2 : std_logic_vector(255 downto 0);
    signal descriptor3 : std_logic_vector(255 downto 0);

    -- Query ROM output
    signal query_descriptor : std_logic_vector(255 downto 0);  
    -- Address used to select a query descriptor
    signal query_address : unsigned(9 downto 0) := (others => '0');
    
    type scan_state_t is (SCANNING, DRAINING, FINISHED);
    signal scan_state : scan_state_t := SCANNING;
    signal scan_address : unsigned(9 downto 0) := (others => '0');
    signal read_address : unsigned(9 downto 0) := (others => '0');
    signal read_valid : std_logic := '0';
    signal best_update_enable : std_logic;
    signal template_nonzero : std_logic_vector(3 downto 0);
    signal template_update_enable : std_logic_vector(3 downto 0);
    signal scan_done_reg : std_logic := '0';
    subtype hamming_count_t is unsigned(8 downto 0);
    
    signal current_distance0 : hamming_count_t;
    signal current_distance1 : hamming_count_t;
    signal current_distance2 : hamming_count_t;
    signal current_distance3 : hamming_count_t;

    -- Best results from each template memory
    signal best_distance0_int : std_logic_vector(8 downto 0);
    signal best_distance1_int : std_logic_vector(8 downto 0);
    signal best_distance2_int : std_logic_vector(8 downto 0);
    signal best_distance3_int : std_logic_vector(8 downto 0);
    
    signal best_index0_int : std_logic_vector(9 downto 0);
    signal best_index1_int : std_logic_vector(9 downto 0);
    signal best_index2_int : std_logic_vector(9 downto 0);
    signal best_index3_int : std_logic_vector(9 downto 0);
    
    -- Overall best result
    signal global_best_distance : std_logic_vector(8 downto 0);
    signal global_best_template : std_logic_vector(1 downto 0);
    signal global_best_index : std_logic_vector(9 downto 0);
    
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
    query_inst : entity work.template_rom
        generic map (
            ADDR_W    => 10,
            INIT_FILE => "../../../../../templates/Nordjylland.mem"
        )
        port map (
            clk  => clk,
            addr => query_address,
            dout => query_descriptor
        );
        
    templates_inst : entity work.template_store_4

    generic map (
        ADDR_W => 10,

        TEMPLATE0_FILE => "../../../../../templates/Egholm.mem",
        TEMPLATE1_FILE => "../../../../../templates/Nordjylland.mem",
        TEMPLATE2_FILE => "../../../../../templates/Kridt.mem",
        TEMPLATE3_FILE => "../../../../../templates/ThatPlaceYouKnow.mem"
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

    best_update_enable <= '1' when read_valid = '1' and scan_state /= FINISHED else '0';
    template_nonzero(0) <= has_one(descriptor0);
    template_nonzero(1) <= has_one(descriptor1);
    template_nonzero(2) <= has_one(descriptor2);
    template_nonzero(3) <= has_one(descriptor3);

    template_update_enable(0) <= best_update_enable and template_nonzero(0);
    template_update_enable(1) <= best_update_enable and template_nonzero(1);
    template_update_enable(2) <= best_update_enable and template_nonzero(2);
    template_update_enable(3) <= best_update_enable and template_nonzero(3);

    best_unit0 : entity work.best_distance_unit
        port map (
            clk => clk,
            enable => template_update_enable(0),
            distance_in => current_distance0,
            index_in => read_address,
            best_distance => best_distance0_int,
            best_index => best_index0_int
        );

    best_unit1 : entity work.best_distance_unit
        port map (
            clk => clk,
            enable => template_update_enable(1),
            distance_in => current_distance1,
            index_in => read_address,
            best_distance => best_distance1_int,
            best_index => best_index1_int
        );

    best_unit2 : entity work.best_distance_unit
        port map (
            clk => clk,
            enable => template_update_enable(2),
            distance_in => current_distance2,
            index_in => read_address,
            best_distance => best_distance2_int,
            best_index => best_index2_int
        );

    best_unit3 : entity work.best_distance_unit
        port map (
            clk => clk,
            enable => template_update_enable(3),
            distance_in => current_distance3,
            index_in => read_address,
            best_distance => best_distance3_int,
            best_index => best_index3_int
        );
        
    ------------------------------------------------
    -- Compare the best results from all templates
    ------------------------------------------------

    best_selector_inst : entity work.best_template_selector

    port map (

        -- Four minimum distances
        best_distance0 => best_distance0_int,
        best_distance1 => best_distance1_int,
        best_distance2 => best_distance2_int,
        best_distance3 => best_distance3_int,

        -- Four corresponding descriptor indices
        best_index0 => best_index0_int,
        best_index1 => best_index1_int,
        best_index2 => best_index2_int,
        best_index3 => best_index3_int,

        -- Overall best result
        global_best_distance => global_best_distance,
        global_best_template => global_best_template,
        global_best_index => global_best_index

    );
        
    -- Connect internal best results to top-level outputs
    best_distance0 <= best_distance0_int;
    best_distance1 <= best_distance1_int;
    best_distance2 <= best_distance2_int;
    best_distance3 <= best_distance3_int;
    
    best_index0 <= best_index0_int;
    best_index1 <= best_index1_int;
    best_index2 <= best_index2_int;
    best_index3 <= best_index3_int;

    nonzero_flags <= template_nonzero;

    scan_done <= scan_done_reg;
    scan_process : process(clk)
    begin
        if rising_edge(clk) then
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