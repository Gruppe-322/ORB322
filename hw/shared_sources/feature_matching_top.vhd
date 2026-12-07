library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity feature_matching_top is
    generic (
        TEMPLATE_DIR : string := "../../../../../templates/"
    );
    port (
        clk : in std_logic;
        scan_done : out std_logic;
        global_best_distance : out std_logic_vector(8 downto 0);
        global_best_template : out std_logic_vector(3 downto 0);
        global_best_index : out std_logic_vector(9 downto 0);
        result_valid : out std_logic;
        result_ready : in std_logic := '0';
        aresetn : in std_logic := '1';
        query_descriptor : in std_logic_vector(255 downto 0);
        query_valid : in std_logic;
        query_ready : out std_logic;
        query_x : in std_logic_vector(15 downto 0) := (others => '0');
        query_y : in std_logic_vector(15 downto 0) := (others => '0');
        global_best_x : out std_logic_vector(15 downto 0);
        global_best_y : out std_logic_vector(15 downto 0)
    );
end entity feature_matching_top;

architecture rtl of feature_matching_top is
    constant TEMPLATE_COUNT : positive := 8;

    subtype descriptor_t is std_logic_vector(255 downto 0);
    type descriptor_array_t is array (natural range <>) of descriptor_t;
    type distance_array_t is array (natural range <>) of unsigned(8 downto 0);
type scan_state_t is (
    WAIT_QUERY,
    SCANNING,
    SELECTING,
    FINISHED
);
    signal query_descriptor_reg : descriptor_t := (others => '0');
    signal template_descriptors : descriptor_array_t(0 to TEMPLATE_COUNT - 1);
    signal template_nonzero : std_logic_vector(TEMPLATE_COUNT - 1 downto 0);
    signal template_distances : distance_array_t(0 to TEMPLATE_COUNT - 1);

    signal scan_state : scan_state_t := WAIT_QUERY;
    signal scan_address : unsigned(9 downto 0) := (others => '0');
    signal read_address : unsigned(9 downto 0) := (others => '0');
    signal read_valid : std_logic := '0';
    signal scan_done_reg : std_logic := '0';
    signal template_update_enable : std_logic_vector(TEMPLATE_COUNT - 1 downto 0);
    signal clear_best : std_logic;
    signal query_x_reg, query_y_reg : std_logic_vector(15 downto 0) := (others => '0');

    -- Delayed copies of the control signals ("_q" = one clock later).
    -- hamming_distance_unit now needs one extra clock, so the distance of descriptor n appears
    -- one clock LATER than before. Everything that describes descriptor n (its address, its
    -- valid flag, its all-zero flag) must be delayed by the same one clock. Otherwise the best
    -- unit would store the distance of descriptor n together with the index of descriptor n+1.
    signal read_address_q      : unsigned(9 downto 0) := (others => '0');
    signal read_valid_q        : std_logic := '0';
    signal template_nonzero_q  : std_logic_vector(TEMPLATE_COUNT - 1 downto 0) := (others => '0');
    signal selector_valid_in_q : std_logic := '0';

    -- Handshake signals for best_template_selector
    signal selector_valid_in  : std_logic := '0';
    signal selector_valid_out : std_logic;
    
    signal best_distances : std_logic_vector(TEMPLATE_COUNT * 9 - 1 downto 0);
    signal best_indices : std_logic_vector(TEMPLATE_COUNT * 10 - 1 downto 0);
    signal global_best_distance_int : std_logic_vector(8 downto 0);
    signal global_best_template_int : std_logic_vector(3 downto 0);
    signal global_best_index_int : std_logic_vector(9 downto 0);

    function has_one(value : std_logic_vector) return std_logic is
        variable result : std_logic := '0';
    begin
        for i in value'range loop
            result := result or value(i);
        end loop;
        return result;
    end function;
begin
    -- A register copies its input on every rising clock edge,
    -- so "x_q <= x" inside a clocked process gives x delayed by exactly one clock.
    align_to_distance : process(clk)
    begin
        if rising_edge(clk) then
            read_address_q      <= read_address;
            read_valid_q        <= read_valid;
            template_nonzero_q  <= template_nonzero;
            selector_valid_in_q <= selector_valid_in;
        end if;
    end process;

    clear_best <= '1' when aresetn = '0' or scan_state = WAIT_QUERY else '0';
    query_ready <= '1' when scan_state = WAIT_QUERY and aresetn = '1' else '0';

    borreholm_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "borreholm.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(0));
    dory_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "dory.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(1));
    hals_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "hals.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(2));
    kridt_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "Kridt.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(3));
    frederikshavn_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "frederikshavn.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(4));
    lundoe_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "lundoe.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(5));
    testcenter_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "testcenter.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(6));
    mariager_fjord_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "mariager_fjord.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(7));

    template_nonzero(0) <= has_one(template_descriptors(0));
    template_nonzero(1) <= has_one(template_descriptors(1));
    template_nonzero(2) <= has_one(template_descriptors(2));
    template_nonzero(3) <= has_one(template_descriptors(3));
    template_nonzero(4) <= has_one(template_descriptors(4));
    template_nonzero(5) <= has_one(template_descriptors(5));
    template_nonzero(6) <= has_one(template_descriptors(6));
    template_nonzero(7) <= has_one(template_descriptors(7));

    distance_units : for template_id in 0 to TEMPLATE_COUNT - 1 generate
        distance_unit : entity work.hamming_distance_unit
            port map (
                clk => clk,
                descriptor_a => template_descriptors(template_id),
                descriptor_b => query_descriptor_reg,
                distance => template_distances(template_id)
            );
    end generate;

    best_units : for template_id in 0 to TEMPLATE_COUNT - 1 generate
        template_update_enable(template_id) <=
            '1' when read_valid_q = '1'
                 and aresetn = '1'
                 and (scan_state = SCANNING)
                 and template_nonzero_q(template_id) = '1'
            else '0';



        best_unit : entity work.best_distance_unit
            port map (
                clk => clk,
                clear => clear_best,
                enable => template_update_enable(template_id),
                distance_in => template_distances(template_id),
                index_in => read_address_q,  -- index travels with its distance
                best_distance => best_distances((template_id + 1) * 9 - 1 downto template_id * 9),
                best_index => best_indices((template_id + 1) * 10 - 1 downto template_id * 10)
            );
    end generate;

best_selector_inst : entity work.best_template_selector
    generic map (
        TEMPLATE_COUNT => TEMPLATE_COUNT,
        TEMPLATE_ID_WIDTH => 4
    )
    
    port map (
        clk => clk,
        
        -- Start the comparison
        valid_in => selector_valid_in_q,  -- start the selector one clock later, when the final best values exist
        
        -- Packed minimum distances and corresponding indices
        best_distances => best_distances,
        best_indices => best_indices,

        -- Indicates when the comparison is complete
        valid_out => selector_valid_out,

        -- Global best result
        global_best_distance => global_best_distance_int,
        global_best_template => global_best_template_int,
        global_best_index => global_best_index_int
    );

    global_best_distance <= global_best_distance_int;
    global_best_template <= global_best_template_int;
    global_best_index <= global_best_index_int;
    global_best_x <= query_x_reg;
    global_best_y <= query_y_reg;
    scan_done <= scan_done_reg;
    result_valid <= '1' when scan_state = FINISHED and aresetn = '1' else '0';

    
scan_process : process(clk)
begin
    if rising_edge(clk) then

        -- Default: valid_in is a one-clock pulse
        selector_valid_in <= '0';

        if aresetn = '0' then
            scan_state <= WAIT_QUERY;
            scan_address <= (others => '0');
            read_address <= (others => '0');
            read_valid <= '0';
            scan_done_reg <= '0';
            query_descriptor_reg <= (others => '0');
            query_x_reg <= (others => '0');
            query_y_reg <= (others => '0');
            selector_valid_in <= '0';

        else
            case scan_state is
                when WAIT_QUERY =>
                    read_valid <= '0';
                    
                    if query_valid = '1' then
                        query_descriptor_reg <= query_descriptor;
                        query_x_reg <= query_x;
                        query_y_reg <= query_y;

                        scan_address <= (others => '0');
                        read_address <= (others => '0');

                        scan_done_reg <= '0';

                        scan_state <= SCANNING;
                    end if;
                    
                when SCANNING =>

                    if read_valid = '1' and
                       read_address = to_unsigned(
                           1023, read_address'length
                       ) then
                        -- Final distance is being processed
                        read_valid <= '0';
                        -- Start the global comparison
                        selector_valid_in <= '1';
                        -- Wait for selector result
                        scan_state <= SELECTING;
                    else
                        read_address <= scan_address;
                        read_valid <= '1';

                        scan_address <= scan_address + 1;
                    end if;

                when SELECTING =>
                    read_valid <= '0';
                    
                    if selector_valid_out = '1' then
                        scan_done_reg <= '1';
                        scan_state <= FINISHED;
                    end if;

                when FINISHED =>
                    if result_ready = '1' then
                        scan_state <= WAIT_QUERY;
                    end if;
            end case;
        end if;
    end if;
end process;

end architecture rtl;
