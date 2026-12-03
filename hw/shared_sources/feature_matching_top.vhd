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
    -- ThatPlaceYouKnow removed (same place as borreholm). Template ids 0-6.
    constant TEMPLATE_COUNT : positive := 7;

    subtype descriptor_t is std_logic_vector(255 downto 0);
    type descriptor_array_t is array (natural range <>) of descriptor_t;
    type distance_array_t is array (natural range <>) of unsigned(8 downto 0);
    type scan_state_t is (WAIT_QUERY, SCANNING, FINISHED);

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

    signal best_distances : std_logic_vector(TEMPLATE_COUNT * 9 - 1 downto 0);
    signal best_indices : std_logic_vector(TEMPLATE_COUNT * 10 - 1 downto 0);
    signal global_best_distance_int : std_logic_vector(8 downto 0);
    signal global_best_template_int : std_logic_vector(3 downto 0);
    signal global_best_index_int : std_logic_vector(9 downto 0);

    -- Distance pipeline (for 100 MHz timing):
    --   stage 1: 8 popcounts of 32 bits per template, registered
    --   stage 2: the 8 partial counts are added, registered
    --   then best_distance_unit compares. read_valid/read_address/nonzero
    --   are delayed 2 clocks to stay lined up with the distance.
    constant SLICES : positive := 8;
    constant SLICE_W : positive := 256 / SLICES;
    type partial_array_t is array (0 to TEMPLATE_COUNT * SLICES - 1) of unsigned(5 downto 0);
    signal partial_counts : partial_array_t;
    signal partial_counts_reg : partial_array_t := (others => (others => '0'));
    signal nonzero_d1, nonzero_d2 : std_logic_vector(TEMPLATE_COUNT - 1 downto 0) := (others => '0');
    signal valid_d1, valid_d2 : std_logic := '0';
    signal address_d1, address_d2 : unsigned(9 downto 0) := (others => '0');
    signal issuing : std_logic := '0';

    -- Registered template selection (select_tree)
    type dist_reg_array_t is array (natural range <>) of std_logic_vector(8 downto 0);
    type tmpl_reg_array_t is array (natural range <>) of std_logic_vector(3 downto 0);
    type index_reg_array_t is array (natural range <>) of std_logic_vector(9 downto 0);
    signal sel1_distance : dist_reg_array_t(0 to 3) := (others => (others => '1'));
    signal sel1_template : tmpl_reg_array_t(0 to 3) := (others => (others => '0'));
    signal sel1_index : index_reg_array_t(0 to 3) := (others => (others => '0'));
    signal sel2_distance : dist_reg_array_t(0 to 1) := (others => (others => '1'));
    signal sel2_template : tmpl_reg_array_t(0 to 1) := (others => (others => '0'));
    signal sel2_index : index_reg_array_t(0 to 1) := (others => (others => '0'));
    signal select_wait : unsigned(1 downto 0) := (others => '0');

    function has_one(value : std_logic_vector) return std_logic is
        variable result : std_logic := '0';
    begin
        for i in value'range loop
            result := result or value(i);
        end loop;
        return result;
    end function;
begin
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
    livoe_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "livoe.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(4));
    lundoe_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "lundoe.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(5));
    testcenter_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "testcenter.mem")
        port map (clk => clk, addr => scan_address, dout => template_descriptors(6));

    template_nonzero(0) <= has_one(template_descriptors(0));
    template_nonzero(1) <= has_one(template_descriptors(1));
    template_nonzero(2) <= has_one(template_descriptors(2));
    template_nonzero(3) <= has_one(template_descriptors(3));
    template_nonzero(4) <= has_one(template_descriptors(4));
    template_nonzero(5) <= has_one(template_descriptors(5));
    template_nonzero(6) <= has_one(template_descriptors(6));

    distance_units : for template_id in 0 to TEMPLATE_COUNT - 1 generate
        slice_units : for s in 0 to SLICES - 1 generate
            distance_unit : entity work.hamming_distance_unit
                generic map (DESC_W => SLICE_W, HAMMING_DIST => 6)
                port map (
                    descriptor_a => template_descriptors(template_id)((s + 1) * SLICE_W - 1 downto s * SLICE_W),
                    descriptor_b => query_descriptor_reg((s + 1) * SLICE_W - 1 downto s * SLICE_W),
                    distance => partial_counts(template_id * SLICES + s)
                );
        end generate;
    end generate;

    distance_pipeline : process(clk)
        type level_t is array (0 to SLICES - 1) of unsigned(8 downto 0);
        variable level : level_t;
    begin
        if rising_edge(clk) then
            -- stage 1
            partial_counts_reg <= partial_counts;
            nonzero_d1 <= template_nonzero;
            address_d1 <= read_address;
            -- stage 2
            -- adder tree: 8 -> 4 -> 2 -> 1
            for t in 0 to TEMPLATE_COUNT - 1 loop
                for s in 0 to SLICES - 1 loop
                    level(s) := resize(partial_counts_reg(t * SLICES + s), 9);
                end loop;
                for s in 0 to 3 loop
                    level(s) := level(2 * s) + level(2 * s + 1);
                end loop;
                for s in 0 to 1 loop
                    level(s) := level(2 * s) + level(2 * s + 1);
                end loop;
                template_distances(t) <= level(0) + level(1);
            end loop;
            nonzero_d2 <= nonzero_d1;
            address_d2 <= address_d1;
            if aresetn = '0' then
                valid_d1 <= '0';
                valid_d2 <= '0';
            else
                valid_d1 <= read_valid;
                valid_d2 <= valid_d1;
            end if;
        end if;
    end process;

    best_units : for template_id in 0 to TEMPLATE_COUNT - 1 generate
        template_update_enable(template_id) <=
            '1' when valid_d2 = '1'
                 and aresetn = '1'
                 and scan_state = SCANNING
                 and nonzero_d2(template_id) = '1'
            else '0';

        best_unit : entity work.best_distance_unit
            port map (
                clk => clk,
                clear => clear_best,
                enable => template_update_enable(template_id),
                distance_in => template_distances(template_id),
                index_in => address_d2,
                best_distance => best_distances((template_id + 1) * 9 - 1 downto template_id * 9),
                best_index => best_indices((template_id + 1) * 10 - 1 downto template_id * 10)
            );
    end generate;

    -- Pick the best of the 7 templates in 3 registered steps (7 -> 4 -> 2 -> 1)
    -- instead of 6 compares in one clock (best_template_selector), for 100 MHz.
    -- On equal distance the lower template id wins, as before.
    -- The best_distance_units stop changing when the scan ends, so the
    -- answer is ready 3 clocks into FINISHED (select_wait = 3).
    select_tree : process(clk)
        type cand_t is record
            distance : unsigned(8 downto 0);
            template : unsigned(3 downto 0);
            index : std_logic_vector(9 downto 0);
        end record;
        type cand_array_t is array (natural range <>) of cand_t;
        variable c : cand_array_t(0 to 7);
        function better(a, b : cand_t) return cand_t is
        begin
            -- a has the lower template ids; b wins only if strictly smaller
            if b.distance < a.distance then
                return b;
            end if;
            return a;
        end function;
    begin
        if rising_edge(clk) then
            -- step 3 (uses step 2 registers)
            c(0) := (unsigned(sel2_distance(0)), unsigned(sel2_template(0)), sel2_index(0));
            c(1) := (unsigned(sel2_distance(1)), unsigned(sel2_template(1)), sel2_index(1));
            c(0) := better(c(0), c(1));
            global_best_distance_int <= std_logic_vector(c(0).distance);
            global_best_template_int <= std_logic_vector(c(0).template);
            global_best_index_int <= c(0).index;
            -- step 2 (uses step 1 registers)
            for i in 0 to 3 loop
                c(i) := (unsigned(sel1_distance(i)), unsigned(sel1_template(i)), sel1_index(i));
            end loop;
            for i in 0 to 1 loop
                c(i) := better(c(2 * i), c(2 * i + 1));
                sel2_distance(i) <= std_logic_vector(c(i).distance);
                sel2_template(i) <= std_logic_vector(c(i).template);
                sel2_index(i) <= c(i).index;
            end loop;
            -- step 1 (uses the best_distance_unit registers)
            for t in 0 to TEMPLATE_COUNT - 1 loop
                c(t) := (unsigned(best_distances(t * 9 + 8 downto t * 9)),
                         to_unsigned(t, 4),
                         best_indices(t * 10 + 9 downto t * 10));
            end loop;
            for i in 0 to 3 loop
                if 2 * i + 1 < TEMPLATE_COUNT then
                    c(i) := better(c(2 * i), c(2 * i + 1));
                else
                    c(i) := c(2 * i);
                end if;
                sel1_distance(i) <= std_logic_vector(c(i).distance);
                sel1_template(i) <= std_logic_vector(c(i).template);
                sel1_index(i) <= c(i).index;
            end loop;
        end if;
    end process;

    global_best_distance <= global_best_distance_int;
    global_best_template <= global_best_template_int;
    global_best_index <= global_best_index_int;
    global_best_x <= query_x_reg;
    global_best_y <= query_y_reg;
    scan_done <= scan_done_reg;
    result_valid <= '1' when scan_state = FINISHED and select_wait = 3 and aresetn = '1' else '0';

    scan_process : process(clk)
    begin
        if rising_edge(clk) then
            if aresetn = '0' then
                scan_state <= WAIT_QUERY;
                scan_address <= (others => '0');
                read_address <= (others => '0');
                read_valid <= '0';
                issuing <= '0';
                select_wait <= (others => '0');
                scan_done_reg <= '0';
                query_x_reg <= (others => '0');
                query_y_reg <= (others => '0');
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
                            issuing <= '1';
                            scan_done_reg <= '0';
                            scan_state <= SCANNING;
                        end if;

                    when SCANNING =>
                        -- Read address 0..1023 once each.
                        if issuing = '1' then
                            read_address <= scan_address;
                            read_valid <= '1';
                            if scan_address = to_unsigned(1023, scan_address'length) then
                                issuing <= '0';
                            else
                                scan_address <= scan_address + 1;
                            end if;
                        else
                            read_valid <= '0';
                        end if;
                        -- Finish when the last ROM row has gone through the
                        -- 2-stage distance pipeline and been compared.
                        if valid_d2 = '1' and address_d2 = to_unsigned(1023, address_d2'length) then
                            scan_done_reg <= '1';
                            scan_state <= FINISHED;
                        end if;

                    when FINISHED =>
                        if select_wait /= 3 then
                            select_wait <= select_wait + 1;
                        elsif result_ready = '1' then
                            select_wait <= (others => '0');
                            scan_state <= WAIT_QUERY;
                        end if;
                end case;
            end if;
        end if;
    end process;
end architecture rtl;
