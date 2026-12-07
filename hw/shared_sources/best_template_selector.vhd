library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity best_template_selector is
    generic (
        TEMPLATE_COUNT : positive := 8;
        TEMPLATE_ID_WIDTH : positive := 3   -- 2**TEMPLATE_ID_WIDTH must be >= TEMPLATE_COUNT
    );
    port (
        clk : in std_logic;

        -- One-clock pulse: "the trackers' results are final, start selecting".
        valid_in : in std_logic;

        -- Packed arrays: template 0 occupies the least-significant slice.
        best_distances : in std_logic_vector(TEMPLATE_COUNT * 9 - 1 downto 0);
        best_indices : in std_logic_vector(TEMPLATE_COUNT * 10 - 1 downto 0);

        -- One-clock pulse, a few clocks after valid_in.
        -- The global_best_* outputs are valid while it is high (and stay so
        -- as long as the inputs do not change).
        valid_out : out std_logic;

        global_best_distance : out std_logic_vector(8 downto 0);
        global_best_template : out std_logic_vector(TEMPLATE_ID_WIDTH - 1 downto 0);
        global_best_index : out std_logic_vector(9 downto 0)
    );
end entity best_template_selector;

architecture rtl of best_template_selector is

    -- Number of tournament rounds: the smallest LEVELS (at least 1) with
    -- 2**LEVELS >= TEMPLATE_COUNT.   (8 templates -> 3, 5 -> 3, 1 -> 1)
    function levels_for(n : positive) return positive is
        variable l : positive := 1;
    begin
        while 2**l < n loop
            l := l + 1;
        end loop;
        return l;
    end function;

    constant LEVELS : positive := levels_for(TEMPLATE_COUNT);
    constant P      : positive := 2**LEVELS;   -- templates rounded UP to a power of 2

    -- One "entry" travels through the tournament:
    --     [ distance (9) | template number | index (10) ]   (distance in the top bits)
    constant ENTRY_W : positive := 9 + TEMPLATE_ID_WIDTH + 10;

    -- stage(0, i) = the inputs, stage(l, i) = the winners after round l
    type stage_array_t is array (0 to LEVELS, 0 to P-1) of std_logic_vector(ENTRY_W-1 downto 0);
    signal stage : stage_array_t;

    -- Unused slots (when TEMPLATE_COUNT is not a power of 2) get the largest
    -- possible distance, so they can never win.
    constant PAD_ENTRY : std_logic_vector(ENTRY_W-1 downto 0) :=
        (ENTRY_W-1 downto ENTRY_W-9 => '1', others => '0');

    -- Delays valid_in by LEVELS clocks, to line up with the data.
    signal vpipe : std_logic_vector(0 to LEVELS) := (others => '0');

    signal result_entry : std_logic_vector(ENTRY_W-1 downto 0);

    -- Pulls the distance out of an entry.
    function dist_of(e : std_logic_vector(ENTRY_W-1 downto 0)) return unsigned is
    begin
        return unsigned(e(ENTRY_W-1 downto ENTRY_W-9));
    end function;

begin

    assert 2**TEMPLATE_ID_WIDTH >= TEMPLATE_COUNT
        report "best_template_selector: TEMPLATE_ID_WIDTH is too small for TEMPLATE_COUNT"
        severity failure;

    ------------------------------------------------------------------
    -- Round 0: pack distance, template number and index into one entry
    -- per template (just wires, no logic).
    ------------------------------------------------------------------
    inputs : for i in 0 to P-1 generate

        real_template : if i < TEMPLATE_COUNT generate
            stage(0, i) <= best_distances(i * 9 + 8 downto i * 9)
                         & std_logic_vector(to_unsigned(i, TEMPLATE_ID_WIDTH))
                         & best_indices(i * 10 + 9 downto i * 10);
        end generate real_template;

        pad_template : if i >= TEMPLATE_COUNT generate
            stage(0, i) <= PAD_ENTRY;
        end generate pad_template;

    end generate inputs;

    -- Rounds 1..LEVELS: each node compares two entries from the previous
    -- round and registers the smaller one. On a tie the lower template number wins
    rounds : for l in 1 to LEVELS generate
        nodes : for i in 0 to (P / (2**l)) - 1 generate

            node : process(clk)
            begin
                if rising_edge(clk) then
                    if dist_of(stage(l-1, 2*i+1)) < dist_of(stage(l-1, 2*i)) then
                        stage(l, i) <= stage(l-1, 2*i+1);
                    else
                        stage(l, i) <= stage(l-1, 2*i);
                    end if;
                end if;
            end process node;

        end generate nodes;
    end generate rounds;

    -- valid_in -> valid_out, delayed by the same number of clocks
    vpipe(0) <= valid_in;

    valid_shift : process(clk)
    begin
        if rising_edge(clk) then
            for l in 1 to LEVELS loop
                vpipe(l) <= vpipe(l-1);
            end loop;
        end if;
    end process valid_shift;

    valid_out <= vpipe(LEVELS);


    -- Unpack the final winner
    result_entry <= stage(LEVELS, 0);

    global_best_distance <= result_entry(ENTRY_W-1 downto ENTRY_W-9);
    global_best_template <= result_entry(10 + TEMPLATE_ID_WIDTH - 1 downto 10);
    global_best_index    <= result_entry(9 downto 0);

end architecture rtl;