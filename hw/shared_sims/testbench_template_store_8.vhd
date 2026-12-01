library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_template_store_8 is
end entity;

architecture sim of tb_template_store_8 is
    signal clk : std_logic := '0';
    signal addr : unsigned(9 downto 0) := (others => '0');

    signal borreholm_descriptor : std_logic_vector(255 downto 0);
    signal dory_descriptor : std_logic_vector(255 downto 0);
    signal hals_descriptor : std_logic_vector(255 downto 0);
    signal kridt_descriptor : std_logic_vector(255 downto 0);
    signal livoe_descriptor : std_logic_vector(255 downto 0);
    signal lundoe_descriptor : std_logic_vector(255 downto 0);
    signal testcenter_descriptor : std_logic_vector(255 downto 0);
    signal that_place_you_know_descriptor : std_logic_vector(255 downto 0);

    function all_binary(value : std_logic_vector) return boolean is
    begin
        for i in value'range loop
            if value(i) /= '0' and value(i) /= '1' then
                return false;
            end if;
        end loop;
        return true;
    end function;
begin
    clk <= not clk after 5 ns;

    dut : entity work.template_store_8
        generic map (
            ADDR_W => 10,
            BORREHOLM_FILE => "../../../../../templates/borreholm.mem",
            DORY_FILE => "../../../../../templates/dory.mem",
            HALS_FILE => "../../../../../templates/hals.mem",
            KRIDT_FILE => "../../../../../templates/Kridt.mem",
            LIVOE_FILE => "../../../../../templates/livoe.mem",
            LUNDOE_FILE => "../../../../../templates/lundoe.mem",
            TESTCENTER_FILE => "../../../../../templates/testcenter.mem",
            THAT_PLACE_YOU_KNOW_FILE => "../../../../../templates/ThatPlaceYouKnow.mem"
        )
        port map (
            clk => clk,
            addr => addr,
            borreholm_descriptor => borreholm_descriptor,
            dory_descriptor => dory_descriptor,
            hals_descriptor => hals_descriptor,
            kridt_descriptor => kridt_descriptor,
            livoe_descriptor => livoe_descriptor,
            lundoe_descriptor => lundoe_descriptor,
            testcenter_descriptor => testcenter_descriptor,
            that_place_you_know_descriptor => that_place_you_know_descriptor
        );

    process
    begin
        for i in 0 to 3 loop
            addr <= to_unsigned(i, addr'length);
            wait until rising_edge(clk);
            wait for 1 ns;

            assert all_binary(borreholm_descriptor) severity error;
            assert all_binary(dory_descriptor) severity error;
            assert all_binary(hals_descriptor) severity error;
            assert all_binary(kridt_descriptor) severity error;
            assert all_binary(livoe_descriptor) severity error;
            assert all_binary(lundoe_descriptor) severity error;
            assert all_binary(testcenter_descriptor) severity error;
            assert all_binary(that_place_you_know_descriptor) severity error;
        end loop;

        wait;
    end process;
end architecture sim;
