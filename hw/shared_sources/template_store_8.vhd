library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity template_store_8 is
    generic (
        ADDR_W : positive := 10;

        BORREHOLM_FILE : string;
        DORY_FILE : string;
        HALS_FILE : string;
        KRIDT_FILE : string;
        LIVOE_FILE : string;
        LUNDOE_FILE : string;
        TESTCENTER_FILE : string;
        THAT_PLACE_YOU_KNOW_FILE : string
    );

    port (
        clk : in std_logic;
        addr : in unsigned(ADDR_W-1 downto 0);

        borreholm_descriptor : out std_logic_vector(255 downto 0);
        dory_descriptor : out std_logic_vector(255 downto 0);
        hals_descriptor : out std_logic_vector(255 downto 0);
        kridt_descriptor : out std_logic_vector(255 downto 0);
        livoe_descriptor : out std_logic_vector(255 downto 0);
        lundoe_descriptor : out std_logic_vector(255 downto 0);
        testcenter_descriptor : out std_logic_vector(255 downto 0);
        that_place_you_know_descriptor : out std_logic_vector(255 downto 0)
    );
end entity template_store_8;

architecture structural of template_store_8 is
begin
    borreholm_rom : entity work.template_rom
        generic map (ADDR_W => ADDR_W, INIT_FILE => BORREHOLM_FILE)
        port map (clk => clk, addr => addr, dout => borreholm_descriptor);

    dory_rom : entity work.template_rom
        generic map (ADDR_W => ADDR_W, INIT_FILE => DORY_FILE)
        port map (clk => clk, addr => addr, dout => dory_descriptor);

    hals_rom : entity work.template_rom
        generic map (ADDR_W => ADDR_W, INIT_FILE => HALS_FILE)
        port map (clk => clk, addr => addr, dout => hals_descriptor);

    kridt_rom : entity work.template_rom
        generic map (ADDR_W => ADDR_W, INIT_FILE => KRIDT_FILE)
        port map (clk => clk, addr => addr, dout => kridt_descriptor);

    livoe_rom : entity work.template_rom
        generic map (ADDR_W => ADDR_W, INIT_FILE => LIVOE_FILE)
        port map (clk => clk, addr => addr, dout => livoe_descriptor);

    lundoe_rom : entity work.template_rom
        generic map (ADDR_W => ADDR_W, INIT_FILE => LUNDOE_FILE)
        port map (clk => clk, addr => addr, dout => lundoe_descriptor);

    testcenter_rom : entity work.template_rom
        generic map (ADDR_W => ADDR_W, INIT_FILE => TESTCENTER_FILE)
        port map (clk => clk, addr => addr, dout => testcenter_descriptor);

    that_place_you_know_rom : entity work.template_rom
        generic map (ADDR_W => ADDR_W, INIT_FILE => THAT_PLACE_YOU_KNOW_FILE)
        port map (clk => clk, addr => addr, dout => that_place_you_know_descriptor);
end architecture structural;
