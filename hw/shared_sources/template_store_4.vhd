library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity template_store_4 is
    
    generic (
        ADDR_W : positive := 10;
    
        TEMPLATE0_FILE : string;
        TEMPLATE1_FILE : string;
        TEMPLATE2_FILE : string;
        TEMPLATE3_FILE : string
    );

    port (
        clk  : in std_logic;

        -- Select which descriptor to read.
        addr : in unsigned(ADDR_W-1 downto 0);

        -- Four simultaneous 256-bit outputs.
        descriptor0 : out std_logic_vector(255 downto 0);
        descriptor1 : out std_logic_vector(255 downto 0);
        descriptor2 : out std_logic_vector(255 downto 0);
        descriptor3 : out std_logic_vector(255 downto 0)
    );

end entity template_store_4;


architecture structural of template_store_4 is

begin

    -- Template 0
    T0 : entity work.template_rom
        generic map (
            ADDR_W    => ADDR_W,
            INIT_FILE => TEMPLATE0_FILE
        )
        port map (
            clk  => clk,
            addr => addr,
            dout => descriptor0
        );


    -- Template 1
    T1 : entity work.template_rom
        generic map (
            ADDR_W    => ADDR_W,
            INIT_FILE => TEMPLATE1_FILE
        )
        port map (
            clk  => clk,
            addr => addr,
            dout => descriptor1
        );


    -- Template 2
    T2 : entity work.template_rom
        generic map (
            ADDR_W    => ADDR_W,
            INIT_FILE => TEMPLATE2_FILE
        )
        port map (
            clk  => clk,
            addr => addr,
            dout => descriptor2
        );


    -- Template 3
    T3 : entity work.template_rom
        generic map (
            ADDR_W    => ADDR_W,
            INIT_FILE => TEMPLATE3_FILE
        )
        port map (
            clk  => clk,
            addr => addr,
            dout => descriptor3
        );

end architecture structural;