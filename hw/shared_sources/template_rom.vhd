library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity template_rom is
    generic (
        ADDR_W    : positive := 10;
        INIT_FILE : string := "template0.mem"
    );
    port (
        clk   : in  std_logic;
        addr  : in  unsigned(ADDR_W-1 downto 0);
        dout  : out std_logic_vector(255 downto 0)
    );
end entity template_rom;


architecture rtl of template_rom is

    -- Memory containing 2**ADDR_W descriptors,
    -- with each descriptor being 256 bits.
    type rom_t is array (
        0 to (2**ADDR_W)-1
    ) of bit_vector(255 downto 0);


    -- Load initial memory contents from file.
    impure function init_rom(file_name : string)
        return rom_t is

        file f : text is in file_name;

        variable l   : line;
        variable mem : rom_t;

    begin

        for i in rom_t'range loop
            readline(f, l);
            read(l, mem(i));
        end loop;

        return mem;

    end function;


    -- Initialize ROM from descriptor file.
    signal rom : rom_t := init_rom(INIT_FILE);

begin

    -- Synchronous read.
    process(clk)
    begin
        if rising_edge(clk) then
            dout <= to_stdlogicvector(
                rom(to_integer(addr))
            );
        end if;
    end process;

end architecture rtl;