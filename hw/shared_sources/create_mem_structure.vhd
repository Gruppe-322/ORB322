library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity template_rom is
  generic (FILE_NAME : string);                 -- e.g. "template0.bin"
  port (
    clk  : in  std_logic;
    addr : in  unsigned(9 downto 0);
    data : out std_logic_vector(255 downto 0)   -- valid one clock after addr
  );
end entity;

architecture rtl of template_rom is
  type rom_t is array (0 to 1023) of bit_vector(255 downto 0);

  impure function init_rom(name : string) return rom_t is
    file f     : text is in name;
    variable l : line;
    variable r : rom_t;
  begin
    for i in rom_t'range loop
      readline(f, l);
      read(l, r(i));
    end loop;
    return r;
  end function;

  signal rom : rom_t := init_rom(FILE_NAME);
begin
  process (clk)
  begin
    if rising_edge(clk) then
      data <= to_stdlogicvector(rom(to_integer(addr)));
    end if;
  end process;
end architecture;