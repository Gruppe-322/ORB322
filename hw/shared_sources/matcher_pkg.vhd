library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

package matcher_pkg is

  constant N_TEMPLATES     : integer := 4;      -- templates der matches parallelt
  constant N_TEMPLATE_DESC : integer := 1024;   -- descriptors pr. template
  constant DESC_W          : integer := 256;    -- bits pr. descriptor
  constant INDEX_W         : integer := 10;     -- 0-1023 kræver 10 bit
  constant DIST_W          : integer := 9;      -- afstand 0-256 kræver 9 bit
  constant MEM_DIR : string := "../../../shared_mem/"; -- placering af .mem templates

  subtype descriptor_t   is std_logic_vector(DESC_W - 1 downto 0);
  type    template_mem_t is array (0 to N_TEMPLATE_DESC - 1) of descriptor_t;

  -- Læs en .mem-fil: én descriptor pr. linje som 64 hex-tegn (bit 255 først)
  impure function read_template(file_name : string) return template_mem_t;

  -- Tæl antallet af 1-taller i en bitvektor
  function count_ones(v : std_logic_vector) return natural;

end package;


package body matcher_pkg is

  -- Ét hex-tegn -> 4 bit
  function hex_to_bits(c : character) return std_logic_vector is
  begin
    case c is
      when '0' => return "0000";  when '1' => return "0001";
      when '2' => return "0010";  when '3' => return "0011";
      when '4' => return "0100";  when '5' => return "0101";
      when '6' => return "0110";  when '7' => return "0111";
      when '8' => return "1000";  when '9' => return "1001";
      when 'a' | 'A' => return "1010";  when 'b' | 'B' => return "1011";
      when 'c' | 'C' => return "1100";  when 'd' | 'D' => return "1101";
      when 'e' | 'E' => return "1110";  when 'f' | 'F' => return "1111";
      when others => return "0000";
    end case;
  end function;

  impure function read_template(file_name : string) return template_mem_t is
    file     f       : text open read_mode is file_name;
    variable l       : line;
    variable c       : character;
    variable mem     : template_mem_t := (others => (others => '0'));
    variable top_bit : integer;
  begin
    for i in 0 to N_TEMPLATE_DESC - 1 loop
      readline(f, l);
      for h in 0 to DESC_W / 4 - 1 loop          -- 64 hex-tegn
        read(l, c);
        top_bit := DESC_W - 1 - 4 * h;            -- første tegn = bit 255..252
        mem(i)(top_bit downto top_bit - 3) := hex_to_bits(c);
      end loop;
    end loop;
    return mem;
  end function;

  function count_ones(v : std_logic_vector) return natural is
    variable n : natural := 0;
  begin
    for i in v'range loop
      if v(i) = '1' then
        n := n + 1;
      end if;
    end loop;
    return n;
  end function;

end package body;