library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity template_rom is
    generic (
        ADDR_W    : positive := 10;
        INIT_FILE : string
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

    file f : text;

    variable l      : line;
    variable mem    : rom_t := (others => (others => '0'));
    variable status : file_open_status;
    variable descriptor_index : natural := rom_t'low;

begin

    -- Print the filename being requested
    report "Attempting to open memory file: " & file_name;
    -- Explicitly open the file
    file_open(status, f, file_name, read_mode);

    -- Check whether the file was opened successfully
    if status /= open_ok then
        report "ERROR: Could not open memory file: " & file_name
            severity failure;
        return mem;
    end if;

    report "SUCCESS: Memory file opened: " & file_name;
    -- Load available descriptors and leave the remaining rows zero-padded.
    while not endfile(f) and descriptor_index <= rom_t'high loop
        readline(f, l);
        read(l, mem(descriptor_index));
        descriptor_index := descriptor_index + 1;
    end loop;

    if not endfile(f) then
        report "WARNING: Template file exceeds ROM depth and will be truncated: " & file_name
            severity warning;
    end if;

    file_close(f);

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