library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity hamming_distance_unit is
    port (
        descriptor_a : in std_logic_vector(255 downto 0);
        descriptor_b : in std_logic_vector(255 downto 0);
        distance : out unsigned(8 downto 0)
    );
end entity hamming_distance_unit;

architecture rtl of hamming_distance_unit is
begin
    process(descriptor_a, descriptor_b)
        variable count : natural range 0 to 256;
    begin
        count := 0;
        for index in descriptor_a'range loop
            if descriptor_a(index) /= descriptor_b(index) then
                count := count + 1;
            end if;
        end loop;

        distance <= to_unsigned(count, distance'length);
    end process;
end architecture rtl;
