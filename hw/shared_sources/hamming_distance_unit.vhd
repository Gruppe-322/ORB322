library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity hamming_distance_unit is
    generic (
        DESC_W : positive := 256;        -- descriptor width in bits. If this is changed, the template memories must be re-generated with the new width.
        HAMMING_DIST : positive := 9     -- width of the Hamming distance output needs to be able to count up to DESC_W.
    );

    port (
        descriptor_a : in std_logic_vector(DESC_W - 1 downto 0);
        descriptor_b : in std_logic_vector(DESC_W - 1 downto 0);
        distance : out unsigned(HAMMING_DIST - 1 downto 0) 
    );
end entity hamming_distance_unit;

architecture rtl of hamming_distance_unit is
begin
    process(descriptor_a, descriptor_b)
        variable count : natural range 0 to DESC_W;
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
