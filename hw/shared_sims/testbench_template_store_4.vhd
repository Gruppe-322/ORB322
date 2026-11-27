library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_template_store_4 is
end entity;

architecture sim of tb_template_store_4 is

    -- Clock and address signals
    signal clk  : std_logic := '0';
    signal addr : unsigned(9 downto 0) := (others => '0');

    -- Four 256-bit descriptor outputs
    signal descriptor0 : std_logic_vector(255 downto 0);
    signal descriptor1 : std_logic_vector(255 downto 0);
    signal descriptor2 : std_logic_vector(255 downto 0);
    signal descriptor3 : std_logic_vector(255 downto 0);

    -- Check that a descriptor contains only 0s and 1s
    function all_binary(v : std_logic_vector)
        return boolean is
    begin
        for i in v'range loop
            if v(i) /= '0' and v(i) /= '1' then
                return false;
            end if;
        end loop;

        return true;
    end function;

begin

    -- Generate a 10 ns clock (100 MHz)
    clk <= not clk after 5 ns;


    -- Instantiate the four template memories
    DUT : entity work.template_store_4

        generic map (
            ADDR_WIDTH => 10,

            TEMPLATE0_FILE => "C:/Users/emila/Documents/zedboard-camera-attitude/ORB_FPGA/feature_matching/templates/Egholm.mem",

            TEMPLATE1_FILE => "C:/Users/emila/Documents/zedboard-camera-attitude/ORB_FPGA/feature_matching/templates/Nordjylland.mem",

            TEMPLATE2_FILE => "C:/Users/emila/Documents/zedboard-camera-attitude/ORB_FPGA/feature_matching/templates/Kridt.mem",

            TEMPLATE3_FILE => "C:/Users/emila/Documents/zedboard-camera-attitude/ORB_FPGA/feature_matching/templates/ThatPlaceYouKnow.mem"
        )

        port map (
            clk => clk,
            addr => addr,

            descriptor0 => descriptor0,
            descriptor1 => descriptor1,
            descriptor2 => descriptor2,
            descriptor3 => descriptor3
        );


    -- Test procedure
    process
    begin

        -- Test addresses 0, 1, 2 and 3
        for i in 0 to 3 loop

            addr <= to_unsigned(i, addr'length);

            -- Wait for the memory read
            wait until rising_edge(clk);
            wait for 1 ns;

            -- Check that all outputs contain valid binary data
            assert all_binary(descriptor0)
                report "Invalid data in template 0"
                severity error;

            assert all_binary(descriptor1)
                report "Invalid data in template 1"
                severity error;

            assert all_binary(descriptor2)
                report "Invalid data in template 2"
                severity error;

            assert all_binary(descriptor3)
                report "Invalid data in template 3"
                severity error;

            report "Successfully read address " & integer'image(i)
                severity note;

        end loop;

        report "Basic memory test completed"
            severity note;

        wait;

    end process;

end architecture;