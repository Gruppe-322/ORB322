library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity testbench_feature_matching_dma is
    generic (TEMPLATE_DIR : string := "../../../../../templates/");
end entity;

architecture sim of testbench_feature_matching_dma is
    signal query_address : unsigned(9 downto 0) := (others => '0');
    signal query : std_logic_vector(255 downto 0);
    signal clk : std_logic := '0';
    signal resetn, input_valid, input_ready, input_last, valid, ready, last : std_logic := '0';
    signal input_data, data : std_logic_vector(31 downto 0) := (others => '0');
    signal keep : std_logic_vector(3 downto 0);
    signal saw_backpressure, source_done : boolean := false;
begin
    clk <= not clk after 5 ns;
    query_rom : entity work.template_rom
        generic map (ADDR_W => 10, INIT_FILE => TEMPLATE_DIR & "Nordjylland.mem")
        port map (clk => clk, addr => query_address, dout => query);
    dut : entity work.feature_matching_dma_top
        generic map (TEMPLATE_DIR => TEMPLATE_DIR)
        port map (aclk => clk, aresetn => resetn,
            s_axis_desc_tdata => input_data, s_axis_desc_tvalid => input_valid,
            s_axis_desc_tready => input_ready, s_axis_desc_tlast => input_last,
            m_axis_tdata => data, m_axis_tkeep => keep, m_axis_tvalid => valid,
            m_axis_tready => ready, m_axis_tlast => last);

    source : process
        procedure send_word(value : std_logic_vector(31 downto 0); final : std_logic) is
        begin
            input_data <= value; input_last <= final; input_valid <= '1';
            loop
                wait until rising_edge(clk);
                exit when input_ready = '1';
                if resetn = '1' then saw_backpressure <= true; end if;
            end loop;
            input_valid <= '0'; wait until falling_edge(clk);
        end procedure;
        procedure send_query(header : std_logic_vector(31 downto 0);
                             descriptor : std_logic_vector(255 downto 0)) is
            variable stream_word : std_logic_vector(31 downto 0);
        begin
            send_word(header, '0');
            for word in 0 to 7 loop
                for lane in 0 to 3 loop
                    stream_word(lane * 8 + 7 downto lane * 8) :=
                        descriptor(255 - word * 32 - lane * 8 downto 248 - word * 32 - lane * 8);
                end loop;
                if word = 7 then send_word(stream_word, '1');
                else send_word(stream_word, '0'); end if;
            end loop;
        end procedure;
    begin
        wait for 30 ns; wait until falling_edge(clk); resetn <= '1';
        -- Feed the original ROM test queries through the rBRIEF wire format.
        send_query(x"0020D9A7", query);
        query_address <= to_unsigned(1, 10);
        wait until falling_edge(clk); wait until falling_edge(clk);
        send_query(x"0064C886", query);
        source_done <= true;
        wait;
    end process;

    sink : process
        variable expected : natural;
        procedure tick is
        begin
            wait until rising_edge(clk); wait for 1 ns;
        end procedure;
    begin
        wait for 25 us; wait until falling_edge(clk);
        for packet in 0 to 1 loop
            for word in 0 to 4 loop
                if valid /= '1' then wait until valid = '1'; end if;
                if packet = 0 then
                    case word is
                        when 0 => expected := 2471; when 1 => expected := 525;
                        when 2 => expected := 4; when 3 => expected := 63;
                        when others => expected := 31;
                    end case;
                else
                    case word is
                        when 0 => expected := 2182; when 1 => expected := 1612;
                        when 2 => expected := 2; when 3 => expected := 45;
                        when others => expected := 426;
                    end case;
                end if;
                ready <= '0';
                for stall in 1 to 3 loop
                    assert valid = '1' and unsigned(data) = expected and keep = "1111"
                        report "Incorrect or unstable live match record" severity failure;
                    if word = 4 then assert last = '1' severity failure;
                    else assert last = '0' severity failure; end if;
                    tick;
                end loop;
                ready <= '1'; tick; ready <= '0';
            end loop;
        end loop;
        for cycle in 1 to 20 loop
            tick;
            assert valid = '0' report "Duplicate result packet" severity failure;
        end loop;
        assert source_done and saw_backpressure
            report "Input backpressure was not exercised" severity failure;
        report "All feature matching DMA tests passed" severity note;
        wait;
    end process;
end architecture;
