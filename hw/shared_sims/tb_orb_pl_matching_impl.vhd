-- tb_orb_pl_matching_impl.vhd
-- Copy of tb_orb_pl_matching.vhd for POST-IMPLEMENTATION functional simulation.
-- Differences from the original (stimulus and checking are unchanged):
--   * entity renamed to tb_orb_pl_matching_impl  (use -strip_path tb_orb_pl_matching_impl)
--   * DUT is orb_pl_chain_netlist (wraps the implemented netlist's BD-cell entities)
--   * TEMPLATE_DIR generic removed (ROM contents are baked into the netlist)
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.orb_pkg.all;

entity tb_orb_pl_matching_impl is
    generic (
        STOP_AFTER_RESULTS : natural  := 800;
        STOP_AFTER_CYCLES  : natural  := 3000000;
        KEYPOINT_GAP       : natural  := 0;
        DM_LATENCY         : natural  := 8;
        DM_GAP             : natural  := 1;
        PRINT_EVERY        : positive := 100;
        WATCHDOG_CYCLES    : natural  := 300000
    );
end entity tb_orb_pl_matching_impl;

architecture sim of tb_orb_pl_matching_impl is

    constant CLK_PERIOD : time := 10 ns;   -- 100 MHz, matches FREQ_HZ of aclk

    signal aclk     : std_logic := '0';
    signal aresetn  : std_logic := '0';
    signal sim_done : boolean   := false;

    -- keypoint generator -> patch_reader
    signal kp_tdata  : std_logic_vector(31 downto 0) := (others => '0');
    signal kp_tvalid : std_logic := '0';
    signal kp_tready : std_logic;

    -- patch_reader -> fake DataMover commands
    signal cmd_tdata  : std_logic_vector(71 downto 0);
    signal cmd_tvalid : std_logic;
    signal cmd_tready : std_logic;

    -- fake DataMover status -> patch_reader
    signal sts_tdata  : std_logic_vector(7 downto 0) := (others => '0');
    signal sts_tvalid : std_logic := '0';

    -- fake DataMover -> rbrief pixels
    signal pix_tdata  : std_logic_vector(7 downto 0) := (others => '0');
    signal pix_tvalid : std_logic := '0';
    signal pix_tready : std_logic;
    signal pix_tlast  : std_logic := '0';

    -- matcher result -> sink
    signal m_tdata  : std_logic_vector(31 downto 0);
    signal m_tvalid : std_logic;
    signal m_tlast  : std_logic;
    signal m_tready : std_logic := '1';

    -- number of completed matches (5-word results), read by the stopper
    signal results_done : natural := 0;

    -- Deterministic pseudo-random byte for a (virtual) image address.
    -- xorshift32: no real image is needed, and a hash of the row address
    -- gives pixel data whose toggle statistics look like natural image data.
    function pixel_byte(a : unsigned(31 downto 0)) return std_logic_vector is
        variable h : unsigned(31 downto 0) := a;
    begin
        h := h xor shift_left(h, 13);
        h := h xor shift_right(h, 7);
        h := h xor shift_left(h, 17);
        return std_logic_vector(h(7 downto 0));
    end function;

begin

    -- ---------------------------------------------------------------- clock
    clk_gen : process
    begin
        while not sim_done loop
            aclk <= '0';
            wait for CLK_PERIOD / 2;
            aclk <= '1';
            wait for CLK_PERIOD / 2;
        end loop;
        wait;   -- clock stops -> "run all" ends, close_saif writes the file
    end process;

    -- ---------------------------------------------------------------- reset
    reset_gen : process
    begin
        aresetn <= '0';
        wait for 10 * CLK_PERIOD;
        aresetn <= '1';
        wait;
    end process;

    -- ------------------------------------------------- cycle counter/stopper
    stopper : process
        variable cycles : natural := 0;
    begin
        wait until rising_edge(aclk);
        while not sim_done loop
            wait until rising_edge(aclk);
            cycles := cycles + 1;
            if cycles mod PRINT_EVERY = 0 then
                report "matching: " & integer'image(cycles) & " cycles, "
                     & integer'image(results_done) & " results";
            end if;
            if STOP_AFTER_RESULTS > 0 and results_done >= STOP_AFTER_RESULTS then
                report "matching: stopping after " & integer'image(results_done)
                     & " match results (" & integer'image(cycles)
                     & " cycles) - close the SAIF file now";
                sim_done <= true;
            end if;
            if STOP_AFTER_CYCLES > 0 and cycles >= STOP_AFTER_CYCLES then
                report "matching: cycle limit " & integer'image(cycles)
                     & " reached after " & integer'image(results_done)
                     & " results";
                sim_done <= true;
            end if;
        end loop;
        wait;
    end process;

    -- ------------------------------------------------------ keypoint generator
    -- Emulates the PS-side DMA streaming keypoints: back-to-back offers of
    -- pseudo-random keypoints in the orb_pkg format
    -- [31:29] unused, [28:24] angle step, [23:12] y, [11:0] x.
    -- x/y stay 16 pixels inside the image so patch addresses stay valid.
    keypoint_gen : process
        variable rnd : unsigned(31 downto 0) := x"CAFEF00D";
        variable x_c : integer;
        variable y_c : integer;
        variable ang : integer;
    begin
        wait until aresetn = '1';
        loop
            rnd := rnd xor shift_left(rnd, 13);
            rnd := rnd xor shift_right(rnd, 7);
            rnd := rnd xor shift_left(rnd, 17);
            x_c := 16 + to_integer(rnd(15 downto 0)) mod (IMG_WIDTH - 32);
            y_c := 16 + to_integer(rnd(31 downto 16)) mod (IMG_HEIGHT - 32);
            ang := to_integer(rnd(23 downto 16)) mod N_ANGLE_STEPS;
            kp_tdata <= "000"
                      & std_logic_vector(to_unsigned(ang, 5))
                      & std_logic_vector(to_unsigned(y_c, 12))
                      & std_logic_vector(to_unsigned(x_c, 12));
            kp_tvalid <= '1';
            -- hold until patch_reader accepts (tvalid/tready handshake)
            loop
                wait until rising_edge(aclk);
                exit when kp_tready = '1';
            end loop;
            kp_tvalid <= '0';
            for g in 1 to KEYPOINT_GAP loop
                wait until rising_edge(aclk);
            end loop;
        end loop;
    end process;

    -- -------------------------------------------------------- fake DataMover
    -- Stands in for the AXI DataMover IP in the block design. Accepts one
    -- row command at a time (tready low while busy - patch_reader simply
    -- holds its next command), models DDR latency, then streams BTT bytes
    -- from a virtual image (hash of the address). Respects rbrief's pixel
    -- backpressure, and pulses a status byte after each transfer
    -- (patch_reader ignores the status content, like the real design).
    datamover : process
        variable saddr : unsigned(31 downto 0);
        variable btt   : natural;
    begin
        cmd_tready <= '0';
        pix_tvalid <= '0';
        pix_tlast  <= '0';
        wait until aresetn = '1';
        loop
            -- accept one row command
            cmd_tready <= '1';
            loop
                wait until rising_edge(aclk);
                exit when cmd_tvalid = '1';
            end loop;
            saddr := unsigned(cmd_tdata(63 downto 32));
            btt   := to_integer(unsigned(cmd_tdata(22 downto 0)));
            cmd_tready <= '0';

            -- modelled DDR read latency
            for k in 1 to DM_LATENCY loop
                wait until rising_edge(aclk);
            end loop;

            -- stream the row, honouring rbrief's pixel backpressure
            for i in 0 to btt - 1 loop
                if i = btt - 1 then
                    pix_tlast <= '1';
                else
                    pix_tlast <= '0';
                end if;
                pix_tvalid <= '1';
                pix_tdata  <= pixel_byte(saddr + i);
                loop
                    wait until rising_edge(aclk);
                    exit when pix_tready = '1';
                end loop;
            end loop;
            pix_tvalid <= '0';
            pix_tlast  <= '0';

            -- status pulse ("transfer OK")
            wait until rising_edge(aclk);
            wait until rising_edge(aclk);
            sts_tvalid <= '1';
            sts_tdata  <= x"01";
            wait until rising_edge(aclk);
            sts_tvalid <= '0';

            -- small gap between row transfers
            for k in 1 to DM_GAP loop
                wait until rising_edge(aclk);
            end loop;
        end loop;
    end process;

    -- ------------------------------------------------------------ result sink
    -- Stands in for the PS-side DMA that reads match results: always ready.
    -- Counts completed 5-word results, prints every PRINT_EVERY-th one, and
    -- warns if the pipeline stops producing results.
    result_sink : process
        variable wcnt       : natural := 0;
        variable results    : natural := 0;
        variable wx, wy, wt, wd, wi : std_logic_vector(31 downto 0);
        variable since_last : natural := 0;
        variable warned     : boolean := false;
    begin
        m_tready <= '1';
        loop
            wait until rising_edge(aclk);
            since_last := since_last + 1;
            if m_tvalid = '1' and m_tready = '1' then
                case wcnt is
                    when 0      => wx := m_tdata;
                    when 1      => wy := m_tdata;
                    when 2      => wt := m_tdata;
                    when 3      => wd := m_tdata;
                    when others => wi := m_tdata;
                end case;
                if m_tlast = '1' then
                    results      := results + 1;
                    results_done <= results;
                    since_last   := 0;
                    warned       := false;
                    if results mod PRINT_EVERY = 0 then
                        report "match #" & integer'image(results)
                            & "  x=" & integer'image(to_integer(unsigned(wx)))
                            & "  y=" & integer'image(to_integer(unsigned(wy)))
                            & "  template=" & integer'image(to_integer(unsigned(wt)))
                            & "  distance=" & integer'image(to_integer(unsigned(wd)))
                            & "  index=" & integer'image(to_integer(unsigned(wi)));
                    end if;
                    wcnt := 0;
                else
                    wcnt := wcnt + 1;
                end if;
            end if;
            if WATCHDOG_CYCLES > 0 and since_last >= WATCHDOG_CYCLES
               and not warned then
                report "WARNING: no match result for "
                     & integer'image(since_last)
                     & " cycles - pipeline stalled?" severity warning;
                warned := true;
            end if;
        end loop;
    end process;

    -- =================================================== DUT: ORB PL chain
    orb_system_i : entity work.orb_pl_chain_netlist
        port map (
            aclk              => aclk,
            aresetn           => aresetn,
            s_axis_kp_tdata   => kp_tdata,
            s_axis_kp_tvalid  => kp_tvalid,
            s_axis_kp_tready  => kp_tready,
            m_axis_cmd_tdata  => cmd_tdata,
            m_axis_cmd_tvalid => cmd_tvalid,
            m_axis_cmd_tready => cmd_tready,
            s_axis_sts_tdata  => sts_tdata,
            s_axis_sts_tvalid => sts_tvalid,
            s_axis_pix_tdata  => pix_tdata,
            s_axis_pix_tvalid => pix_tvalid,
            s_axis_pix_tready => pix_tready,
            s_axis_pix_tlast  => pix_tlast,
            m_axis_tdata      => m_tdata,
            m_axis_tvalid     => m_tvalid,
            m_axis_tready     => m_tready,
            m_axis_tlast      => m_tlast
        );

end architecture sim;