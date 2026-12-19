-- tb_orb_pl_idle_impl.vhd
-- Copy of tb_orb_pl_idle.vhd for POST-IMPLEMENTATION functional simulation.
-- Differences from the original (stimulus is unchanged):
--   * entity renamed to tb_orb_pl_idle_impl  (use -strip_path tb_orb_pl_idle_impl)
--   * DUT is orb_pl_chain_netlist (wraps the implemented netlist's BD-cell entities)
--   * TEMPLATE_DIR generic removed (ROM contents are baked into the netlist)
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_orb_pl_idle_impl is
    generic (
        STOP_AFTER_CYCLES : natural  := 1000000;
        PRINT_EVERY       : positive := 100000
    );
end entity tb_orb_pl_idle_impl;

architecture sim of tb_orb_pl_idle_impl is

    constant CLK_PERIOD : time := 10 ns;   -- 100 MHz, matches FREQ_HZ of aclk

    signal aclk     : std_logic := '0';
    signal aresetn  : std_logic := '0';
    signal sim_done : boolean   := false;

    -- keypoint source (a PS-side DMA in the real system): silent in idle
    signal kp_tdata  : std_logic_vector(31 downto 0) := (others => '0');
    signal kp_tvalid : std_logic := '0';
    signal kp_tready : std_logic;

    -- patch_reader -> DataMover commands: none in idle
    signal cmd_tdata  : std_logic_vector(71 downto 0);
    signal cmd_tvalid : std_logic;
    signal cmd_tready : std_logic := '1';

    -- DataMover status -> patch_reader: silent in idle
    signal sts_tdata  : std_logic_vector(7 downto 0) := (others => '0');
    signal sts_tvalid : std_logic := '0';

    -- DataMover -> rbrief pixels: silent in idle
    signal pix_tdata  : std_logic_vector(7 downto 0) := (others => '0');
    signal pix_tvalid : std_logic := '0';
    signal pix_tready : std_logic;
    signal pix_tlast  : std_logic := '0';

    -- matcher result -> sink: always ready, nothing arrives in idle
    signal m_tdata  : std_logic_vector(31 downto 0);
    signal m_tvalid : std_logic;
    signal m_tlast  : std_logic;
    signal m_tready : std_logic := '1';

begin

    clk_gen : process
    begin
        while not sim_done loop
            aclk <= '0';
            wait for CLK_PERIOD / 2;
            aclk <= '1';
            wait for CLK_PERIOD / 2;
        end loop;
        wait;
    end process;

    reset_gen : process
    begin
        aresetn <= '0';
        wait for 10 * CLK_PERIOD;
        aresetn <= '1';
        wait;
    end process;

    stopper : process
        variable cycles : natural := 0;
    begin
        wait until rising_edge(aclk);
        while not sim_done loop
            wait until rising_edge(aclk);
            cycles := cycles + 1;
            if cycles mod PRINT_EVERY = 0 then
                report "idle: " & integer'image(cycles) & " cycles elapsed";
            end if;
            if STOP_AFTER_CYCLES > 0 and cycles >= STOP_AFTER_CYCLES then
                report "idle: stopping after " & integer'image(cycles)
                     & " cycles - close the SAIF file now";
                sim_done <= true;
            end if;
        end loop;
        wait;
    end process;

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