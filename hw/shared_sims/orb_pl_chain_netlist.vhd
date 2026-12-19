library ieee;
use ieee.std_logic_1164.all;

-- orb_pl_chain_netlist.vhd  (v3)
--
-- Post-implementation twin of orb_pl_chain.vhd.
--
-- orb_pl_chain.vhd binds to the RTL entities (work.patch_reader, work.rbrief,
-- work.feature_matching_dma_top).  That is why the SAIF it produced carried
-- RTL names (distance_units(0), line__62, ...) that cannot be matched to the
-- implemented design.
--
-- This file binds to the entities that the post-implementation functional
-- netlist (<sim_top>_func_impl.vhd) defines for the block-design cells, and
-- wires them exactly like the orb_system block design does:
--
--     BD cell         netlist entity                 aresetn / pwropt source
--     rst_ps7_0_100M  orb_system_rst_ps7_0_100M_0    ext_reset_in <= tb aresetn
--     patch_reader_0  orb_system_patch_reader_0_0    peripheral_aresetn
--     rbrief_0        orb_system_rbrief_0_0          peripheral_aresetn, pwropt_2
--     matching_top    orb_system_matching_top_0      peripheral_aresetn, pwropt/_3/_4
--
-- Why the reset block is here:
--   power_opt_design gated the BRAM enables of the template ROMs (cells named
--   *_cooolgate_en_gate_*) with internal state of the processor-system reset
--   block, and exported that state as new "pwropt*" ports.  In the real design
--   these come from rst_ps7_0_100M, and the three cells take their aresetn from
--   its peripheral_aresetn.  Instantiating the netlist's own reset block keeps
--   the gating, the reset sequence and the reset timing identical to hardware.
--   It also puts rst_ps7_0_100M in the SAIF, so its nets get annotated too.
--
-- Instance labels match the BD cell names, so SAIF scopes are
--     <tb>/orb_system_i/<cell>/...   ==   orb_system_i/<cell>/... in the design.
--
-- Note: the reset block holds peripheral_aresetn low for a few dozen cycles
-- after the testbench releases aresetn, just like on the board.
--
-- Undriven output bits (v4): output bits that are constant '0' in the RTL
-- were folded into the downstream IP by cross-boundary constant propagation,
-- so the netlist leaves them without a driver and they read 'U' in simulation:
--     patch_reader_0 m_axis_cmd_tdata bits 71:64, 31, 29:24, 22:5
--     matching_top   m_axis_tdata     bits 31:12
-- 'U' bits in the BTT field made the testbench DataMover read BTT = 0, so no
-- pixels were ever sent and the pipeline stalled.  undriven_to_0 restores the
-- RTL value '0' for 'U' bits only; 'X' and real values pass through unchanged.
--
-- Output ports that are unconnected in the BD (s_axis_sts_tready, m_axis_tkeep,
-- reset outputs other than peripheral_aresetn) are left unassociated.

entity orb_pl_chain_netlist is
    port (
        aclk              : in  std_logic;
        aresetn           : in  std_logic;
        s_axis_kp_tdata   : in  std_logic_vector(31 downto 0);
        s_axis_kp_tvalid  : in  std_logic;
        s_axis_kp_tready  : out std_logic;
        m_axis_cmd_tdata  : out std_logic_vector(71 downto 0);
        m_axis_cmd_tvalid : out std_logic;
        m_axis_cmd_tready : in  std_logic;
        s_axis_sts_tdata  : in  std_logic_vector(7 downto 0);
        s_axis_sts_tvalid : in  std_logic;
        s_axis_pix_tdata  : in  std_logic_vector(7 downto 0);
        s_axis_pix_tvalid : in  std_logic;
        s_axis_pix_tready : out std_logic;
        s_axis_pix_tlast  : in  std_logic;
        m_axis_tdata      : out std_logic_vector(31 downto 0);
        m_axis_tvalid     : out std_logic;
        m_axis_tready     : in  std_logic;
        m_axis_tlast      : out std_logic
    );
end entity orb_pl_chain_netlist;

architecture structural of orb_pl_chain_netlist is

    -- 'U' (never driven) -> '0'; every other value unchanged
    function undriven_to_0(v : std_logic_vector) return std_logic_vector is
        variable r : std_logic_vector(v'range);
    begin
        for i in v'range loop
            if v(i) = 'U' then
                r(i) := '0';
            else
                r(i) := v(i);
            end if;
        end loop;
        return r;
    end function;

    -- raw cell outputs that contain undriven bits
    signal cmd_tdata_raw : std_logic_vector(71 downto 0);
    signal res_tdata_raw : std_logic_vector(31 downto 0);

    -- reset block outputs (names follow the orb_system netlist)
    signal periph_aresetn : std_logic_vector(0 downto 0);
    signal pwropt         : std_logic;
    signal pwropt_2       : std_logic;
    signal pwropt_3       : std_logic;
    signal pwropt_4       : std_logic;

    signal kp2_tdata  : std_logic_vector(31 downto 0);
    signal kp2_tvalid : std_logic;
    signal kp2_tready : std_logic;

    signal desc_tdata  : std_logic_vector(31 downto 0);
    signal desc_tvalid : std_logic;
    signal desc_tready : std_logic;
    signal desc_tlast  : std_logic;

begin

    -- Processor-system reset.  ext_reset_in is active low (C_EXT_RESET_HIGH = 0)
    -- and stands in for the PS's FCLK_RESET0_N.  aux_reset_in, dcm_locked and
    -- mb_debug_sys_rst have no loads in the implemented netlist; they are tied
    -- to their inactive values only so that the inputs are driven.
    rst_ps7_0_100M : entity work.orb_system_rst_ps7_0_100M_0
        port map (
            slowest_sync_clk   => aclk,
            ext_reset_in       => aresetn,
            aux_reset_in       => '1',
            mb_debug_sys_rst   => '0',
            dcm_locked         => '1',
            peripheral_aresetn => periph_aresetn,
            pwropt             => pwropt,
            pwropt_2           => pwropt_2,
            pwropt_3           => pwropt_3,
            pwropt_4           => pwropt_4
        );

    patch_reader_0 : entity work.orb_system_patch_reader_0_0
        port map (
            aclk              => aclk,
            aresetn           => periph_aresetn(0),
            s_axis_kp_tdata   => s_axis_kp_tdata,
            s_axis_kp_tvalid  => s_axis_kp_tvalid,
            s_axis_kp_tready  => s_axis_kp_tready,
            m_axis_cmd_tdata  => cmd_tdata_raw,
            m_axis_cmd_tvalid => m_axis_cmd_tvalid,
            m_axis_cmd_tready => m_axis_cmd_tready,
            s_axis_sts_tdata  => s_axis_sts_tdata,
            s_axis_sts_tvalid => s_axis_sts_tvalid,
            m_axis_kp_tdata   => kp2_tdata,
            m_axis_kp_tvalid  => kp2_tvalid,
            m_axis_kp_tready  => kp2_tready
        );

    rbrief_0 : entity work.orb_system_rbrief_0_0
        port map (
            aclk               => aclk,
            aresetn            => periph_aresetn(0),
            s_axis_kp_tdata    => kp2_tdata,
            s_axis_kp_tvalid   => kp2_tvalid,
            s_axis_kp_tready   => kp2_tready,
            s_axis_pix_tdata   => s_axis_pix_tdata,
            s_axis_pix_tvalid  => s_axis_pix_tvalid,
            s_axis_pix_tready  => s_axis_pix_tready,
            s_axis_pix_tlast   => s_axis_pix_tlast,
            m_axis_desc_tdata  => desc_tdata,
            m_axis_desc_tvalid => desc_tvalid,
            m_axis_desc_tready => desc_tready,
            m_axis_desc_tlast  => desc_tlast,
            pwropt             => pwropt_2          -- as in orb_system
        );

    matching_top : entity work.orb_system_matching_top_0
        port map (
            aclk               => aclk,
            aresetn            => periph_aresetn(0),
            s_axis_desc_tdata  => desc_tdata,
            s_axis_desc_tvalid => desc_tvalid,
            s_axis_desc_tready => desc_tready,
            s_axis_desc_tlast  => desc_tlast,
            m_axis_tdata       => res_tdata_raw,
            m_axis_tvalid      => m_axis_tvalid,
            m_axis_tready      => m_axis_tready,
            m_axis_tlast       => m_axis_tlast,
            pwropt             => pwropt,           -- as in orb_system
            pwropt_3           => pwropt_3,
            pwropt_4           => pwropt_4
        );

    m_axis_cmd_tdata <= undriven_to_0(cmd_tdata_raw);
    m_axis_tdata     <= undriven_to_0(res_tdata_raw);

end architecture structural;
