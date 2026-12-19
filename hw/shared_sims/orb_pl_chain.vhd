library ieee;
use ieee.std_logic_1164.all;

entity patch_reader_bd is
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
        m_axis_kp_tdata   : out std_logic_vector(31 downto 0);
        m_axis_kp_tvalid  : out std_logic;
        m_axis_kp_tready  : in  std_logic
    );
end entity patch_reader_bd;

architecture bdsim of patch_reader_bd is
begin
    U0 : entity work.patch_reader
        port map (
            aclk              => aclk,
            aresetn           => aresetn,
            s_axis_kp_tdata   => s_axis_kp_tdata,
            s_axis_kp_tvalid  => s_axis_kp_tvalid,
            s_axis_kp_tready  => s_axis_kp_tready,
            m_axis_cmd_tdata  => m_axis_cmd_tdata,
            m_axis_cmd_tvalid => m_axis_cmd_tvalid,
            m_axis_cmd_tready => m_axis_cmd_tready,
            s_axis_sts_tdata  => s_axis_sts_tdata,
            s_axis_sts_tvalid => s_axis_sts_tvalid,
            s_axis_sts_tready => open,
            m_axis_kp_tdata   => m_axis_kp_tdata,
            m_axis_kp_tvalid  => m_axis_kp_tvalid,
            m_axis_kp_tready  => m_axis_kp_tready
        );
end architecture bdsim;

library ieee;
use ieee.std_logic_1164.all;

entity rbrief_bd is
    port (
        aclk               : in  std_logic;
        aresetn            : in  std_logic;
        s_axis_kp_tdata    : in  std_logic_vector(31 downto 0);
        s_axis_kp_tvalid   : in  std_logic;
        s_axis_kp_tready   : out std_logic;
        s_axis_pix_tdata   : in  std_logic_vector(7 downto 0);
        s_axis_pix_tvalid  : in  std_logic;
        s_axis_pix_tready  : out std_logic;
        s_axis_pix_tlast   : in  std_logic;
        m_axis_desc_tdata  : out std_logic_vector(31 downto 0);
        m_axis_desc_tvalid : out std_logic;
        m_axis_desc_tready : in  std_logic;
        m_axis_desc_tlast  : out std_logic
    );
end entity rbrief_bd;

architecture bdsim of rbrief_bd is
begin
    U0 : entity work.rbrief
        port map (
            aclk               => aclk,
            aresetn            => aresetn,
            s_axis_kp_tdata    => s_axis_kp_tdata,
            s_axis_kp_tvalid   => s_axis_kp_tvalid,
            s_axis_kp_tready   => s_axis_kp_tready,
            s_axis_pix_tdata   => s_axis_pix_tdata,
            s_axis_pix_tvalid  => s_axis_pix_tvalid,
            s_axis_pix_tready  => s_axis_pix_tready,
            s_axis_pix_tlast   => s_axis_pix_tlast,
            m_axis_desc_tdata  => m_axis_desc_tdata,
            m_axis_desc_tvalid => m_axis_desc_tvalid,
            m_axis_desc_tready => m_axis_desc_tready,
            m_axis_desc_tlast  => m_axis_desc_tlast
        );
end architecture bdsim;

library ieee;
use ieee.std_logic_1164.all;

entity feature_matching_bd is
    generic (
        TEMPLATE_DIR : string := "../../../../../templates/"
    );
    port (
        aclk               : in  std_logic;
        aresetn            : in  std_logic;
        s_axis_desc_tdata  : in  std_logic_vector(31 downto 0);
        s_axis_desc_tvalid : in  std_logic;
        s_axis_desc_tready : out std_logic;
        s_axis_desc_tlast  : in  std_logic;
        m_axis_tdata       : out std_logic_vector(31 downto 0);
        m_axis_tvalid      : out std_logic;
        m_axis_tready      : in  std_logic;
        m_axis_tlast       : out std_logic
    );
end entity feature_matching_bd;

architecture bdsim of feature_matching_bd is
begin
    U0 : entity work.feature_matching_dma_top
        generic map (
            TEMPLATE_DIR => TEMPLATE_DIR
        )
        port map (
            aclk               => aclk,
            aresetn            => aresetn,
            s_axis_desc_tdata  => s_axis_desc_tdata,
            s_axis_desc_tvalid => s_axis_desc_tvalid,
            s_axis_desc_tready => s_axis_desc_tready,
            s_axis_desc_tlast  => s_axis_desc_tlast,
            m_axis_tdata       => m_axis_tdata,
            m_axis_tkeep       => open,
            m_axis_tvalid      => m_axis_tvalid,
            m_axis_tready      => m_axis_tready,
            m_axis_tlast       => m_axis_tlast
        );
end architecture bdsim;

library ieee;
use ieee.std_logic_1164.all;

entity orb_pl_chain is
    generic (
        TEMPLATE_DIR : string := "../../../../../templates/"
    );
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
end entity orb_pl_chain;

architecture structural of orb_pl_chain is

    signal kp2_tdata  : std_logic_vector(31 downto 0);
    signal kp2_tvalid : std_logic;
    signal kp2_tready : std_logic;

    signal desc_tdata  : std_logic_vector(31 downto 0);
    signal desc_tvalid : std_logic;
    signal desc_tready : std_logic;
    signal desc_tlast  : std_logic;

begin

    patch_reader_0 : entity work.patch_reader_bd
        port map (
            aclk              => aclk,
            aresetn           => aresetn,
            s_axis_kp_tdata   => s_axis_kp_tdata,
            s_axis_kp_tvalid  => s_axis_kp_tvalid,
            s_axis_kp_tready  => s_axis_kp_tready,
            m_axis_cmd_tdata  => m_axis_cmd_tdata,
            m_axis_cmd_tvalid => m_axis_cmd_tvalid,
            m_axis_cmd_tready => m_axis_cmd_tready,
            s_axis_sts_tdata  => s_axis_sts_tdata,
            s_axis_sts_tvalid => s_axis_sts_tvalid,
            m_axis_kp_tdata   => kp2_tdata,
            m_axis_kp_tvalid  => kp2_tvalid,
            m_axis_kp_tready  => kp2_tready
        );

    rbrief_0 : entity work.rbrief_bd
        port map (
            aclk               => aclk,
            aresetn            => aresetn,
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
            m_axis_desc_tlast  => desc_tlast
        );

    matching_top : entity work.feature_matching_bd
        generic map (
            TEMPLATE_DIR => TEMPLATE_DIR
        )
        port map (
            aclk               => aclk,
            aresetn            => aresetn,
            s_axis_desc_tdata  => desc_tdata,
            s_axis_desc_tvalid => desc_tvalid,
            s_axis_desc_tready => desc_tready,
            s_axis_desc_tlast  => desc_tlast,
            m_axis_tdata       => m_axis_tdata,
            m_axis_tvalid      => m_axis_tvalid,
            m_axis_tready      => m_axis_tready,
            m_axis_tlast       => m_axis_tlast
        );

end architecture structural;