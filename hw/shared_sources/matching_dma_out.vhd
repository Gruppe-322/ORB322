library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity matching_dma_out is
    port (
        aclk : in std_logic;
        aresetn : in std_logic;

        result_valid : in std_logic;
        result_ready : out std_logic;
        result_x : in std_logic_vector(15 downto 0);
        result_y : in std_logic_vector(15 downto 0);
        result_template : in std_logic_vector(3 downto 0);
        result_distance : in std_logic_vector(8 downto 0);
        result_index : in std_logic_vector(9 downto 0);

        m_axis_tdata : out std_logic_vector(31 downto 0);
        m_axis_tkeep : out std_logic_vector(3 downto 0);
        m_axis_tvalid : out std_logic;
        m_axis_tready : in std_logic;
        m_axis_tlast : out std_logic
    );
end entity;

architecture rtl of matching_dma_out is
    type state_t is (IDLE, SEND_WORDS);
    type words_t is array (0 to 4) of std_logic_vector(31 downto 0);
    signal state : state_t := IDLE;
    signal words : words_t := (others => (others => '0'));
    signal word_index : natural range 0 to 4 := 0;
begin
    result_ready <= '1' when state = IDLE and aresetn = '1' else '0';
    m_axis_tvalid <= '1' when state = SEND_WORDS and aresetn = '1' else '0';
    m_axis_tdata <= words(word_index);
    m_axis_tkeep <= "1111";
    m_axis_tlast <= '1' when state = SEND_WORDS and word_index = 4 else '0';

    process(aclk)
    begin
        if rising_edge(aclk) then
            if aresetn = '0' then
                state <= IDLE;
                word_index <= 0;
            else
                case state is
                    when IDLE =>
                        if result_valid = '1' then
                            words(0) <= std_logic_vector(resize(unsigned(result_x), 32));
                            words(1) <= std_logic_vector(resize(unsigned(result_y), 32));
                            words(2) <= std_logic_vector(resize(unsigned(result_template), 32));
                            words(3) <= std_logic_vector(resize(unsigned(result_distance), 32));
                            words(4) <= std_logic_vector(resize(unsigned(result_index), 32));
                            word_index <= 0;
                            state <= SEND_WORDS;
                        end if;

                    when SEND_WORDS =>
                        if m_axis_tready = '1' then
                            if word_index = 4 then
                                word_index <= 0;
                                state <= IDLE;
                            else
                                word_index <= word_index + 1;
                            end if;
                        end if;
                end case;
            end if;
        end if;
    end process;
end architecture;
