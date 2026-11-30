-- Test-only stand-in for Quartus's encrypted sld_rom_sr (vendor/README.md):
-- a ROM read four bits per capture (ENA without SHIFT), N_BITS/WORD_SIZE
-- words and one zero word, then again; UPDATE with USR1 restarts it.
library ieee;
use ieee.std_logic_1164.all;
entity sld_rom_sr is
    generic (COMMON_IP_VERSION : natural := 0; N_BITS : natural := 128; WORD_SIZE : natural := 4);
    port (ROM_DATA : in std_logic_vector(N_BITS - 1 downto 0) := (others => '0');
          TCK, SHIFT, UPDATE, USR1, ENA, TDI : in std_logic;
          TDO : out std_logic);
end entity;
architecture qcv of sld_rom_sr is
    constant NW : natural := N_BITS / WORD_SIZE;
    signal cnt : natural range 0 to NW := 0;
    signal word : std_logic_vector(WORD_SIZE - 1 downto 0) := (others => '0');
begin
    process (TCK)
    begin
        if rising_edge(TCK) then
            if UPDATE = '1' and USR1 = '1' then
                cnt <= 0;
                word <= (others => '0');
            elsif ENA = '1' and SHIFT = '0' then
                if cnt < NW then
                    word <= ROM_DATA(WORD_SIZE * cnt + WORD_SIZE - 1 downto WORD_SIZE * cnt);
                else
                    word <= (others => '0');
                end if;
                if cnt = NW then cnt <= 0; else cnt <= cnt + 1; end if;
            elsif SHIFT = '1' then
                word <= TDI & word(WORD_SIZE - 1 downto 1);
            end if;
        end if;
    end process;
    TDO <= word(0);
end architecture;
