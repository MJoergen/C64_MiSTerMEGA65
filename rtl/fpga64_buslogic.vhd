-- -----------------------------------------------------------------------
--
--                                 FPGA 64
--
--     A fully functional commodore 64 implementation in a single FPGA
--
-- -----------------------------------------------------------------------
-- Copyright 2005-2008 by Peter Wendrich (pwsoft@syntiac.com)
-- http://www.syntiac.com/fpga64.html
-- -----------------------------------------------------------------------

-- -----------------------------------------------------------------------
-- Dar 08/03/2014
--
-- Based on mixing both fpga64_buslogic_roms and fpga64_buslogic_nommu
-- RAM should be external SRAM
-- Basic, Char and Kernel ROMs are included
-- Original Kernel replaced by JiffyDos
-- -----------------------------------------------------------------------

-- -----------------------------------------------------------------------
-- sy2002 04/07/2023
--
-- When implementing support for actual hardware cartridges for the
-- MEGA65's Expansion Port, we fixed several bugs where this simulation
-- was not in line with the behavior of the real PLA as described in
-- "The C64 PLA Dissected", Revision 1.1 by Thomas 'skoe' Giesel
--
-- 1. In Ultimax mode, writing to E000 to FFFF needs to trigger cs_romH,
--    in contrast to the "read-only" logic that was implemented before.
--    For example EasyFlash 1CR needs this capability.
--
-- 2. In non-Ultimax modes, the C64 can never write to the cartridge's
--    memory space 8000..9FFF and A000..BFFF (but read from it) while
--    in Ultimax mode it always can read and write.
--
-- 3. Implemented the correct aec dependencies for cs_romL, cs_romH
--    and cs_UMAXromH
--
-- 4. Fixed outside of this file: The chip select / chip enable for the
--    RAM is wrong: It selects the RAM in situations where it must
--    absolutely not be selected.
-- -----------------------------------------------------------------------

-- -----------------------------------------------------------------------
-- sy2002 3/27/25 and 06/29/25 and 07/05/25
--
-- Fix GitHub issue https://github.com/MJoergen/C64MEGA65/issues/176
--
-- In Ultimax mode, there is an unmapped memory region $1000-$7FFF and 
-- $C000-$CFFF that some cartridges such as the IDE64 utilize. Together
-- with changes in fpga64_sid_iec.vhd tagged with 06/29/25, we are now
-- ensuring that the RAM chip enable is not true in this situation and
-- that cs_romH is not activated.
-- -----------------------------------------------------------------------

-- -----------------------------------------------------------------------
-- sy2002 6/7/26
--
-- Implemented turbo-mode protections for hardware cartridges
-- as described here:
--
-- https://github.com/MJoergen/C64MEGA65/issues/87#issuecomment-4643004168
--
-- See the comment at the cs_turbo_eligible_o formula below for details
-- -----------------------------------------------------------------------

-- -----------------------------------------------------------------------
-- sy2002 11/5/26
--
-- Clean-cycle rule for hardware cartridges in turbo mode
-- (https://github.com/MJoergen/C64MEGA65/issues/87):
--
-- 1. In hardware-cartridge mode, cs_romL and cs_romH of CPU accesses are
--    gated with io_enable, like cs_ioE and cs_ioF, so that a cartridge
--    access never strobes the expansion port in a 1 MHz cycle in which the
--    CPU already ran in a turbo slot.
--
-- 2. A CPU write to $FF00 is never turbo-eligible, so that a hardware REU
--    sees this trigger at the falling edge of PHI2 at every turbo speed.
--
-- See the comments at cs_turbo_eligible_o and cs_romL below for details
-- -----------------------------------------------------------------------

library IEEE;
USE ieee.std_logic_1164.ALL;
USE ieee.numeric_std.ALL;

entity fpga64_buslogic is
	port (
		clk         : in std_logic;
		reset       : in std_logic;
		
		-- Select C64's ROM:
		-- 0 Custom
		-- 1 Standard
		-- 2 GS
		-- 3 Japan
		bios        : in std_logic_vector(1 downto 0);

		cpuHasBus   : in std_logic;
		aec         : in std_logic;

		ramData     : in unsigned(7 downto 0);

		-- 2 CHAREN
		-- 1 HIRAM
		-- 0 LORAM
		bankSwitch  : in unsigned(2 downto 0);

		-- From cartridge port
		game        : in std_logic;
		exrom       : in std_logic;
		io_rom      : in std_logic;
		io_ext      : in std_logic;
		io_data     : in unsigned(7 downto 0);
		
		cpuWe       : in std_logic;
		cpuAddr     : in unsigned(15 downto 0);
		cpuData     : in unsigned(7 downto 0);
		vicAddr     : in unsigned(15 downto 0);
		vicData     : in unsigned(7 downto 0);
		sidData     : in unsigned(7 downto 0);
		colorData   : in unsigned(3 downto 0);
		cia1Data    : in unsigned(7 downto 0);
		cia2Data    : in unsigned(7 downto 0);
		lastVicData : in unsigned(7 downto 0);

		io_enable   : in std_logic;

		systemWe    : out std_logic;
		systemAddr  : out unsigned(15 downto 0);
		dataToCpu   : out unsigned(7 downto 0);
		dataToVic   : out unsigned(7 downto 0);

		cs_vic      : out std_logic;
		cs_sid      : out std_logic;
		cs_color    : out std_logic;
		cs_cia1     : out std_logic;
		cs_cia2     : out std_logic;
		cs_ram      : out std_logic;

		-- To catridge port
		cs_ioE      : out std_logic;
		cs_ioF      : out std_logic;
		cs_romL     : out std_logic;
		cs_romH     : out std_logic;
		cs_UMAXromH : out std_logic;
		cs_UMAXnomap : out std_logic;   -- 6/29/25 sy2002: "unmapped Ultimax" indicator
		
		-- Custom Kernal
      c64rom_clk_i    : in std_logic;
      c64rom_we_i     : in std_logic;
		c64rom_addr_i   : in std_logic_vector(13 downto 0);
		c64rom_data_i   : in std_logic_vector(7 downto 0);
		c64rom_data_o   : out std_logic_vector(7 downto 0);

		-- C64MEGA65 turbo-mode protection for hardware cartridges (sy2002 6/7/26)
		sim_crt_i           : in  std_logic;
		cs_turbo_eligible_o : out std_logic
	);
end fpga64_buslogic;

-- -----------------------------------------------------------------------

architecture rtl of fpga64_buslogic is
	signal charData       : std_logic_vector(7 downto 0);
	signal charData_std   : std_logic_vector(7 downto 0);
	signal charData_jap   : std_logic_vector(7 downto 0);
	signal romData        : std_logic_vector(7 downto 0);
	signal romData_c64_custom : std_logic_vector(7 downto 0);
	signal romData_c64std : std_logic_vector(7 downto 0);
	signal romData_c64gs  : std_logic_vector(7 downto 0);
	signal romData_c64jap : std_logic_vector(7 downto 0);
	signal c64gs_ena      : std_logic := '0';
	signal c64std_ena     : std_logic := '0';
	signal c64jap_ena     : std_logic := '0';

	signal cs_CharLoc     : std_logic;
	signal cs_romLoc      : std_logic;
	signal vicCharLoc     : std_logic;

	signal cs_ramLoc      : std_logic;
	signal cs_vicLoc      : std_logic;
	signal cs_sidLoc      : std_logic;
	signal cs_colorLoc    : std_logic;
	signal cs_cia1Loc     : std_logic;
	signal cs_cia2Loc     : std_logic;
	signal cs_ioELoc      : std_logic;
	signal cs_ioFLoc      : std_logic;
	signal cs_romLLoc     : std_logic;
	signal cs_romHLoc     : std_logic;
	signal cs_UMAXromHLoc : std_logic;
	signal cs_UMAXnomapLoc: std_logic;
	signal ultimax        : std_logic;
	signal cpu_ff00_wr    : std_logic; -- 11/5/26 by sy2002: CPU write to $FF00 (REU trigger)

	signal currentAddr    : unsigned(15 downto 0);
	
begin
	chargen: entity work.dprom
	generic map ("./roms/chargen.mif", 12)
	port map
	(
		wrclock => clk,
		rdclock => clk,

		rdaddress => std_logic_vector(currentAddr(11 downto 0)),
		q => charData_std
	);

	chargen_j: entity work.dprom
	generic map ("./roms/chargenj.mif", 12)
	port map
	(
		wrclock => clk,
		rdclock => clk,

		rdaddress => std_logic_vector(currentAddr(11 downto 0)),
		q => charData_jap
	);

	kernel_c64gs: entity work.dprom
	generic map ("./roms/std_C64GS.mif", 14)
	port map
	(
		wrclock => clk,
		rdclock => clk,

		rdaddress => std_logic_vector(cpuAddr(14) & cpuAddr(12 downto 0)),
		q => romData_c64gs
	);

   custom_kernal: entity work.dualport_2clk_ram
   generic map
   (
      ADDR_WIDTH   => 14,
      DATA_WIDTH   => 8,
      MAXIMUM_SIZE => 16384,
      FALLING_B    => true
   )
   port map
   (
		clock_a      => clk,
		address_a    => std_logic_vector(cpuAddr(14) & cpuAddr(12 downto 0)),
		q_a          => romData_c64_custom,
		
		clock_b      => c64rom_clk_i,
		address_b    => c64rom_addr_i,
		data_b       => c64rom_data_i,
		wren_b       => c64rom_we_i,
		q_b          => c64rom_data_o		 
   );
   
	kernel_c64std: entity work.dprom
	generic map ("./roms/std_C64.mif", 14)
	port map
	(
		wrclock => clk,
		rdclock => clk,

		rdaddress => std_logic_vector(cpuAddr(14) & cpuAddr(12 downto 0)),
		q => romData_c64std
	);

	kernel_c64jap: entity work.dprom
	generic map ("./roms/jap_C64.mif", 14)
	port map
	(
		wrclock => clk,
		rdclock => clk,

		rdaddress => std_logic_vector(cpuAddr(14) & cpuAddr(12 downto 0)),
		q => romData_c64jap
	);

	romData <= romData_c64jap when c64jap_ena = '1' else
				  romData_c64std when c64std_ena = '1' else
				  romData_c64gs  when c64gs_ena  = '1' else
				  romData_c64_custom;

	charData <= charData_jap when c64jap_ena = '1' else charData_std;

	process(clk)
	begin
		if rising_edge(clk) then
			if reset = '1' then 
				c64gs_ena  <= bios(1);
				c64std_ena <= bios(0);
				c64jap_ena <= bios(1) and bios(0);
			end if;
		end if;
	end process;

	--
	--begin
	process(ramData, vicData, sidData, colorData,
           cia1Data, cia2Data, charData, romData,
			  cs_romHLoc, cs_romLLoc, cs_romLoc, cs_CharLoc,
			  cs_ramLoc, cs_vicLoc, cs_sidLoc, cs_colorLoc,
			  cs_cia1Loc, cs_cia2Loc, lastVicData,
			  cs_ioELoc, cs_ioFLoc, cs_UMAXnomapLoc,
			  io_rom, io_ext, io_data)
	begin
		-- If no hardware is addressed the bus is floating.
		-- It will contain the last data read by the VIC. (if a C64 is shielded correctly)
		dataToCpu <= lastVicData;
		if cs_CharLoc = '1' then	
			dataToCpu <= unsigned(charData);
		elsif cs_UMAXnomapLoc = '1' then  /* main.vhd is ingesting data from the cartridge instead of "RAM" done by sy2002 on 07/05/25 */
		   dataToCPU <= ramData;
		elsif cs_romLoc = '1' then	
			dataToCpu <= unsigned(romData);
		elsif cs_ramLoc = '1' then
			dataToCpu <= ramData;
		elsif cs_vicLoc = '1' then
			dataToCpu <= vicData;
		elsif cs_sidLoc = '1' then
			dataToCpu <= sidData;
		elsif cs_colorLoc = '1' then
			dataToCpu(3 downto 0) <= colorData;
		elsif cs_cia1Loc = '1' then
			dataToCpu <= cia1Data;
		elsif cs_cia2Loc = '1' then
			dataToCpu <= cia2Data;
		elsif cs_romLLoc = '1' then
			dataToCpu <= ramData;
		elsif cs_romHLoc = '1' then
			dataToCpu <= ramData;
		elsif cs_ioELoc = '1' and io_rom = '1' then
			dataToCpu <= ramData;
		elsif cs_ioFLoc = '1' and io_rom = '1' then
			dataToCpu <= ramData;
		elsif cs_ioELoc = '1' and io_ext = '1' then
			dataToCpu <= io_data;
		elsif cs_ioFLoc = '1' and io_ext = '1' then
			dataToCpu <= io_data;
		end if;
	end process;

	ultimax <= exrom and (not game);

	process(cpuHasBus, cpuAddr, ultimax, cpuWe, bankSwitch, exrom, game, aec, vicAddr)
	begin
		currentAddr <= (others => '1');
		systemWe <= '0';
		vicCharLoc <= '0';
		cs_CharLoc <= '0';
		cs_romLoc <= '0';
		cs_ramLoc <= '0';
		cs_vicLoc <= '0';
		cs_sidLoc <= '0';
		cs_colorLoc <= '0';
		cs_cia1Loc <= '0';
		cs_cia2Loc <= '0';
		cs_ioELoc <= '0';
		cs_ioFLoc <= '0';
		cs_romLLoc <= '0';
		cs_romHLoc <= '0';
		cs_UMAXromHLoc <= '0';		-- Ultimax flag for the VIC access - LCA
		cs_UMAXnomapLoc <= '0';

		if (cpuHasBus = '1') then
			-- The 6502 CPU has the bus.					
			currentAddr <= cpuAddr;
			case cpuAddr(15 downto 12) is
			when X"E" | X"F" =>
				if ultimax = '1' /* and cpuWe = '0' commented out by sy2002 on 4/2/23 */ then
					-- ULTIMAX MODE - drop out the kernal - LCA
					cs_romHLoc <= '1';
				/* elsif ultimax = '1' then
					cs_UMAXnomapLoc <= '1'; */
				elsif cpuWe = '0' and bankSwitch(1) = '1' then
					-- Read kernal
					cs_romLoc <= '1';
				else
					-- 64Kbyte RAM layout
					cs_ramLoc <= '1';
				end if;
			when X"D" =>
				if ultimax = '0' and bankSwitch(1) = '0' and bankSwitch(0) = '0' then
					-- 64Kbyte RAM layout
					cs_ramLoc <= '1';
				elsif ultimax = '1' or bankSwitch(2) = '1' then
					case cpuAddr(11 downto 8) is
						when X"0" | X"1" | X"2" | X"3" =>
							cs_vicLoc <= '1';
						when X"4" | X"5" | X"6" | X"7" =>
							cs_sidLoc <= '1';
						when X"8" | X"9" | X"A" | X"B" =>
							cs_colorLoc <= '1';
						when X"C" =>
							cs_cia1Loc <= '1';
						when X"D" =>
							cs_cia2Loc <= '1';
						when X"E" =>
							cs_ioELoc <= '1';
						when X"F" =>
							cs_ioFLoc <= '1';
						when others =>
							null;
					end case;
				else
					-- I/O space turned off. Read from charrom or write to RAM.
					if cpuWe = '0' then
						  cs_CharLoc <= '1';
					else
						  cs_ramLoc <= '1';
					end if;
				end if;
			when X"A" | X"B" =>
				if ultimax = '1' then
					cs_UMAXnomapLoc <= '1';  /* $A000..$BFFF are unmapped regions in Ultimax mode done by sy2002 on 07/05/25 */
				elsif exrom = '0' and game = '0' and bankSwitch(1) = '1' and cpuWe = '0' then -- 4/7/23 added and cpuWE = '0' by sy2002 
					cs_romHLoc <= '1';
				elsif ultimax = '0' and cpuWe = '0' and bankSwitch(1) = '1' and bankSwitch(0) = '1' then
					-- Access basic rom
					-- May need turning off if kernal banked out LCA
					cs_romLoc <= '1';
				else
					cs_ramLoc <= '1';
				end if;
			when X"8" | X"9" =>
				if ultimax = '1' then
					cs_romLLoc <= '1';
				elsif exrom = '0' and bankSwitch(1) = '1' and bankSwitch(0) = '1' and cpuWe = '0' then -- 4/7/23 added and cpuWE = '0' by sy2002
					cs_romLLoc <= '1';
				else
					cs_ramLoc <= '1';
				end if;
			when X"0" =>
				cs_ramLoc <= '1';
			when others =>
				-- If not in Ultimax mode access ram
				if ultimax = '0' then
					cs_ramLoc <= '1';
				else
					cs_UMAXnomapLoc <= '1';
				end if;
			end case;

			systemWe <= cpuWe;
		else
			-- The VIC-II has the bus, but only when aec is asserted
			if aec = '1' then
				currentAddr <= vicAddr;
			else
				currentAddr <= cpuAddr;
			end if;

			if ultimax = '0' and vicAddr(14 downto 12)="001" then
				vicCharLoc <= '1';
			elsif ultimax = '1' and vicAddr(13 downto 12)="11" then
				-- ultimax mode changes vic addressing - LCA 
				cs_UMAXromHLoc <= '1';
			else
				cs_ramLoc <= '1';
			end if;
		end if;
	end process;

   -- 4/7/23 by sy2002: This is not really a chip-select for the RAM because it would also select the RAM when
   -- other chips such as the character ROM or cartridge RAMs/ROMs are selected. Due to a quirk in fpga64_sid_iec.vhd
   -- where the CPU's clock speed (via chip enable) is determined via this cs_ram signal, we cannot improve this
   -- without a larger refactoring. So the solution is to clean up the signal outside of fpga64_buslogic.vhd
   -- and inside fpga64_sid_iec.vhd: Search for: 4/7/23 by sy2002: added "and (romL = '0' and romH = '0' and UMAXromH = '0')"
	cs_ram <= cs_ramLoc or cs_romLLoc or cs_romHLoc or cs_UMAXromHLoc or cs_UMAXnomapLoc or cs_CharLoc or cs_romLoc;

   -- 6/7/26 by sy2002: C64MEGA65 turbo-mode protection for hardware cartridges
   --
	-- 11/5/26 by sy2002: clean-cycle rule for hardware cartridges
	--
	-- Narrower companion of cs_ram for cpu_cyc in fpga64_sid_iec.vhd. It selects the accesses
	-- that may run in the turbo slots CPU0/4/8 and at CYCLE_CPUC after a turbo access in the
	-- same 1 MHz cycle. Every other access (I/O, IO1/IO2, everything on the physical expansion
	-- port and the CPU write to $FF00) runs only at CYCLE_CPUC of a clean 1 MHz cycle, i.e. one
	-- in which the CPU has not run before (io_enable = '1'). There, a cartridge gets the same
	-- window as with turbo off: the CPU address reaches the port only while PHI2 is high (while
	-- PHI2 is low, aec = '1' and the port shows the VIC-II address), and the data must be valid
	-- about 410 ns later (CPU1 to CPUD).
	-- Includes only chip-selects that target fast internal memory:
	--   cs_ramLoc            — main DRAM (BRAM here), fast.
	--   cs_CharLoc           — character ROM, internal BRAM, fast.
	--   cs_romLoc            — BASIC / KERNAL ROM, internal BRAM, fast.
	--   cs_romLLoc/HLoc/UMAXromHLoc — cartridge ROM, fast ONLY in SIMCRT mode (BRAM cache).
	--                          In hardware-cart mode they would force a 1 MHz expansion-port
	--                          access, so they are masked out by sim_crt_i.
	-- Deliberately excluded:
	--   cs_UMAXnomapLoc      — Ultimax unmapped (IDE64 path); always served by the physical
	--                          cart, never turbo-eligible.
	--   cs_ioE / cs_ioF      — cart bank-switch registers; must run at 1 MHz on real carts
	--                          AND are already gated with io_enable (cs_ioE / cs_ioF below).
	--   cpu_ff00_wr          — 11/5/26 by sy2002: a CPU write to $FF00 (RAM below the KERNAL)
	--                          starts a REU command that waits for it (command bit 4 = 0). A
	--                          hardware REU snoops the bus for this write at the falling edge
	--                          of PHI2, where a write from a turbo slot never is. So the write
	--                          waits for a clean 1 MHz cycle, in all modes. With turbo off,
	--                          every write runs at CYCLE_CPUC of a clean cycle anyway.
	cpu_ff00_wr <= '1' when cpuHasBus = '1' and cpuWe = '1' and cpuAddr = x"FF00" else '0';

	cs_turbo_eligible_o <= (cs_ramLoc or cs_CharLoc or cs_romLoc
	                        or (sim_crt_i and (cs_romLLoc or cs_romHLoc or cs_UMAXromHLoc)))
	                       and not cpu_ff00_wr;

	cs_vic <= cs_vicLoc and io_enable;
	cs_sid <= cs_sidLoc and io_enable;
	cs_color <= cs_colorLoc and io_enable;
	cs_cia1 <= cs_cia1Loc and io_enable;
	cs_cia2 <= cs_cia2Loc and io_enable;
	cs_ioE <= cs_ioELoc and io_enable;
	cs_ioF <= cs_ioFLoc and io_enable;

	-- 11/5/26 by sy2002: clean-cycle rule for hardware cartridges
	--
	-- In hardware-cartridge mode (sim_crt_i = '0'), cs_romL and cs_romH are gated with io_enable
	-- like cs_ioE and cs_ioF: a ROML or ROMH access that waits for the next clean 1 MHz cycle (see
	-- cs_turbo_eligible_o) must not strobe the cartridge in the cycle in which it waits. Otherwise
	-- a write, e.g. to the Ultimax ROMH area $E000-$FFFF, reaches the cartridge twice: at the
	-- falling edge of PHI2 of the waiting cycle and again in the clean cycle.
	-- Only CPU accesses are affected: their chip selects are set only while cpuHasBus = '1', i.e.
	-- from CYCLE_CPU0 to CYCLE_CPUF, and there io_enable is always '1' while turbo is off (after the
	-- first cycle that follows the configuration of the FPGA, in which the CPU is in reset). In SIMCRT
	-- mode, the BRAM cache serves ROML and ROMH in the turbo slots, too, so both stay ungated there.
	-- cs_UMAXromH (VIC-II fetches) stays as it is. cs_UMAXnomap stays ungated, too: this area has
	-- no strobe on the port, and main.vhd needs the signal to keep its data bus driver off while a
	-- cartridge may answer. For a waiting access, main.vhd keeps R/W high instead (cpu_deferred in
	-- fpga64_sid_iec.vhd).
	cs_romL <= cs_romLLoc and not aec and (io_enable or sim_crt_i); -- 4/7/23 added and not aec by sy2002
	cs_romH <= cs_romHLoc and not aec and (io_enable or sim_crt_i); -- 4/7/23 added and not aec by sy2002
	cs_UMAXromH   <= cs_UMAXromHLoc and aec;    -- 4/7/23 added and aec by sy2002
	cs_UMAXnomap  <= cs_UMAXnomapLoc;           -- 6/29/25 added by sy2002

	dataToVic  <= unsigned(charData) when vicCharLoc = '1' else ramData;
	systemAddr <= currentAddr;
end architecture;
