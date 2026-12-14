// license:BSD-3-Clause
// copyright-holders: Peter Hicks
/***************************************************************************

    Research Machines AX/2 and VX/2 (X Series)

    The AX/2 is  12MHz Intel 80286 machine with ISA bus, on-board Paradise
    VGA graphics, floppy and Winchester interfaces and 1-12MB DRAM.

    The VX/2 is a 16MHz Intel 80386 with a socket for a 80387 coprocessor.

    Both use the same firmware, which determines the machine type by looking
    at the gate array, register 0 and bit 7.

    Currently in development with firmware 2.63B (11-DEC-90) and 2.63A
    (21-APR-88).


    RM-specific hardware, worked out from the firmware (unverified against
    schematics):

    0x04f8 (w)  System gate array register index
    0x04f9 (rw) Gate array register data
                00  control.  Read: bit 7 = 80386 fitted.
                    Write: bit 1 forces A20 on (used to size memory above 1M);
                    bit 5 is read and set by XCLAIM.SYS (meaning unknown)
                01  ?   (0x3f at reset, 0x01 written by the 286 path)
                02  ROM control; bit 0 maps the on-board video BIOS at 0xc000
                    (the firmware sets it only if no ROM is found there).
                    XCLAIM.SYS treats bits 1 and 2 the same way for 0xe000
                    and 0xf000, and HILOAD clears bit 1 before it uses DRAM
                    at 0xe000 (bits 1 and 2 not emulated)
                03  ?   (speed/wait states from EEROM settings?)
                04  on-board DRAM enables below 1M: bit 0 = 256K-512K,
                    bit 1 = 512K-576K, bit 2 = 576K-640K, bits 3-7 =
                    segments 0xa000-0xe000 (only 0xc000-0xe000 emulated).
                    HILOAD sets these through XCLAIM.SYS for the 64K
                    segments it finds free; DRAM at 0xc000-0xdfff is kept
                    out of DOS as "NODMA" memory, so only 0xe000 is loaded
                    into, and only if the firmware's data area isn't there
                05/06  on-board DRAM above 1M, one bit per megabyte (reg 5
                    bit 0 is used by the EMS setup; meaning unknown)
                07  DRAM bank enable mask (4 banks)
                08-0b  bank configuration for banks 0-3: bits 0-3 base and
                    bits 4-6 size-1, in megabytes (0xff = bank unused)
                0c-0f  low 8 bits of the physical page (16K units) shown in
                    each 16K page of the paged window
                10  high 2 bits of those page numbers, bits 0-1 for page 0
                    up to bits 6-7 for page 3, so the window reaches 16MB
                    (RM's EMS driver XEMM.SYS writes them this way)
                11  segment >> 12 of the paged window (0 = none): 0x0e
                    while sizing DRAM, the EMS window afterwards
    0x04fa (rw) latch; high byte of the segment the firmware keeps its
                data in (0xe0 = 0xe000 by default; XSETUP can also put it
                at 0x9000 or 0x9400, which leaves 0xe000 free for HILOAD)
    0x08fa (rw) latch, read back at POST; 0x38fa must not alias it,
                otherwise an expansion "bus board" is assumed
    0x08fb (rw) EEROM: write bit 1 = DI, read bit 0 = DO (reads 1 when no
                chip is fitted / CS low)
    0x08fc (w)  EEROM CS (bit 0)
    0x08fd (w)  EEROM CLK (bit 0) - 93C46, 64 x 16 bits
    0x0102 / 0x46e8 (w)  on-board VGA setup/enable (PS/2 style)
    0x0cf8/9 (rw) POST checkpoint display, 0xcf9 = stage, 0xcf8 = step;
                reading 'N','C',0x01 at 0xcf8 starts a factory test loader
    0x0cff (w)  0x80 written at reset
    0x28f8 (w)  status/error code; also written by the fatal error loop

    TODO:
    - Shadowing, parity, and what happens on accesses the firmware doesn't
      make (banks that overlap)
    - Low speed mode, front panel keyswitch, reg 1/3/5/6 meanings
    - Check the PVGA1A video RAM size (256K assumed); port 0x3c3 ignored
    - RM keyboard (a Microsoft Natural keyboard is used for now)
    - Beeper doesn't sound quite right (PIT channel 2 via the AT motherboard)

***************************************************************************/

#include "emu.h"

#include "bus/isa/isa_cards.h"
#include "bus/pc_kbd/keyboards.h"
#include "bus/pc_kbd/pc_kbdc.h"
#include "cpu/i386/i386.h"
#include "cpu/i386/x87slot.h"
#include "cpu/i86/i286.h"
#include "machine/at.h"
#include "machine/at_keybc.h"
#include "machine/eepromser.h"
#include "machine/ram.h"
#include "video/pc_vga_paradise.h"

#include "rmznet_isa.h"

#include "screen.h"

#define LOG_POST    (1U << 1)
#define LOG_GA      (1U << 2)
#define LOG_EEROM   (1U << 3)
#define LOG_UNKNOWN (1U << 4)

#define VERBOSE (0)
#include "logmacro.h"

#define LOGPOST(...)    LOGMASKED(LOG_POST, __VA_ARGS__)
#define LOGGA(...)      LOGMASKED(LOG_GA, __VA_ARGS__)
#define LOGEEROM(...)   LOGMASKED(LOG_EEROM, __VA_ARGS__)
#define LOGUNKNOWN(...) LOGMASKED(LOG_UNKNOWN, __VA_ARGS__)


namespace {

class rmnimbusax_state : public driver_device
{
public:
	rmnimbusax_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_mb(*this, "mb")
		, m_ram(*this, RAM_TAG)
		, m_eeprom(*this, "eerom")
		, m_vga(*this, "vga")
		, m_vgarom(*this, "viewc0")
		, m_vgamem(*this, "viewvgamem")
		, m_vgaio(*this, "viewvgaio")
		, m_fill{ { *this, "viewc8" }, { *this, "viewd" }, { *this, "viewe" } }
	{ }

	void ax2(machine_config &config) ATTR_COLD;
	void vx2(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	required_device<cpu_device> m_maincpu;
	required_device<at_mb_device> m_mb;
	required_device<ram_device> m_ram;
	required_device<eeprom_serial_93cxx_device> m_eeprom;
	required_device<pvga1a_vga_device> m_vga;
	memory_view m_vgarom;
	memory_view m_vgamem;
	memory_view m_vgaio;
	memory_view m_fill[3];

	uint8_t m_ga_index = 0;
	uint8_t m_ga_regs[0x20]{};
	uint8_t m_latch_4fa = 0;
	uint8_t m_latch_8fa = 0;
	uint8_t m_post[2]{};
	uint8_t m_eerom_cs = 0;
	uint8_t m_kbc_a20 = 0;
	uint8_t m_vga_setup = 0;  // port 0x46e8
	uint8_t m_vga_pos = 0;    // port 0x102
	bool m_is386 = false;     // VX/2: gate array register 0 bit 7
	uint32_t m_bank_size[4]{};  // fitted DRAM per bank, bytes
	uint32_t m_bank_start[4]{}; // where each bank is in m_ram

	void common(machine_config &config) ATTR_COLD;
	void mem_common(address_map &map) ATTR_COLD;
	void mem_map(address_map &map) ATTR_COLD;
	void mem_map32(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;

	void update_window();
	void update_ram();
	void update_a20();
	void update_vga_enable();
	void vga_setup_w(uint8_t data);
	void vga_pos_w(uint8_t data);
	void kbc_a20_w(int state);
	uint8_t *dram(offs_t addr) const;
	offs_t ewin_addr(offs_t offset) const;
	uint16_t ewin_r(offs_t offset, uint16_t mem_mask);
	void ewin_w(offs_t offset, uint16_t data, uint16_t mem_mask);

	void ga_index_w(uint8_t data);
	uint8_t ga_data_r();
	void ga_data_w(uint8_t data);

	uint8_t latch_4fa_r() { return m_latch_4fa; }
	void latch_4fa_w(uint8_t data) { m_latch_4fa = data; }
	uint8_t latch_8fa_r() { return m_latch_8fa; }
	void latch_8fa_w(uint8_t data) { m_latch_8fa = data; }

	uint8_t eerom_do_r();
	void eerom_di_w(uint8_t data);
	void eerom_cs_w(uint8_t data);
	void eerom_clk_w(uint8_t data);

	uint8_t post_r(offs_t offset);
	void post_w(offs_t offset, uint8_t data);
	void fatal_w(uint8_t data);
	void unk_w(offs_t offset, uint8_t data);

	static void cfg_floppy(device_t *device);
	static void isa16_cards(device_slot_interface &device);
};


void rmnimbusax_state::mem_common(address_map &map)
{
	map.unmap_value_high();
	// 0-256K is always on-board DRAM; 256K-640K and memory above 1M are
	// mapped by update_ram() according to gate array registers 4, 5 and 6
	map(0x000000, 0x03ffff).bankrw("lowram");
	// on-board DRAM can fill in the upper memory blocks where nothing is
	// fitted on the bus; 0xe0000 can also be used as a paged window
	map(0x0a0000, 0x0bffff).view(m_vgamem);
	m_vgamem[0](0x0a0000, 0x0bffff).rw(m_vga, FUNC(pvga1a_vga_device::mem_r), FUNC(pvga1a_vga_device::mem_w));
	// on-board video BIOS, enabled by gate array register 2 bit 0
	map(0x0c0000, 0x0c7fff).view(m_vgarom);
	m_vgarom[0](0x0c0000, 0x0c7fff).rom().region("vgabios", 0);
	m_vgarom[1](0x0c0000, 0x0c7fff).bankrw("fillc");
	map(0x0c8000, 0x0cffff).view(m_fill[0]);
	m_fill[0][0](0x0c8000, 0x0cffff).bankrw("fillc8");
	map(0x0d0000, 0x0dffff).view(m_fill[1]);
	m_fill[1][0](0x0d0000, 0x0dffff).bankrw("filld");
	m_fill[1][1](0x0d0000, 0x0dffff).rw(FUNC(rmnimbusax_state::ewin_r), FUNC(rmnimbusax_state::ewin_w));
	map(0x0e0000, 0x0effff).view(m_fill[2]);
	m_fill[2][0](0x0e0000, 0x0effff).bankrw("fille");
	m_fill[2][1](0x0e0000, 0x0effff).rw(FUNC(rmnimbusax_state::ewin_r), FUNC(rmnimbusax_state::ewin_w));
	map(0x0f0000, 0x0fffff).rom().region("bios", 0);
	map(0xff0000, 0xffffff).rom().region("bios", 0);
}

void rmnimbusax_state::mem_map(address_map &map)
{
	mem_common(map);
}

void rmnimbusax_state::mem_map32(address_map &map)
{
	mem_common(map);
	// the 80386 starts at 0xfffffff0; with A20 masked at reset it fetches
	// from 0xffeffff0
	map(0xffef0000, 0xffefffff).rom().region("bios", 0);
	map(0xffff0000, 0xffffffff).rom().region("bios", 0);
}

void rmnimbusax_state::io_map(address_map &map)
{
	map.unmap_value_high();
	map(0x0000, 0x00ff).m(m_mb, FUNC(at_mb_device::map));
	map(0x03b0, 0x03df).view(m_vgaio);
	m_vgaio[0](0x03b0, 0x03df).m(m_vga, FUNC(pvga1a_vga_device::io_map));
	map(0x0102, 0x0102).w(FUNC(rmnimbusax_state::vga_pos_w));
	map(0x46e8, 0x46e8).w(FUNC(rmnimbusax_state::vga_setup_w));
	map(0x04f8, 0x04f8).w(FUNC(rmnimbusax_state::ga_index_w));
	map(0x04f9, 0x04f9).rw(FUNC(rmnimbusax_state::ga_data_r), FUNC(rmnimbusax_state::ga_data_w));
	map(0x04fa, 0x04fa).rw(FUNC(rmnimbusax_state::latch_4fa_r), FUNC(rmnimbusax_state::latch_4fa_w));

	map(0x08fa, 0x08fa).rw(FUNC(rmnimbusax_state::latch_8fa_r), FUNC(rmnimbusax_state::latch_8fa_w));
	map(0x08fb, 0x08fb).rw(FUNC(rmnimbusax_state::eerom_do_r), FUNC(rmnimbusax_state::eerom_di_w));
	map(0x08fc, 0x08fc).w(FUNC(rmnimbusax_state::eerom_cs_w));
	map(0x08fd, 0x08fd).w(FUNC(rmnimbusax_state::eerom_clk_w));

	map(0x0cf8, 0x0cf9).rw(FUNC(rmnimbusax_state::post_r), FUNC(rmnimbusax_state::post_w));
	map(0x0cff, 0x0cff).lw8(NAME([this] (uint8_t data) { unk_w(0x0cff, data); }));
	map(0x28f8, 0x28f8).w(FUNC(rmnimbusax_state::fatal_w));
	map(0x38fa, 0x38fa).lw8(NAME([this] (uint8_t data) { unk_w(0x38fa, data); }));
}


/***************************************************************************
    Gate array
***************************************************************************/

void rmnimbusax_state::update_window()
{
	// reg 4 bits 5-7 enable on-board DRAM at 0xc0000/0xd0000/0xe0000.
	// Reg 0x11 holds the segment (>> 12) of the paged window, 0 for none:
	// the firmware sets 0x0e while it sizes DRAM, and the window is where
	// EMS pages appear (XSETUP offers 0xc000, 0xd000 or 0xe000; 0xc000 is
	// not emulated, the on-board video BIOS is there).
	for (int i = 0; i < 3; i++)
	{
		if (!BIT(m_ga_regs[0x04], 5 + i))
			m_fill[i].disable();
		else if ((i > 0) && (m_ga_regs[0x11] == 0x0c + i))
			m_fill[i].select(1);
		else
			m_fill[i].select(0);
	}

	// register 2 bit 0 maps the on-board video BIOS over 0xc0000-0xc7fff
	if (BIT(m_ga_regs[0x02], 0))
		m_vgarom.select(0);
	else if (BIT(m_ga_regs[0x04], 5))
		m_vgarom.select(1);
	else
		m_vgarom.disable();
}

// Find the DRAM behind a physical address, decoding it the way the gate
// array does: registers 8-0x0b place each enabled bank (register 7) at a
// base address, in megabytes.  An address past the end of a bank's DRAM
// wraps round inside it (the chips ignore the address lines they don't
// have).  Returns nullptr where no DRAM answers.
uint8_t *rmnimbusax_state::dram(offs_t addr) const
{
	offs_t const mb = addr >> 20;
	for (int j = 0; j < 4; j++)
	{
		uint8_t const cfg = m_ga_regs[0x08 + j];
		offs_t const base = cfg & 0x0f;
		offs_t const size = ((cfg >> 4) & 0x07) + 1;
		if (!BIT(m_ga_regs[0x07], j) || (mb < base) || (mb >= base + size))
			continue;
		if (!m_bank_size[j])
			return nullptr;
		return m_ram->pointer() + m_bank_start[j] + (addr - (base << 20)) % m_bank_size[j];
	}
	return nullptr;
}

// Base memory above 256K and memory above 1M can be given to the bus:
// reg 4 bits 0-2 enable on-board DRAM at 256K-512K, 512K-576K and
// 576K-640K, and regs 5 (low) and 6 (high) hold a mask with one bit per
// megabyte above 1M (bit n = n MB) for on-board DRAM there.  The firmware
// probes for bus memory with these clear and complains ("some memory is
// disabled in favour of bus memory") if it finds any where on-board DRAM
// is fitted.  Which DRAM appears where follows the bank registers.
void rmnimbusax_state::update_ram()
{
	address_space &space = m_maincpu->space(AS_PROGRAM);

	// the first 256K and the upper memory fill-in blocks are always on-board
	static const char *const banks[] = { "lowram", "fillc", "fillc8", "filld", "fille" };
	static constexpr offs_t starts[] = { 0x00000, 0xc0000, 0xc8000, 0xd0000, 0xe0000 };
	for (int i = 0; i < 5; i++)
	{
		uint8_t *const p = dram(starts[i]);
		membank(banks[i])->set_base(p ? p : m_ram->pointer() + starts[i]);
	}

	static constexpr offs_t base_start[3] = { 0x40000, 0x80000, 0x90000 };
	static constexpr offs_t base_end[3] = { 0x7ffff, 0x8ffff, 0x9ffff };
	for (int i = 0; i < 3; i++)
	{
		uint8_t *const p = dram(base_start[i]);
		if (BIT(m_ga_regs[0x04], i) && p)
			space.install_ram(base_start[i], base_end[i], p);
		else
			space.unmap_readwrite(base_start[i], base_end[i]);
	}

	uint16_t const mask = m_ga_regs[0x05] | (m_ga_regs[0x06] << 8);
	for (int mb = 1; mb < 15; mb++)
	{
		offs_t const start = offs_t(mb) << 20;
		uint8_t *const p = dram(start);
		if (BIT(mask, mb) && p)
			space.install_ram(start, start + 0xfffff, p);
		else
			space.unmap_readwrite(start, start + 0xfffff);
	}
	// the reset vector is fetched here while A20 is still masked
	space.install_rom(0xef0000, 0xefffff, memregion("bios")->base());
}

// The 64K paged window is split into four 16K pages; gate array registers
// 0x0c-0x0f hold the low 8 bits of the physical page (16K units) for each,
// and register 0x10 two more bits per page.  The firmware uses the window
// to size DRAM and test memory above 640K, and XEMM.SYS for EMS.
offs_t rmnimbusax_state::ewin_addr(offs_t offset) const
{
	offs_t const byteoffs = offset << 1;
	int const n = byteoffs >> 14;
	offs_t const page = m_ga_regs[0x0c + n] | (((m_ga_regs[0x10] >> (2 * n)) & 3) << 8);
	return (page << 14) | (byteoffs & 0x3fff);
}

uint16_t rmnimbusax_state::ewin_r(offs_t offset, uint16_t mem_mask)
{
	uint8_t const *const p = dram(ewin_addr(offset));
	return p ? (p[0] | (p[1] << 8)) : 0xffff;
}

void rmnimbusax_state::ewin_w(offs_t offset, uint16_t data, uint16_t mem_mask)
{
	uint8_t *const p = dram(ewin_addr(offset));
	if (!p)
		return;
	if (ACCESSING_BITS_0_7)
		p[0] = data & 0xff;
	if (ACCESSING_BITS_8_15)
		p[1] = data >> 8;
}

// On-board VGA enable, PS/2 style: bit 4 of 0x46e8 selects setup mode, in
// which 0x102 bit 0 enables the subsystem; bit 3 of 0x46e8 must also be set.
// The system firmware disables the VGA early in POST so that its adapter
// probe finds nothing at 0xb800/0x3d4, then maps the video BIOS, which
// enables the VGA again.  Without this, a VGA left in colour text mode by a
// warm reset is taken for a CGA and the video BIOS is never run.
void rmnimbusax_state::update_vga_enable()
{
	if (BIT(m_vga_pos, 0) && BIT(m_vga_setup, 3))
	{
		m_vgamem.select(0);
		m_vgaio.select(0);
	}
	else
	{
		m_vgamem.disable();
		m_vgaio.disable();
	}
}

void rmnimbusax_state::vga_setup_w(uint8_t data)
{
	m_vga_setup = data;
	update_vga_enable();
}

void rmnimbusax_state::vga_pos_w(uint8_t data)
{
	if (BIT(m_vga_setup, 4))
	{
		m_vga_pos = data;
		update_vga_enable();
	}
}

// Gate array register 0 bit 1 forces A20 on (the firmware uses this rather
// than the keyboard controller when it sizes memory above 1M)
void rmnimbusax_state::update_a20()
{
	m_maincpu->set_input_line(INPUT_LINE_A20, (m_kbc_a20 || BIT(m_ga_regs[0x00], 1)) ? ASSERT_LINE : CLEAR_LINE);
}

void rmnimbusax_state::kbc_a20_w(int state)
{
	m_kbc_a20 = state ? 1 : 0;
	update_a20();
}

void rmnimbusax_state::ga_index_w(uint8_t data)
{
	m_ga_index = data & 0x1f;
}

uint8_t rmnimbusax_state::ga_data_r()
{
	uint8_t data = m_ga_regs[m_ga_index];

	// register 0 bit 7 reads as 1 when an 80386 is fitted
	if (m_ga_index == 0x00)
		data = (data & 0x7f) | (m_is386 ? 0x80 : 0x00);

	if (!machine().side_effects_disabled())
		LOGGA("%s: GA reg %02x read %02x\n", machine().describe_context(), m_ga_index, data);
	return data;
}

void rmnimbusax_state::ga_data_w(uint8_t data)
{
	LOGGA("%s: GA reg %02x = %02x\n", machine().describe_context(), m_ga_index, data);
	m_ga_regs[m_ga_index] = data;

	if ((m_ga_index == 0x02) || (m_ga_index == 0x04) || (m_ga_index == 0x11))
		update_window();
	if ((m_ga_index >= 0x04) && (m_ga_index <= 0x0b))
		update_ram();
	else if (m_ga_index == 0x00)
		update_a20();
}


/***************************************************************************
    EEROM (93C46 type, bit-banged)
***************************************************************************/

uint8_t rmnimbusax_state::eerom_do_r()
{
	// DO floats high (pulled up) while the chip is deselected; the
	// firmware checks for this to decide whether an EEROM is fitted
	if (!m_eerom_cs)
		return 0xff;
	return 0xfe | (m_eeprom->do_read() & 1);
}

void rmnimbusax_state::eerom_di_w(uint8_t data)
{
	m_eeprom->di_write(BIT(data, 1));
}

void rmnimbusax_state::eerom_cs_w(uint8_t data)
{
	LOGEEROM("EEROM CS %d\n", BIT(data, 0));
	m_eerom_cs = BIT(data, 0);
	m_eeprom->cs_write(m_eerom_cs);
}

void rmnimbusax_state::eerom_clk_w(uint8_t data)
{
	m_eeprom->clk_write(BIT(data, 0));
}


/***************************************************************************
    Diagnostics
***************************************************************************/

uint8_t rmnimbusax_state::post_r(offs_t offset)
{
	// anything other than 'N' here skips the factory test loader
	return 0xff;
}

void rmnimbusax_state::post_w(offs_t offset, uint8_t data)
{
	m_post[offset] = data;
	if (offset == 0)
		LOGPOST("%s: POST %02x.%02x\n", machine().describe_context(), m_post[1], m_post[0]);
}

void rmnimbusax_state::fatal_w(uint8_t data)
{
	LOGPOST("%s: status/fatal code %02x (POST %02x.%02x)\n", machine().describe_context(), data, m_post[1], m_post[0]);
}

void rmnimbusax_state::unk_w(offs_t offset, uint8_t data)
{
	LOGUNKNOWN("%s: write %04x = %02x\n", machine().describe_context(), offset, data);
}


/***************************************************************************
    Machine
***************************************************************************/

void rmnimbusax_state::machine_start()
{
	// DRAM is not remapped AT-style: 640K-1M of the first megabyte is only
	// reachable through the fill-in blocks and the paged window, and DRAM
	// beyond 1M appears where the bank registers put it, when enabled.
	//
	// Split the RAM option into banks: up to 4MB as 1MB banks, more as 4MB
	// banks with any remaining megabytes as 1MB banks (5MB = 4+1).  Banks
	// are numbered largest first, which is also the order the firmware
	// stacks them in, so DRAM ends up in m_ram in address order.
	uint32_t mb = m_ram->size() >> 20;
	int n4 = (mb > 4) ? mb / 4 : 0;
	int n1 = mb - 4 * n4;
	if ((n4 + n1) > 4)
		fatalerror("%u MB of DRAM can't be made from four 1MB/4MB banks\n", mb);
	uint32_t start = 0;
	for (int r = 0; r < 4; r++)
	{
		m_bank_size[r] = (r < n4) ? (4 << 20) : (r < n4 + n1) ? (1 << 20) : 0;
		m_bank_start[r] = start;
		start += m_bank_size[r];
	}

	save_item(NAME(m_ga_index));
	save_item(NAME(m_ga_regs));
	save_item(NAME(m_latch_4fa));
	save_item(NAME(m_latch_8fa));
	save_item(NAME(m_post));
	save_item(NAME(m_eerom_cs));
	save_item(NAME(m_kbc_a20));
	save_item(NAME(m_vga_setup));
	save_item(NAME(m_vga_pos));
	machine().save().register_postload(save_prepost_delegate(FUNC(rmnimbusax_state::update_ram), this));
}

void rmnimbusax_state::machine_reset()
{
	m_ga_index = 0;
	std::fill(std::begin(m_ga_regs), std::end(m_ga_regs), 0);
	update_window();
	update_ram();
	update_a20();

	m_vga_setup = 0;
	m_vga_pos = 0;
	update_vga_enable();
}

void rmnimbusax_state::cfg_floppy(device_t *device)
{
	dynamic_cast<device_slot_interface &>(*device->subdevice("fdc:0")).set_default_option("35hd");
	dynamic_cast<device_slot_interface &>(*device->subdevice("fdc:1")).set_default_option(nullptr);
}

void rmnimbusax_state::isa16_cards(device_slot_interface &device)
{
	pc_isa16_cards(device);
	device.option_add("rmznet", ISA16_RM_ZNET);
}

void rmnimbusax_state::ax2(machine_config &config)
{
	i80286_cpu_device &maincpu(I80286(config, m_maincpu, 24_MHz_XTAL / 2));
	maincpu.set_addrmap(AS_PROGRAM, &rmnimbusax_state::mem_map);
	maincpu.set_addrmap(AS_IO, &rmnimbusax_state::io_map);
	maincpu.set_irq_acknowledge_callback("mb:pic8259_master", FUNC(pic8259_device::inta_cb));
	maincpu.shutdown_callback().set("mb", FUNC(at_mb_device::shutdown));

	common(config);
	RAM(config, m_ram).set_default_size("1M").set_extra_options("2M,3M,4M,5M,8M,12M");
}

void rmnimbusax_state::vx2(machine_config &config)
{
	m_is386 = true;

	i386_device &maincpu(I386(config, m_maincpu, 32_MHz_XTAL / 2));
	maincpu.set_addrmap(AS_PROGRAM, &rmnimbusax_state::mem_map32);
	maincpu.set_addrmap(AS_IO, &rmnimbusax_state::io_map);
	maincpu.set_irq_acknowledge_callback("mb:pic8259_master", FUNC(pic8259_device::inta_cb));
	maincpu.ferr().set(m_mb, FUNC(at_mb_device::fpu_error_w));

	I387_SLOT(config, "fpu", m_maincpu);

	common(config);
	RAM(config, m_ram).set_default_size("2M").set_extra_options("1M,3M,4M,5M,8M,12M");
}

void rmnimbusax_state::common(machine_config &config)
{
	config.set_maximum_quantum(attotime::from_hz(60));

	AT_MB(config, m_mb).at_softlists(config);
	m_mb->kbd_clk().set("kbd", FUNC(pc_kbdc_device::clock_write_from_mb));
	m_mb->kbd_data().set("kbd", FUNC(pc_kbdc_device::data_write_from_mb));
	subdevice<at_keyboard_controller_device>("mb:keybc")->gate_a20().set(FUNC(rmnimbusax_state::kbc_a20_w));

	EEPROM_93C46_16BIT(config, m_eeprom);

	// on-board Paradise PVGA1A
	screen_device &screen(SCREEN(config, "screen"));
	screen.set_raw(25.175_MHz_XTAL, 800, 0, 640, 524, 0, 480);
	screen.set_screen_update(m_vga, FUNC(pvga1a_vga_device::screen_update));

	PVGA1A(config, m_vga, 0);
	m_vga->set_screen("screen");
	m_vga->set_vram_size(256 * 1024);

	// other on-board peripherals, modelled as ISA cards for now
	ISA16_SLOT(config, "board2", 0, "mb:isabus", pc_isa16_cards, "fdc", true).set_option_machine_config("fdc", cfg_floppy);
	ISA16_SLOT(config, "board3", 0, "mb:isabus", pc_isa16_cards, "ide", true);
	ISA16_SLOT(config, "board4", 0, "mb:isabus", pc_isa16_cards, "comat", true);

	// expansion slots
	ISA16_SLOT(config, "isa1", 0, "mb:isabus", isa16_cards, "rmznet", false); // Znet card, configured with -znet socket.host:port
	ISA16_SLOT(config, "isa2", 0, "mb:isabus", isa16_cards, nullptr, false);
	ISA16_SLOT(config, "isa3", 0, "mb:isabus", isa16_cards, nullptr, false);
	ISA16_SLOT(config, "isa4", 0, "mb:isabus", isa16_cards, nullptr, false);
	ISA16_SLOT(config, "isa5", 0, "mb:isabus", isa16_cards, nullptr, false);

	pc_kbdc_device &kbd(PC_KBDC(config, "kbd", pc_at_keyboards, STR_KBD_MICROSOFT_NATURAL));
	kbd.out_clock_cb().set(m_mb, FUNC(at_mb_device::kbd_clk_w));
	kbd.out_data_cb().set(m_mb, FUNC(at_mb_device::kbd_data_w));
}


ROM_START( nimbusax2 )
	ROM_REGION16_LE(0x10000, "bios", 0)
	ROM_LOAD16_BYTE( "27640_sys1_v2.63b.bin", 0x0000, 0x8000, CRC(4531d1c6) SHA1(d072b58710979b9a1357951849da3d48999005b9) )
	ROM_LOAD16_BYTE( "27639_sys2_v2.63b.bin", 0x0001, 0x8000, CRC(d5e2f38a) SHA1(89d0ed12bc6309055b133384ec417ec8ca883513) )

	// on-board video BIOS: Paradise PVGA1A, 05/04/88, RM part 21248
	// The two 4K blocks at 0x6000 and 0x7000 appear swapped in the CPU's
	// view (A12 inverted for the top 8K?): the code reads its mode table at
	// 0x684a and its save pointer table at 0x7848, which are at 0x784a and
	// 0x6848 in the EPROM.
	ROM_REGION16_LE(0x8000, "vgabios", 0)
	ROM_LOAD( "21248_vga.bin", 0x0000, 0x6000, CRC(857514d3) SHA1(cd3df6c5e8250096dcce1e8258f57e8f24fd1dd3) )
	ROM_CONTINUE(              0x7000, 0x1000 )
	ROM_CONTINUE(              0x6000, 0x1000 )

	// Default EEROM settings:
	//
	// - 0x03: 80-column screen
	// - 0x1b: checksum
	// - 0x24: RM data area segment (5 = 0xE000)
	// - 0x3c: White text on black background
	// - 0x3d: bits 4-7 - display option 1 (on-board VGA; 3 means an EGA/VGA
	//   card, and makes the firmware warn that the display adapters are
	//   incorrectly specified)
	// - 0x3f: checksum
	// - 0x4e: Single 1.44MB floppy drive
	// - 0x52-0x5f and 0x60: Up to four Znet cards - cards 1-3 not tested
	// - 0x5f, 0x7f: checksums
	ROM_REGION16_LE(0x80, "eerom", ROMREGION_ERASE00)
	ROM_FILL(0x03, 1, 0x02)
	ROM_FILL(0x1b, 1, 0xfd)
	ROM_FILL(0x24, 1, 0x05)
	ROM_FILL(0x3c, 1, 0x07)
	ROM_FILL(0x3d, 1, 0x10)
	ROM_FILL(0x3f, 1, 0xe3)
	ROM_FILL(0x4e, 1, 0x04)
	ROM_FILL(0x52, 1, 0x01)
	ROM_FILL(0x53, 1, 0x80)
	ROM_FILL(0x54, 1, 0x66)
	ROM_FILL(0x55, 1, 0x0d)
	ROM_FILL(0x56, 2, 0xff)
	ROM_FILL(0x5a, 2, 0xff)
	ROM_FILL(0x5f, 1, 0x0b)
	ROM_FILL(0x60, 1, 0x03)
	ROM_FILL(0x7f, 1, 0xfc)
ROM_END

ROM_START( nimbusvx2 )
	// firmware 2.63A (21-APR-88)
	ROM_REGION32_LE(0x10000, "bios", 0)
	ROM_LOAD16_BYTE( "21245_sys1_v2.63a.bin", 0x0000, 0x8000, CRC(476841a7) SHA1(a9dcbfae60ce5d586af66cb9998903ec1614b655) )
	ROM_LOAD16_BYTE( "21246_sys2_v2.63a.bin", 0x0001, 0x8000, CRC(a2e7b88d) SHA1(ea12ab0a87f1ba3caad6d95ceab97b68899e2f29) )

	// on-board video BIOS: assumed to be the same as the AX/2 (see there)
	ROM_REGION32_LE(0x8000, "vgabios", 0)
	ROM_LOAD( "21248_vga.bin", 0x0000, 0x6000, CRC(857514d3) SHA1(cd3df6c5e8250096dcce1e8258f57e8f24fd1dd3) )
	ROM_CONTINUE(              0x7000, 0x1000 )
	ROM_CONTINUE(              0x6000, 0x1000 )

	// default EEROM settings: the same as the AX/2
	ROM_REGION16_LE(0x80, "eerom", ROMREGION_ERASE00)
	ROM_FILL(0x03, 1, 0x02)
	ROM_FILL(0x1b, 1, 0xfd)
	ROM_FILL(0x24, 1, 0x05)
	ROM_FILL(0x3c, 1, 0x07)
	ROM_FILL(0x3d, 1, 0x10)
	ROM_FILL(0x3f, 1, 0xe3)
	ROM_FILL(0x4e, 1, 0x04)
	ROM_FILL(0x52, 1, 0x01)
	ROM_FILL(0x53, 1, 0x80)
	ROM_FILL(0x54, 1, 0x66)
	ROM_FILL(0x55, 1, 0x0d)
	ROM_FILL(0x56, 2, 0xff)
	ROM_FILL(0x5a, 2, 0xff)
	ROM_FILL(0x5f, 1, 0x0b)
	ROM_FILL(0x60, 1, 0x03)
	ROM_FILL(0x7f, 1, 0xfc)
ROM_END

} // anonymous namespace


//    YEAR  NAME       PARENT     COMPAT  MACHINE  INPUT  CLASS             INIT        COMPANY             FULLNAME                FLAGS
COMP( 1990, nimbusax2, 0,         0,      ax2,     0,     rmnimbusax_state, empty_init, "Research Machines", "RM Nimbus AX/2",       MACHINE_IMPERFECT_SOUND )
COMP( 1988, nimbusvx2, nimbusax2, 0,      vx2,     0,     rmnimbusax_state, empty_init, "Research Machines", "RM Nimbus VX/2",       MACHINE_IMPERFECT_SOUND )
