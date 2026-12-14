// license:BSD-3-Clause
// copyright-holders: Peter Hicks
/***************************************************************************

    RM Znet ISA card for the X-Series Nimbus (AX/2 and VX/2)

    This is a Zilog Z8530 SCC on a 16-bit ISA card.  The Znet driver is
    part of the X-Series firmware (interrupt 0xff, device 0x07), and
    handles network boot.

    Address decoding is via a PN18396 PAL, taking 16 bytes at base address
    0x330, 0x340 or 0x350.  These decode ISA bus address lines SA4-SA9.

    The PAL will also lengthen accesses with IOCHRDY (I/O channel ready) so
    that the SCC will get enough recovery time.  This is emulated by waiting
    a few (ACCESS_NS) units of CPU time for every card access.  On real
    hardware, this happens much slower and so faster CPUs such as the VX/2
    get parts of the ends of frames cut off.

    Channel A carries Znet, which is SDLC with NRZI encoding.  Channel B
    is probably not used.

    Control and status registers have been worked out as:

      C0: Card logic enable - pulsed low to reset the card
      C1: TX length is odd, and the high-byte of the last DMA word is not sent
      C3: DMA direction (1 = transmit, 0 = receive)
      C4: Interrupt enable
      C5-7: Set by the 'mode' the driver was opened with, details unknown

      S0-3: Checked after receiving a frame, and always 0
      S6: Follows C4

    Tested with firmware 2.63B - network booting (request, response, jump to
    address 0:7c09) works on DMA 6 and 3, with odd and even frame lengths.

    FAST and SLOW speeds:

      Byte 3 of every frame header says which speed it was sent at - 0xfd
      for FAST, 0xfe for SLOW, and 0xff for the boot ROM (boot requests,
      and the frame that wakes a station set to AUTO).  When a receive
      completes, the firmware stores this byte sign-extended into the
      caller's parameter block, and the network boot loader rejects any
      frame not sent at its own speed.  The speed is passed as the mode
      (0 = SLOW, 1 = FAST) when the driver is opened, and appears to end up
      in C5.  A station set to AUTO listens for traffic to pick a speed, and
      will wait forever on a silent network.

    TODO:
     - Find out what C5-7 do to the line on real hardware.  They are
       ignored here, so frames sent at either speed are received.
     - Actual line bit rates for FAST and SLOW, guessed at 4,915,200
       (not measured)

***************************************************************************/

#include "emu.h"
#include "rmznet_isa.h"

#define LOG_DMA     (1U << 1)
#define LOG_IO      (1U << 2)

//#define VERBOSE (LOG_GENERAL | LOG_IO | LOG_DMA)
#include "logmacro.h"

#define LOGDMA(...) LOGMASKED(LOG_DMA, __VA_ARGS__)
#define LOGIO(...)  LOGMASKED(LOG_IO, __VA_ARGS__)


DEFINE_DEVICE_TYPE(ISA16_RM_ZNET, isa16_rm_znet_device, "isa16_rm_znet", "RM Znet ISA card")


static INPUT_PORTS_START( rm_znet )
	PORT_START("CONFIG")
	PORT_CONFNAME(0x0003, 0x0000, "I/O address (JMP1/JMP2)")
	PORT_CONFSETTING(0x0000, "0x350")
	PORT_CONFSETTING(0x0001, "0x340")
	PORT_CONFSETTING(0x0002, "0x330")
	PORT_CONFNAME(0x00f0, 0x0030, "IRQ")
	PORT_CONFSETTING(0x0020, "IRQ 2/9")
	PORT_CONFSETTING(0x0030, "IRQ 3")
	PORT_CONFSETTING(0x0040, "IRQ 4")
	PORT_CONFSETTING(0x0050, "IRQ 5")
	PORT_CONFSETTING(0x0070, "IRQ 7")
	PORT_CONFSETTING(0x00a0, "IRQ 10")
	PORT_CONFSETTING(0x00b0, "IRQ 11")
	PORT_CONFSETTING(0x00c0, "IRQ 12")
	PORT_CONFNAME(0x0f00, 0x0600, "DMA channel")
	PORT_CONFSETTING(0x0000, "DMA 0")
	PORT_CONFSETTING(0x0100, "DMA 1")
	PORT_CONFSETTING(0x0200, "DMA 2")
	PORT_CONFSETTING(0x0300, "DMA 3")
	PORT_CONFSETTING(0x0500, "DMA 5")
	PORT_CONFSETTING(0x0600, "DMA 6")
	PORT_CONFSETTING(0x0700, "DMA 7")
INPUT_PORTS_END


isa16_rm_znet_device::isa16_rm_znet_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: device_t(mconfig, ISA16_RM_ZNET, tag, owner, clock)
	, device_isa16_card_interface(mconfig, *this)
	, m_scc(*this, "scc")
	, m_znet(*this, "znet")
	, m_config(*this, "CONFIG")
	, m_cpu(nullptr)
	, m_installed(false)
	, m_irq(3)
	, m_dma(6)
	, m_control(0)
	, m_aux(0)
	, m_scc_int(0)
	, m_scc_req(0)
	, m_drq(0)
	, m_eop(0)
	, m_busy(false)
	, m_have_lo(false)
	, m_lo(0)
	, m_have_hi(false)
	, m_hi(0)
	, m_scc_ptr(0)
	, m_scc_wr1(0)
{
}

ioport_constructor isa16_rm_znet_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(rm_znet);
}

void isa16_rm_znet_device::device_add_mconfig(machine_config &config)
{
	SCC8530(config, m_scc, 4'915'200); // clock is a guess; only channel B's (unused) baud rate generator depends on it
	m_scc->out_int_callback().set(FUNC(isa16_rm_znet_device::scc_int_w));
	m_scc->out_wreqa_callback().set(FUNC(isa16_rm_znet_device::scc_wreq_w));
	m_scc->out_txda_callback().set(m_znet, FUNC(rmnimbus_znet_device::txd_w));
	m_scc->out_rtsa_callback().set(m_znet, FUNC(rmnimbus_znet_device::rts_w));

	// line interface, connected to a relay hub with -znet socket.host:port
	RMNIMBUS_ZNET(config, m_znet, 1'000'000); // bit rate is a guess
	m_znet->set_nrzi(true);
	m_znet->clock_callback().set(m_scc, FUNC(z80scc_device::rtxca_w));
	m_znet->rxd_callback().set(m_scc, FUNC(z80scc_device::rxa_w));
	m_znet->cts_callback().set(m_scc, FUNC(z80scc_device::ctsa_w));
	m_znet->dcd_callback().set(m_scc, FUNC(z80scc_device::dcda_w));
	m_znet->dcd_callback().append(m_scc, FUNC(z80scc_device::dcdb_w));
}

// Delay time per card access - an 8-bi ISA I/O cycle is about 1uS, and
// we add on another 0.75uS for good measure
static constexpr unsigned ACCESS_NS = 1750;

void isa16_rm_znet_device::device_start()
{
	set_isa_device();
	m_cpu = dynamic_cast<device_execute_interface *>(&m_isa->memspace().device());

	save_item(NAME(m_control));
	save_item(NAME(m_aux));
	save_item(NAME(m_scc_int));
	save_item(NAME(m_scc_req));
	save_item(NAME(m_drq));
	save_item(NAME(m_eop));
	save_item(NAME(m_have_lo));
	save_item(NAME(m_lo));
	save_item(NAME(m_have_hi));
	save_item(NAME(m_hi));
	save_item(NAME(m_scc_ptr));
	save_item(NAME(m_scc_wr1));
}

void isa16_rm_znet_device::device_reset()
{
	if (!m_installed)
	{
		ioport_value const config = m_config->read();
		static const offs_t bases[] = { 0x350, 0x340, 0x330, 0x350 };
		offs_t const base = bases[config & 0x03];
		m_irq = (config >> 4) & 0x0f;
		m_dma = (config >> 8) & 0x0f;

		m_isa->install_device(base, base + 0x0f, *this, &isa16_rm_znet_device::io_map);
		m_isa->set_dma_channel(m_dma, this, true);
		m_installed = true;
	}

	set_drq(0);
	m_control = 0;
	m_aux = 0;
	m_eop = 0;
	m_have_lo = false;
	m_have_hi = false;
	m_scc_ptr = 0;
	m_scc_wr1 = 0;
	update_irq();
}

void isa16_rm_znet_device::io_map(address_map &map)
{
	map(0x0, 0x0).rw(FUNC(isa16_rm_znet_device::control_r), FUNC(isa16_rm_znet_device::control_w));
	map(0x1, 0x1).rw(FUNC(isa16_rm_znet_device::status_r), FUNC(isa16_rm_znet_device::status_w));
	map(0x8, 0xb).rw(FUNC(isa16_rm_znet_device::scc_r), FUNC(isa16_rm_znet_device::scc_w));
}


//-------------------------------------------------
//  card registers
//-------------------------------------------------

void isa16_rm_znet_device::io_wait()
{
	if (m_cpu && !machine().side_effects_disabled())
		m_cpu->adjust_icount(-int(m_cpu->attotime_to_cycles(attotime::from_nsec(ACCESS_NS))));
}

uint8_t isa16_rm_znet_device::scc_r(offs_t offset)
{
	io_wait();
	uint8_t data = 0;
	if (!machine().side_effects_disabled() && (offset <= 1))
		m_scc_ptr = 0;
	switch (offset)
	{
	case 0: data = m_scc->cb_r(0); break;
	case 1: data = m_scc->ca_r(0); break;
	case 2: data = m_scc->db_r(0); break;
	case 3: data = m_scc->da_r(0); break;
	}
	if (!machine().side_effects_disabled())
		LOGIO("%s: SCC %s %s read %02x\n", machine().describe_context(), (offset & 1) ? "A" : "B", (offset & 2) ? "data" : "ctrl", data);
	return data;
}

void isa16_rm_znet_device::scc_w(offs_t offset, uint8_t data)
{
	io_wait();
	LOGIO("%s: SCC %s %s write %02x\n", machine().describe_context(), (offset & 1) ? "A" : "B", (offset & 2) ? "data" : "ctrl", data);

	// follow channel A's register pointer to see which way /W//REQ points (WR1 D5)
	if (offset == 1)
	{
		if (m_scc_ptr == 0)
		{
			m_scc_ptr = data & 0x07;
			if ((data & 0x38) == 0x08)
				m_scc_ptr |= 0x08; // Point High
		}
		else
		{
			if (m_scc_ptr == 1)
				m_scc_wr1 = data;
			m_scc_ptr = 0;
		}
	}
	else if (offset == 0)
	{
		// channel B shares the pointer logic; a write there ends any pending channel A access
		m_scc_ptr = 0;
	}
	switch (offset)
	{
	case 0: m_scc->cb_w(0, data); break;
	case 1: m_scc->ca_w(0, data); break;
	case 2: m_scc->db_w(0, data); break;
	case 3: m_scc->da_w(0, data); break;
	}
}

uint8_t isa16_rm_znet_device::control_r()
{
	io_wait();
	return m_control;
}

void isa16_rm_znet_device::control_w(uint8_t data)
{
	io_wait();
	LOGIO("%s: control %02x\n", machine().describe_context(), data);
	uint8_t const changed = m_control ^ data;
	m_control = data;

	// bit 0 low resets the card logic, and so does a change of direction
	if (!BIT(data, 0) || BIT(changed, 3))
	{
		m_have_lo = false;
		m_have_hi = false;
	}

	if (changed & 0x10)
		update_irq();
	update_drq();
}

uint8_t isa16_rm_znet_device::status_r()
{
	io_wait();
	return BIT(m_control, 4) ? 0x40 : 0x00;
}

void isa16_rm_znet_device::status_w(uint8_t data)
{
	io_wait();
	LOGIO("%s: aux %02x\n", machine().describe_context(), data);
	m_aux = data;
}


//-------------------------------------------------
//  interrupt
//-------------------------------------------------

void isa16_rm_znet_device::scc_int_w(int state)
{
	m_scc_int = state ? 1 : 0;
	update_irq();
	update_drq();
}

void isa16_rm_znet_device::update_irq()
{
	int const state = (m_scc_int && BIT(m_control, 4)) ? ASSERT_LINE : CLEAR_LINE;
	switch (m_irq)
	{
	case 2:  m_isa->irq2_w(state); break;
	case 3:  m_isa->irq3_w(state); break;
	case 4:  m_isa->irq4_w(state); break;
	case 5:  m_isa->irq5_w(state); break;
	case 7:  m_isa->irq7_w(state); break;
	case 10: m_isa->irq10_w(state); break;
	case 11: m_isa->irq11_w(state); break;
	case 12: m_isa->irq12_w(state); break;
	}
}


//-------------------------------------------------
//  DMA
//-------------------------------------------------

void isa16_rm_znet_device::scc_wreq_w(int state)
{
	m_scc_req = state ? 0 : 1;
	update_drq();
}

void isa16_rm_znet_device::set_drq(int state)
{
	if (state == m_drq)
		return;
	m_drq = state;
	LOGDMA("DRQ%u %d\n", m_dma, state);
	switch (m_dma)
	{
	case 0: m_isa->drq0_w(state); break;
	case 1: m_isa->drq1_w(state); break;
	case 2: m_isa->drq2_w(state); break;
	case 3: m_isa->drq3_w(state); break;
	case 5: m_isa->drq5_w(state); break;
	case 6: m_isa->drq6_w(state); break;
	case 7: m_isa->drq7_w(state); break;
	}
}

void isa16_rm_znet_device::update_drq()
{
	if (m_busy)
		return;
	m_busy = true;

	if (m_dma < 4)
	{
		// 8-bit channel: one character per transfer
		set_drq(m_scc_req);
	}
	else if (BIT(m_control, 3) != !BIT(m_scc_wr1, 5))
	{
		// the SCC is asking in the other direction from the card's DMA setting
		set_drq(0);
	}
	else if (BIT(m_control, 3))
	{
		// transmit: feed the SCC the high byte of the last word before asking for another
		while (m_scc_req && m_have_hi)
		{
			m_have_hi = false;
			m_scc->da_w(0, m_hi);
		}
		set_drq((m_scc_req && !m_have_hi) ? 1 : 0);
	}
	else
	{
		// receive: take the first character of a word from the SCC, ask for DMA with the second;
		// when the SCC interrupts (end of frame) a lone first character goes as a word by itself
		while (m_scc_req && !m_have_lo)
		{
			m_lo = m_scc->da_r(0);
			m_have_lo = true;
		}
		set_drq((m_have_lo && (m_scc_req || m_scc_int)) ? 1 : 0);
	}

	m_busy = false;
}

uint8_t isa16_rm_znet_device::dack_r(int line)
{
	uint8_t const data = m_scc->da_r(0);
	LOGDMA("DMA read %02x\n", data);
	return data;
}

void isa16_rm_znet_device::dack_w(int line, uint8_t data)
{
	LOGDMA("DMA write %02x\n", data);
	m_scc->da_w(0, data);
}

uint16_t isa16_rm_znet_device::dack16_r(int line)
{
	m_busy = true;
	uint16_t data = m_lo | 0xff00;
	if (m_scc_req)
		data = m_lo | (uint16_t(m_scc->da_r(0)) << 8);
	m_have_lo = false;
	m_busy = false;
	LOGDMA("DMA read %04x\n", data);
	update_drq();
	return data;
}

void isa16_rm_znet_device::dack16_w(int line, uint16_t data)
{
	LOGDMA("DMA write %04x%s\n", data, (m_eop && BIT(m_control, 1)) ? " (last, odd)" : "");
	m_busy = true;
	m_scc->da_w(0, data & 0xff);
	m_hi = data >> 8;
	// the last word of an odd-length frame carries a single byte
	m_have_hi = !(m_eop && BIT(m_control, 1));
	m_busy = false;
	update_drq();
}

void isa16_rm_znet_device::eop_w(int state)
{
	m_eop = (state == ASSERT_LINE) ? 1 : 0;
}
