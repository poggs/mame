// license:BSD-3-Clause
// copyright-holders: Peter Hicks
#ifndef MAME_RM_RMZNET_ISA_H
#define MAME_RM_RMZNET_ISA_H

#pragma once

#include "bus/isa/isa.h"
#include "machine/z80scc.h"

#include "rmnimbus_znet.h"


class isa16_rm_znet_device : public device_t, public device_isa16_card_interface
{
public:
	isa16_rm_znet_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock = 0);

	static constexpr feature_type imperfect_features() { return feature::LAN | feature::TIMING; }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

	// device_isa8_card_interface
	virtual uint8_t dack_r(int line) override;
	virtual void dack_w(int line, uint8_t data) override;
	virtual void eop_w(int state) override;

	// device_isa16_card_interface
	virtual uint16_t dack16_r(int line) override;
	virtual void dack16_w(int line, uint16_t data) override;

private:
	void io_map(address_map &map) ATTR_COLD;
	void io_wait();

	uint8_t scc_r(offs_t offset);
	void scc_w(offs_t offset, uint8_t data);
	uint8_t control_r();
	void control_w(uint8_t data);
	uint8_t status_r();
	void status_w(uint8_t data);

	void scc_int_w(int state);
	void scc_wreq_w(int state);
	void update_irq();
	void update_drq();
	void set_drq(int state);

	required_device<z80scc_device> m_scc;
	required_device<rmnimbus_znet_device> m_znet;
	required_ioport m_config;

	device_execute_interface *m_cpu;  // for the IOCHRDY wait states
	bool m_installed;
	unsigned m_irq;         // ISA IRQ number
	unsigned m_dma;         // ISA DMA channel

	uint8_t m_control;      // base+0
	uint8_t m_aux;          // last value written to base+1
	int m_scc_int;          // SCC /INT asserted
	int m_scc_req;          // SCC /W//REQ (channel A) asserted
	int m_drq;              // DRQ level presented to the bus
	int m_eop;              // ISA terminal count

	// 16-bit DMA packing
	bool m_busy;            // inside update_drq
	bool m_have_lo;         // receive: low byte already taken from the SCC
	uint8_t m_lo;
	bool m_have_hi;         // transmit: high byte waiting for the SCC
	uint8_t m_hi;

	uint8_t m_scc_ptr;      // channel A register pointer, as the card sees it
	uint8_t m_scc_wr1;      // channel A WR1
};

DECLARE_DEVICE_TYPE(ISA16_RM_ZNET, isa16_rm_znet_device)

#endif // MAME_RM_RMZNET_ISA_H
