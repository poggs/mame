// license:BSD-3-Clause
// copyright-holders:Peter Hicks
/*
    RM Nimbus Znet transceiver

    Znet is a networking protocol developed by Zilog in the 1980s, and used
    by Research Machines for networking.

    A BIOS driver (ZEND) runs channel B of the Z80 SIO in SDLC mode and moves
    frames with DMA channel 0.

    This device implements the transceiver, decoding the frames that are
    transmitted by the SIO and sending them to a external relay hub over a TCP
    socket connection.  In reverse, frames form the hub are reassembled in to
    an SDLC bit-stream for the SIO.

    The relay hub is at https://github.com/poggs/mame-znet-hub and requires
    Python.

*/

#ifndef MAME_RM_RMNIMBUS_ZNET_H
#define MAME_RM_RMNIMBUS_ZNET_H

#pragma once

#include "machine/sdlc.h"

#include "osdfile.h"

#include <deque>
#include <string>
#include <vector>


class rmnimbus_znet_device : public device_t, public device_image_interface, public device_sdlc_consumer_interface
{
public:
	rmnimbus_znet_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock = 1'000'000);

	// outputs to the SIO (CTS, DCD active low)
	auto clock_callback() { return m_clock_cb.bind(); }
	auto rxd_callback() { return m_rxd_cb.bind(); }
	auto cts_callback() { return m_cts_cb.bind(); }
	auto dcd_callback() { return m_dcd_cb.bind(); }
	// goes high while connected to the hub
	auto active_callback() { return m_active_cb.bind(); }

	// NRZI line coding on TxD/RxD, used by the Znet ISA card's SCC
	void set_nrzi(bool nrzi) { m_nrzi = nrzi; }

	// inputs from the SIO
	void txd_w(int state) { m_txd = state ? 1 : 0; }

	void rts_w(int state);

	bool is_active() const { return m_active; }

	// device_image_interface
	virtual std::pair<std::error_condition, std::string> call_load() override;

	virtual void call_unload() override;

	virtual bool core_opens_image_file() const noexcept override { return false; }
	virtual bool is_readable() const noexcept override { return true; }
	virtual bool is_writeable() const noexcept override { return true; }
	virtual bool is_creatable() const noexcept override { return false; }
	virtual bool is_reset_on_load() const noexcept override { return false; }
	virtual const char *file_extensions() const noexcept override { return ""; }
	virtual const char *image_type_name() const noexcept override { return "znet"; }
	virtual const char *image_brief_type_name() const noexcept override { return "znet"; }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	// device_sdlc_consumer_interface
	virtual void frame_start() override;

	virtual void frame_end() override;

	virtual void frame_abort() override;

	virtual void data_bit(bool value) override;

	TIMER_CALLBACK_MEMBER(clock_tick);
	TIMER_CALLBACK_MEMBER(poll_hub);

	void set_active(bool active);

	void rxd_out(int bit);

	void update_cts();

	void start_receive();

	void queue_bits(uint8_t data, bool stuff);

	void hub_input(const uint8_t *data, uint32_t length);

	void hub_connect();

	void hub_disconnect(const char *reason);

	void hub_output(const uint8_t *data, uint32_t length);

	osd_file::ptr m_socket;
	std::string m_address; // Hub address in the format socket.<host>:<port>
	unsigned m_retry; // Number of ticks until attempting a reconnection

	devcb_write_line m_clock_cb;
	devcb_write_line m_rxd_cb;
	devcb_write_line m_cts_cb;
	devcb_write_line m_dcd_cb;
	devcb_write_line m_active_cb;

	emu_timer *m_clock_timer;
	emu_timer *m_poll_timer;

	bool m_nrzi;
	int m_tx_level; // last TxD level, for NRZI decoding
	int m_rx_level; // RxD line level, for NRZI encoding
	bool m_active;
	int m_clk;
	int m_txd;
	int m_rts; // pin level from SIO, low = asserted
	int m_cts; // pin level to SIO, low = asserted

	// transmit side: frames decoded from the SIO
	bool m_tx_in_frame;
	std::vector<uint8_t> m_tx_frame;
	uint8_t m_tx_byte;
	unsigned m_tx_bits;

	// receive side: frames from the hub turned into bits for the SIO
	std::deque<std::vector<uint8_t> > m_rx_queue;
	std::vector<uint8_t> m_rx_bits;
	size_t m_rx_pos;
	bool m_rx_busy; // carrier up, bit stream being sent
	unsigned m_rx_gap; // idle bit times left before the next frame
	unsigned m_ones; // consecutive ones for bit stuffing

	// Hub input parser
	std::vector<uint8_t> m_in_frame;
	unsigned m_in_need; // remaining bytes for the current frame
	uint8_t m_in_len[2];
	unsigned m_in_len_count;
};

DECLARE_DEVICE_TYPE(RMNIMBUS_ZNET, rmnimbus_znet_device)

#endif // MAME_RM_RMNIMBUS_ZNET_H
