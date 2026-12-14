// license:BSD-3-Clause
// copyright-holders:Peter Hicks
/*
    RM Nimbus Znet transceiver
*/

#include "emu.h"
#include "rmnimbus_znet.h"

#define LOG_FRAMES  (1U << 1)
#define LOG_LINES   (1U << 2)

//#define VERBOSE (LOG_GENERAL | LOG_FRAMES | LOG_LINES)
#include "logmacro.h"

#define LOGFRAMES(...) LOGMASKED(LOG_FRAMES, __VA_ARGS__)
#define LOGLINES(...)  LOGMASKED(LOG_LINES, __VA_ARGS__)


DEFINE_DEVICE_TYPE(RMNIMBUS_ZNET, rmnimbus_znet_device, "rmnimbus_znet", "RM Nimbus Znet transceiver")


namespace {
	constexpr unsigned LEAD_FLAGS = 4; // flags sent before each received frame
	constexpr unsigned TRAIL_FLAGS = 2; // flags sent after it
	constexpr unsigned FRAME_GAP = 1000; // idle bit times between received frames
	constexpr size_t MAX_FRAME = 4096;
	constexpr size_t MAX_QUEUE = 64;
	constexpr unsigned RETRY_TICKS = 1000; // poll ticks (1 ms) between connection attempts
}


rmnimbus_znet_device::rmnimbus_znet_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: device_t(mconfig, RMNIMBUS_ZNET, tag, owner, clock)
	, device_image_interface(mconfig, *this)
	, device_sdlc_consumer_interface(mconfig, *this)
	, m_retry(0)
	, m_clock_cb(*this)
	, m_rxd_cb(*this)
	, m_cts_cb(*this)
	, m_dcd_cb(*this)
	, m_active_cb(*this)
	, m_clock_timer(nullptr)
	, m_poll_timer(nullptr)
	, m_nrzi(false)
	, m_tx_level(1)
	, m_rx_level(1)
	, m_active(false)
	, m_clk(0)
	, m_txd(1)
	, m_rts(1)
	, m_cts(1)
	, m_tx_in_frame(false)
	, m_tx_byte(0)
	, m_tx_bits(0)
	, m_rx_pos(0)
	, m_rx_busy(false)
	, m_rx_gap(0)
	, m_ones(0)
	, m_in_need(0)
	, m_in_len{0, 0}
	, m_in_len_count(0)
{
}

void rmnimbus_znet_device::device_start()
{
	m_clock_timer = timer_alloc(FUNC(rmnimbus_znet_device::clock_tick), this);
	m_poll_timer = timer_alloc(FUNC(rmnimbus_znet_device::poll_hub), this);

	// The frame queues are not saved: a state load drops frames in flight,
	// which the Znet software recovers from with its retries.
	save_item(NAME(m_tx_level));
	save_item(NAME(m_rx_level));
	save_item(NAME(m_active));
	save_item(NAME(m_clk));
	save_item(NAME(m_txd));
	save_item(NAME(m_rts));
	save_item(NAME(m_cts));
}

void rmnimbus_znet_device::device_reset()
{
	m_tx_in_frame = false;
	m_tx_frame.clear();
	m_tx_bits = 0;

	m_rx_queue.clear();
	m_rx_bits.clear();
	m_rx_pos = 0;
	m_rx_busy = false;
	m_rx_gap = 0;

	m_in_need = 0;
	m_in_len_count = 0;
	m_in_frame.clear();

	rx_reset();

	m_cts = 1;
	m_cts_cb(1);
	m_dcd_cb(1);
	rxd_out(1);

	// connections to the hub will survive a reset
	m_active = false;
	m_clock_timer->adjust(attotime::never);
	m_poll_timer->adjust(attotime::zero, 0, attotime::from_msec(1));
}


//-------------------------------------------------
//  Start Znet
//-------------------------------------------------

std::pair<std::error_condition, std::string> rmnimbus_znet_device::call_load()
{
	std::string const address(filename());
	if (address.compare(0, 7, "socket.") != 0)
		return std::make_pair(image_error::INVALIDIMAGE,
		                      std::string("Specify the hub address as host:port, e.g. 127.0.0.1:2323"));

	hub_disconnect(nullptr);
	m_address = address;
	m_retry = 0;
	hub_connect();
	return std::make_pair(std::error_condition(), std::string());
}

void rmnimbus_znet_device::call_unload()
{
	hub_disconnect("Hub address removed");
	m_address.clear();
}


//-------------------------------------------------
//  Connect to the hub
//-------------------------------------------------

void rmnimbus_znet_device::hub_connect()
{
	if (m_socket || m_address.empty())
		return;

	std::uint64_t size;
	std::error_condition const err = osd_file::open(m_address, OPEN_FLAG_READ | OPEN_FLAG_WRITE, m_socket, size);
	if (err)
	{
		if (!m_retry)
			LOG("Failed to connect to hub %s (%s) - retrying in %d\n", m_address, err.message(), RETRY_TICKS);
		m_socket.reset();
		m_retry = RETRY_TICKS;
		return;
	}

	LOG("Connected to hub at %s\n", m_address);
	osd_printf_info("Znet: connected to hub %s\n", m_address);
	m_in_need = 0;
	m_in_len_count = 0;
	m_in_frame.clear();
}

//-------------------------------------------------
//  Handle disconnects from the hub
//-------------------------------------------------

void rmnimbus_znet_device::hub_disconnect(const char *reason)
{
	if (!m_socket)
		return;

	m_socket.reset();
	if (reason)
		osd_printf_info("Znet: disconnected from hub %s (%s)\n", m_address, reason);
	m_retry = RETRY_TICKS;
}

void rmnimbus_znet_device::hub_output(const uint8_t *data, uint32_t length)
{
	while (m_socket && length)
	{
		std::uint32_t actual = 0;
		std::error_condition const err = m_socket->write(data, 0, length, actual);
		if (err)
		{
			hub_disconnect(err.message().c_str());
			return;
		}
		data += actual;
		length -= actual;
	}
}


//-------------------------------------------------
//  Manage the hub connection state
//-------------------------------------------------

void rmnimbus_znet_device::set_active(bool active)
{
	if (active == m_active)
		return;

	m_active = active;
	LOG("Transceiver %s\n", active ? "active" : "inactive");

	if (active)
	{
		// two timer ticks per bit: rising and falling clock edges
		const attotime half = attotime::from_hz(clock() * 2);
		m_clock_timer->adjust(half, 0, half);
	}
	else
	{
		m_clock_timer->adjust(attotime::never);
		m_rx_queue.clear();
		m_rx_bits.clear();
		m_rx_busy = false;
		m_dcd_cb(1);
		rxd_out(1);
	}

	m_active_cb(active ? 1 : 0);
	update_cts();
}

TIMER_CALLBACK_MEMBER(rmnimbus_znet_device::poll_hub)
{
	if (!m_socket && !m_address.empty())
	{
		if (m_retry)
			m_retry--;
		else
			hub_connect();
	}

	while (m_socket)
	{
		uint8_t buffer[512];
		std::uint32_t count = 0;
		std::error_condition const err = m_socket->read(buffer, 0, sizeof(buffer), count);
		if (err == std::errc::operation_would_block)
			break; // no data waiting
		if (err)
			hub_disconnect(err.message().c_str());
		else if (!count)
			hub_disconnect("Hub closed the connection");
		else
			hub_input(buffer, count);
	}

	set_active(bool(m_socket));
}

void rmnimbus_znet_device::hub_input(const uint8_t *data, uint32_t length)
{
	for (uint32_t i = 0; i < length; i++)
	{
		if (m_in_need == 0)
		{
			// collecting the 2-byte length
			m_in_len[m_in_len_count++] = data[i];
			if (m_in_len_count == 2)
			{
				m_in_len_count = 0;
				m_in_need = (m_in_len[0] << 8) | m_in_len[1];
				m_in_frame.clear();
				if (m_in_need > MAX_FRAME)
				{
					logerror("Hub sent a frame of %u bytes, exceeding %u maximum - resynchronising\n", m_in_need,
					         MAX_FRAME);
					m_in_need = 0;
				}
			}
		}
		else
		{
			m_in_frame.push_back(data[i]);
			if (--m_in_need == 0)
			{
				LOGFRAMES("%u byte frame from hub, to station %02X\n", unsigned(m_in_frame.size()),
				          m_in_frame.empty() ? 0 : m_in_frame[0]);
				if (m_rx_queue.size() < MAX_QUEUE)
					m_rx_queue.push_back(std::move(m_in_frame));
				else
					logerror("Receive queue full, frame dropped\n");
				m_in_frame.clear();
			}
		}
	}
}


//-------------------------------------------------
//  Ready-to-Send (RTS) control
//-------------------------------------------------

void rmnimbus_znet_device::rts_w(int state)
{
	m_rts = state ? 1 : 0;
	LOGLINES("RTS %s\n", m_rts ? "released" : "asserted");
	update_cts();
}

void rmnimbus_znet_device::update_cts()
{
	// Grant the request unless a received frame is in the process of being delivered
	const int cts = (m_active && !m_rts && !m_rx_busy) ? 0 : 1;
	if (cts != m_cts)
	{
		m_cts = cts;
		LOGLINES("CTS %s\n", cts ? "released" : "asserted");
		m_cts_cb(cts);
	}
}


//-------------------------------------------------
//  bit clock
//-------------------------------------------------

TIMER_CALLBACK_MEMBER(rmnimbus_znet_device::clock_tick)
{
	m_clk ^= 1;

	if (m_clk)
	{
		// rising edge: the SIO samples RxD, and TxD is stable
		int bit = m_txd;
		if (m_nrzi)
		{
			// NRZI encoding - no transition is a logic 1, a transition is a logic 0
			bit = (m_txd == m_tx_level) ? 1 : 0;
			m_tx_level = m_txd;
		}
		rx_bit(bit);
		m_clock_cb(1);
		return;
	}

	// falling edge: the SIO shifts out TxD; present the next RxD bit
	if (m_rx_busy)
	{
		if (m_rx_pos < m_rx_bits.size())
		{
			rxd_out(m_rx_bits[m_rx_pos++]);
		}
		else
		{
			// frame delivered: drop carrier and leave a gap
			m_rx_busy = false;
			m_rx_bits.clear();
			m_rx_gap = FRAME_GAP;
			rxd_out(1);
			m_dcd_cb(1);
			LOGLINES("DCD released\n");
			update_cts();
		}
	}
	else if (m_rx_gap)
	{
		m_rx_gap--;
	}
	else if (!m_rx_queue.empty() && m_rts && !m_tx_in_frame)
	{
		start_receive();
	}

	m_clock_cb(0);
}


void rmnimbus_znet_device::rxd_out(int bit)
{
	if (m_nrzi)
	{
		// NRZI: a zero is sent as a transition, so an idle line (all ones) holds its level
		if (!bit)
			m_rx_level ^= 1;
		m_rxd_cb(m_rx_level);
	}
	else
	{
		m_rxd_cb(bit);
	}
}


//-------------------------------------------------
//  receive side: build the SDLC bit stream
//-------------------------------------------------

void rmnimbus_znet_device::queue_bits(uint8_t data, bool stuff)
{
	for (int bit = 0; bit < 8; bit++)
	{
		const uint8_t b = BIT(data, bit); // least significant bit first
		m_rx_bits.push_back(b);
		if (!stuff)
			continue;
		if (b)
		{
			if (++m_ones == 5)
			{
				m_rx_bits.push_back(0);
				m_ones = 0;
			}
		}
		else
		{
			m_ones = 0;
		}
	}
}

void rmnimbus_znet_device::start_receive()
{
	std::vector<uint8_t> frame = std::move(m_rx_queue.front());
	m_rx_queue.pop_front();
	if (frame.empty())
		return;

	m_rx_bits.clear();
	m_rx_pos = 0;
	m_ones = 0;

	for (unsigned i = 0; i < LEAD_FLAGS; i++)
		queue_bits(0x7e, false);
	for (uint8_t b: frame)
		queue_bits(b, true);
	for (unsigned i = 0; i < TRAIL_FLAGS + 1; i++)
		queue_bits(0x7e, false);

	m_rx_busy = true;
	update_cts();
	m_dcd_cb(0);
	LOGLINES("DCD asserted, delivering %u-byte frame\n", unsigned(frame.size()));
	rxd_out(m_rx_bits[m_rx_pos++]);
}


//-------------------------------------------------
//  transmit side: frames decoded from the SIO
//-------------------------------------------------

void rmnimbus_znet_device::frame_start()
{
	m_tx_in_frame = true;
	m_tx_frame.clear();
	m_tx_byte = 0;
	m_tx_bits = 0;
}

void rmnimbus_znet_device::data_bit(bool value)
{
	if (!m_tx_in_frame)
		return;

	m_tx_byte = (m_tx_byte >> 1) | (value ? 0x80 : 0x00);
	if (++m_tx_bits == 8)
	{
		if (m_tx_frame.size() < MAX_FRAME)
			m_tx_frame.push_back(m_tx_byte);
		m_tx_bits = 0;
		m_tx_byte = 0;
	}
}

void rmnimbus_znet_device::frame_end()
{
	m_tx_in_frame = false;

	// back-to-back flags produce empty frames; ignore them
	if (m_tx_frame.size() < 3)
		return;

	if (m_tx_bits)
		logerror("Transmitted frame has %u residual bits, sending whole bytes only\n", m_tx_bits);

	const bool fcs_good = is_frame_check_good();
	LOGFRAMES("Frame to hub, %u bytes, to station %02X, FCS %s\n", unsigned(m_tx_frame.size()), m_tx_frame[0],
	          fcs_good ? "good" : "BAD");
	if (!fcs_good)
		logerror("Transmitted frame has a bad FCS, sending it anyway\n");

	if (!m_active)
		return;

	const uint16_t len = uint16_t(m_tx_frame.size());
	const uint8_t header[2] = {uint8_t(len >> 8), uint8_t(len)};
	hub_output(header, 2);
	hub_output(m_tx_frame.data(), len);
	m_tx_frame.clear();
}

void rmnimbus_znet_device::frame_abort()
{
	LOGFRAMES("Transmitted frame aborted\n");
	m_tx_in_frame = false;
	m_tx_frame.clear();
}
