// license:BSD-3-Clause
// copyright-holders:Chris Simmons

/*
 * SDLC frames over a bitbanger, for the IBM 5080 Attachment Adapter <-> 5085 link.
 *
 * Frames use asynchronous HDLC style framing: 0x7e flags, 0x7d escape (next byte xor 0x20), FCS
 * omitted. Both ends of the link are timing sensitive (the attachment adapter waits about 2 ms for a
 * response), which two free-running emulators cannot meet. So each end also sends its emulated time
 * as a token, 0x7d 0x7e followed by 8 escaped bytes (big-endian nanoseconds); 0x7d 0x7e never occurs
 * in a framed byte stream. Once a token arrives, the receiver locks to the sender: it stalls whenever
 * it gets more than QUANTUM ahead of the peer's time (taken relative to when the first token arrived).
 * Run both emulators unthrottled; the slower one sets the pace. A peer that stops sending tokens for
 * a second (paused, closed) releases the lock until its tokens resume.
 *
 * Frames can also be streamed: stream_line() takes the transmitter's character events as they leave the
 * chip (the last two characters before the end are the FCS, held back and dropped), so the peer starts
 * receiving while the frame is still being sent, as on a real line. poll_stream() delivers received
 * characters one at a time, then the end of the frame (or 0x7d 0x00, an abort).
 */

#ifndef MAME_MACHINE_SDLC_LINK_H
#define MAME_MACHINE_SDLC_LINK_H

#pragma once

#include "imagedev/bitbngr.h"

#include <chrono>
#include <functional>
#include <thread>
#include <vector>

class sdlc_bitbanger_link
{
public:
	static constexpr u64 QUANTUM = 200'000; // ns of emulated time either end may run ahead

	sdlc_bitbanger_link(bitbanger_device &link) : m_link(link) { }

	void set_sync(bool sync) { m_sync = sync; if (!sync) m_locked = false; }

	// after a state load: drop the lock and hold the emulation at the next poll until the peer's time
	// tokens arrive (up to a minute), so two machines restored together resume in step
	void wait_peer() { m_locked = false; m_wait_peer = m_sync; m_frame.clear(); m_state = RX_DATA; m_tx_open = false; m_tx_held = 0; }
	bool locked() const { return m_locked; }

	void reset()
	{
		m_frame.clear();
		m_state = RX_DATA;
		m_locked = false;
		m_last_token = 0;
		m_tx_open = false;
		m_tx_held = 0;
	}

	// character events from the transmitter: 0x0xx data, 0x100 frame end, 0x200 abort
	void stream_line(u16 event)
	{
		if (!m_link.exists())
			return;

		if (event < 0x100)
		{
			if (m_tx_held == 2)
			{
				if (!m_tx_open)
				{
					m_link.output(0x7e);
					m_tx_open = true;
				}
				put(m_tx_hold[0]);
				m_tx_hold[0] = m_tx_hold[1];
				m_tx_hold[1] = u8(event);
			}
			else
				m_tx_hold[m_tx_held++] = u8(event);
		}
		else
		{
			// the held characters are the fcs
			if (m_tx_open)
			{
				if (event & 0x200)
				{
					m_link.output(0x7d);
					m_link.output(0x00);
				}
				else
					m_link.output(0x7e);
			}
			m_tx_open = false;
			m_tx_held = 0;
		}
	}

	void send_frame(std::vector<u8> const &frame)
	{
		if (!m_link.exists())
			return;

		m_link.output(0x7e);
		for (u8 const data : frame)
			put(data);
		m_link.output(0x7e);
	}

	// call often: delivers received frames to the callback, sends time tokens and stalls while ahead
	template <typename T> void poll(T &&deliver)
	{
		if (!m_link.exists())
			return;

		u64 const now = now_ns();
		if (m_sync && (now - m_last_token >= QUANTUM / 2 || now < m_last_token))
		{
			m_last_token = now;
			m_link.output(0x7d);
			m_link.output(0x7e);
			for (int i = 56; i >= 0; i -= 8)
				put(u8(now >> i));
		}

		receive(deliver);

		if (m_wait_peer)
		{
			auto const start = std::chrono::steady_clock::now();
			while (!m_locked && std::chrono::steady_clock::now() - start < std::chrono::seconds(60))
				if (!receive(deliver))
					std::this_thread::sleep_for(std::chrono::microseconds(50));
			m_wait_peer = false;
		}

		stall(deliver);
	}

	// as poll(), delivering characters as they arrive: byte(u8), end(), abort()
	template <typename B, typename E, typename A> void poll_stream(B &&byte, E &&end, A &&abort)
	{
		m_byte = byte;
		m_end = end;
		m_abort = abort;
		poll([] (u8 const *, u32) { });
		m_byte = nullptr;
		m_end = nullptr;
		m_abort = nullptr;
	}

private:
	template <typename T> void stall(T &&deliver)
	{
		u64 const now = now_ns();
		if (!m_locked || now <= m_peer + QUANTUM)
			return;

		// stall the emulation until the peer catches up
		auto const start = std::chrono::steady_clock::now();
		while (m_locked && now > m_peer + QUANTUM)
		{
			if (!receive(deliver))
			{
				if (std::chrono::steady_clock::now() - start > std::chrono::seconds(1))
					m_locked = false;
				else
					std::this_thread::sleep_for(std::chrono::microseconds(5));
			}
		}
	}

	enum rx_state : u8 { RX_DATA, RX_ESCAPE, RX_TOKEN, RX_TOKEN_ESCAPE };

	u64 now_ns() const { return m_link.machine().time().as_ticks(1'000'000'000); }

	void rx_char(u8 data)
	{
		m_frame.push_back(data);
		if (m_byte)
			m_byte(data);
	}

	void put(u8 data)
	{
		if (data == 0x7e || data == 0x7d)
		{
			m_link.output(0x7d);
			m_link.output(data ^ 0x20);
		}
		else
			m_link.output(data);
	}

	template <typename T> bool receive(T &&deliver)
	{
		u8 buffer[256];
		u32 const length = m_link.input(buffer, sizeof(buffer));
		for (u32 i = 0; i < length; i++)
		{
			u8 const data = buffer[i];
			switch (m_state)
			{
			case RX_DATA:
				if (data == 0x7e)
				{
					if (!m_frame.empty())
					{
						if (m_end)
							m_end();
						else
							deliver(m_frame.data(), u32(m_frame.size()));
					}
					m_frame.clear();
				}
				else if (data == 0x7d)
					m_state = RX_ESCAPE;
				else
					rx_char(data);
				break;

			case RX_ESCAPE:
				if (data == 0x7e)
				{
					m_token = 0;
					m_token_bytes = 0;
					m_state = RX_TOKEN;
				}
				else if (data == 0x00)
				{
					// abort
					if (!m_frame.empty() && m_abort)
						m_abort();
					m_frame.clear();
					m_state = RX_DATA;
				}
				else
				{
					rx_char(data ^ 0x20);
					m_state = RX_DATA;
				}
				break;

			case RX_TOKEN:
			case RX_TOKEN_ESCAPE:
				if (m_state == RX_TOKEN && data == 0x7d)
				{
					m_state = RX_TOKEN_ESCAPE;
					break;
				}
				m_token = (m_token << 8) | (m_state == RX_TOKEN_ESCAPE ? (data ^ 0x20) : data);
				m_state = RX_TOKEN;
				if (++m_token_bytes == 8)
				{
					m_state = RX_DATA;
					if (m_sync)
					{
						u64 const now = now_ns();
						if (!m_locked)
						{
							m_offset = now - m_token;
							m_locked = true;
						}
						m_peer = m_token + m_offset;
					}
				}
				break;
			}
		}
		return length != 0;
	}

	bitbanger_device &m_link;
	bool m_sync = true;

	std::function<void(u8)> m_byte;
	std::function<void()> m_end;
	std::function<void()> m_abort;
	bool m_wait_peer = false;
	bool m_tx_open = false;
	unsigned m_tx_held = 0;
	u8 m_tx_hold[2] = { 0, 0 };

	std::vector<u8> m_frame;
	rx_state m_state = RX_DATA;
	u64 m_token = 0;
	unsigned m_token_bytes = 0;

	bool m_locked = false;
	u64 m_offset = 0;           // our time minus the peer's at the first token (wraps, used modulo 2^64)
	u64 m_peer = 0;             // the peer's time on our time base
	u64 m_last_token = 0;
};

#endif // MAME_MACHINE_SDLC_LINK_H
