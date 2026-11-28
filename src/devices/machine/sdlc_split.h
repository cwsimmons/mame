// license:BSD-3-Clause
// copyright-holders:Chris Simmons

/*
 * A split SDLC link with local acknowledgement, for the IBM 5080 Attachment Adapter <-> 5085 link.
 *
 * The adapter (primary) expects every polled frame to be answered within about 2 ms, which two
 * free-running emulators connected by a socket cannot meet. Instead each end of the link talks to a
 * local stand-in for the far station, in its own emulated time, and the two stand-ins exchange
 * messages (in the style of IBM's DLSw):
 *
 *   sdlc_station_stand_in   at the primary's end (RT PC), stands in for the secondary stations
 *   sdlc_primary_stand_in   at a secondary's end (5085), stands in for the primary
 *
 * The primary's frames are forwarded in order. When a polled frame (P bit) is addressed to a
 * station known to be present, the primary's end holds its emulation (blocks) until the far end has
 * sent the frame to the real station and collected the response, then replays that response with
 * the delay the station took in its own emulated time (capped well inside the primary's timeout).
 * Polls with an unnumbered information frame (UI+P, the 5085 status poll) are answered at once from
 * the last response the station gave to the same frame; the poll is still forwarded so the far end
 * refreshes the answer. Everything else is forwarded without waiting. Between holds the two
 * emulators run freely.
 *
 * Messages are framed with 0x7e flags and 0x7d escapes (next byte xor 0x20); the first byte is the
 * type, multi-byte numbers are big-endian:
 *   01 FORWARD  flags, frame        primary -> secondary end; flags 01 = held (answer with RESPONSE*
 *                                   then DONE), 02 = may be dropped when more frames are queued
 *   02 RESPONSE delay(u32 ns), frame  a frame the station sent in answer; delay from the end of the
 *                                   previous frame on the line to the start of this one
 *   03 DONE                         the held exchange is complete (no RESPONSE = no answer)
 *   04 ANSWER   delay(u32 ns), request length, request, response
 *                                   the station's latest answer to an unheld UI poll
 *   05 PRESENT  address             a station answered an unheld poll
 * Frames are the address, control and information fields (no flags or FCS).
 */

#ifndef MAME_MACHINE_SDLC_SPLIT_H
#define MAME_MACHINE_SDLC_SPLIT_H

#pragma once

#include "imagedev/bitbngr.h"

#include <algorithm>
#include <chrono>
#include <deque>
#include <functional>
#include <map>
#include <thread>
#include <vector>

class sdlc_split_port
{
public:
	enum msg_type : u8 { FORWARD = 1, RESPONSE = 2, DONE = 3, ANSWER = 4, PRESENT = 5 };
	enum forward_flags : u8 { HELD = 1, DROPPABLE = 2 };

	sdlc_split_port(bitbanger_device &link) : m_link(link) { }

	bool connected() const { return m_link.exists(); }
	void reset() { m_rx.clear(); m_escape = false; m_tx.clear(); }

	// queue a message (sent by flush)
	void send(u8 type, std::initializer_list<std::pair<u8 const *, size_t>> parts)
	{
		m_tx.push_back(0x7e);
		put(type);
		for (auto const &p : parts)
			for (size_t i = 0; i < p.second; i++)
				put(p.first[i]);
		m_tx.push_back(0x7e);
	}

	void flush()
	{
		if (!m_tx.empty() && m_link.exists())
			m_link.fwrite(m_tx.data(), u32(m_tx.size()));
		m_tx.clear();
	}

	// read what has arrived; calls handler(type, data, length) for each complete message
	template <typename T> bool receive(T &&handler)
	{
		if (!m_link.exists())
			return false;

		u8 buffer[1024];
		u32 const length = m_link.input(buffer, sizeof(buffer));
		for (u32 i = 0; i < length; i++)
		{
			u8 const data = buffer[i];
			if (data == 0x7e)
			{
				if (!m_rx.empty())
					handler(m_rx[0], m_rx.data() + 1, m_rx.size() - 1);
				m_rx.clear();
				m_escape = false;
			}
			else if (data == 0x7d)
				m_escape = true;
			else
			{
				m_rx.push_back(m_escape ? (data ^ 0x20) : data);
				m_escape = false;
			}
		}
		return length != 0;
	}

	static void put32(std::vector<u8> &v, u32 n) { for (int i = 24; i >= 0; i -= 8) v.push_back(u8(n >> i)); }
	static u32 get32(u8 const *p) { return (u32(p[0]) << 24) | (u32(p[1]) << 16) | (u32(p[2]) << 8) | p[3]; }

private:
	void put(u8 data)
	{
		if (data == 0x7e || data == 0x7d)
		{
			m_tx.push_back(0x7d);
			m_tx.push_back(data ^ 0x20);
		}
		else
			m_tx.push_back(data);
	}

	bitbanger_device &m_link;
	std::vector<u8> m_rx;
	bool m_escape = false;
	std::vector<u8> m_tx;
};

// frame helpers
namespace sdlc_frame {
	inline bool poll(std::vector<u8> const &f) { return f.size() >= 2 && BIT(f[1], 4); }
	inline bool ui(std::vector<u8> const &f) { return f.size() >= 2 && (f[1] & 0xef) == 0x03; }
}

// At the primary's end: stands in for the far secondary stations.
class sdlc_station_stand_in
{
public:
	using deliver_func = std::function<void (std::vector<u8> const &)>;
	using log_func = std::function<void (std::string const &)>;

	// longest reply delay replayed to the primary (its response timeout is about 2 ms)
	static constexpr u64 MAX_DELAY = 1'000'000;
	// a held exchange that gets no reply from the far end in this long (wall time) is abandoned
	static constexpr auto HOLD_LIMIT = std::chrono::seconds(5);

	sdlc_station_stand_in(bitbanger_device &link, running_machine &machine, deliver_func deliver, log_func log)
		: m_port(link), m_machine(machine), m_deliver(std::move(deliver)), m_log(std::move(log)) { }

	void set_char_time(attotime t) { m_char = u64(t.as_ticks(1'000'000'000)); }

	void reset()
	{
		m_port.reset();
		m_pending.clear();
		std::fill(std::begin(m_present), std::end(m_present), false);
		std::fill(std::begin(m_misses), std::end(m_misses), 0);
		m_answers.clear();
	}

	// a frame transmitted by the primary (at its closing flag)
	void tx_frame(std::vector<u8> const &frame)
	{
		if (frame.size() < 2 || !m_port.connected())
			return;

		u8 const address = frame[0];
		u64 const now = now_ns();

		if (sdlc_frame::poll(frame) && address != 0xff && m_present[address])
		{
			if (sdlc_frame::ui(frame))
			{
				auto const answer = m_answers.find(frame);
				if (answer != m_answers.end())
				{
					// answer from the last known reply, and let the far end refresh it
					schedule(now, { { answer->second.first, answer->second.second } });
					forward(frame, sdlc_split_port::DROPPABLE);
					m_port.flush();
					return;
				}
			}

			hold(frame, now);
			return;
		}

		forward(frame, sdlc_frame::poll(frame) ? sdlc_split_port::DROPPABLE : 0);
		m_port.flush();
	}

	// called often (every 25 us): delivers replies that are due and takes in unsolicited messages
	void poll()
	{
		if (!m_port.connected())
			return;

		while (m_port.receive([this] (u8 type, u8 const *data, size_t length) { message(type, data, length, nullptr); })) { }

		u64 const now = now_ns();
		while (!m_pending.empty() && m_pending.front().at <= now)
		{
			m_deliver(m_pending.front().frame);
			m_pending.pop_front();
		}
	}

private:
	struct pending { u64 at; std::vector<u8> frame; };
	using reply = std::vector<std::pair<u32, std::vector<u8>>>;

	u64 now_ns() const { return m_machine.time().as_ticks(1'000'000'000); }

	void forward(std::vector<u8> const &frame, u8 flags)
	{
		m_port.send(sdlc_split_port::FORWARD, { { &flags, 1 }, { frame.data(), frame.size() } });
	}

	void message(u8 type, u8 const *data, size_t length, reply *held)
	{
		switch (type)
		{
		case sdlc_split_port::RESPONSE:
			if (held && length >= 6)
				held->emplace_back(sdlc_split_port::get32(data), std::vector<u8>(data + 4, data + length));
			break;

		case sdlc_split_port::DONE:
			m_done = true;
			break;

		case sdlc_split_port::ANSWER:
			if (length >= 5 && length >= 5 + size_t(data[4]))
			{
				std::vector<u8> request(data + 5, data + 5 + data[4]);
				std::vector<u8> response(data + 5 + data[4], data + length);
				if (request.size() >= 2 && response.size() >= 2)
				{
					m_present[request[0]] = true;
					m_answers[request] = { sdlc_split_port::get32(data), response };
				}
			}
			break;

		case sdlc_split_port::PRESENT:
			if (length >= 1 && !m_present[data[0]])
			{
				m_present[data[0]] = true;
				m_misses[data[0]] = 0;
				m_log(util::string_format("station %02x present\n", data[0]));
			}
			break;
		}
	}

	// forward a polled frame and wait (holding the emulation) for the far station's reply
	void hold(std::vector<u8> const &frame, u64 now)
	{
		forward(frame, sdlc_split_port::HELD);
		m_port.flush();

		reply r;
		m_done = false;
		auto const start = std::chrono::steady_clock::now();
		while (!m_done && m_port.connected())
		{
			if (!m_port.receive([this, &r] (u8 type, u8 const *data, size_t length) { message(type, data, length, &r); }))
			{
				if (std::chrono::steady_clock::now() - start > HOLD_LIMIT)
				{
					m_log(util::string_format("no reply from the far end for station %02x\n", frame[0]));
					break;
				}
				std::this_thread::yield();
			}
		}

		u8 const address = frame[0];
		if (!r.empty())
		{
			m_misses[address] = 0;
			if (sdlc_frame::ui(frame))
				m_answers[frame] = r.front();
			schedule(now, r);
		}
		else if (++m_misses[address] >= 3)
		{
			m_present[address] = false;
			m_answers.clear();
			m_log(util::string_format("station %02x absent\n", address));
		}
	}

	// replay a reply: each frame starts its delay after the previous one ended
	void schedule(u64 now, reply const &r)
	{
		u64 end = now;
		for (auto const &[delay, frame] : r)
		{
			u64 const start = end + std::min<u64>(delay, MAX_DELAY);
			// rx_frame() starts the frame one character after it is called
			u64 const at = std::max(now, start > m_char ? start - m_char : 0);
			m_pending.push_back(pending{ at, frame });
			end = start + (frame.size() + 2) * m_char;
		}
	}

	sdlc_split_port m_port;
	running_machine &m_machine;
	deliver_func m_deliver;
	log_func m_log;
	u64 m_char = 8'000;
	std::deque<pending> m_pending;
	bool m_present[256] = { };
	u8 m_misses[256] = { };
	std::map<std::vector<u8>, std::pair<u32, std::vector<u8>>> m_answers;
	bool m_done = false;
};

// At a secondary's end: stands in for the primary, sending it the forwarded frames.
class sdlc_primary_stand_in
{
public:
	using deliver_func = std::function<void (std::vector<u8> const &)>;
	using log_func = std::function<void (std::string const &)>;

	// how long to wait for the station's final frame (emulated time)
	static constexpr u64 REPLY_LIMIT = 20'000'000;

	sdlc_primary_stand_in(bitbanger_device &link, running_machine &machine, deliver_func deliver, log_func log)
		: m_port(link), m_machine(machine), m_deliver(std::move(deliver)), m_log(std::move(log)) { }

	void set_char_time(attotime t) { m_char = u64(t.as_ticks(1'000'000'000)); }

	void reset()
	{
		m_port.reset();
		m_queue.clear();
		m_state = IDLE;
		m_replies.clear();
		m_sent.clear();
		m_status_poll.clear();
	}

	// a frame transmitted by the station (at its closing flag)
	void tx_frame(std::vector<u8> const &frame)
	{
		if (frame.size() < 2)
			return;

		if (m_state == IDLE)
			return; // unsolicited

		m_replies.emplace_back(now_ns(), frame);
		if (BIT(frame[1], 4))
			finish();
	}

	// called often (every 25 us)
	void poll()
	{
		if (!m_port.connected())
			return;

		while (m_port.receive(
				[this] (u8 type, u8 const *data, size_t length)
				{
					if (type == sdlc_split_port::FORWARD && length >= 3)
						m_queue.push_back(entry{ data[0], std::vector<u8>(data + 1, data + length) });
				})) { }

		u64 const now = now_ns();
		if (m_state == SENDING && now >= m_line_end)
		{
			if (sdlc_frame::poll(m_current.frame))
			{
				m_state = WAITING;
				m_deadline = m_line_end + REPLY_LIMIT;
			}
			else
				m_state = IDLE;
		}
		if (m_state == WAITING && now >= m_deadline)
			finish();

		if (m_state == IDLE)
			next(now);

		m_port.flush();
	}

private:
	enum state { IDLE, SENDING, WAITING };
	struct entry { u8 flags; std::vector<u8> frame; };

	u64 now_ns() const { return m_machine.time().as_ticks(1'000'000'000); }

	void next(u64 now)
	{
		// polls that need no answer may be skipped when there is a backlog
		while (m_queue.size() > 1 && (m_queue.front().flags & sdlc_split_port::DROPPABLE))
			m_queue.pop_front();
		if (m_queue.empty())
			return;

		m_current = std::move(m_queue.front());
		m_queue.pop_front();
		if (sdlc_frame::ui(m_current.frame) && sdlc_frame::poll(m_current.frame))
			m_status_poll = m_current.frame;

		m_replies.clear();
		m_deliver(m_current.frame);
		// rx_frame() delivers the closing flag after the frame, two fcs characters and one character of delay
		m_line_end = now + (m_current.frame.size() + 3) * m_char;
		m_state = SENDING;
	}

	void finish()
	{
		u8 const address = m_current.frame[0];

		// delays from the end of the previous frame on the line to the start of each reply frame
		std::vector<std::pair<u32, std::vector<u8> const *>> delays;
		u64 end = m_line_end;
		for (auto const &[at, frame] : m_replies)
		{
			u64 const start = at - std::min<u64>(at, (frame.size() + 2) * m_char);
			delays.emplace_back(u32(std::min<u64>(start > end ? start - end : 0, 0xffff'ffff)), &frame);
			end = at;
		}

		if (m_current.flags & sdlc_split_port::HELD)
		{
			for (auto const &[delay, frame] : delays)
			{
				std::vector<u8> d;
				sdlc_split_port::put32(d, delay);
				m_port.send(sdlc_split_port::RESPONSE, { { d.data(), d.size() }, { frame->data(), frame->size() } });
			}
			m_port.send(sdlc_split_port::DONE, { });

			// refresh the status answer straight after a command
			if (!m_status_poll.empty() && m_status_poll[0] == address)
				m_queue.push_front(entry{ 0, m_status_poll });
		}
		else if (!delays.empty())
		{
			if (sdlc_frame::ui(m_current.frame))
			{
				auto &sent = m_sent[m_current.frame];
				if (sent != *delays.front().second)
				{
					sent = *delays.front().second;
					std::vector<u8> d;
					sdlc_split_port::put32(d, delays.front().first);
					d.push_back(u8(m_current.frame.size()));
					m_port.send(sdlc_split_port::ANSWER, { { d.data(), d.size() }, { m_current.frame.data(), m_current.frame.size() }, { sent.data(), sent.size() } });
				}
			}
			else
				m_port.send(sdlc_split_port::PRESENT, { { &address, 1 } });
		}

		m_replies.clear();
		m_state = IDLE;
		m_port.flush();
	}

	sdlc_split_port m_port;
	running_machine &m_machine;
	deliver_func m_deliver;
	log_func m_log;
	u64 m_char = 8'000;
	std::deque<entry> m_queue;
	state m_state = IDLE;
	entry m_current;
	u64 m_line_end = 0;
	u64 m_deadline = 0;
	std::vector<std::pair<u64, std::vector<u8>>> m_replies;
	std::map<std::vector<u8>, std::vector<u8>> m_sent;
	std::vector<u8> m_status_poll;
};

#endif // MAME_MACHINE_SDLC_SPLIT_H
