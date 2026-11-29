// license:BSD-3-Clause
// copyright-holders:Christopher Simmons

#ifndef MAME_IBM_IBM5085_GP_H
#define MAME_IBM_IBM5085_GP_H

#pragma once

#include "ibm5085_dp.h"

#include "screen.h"

// IBM 5085 display adapter (vector to raster graphics processor). Almost nothing is known about
// this hardware yet; this device models only what the microcode's display tests have shown.
class ibm5085_gp_device : public device_t
{
public:
	ibm5085_gp_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

	auto irq3_callback() { return m_irq3_cb.bind(); }
	auto bus_read() { return m_bus_r.bind(); }      // host memory, word offsets
	auto bus_write() { return m_bus_w.bind(); }

	void f0_map(address_map &map) ATTR_COLD;   // F00000-F7FFFF window (gaps bus error)
	void fce_map(address_map &map) ATTR_COLD;  // FCE000-FCEFFF registers (gaps bus error)

	// control store F00000-F13FFF, only reachable while the display processor is stopped
	bool cs_accessible() const { return !m_running; }
	void stop() { select_bank(m_bank); }  // F14000 write while running (bus error while stopped)
	u16 cs_r(offs_t offset, u16 mem_mask);
	void cs_w(offs_t offset, u16 data, u16 mem_mask);
	// $F10016-$F10021 while the display processor runs: the VC's backplane latches (tablet cursor)
	void backplane_w(offs_t offset, u16 data);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

private:
	void select_bank(u8 bank);
	void start_w(u8 data);
	void doorbell_w(u8 data);
	TIMER_CALLBACK_MEMBER(respond);

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);

	required_device<ibm5085_dp_device> m_dp;
	required_device<screen_device> m_screen;
	required_ioport m_config;

	devcb_write_line m_irq3_cb;
	devcb_read16 m_bus_r;
	devcb_write16 m_bus_w;

	emu_timer *m_timer = nullptr;

	std::unique_ptr<u16[]> m_list;  // F00000-F0FFFF, two banks of 32K words
	std::unique_ptr<u8[]> m_byte;   // F10000-F13FFF, two banks of 8K bytes (low byte lane)
	u8 m_bank = 0;                  // selected by writes to F1C000 (0) and F1E000 (1)
	bool m_running = false;         // started by F18000, stopped by a bank select
	u8 m_doorbell = 1;              // FCE01C D0, 0 rings
	u16 m_command = 0;
	u8 m_pulses = 0;                // remaining interrupts of the $104 timing test
	bool m_hle = false;             // high level model instead of running the microcode
};

DECLARE_DEVICE_TYPE(IBM5085_GP, ibm5085_gp_device)

#endif // MAME_IBM_IBM5085_GP_H
