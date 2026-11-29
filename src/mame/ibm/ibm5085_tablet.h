// license:BSD-3-Clause
// copyright-holders:Chris Simmons

#ifndef MAME_IBM_IBM5085_TABLET_H
#define MAME_IBM_IBM5085_TABLET_H

#pragma once

#include "bus/rs232/rs232.h"

class ibm5083_tablet_device : public buffered_rs232_device<64>
{
public:
	ibm5083_tablet_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);

	// the answer to 06 (read configuration)
	u8 device_id() const { return m_config->read(); }

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void received_byte(u8 data) override;   // a command from the 5085

private:
	TIMER_CALLBACK_MEMBER(sample);
	void send_report();
	void set_sample_rate();
	void update_position();

	required_ioport m_config;
	required_ioport m_x;
	required_ioport m_y;
	required_ioport m_buttons;
	emu_timer *m_sample_timer;

	bool m_loopback;
	u8 m_command;       // a two-byte setting waiting for its argument
	bool m_enabled;     // 08 enable / 09 disable
	bool m_stream;      // 8D 00 stream mode, 8D 03 remote mode
	u8 m_param[16];     // the arguments of settings 80-8F
	u32 m_last;         // the last report's position and buttons, to send only changes
	int m_pos[2];       // the cursor position on the tablet
};

DECLARE_DEVICE_TYPE(IBM5083_TABLET, ibm5083_tablet_device)

#endif // MAME_IBM_IBM5085_TABLET_H
