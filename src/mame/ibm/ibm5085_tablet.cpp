// license:BSD-3-Clause
// copyright-holders:Chris Simmons

/*
 * IBM 5083 Tablet on a 5085 peripheral port (ports 2-4).
 *
 * No documentation of the 5083's own protocol has been found; this follows what the 5085 microcode does
 * with it, and the RT PC locator (Technical Reference 9-24), which uses the same command family.
 *
 * Each port is its own 8274 channel at 9600 bit/s, 8 data bits, odd parity, one stop bit.
 *
 * Commands (AP power-on tests $84/$85 at $54EE and the operational microcode's port command table):
 *   01  reset (no answer: test $8A reads the type straight after a reset)
 *   06  read configuration: one byte, the device type (SY66-0101-3 fig. 2-15: 04 = 5083-1 tablet,
 *       14 = 5083-12 tablet, 15 = 5083-11 CursorPad)
 *   08  enable, 09 disable
 *   0B  read one report
 *   0E  loopback: echo every byte until 0F or 01
 *   8x yy  settings: 8A = sampling rate (3C = 60/s), 8D = mode (00 stream, 03 remote); the microcode
 *       also sends 83, 86 and 89, whose meanings are unknown (PLACEHOLDER)
 *
 * Reports are six bytes. A byte with bit 0 set starts a report and the other bytes keep bit 0 clear; a
 * byte with bits 0 and 1 set is a reset/error report (receive handler $1F3BE). The decode ($1F588):
 *   byte 0  bit 0 = 1 (start), bit 1 = 0, bit 7 = position valid (in proximity), bit 6 = 1 (test $85),
 *           bits 4-3 not both clear = button field valid
 *   byte 1  bits 7-3 = button number (0 none, 1F invalid)
 *   byte 2  X bits 12-6 in bits 7-1      byte 3  X bits 5-0 in bits 7-2
 *   byte 4  Y bits 12-6 in bits 7-1      byte 5  Y bits 5-0 in bits 7-2
 * The microcode maps the 5083-12's coordinates with (v - 315) * 4 / 5 onto 0-4095 (clamped to 315-5434,
 * $1F79E), so the raw range is taken as 0-5749 (11.5 inches at 500 lines per inch, PLACEHOLDER); the
 * CursorPad's is 0-7FF. PLACEHOLDER: the bit layout of the coordinate bytes is inferred from the decode, and
 * the meaning of byte 0 bits 4-3 is unknown (4 is used).
 */

#include "emu.h"
#include "ibm5085_tablet.h"

#include "render.h"
#include "screen.h"

#define LOG_CMD (1U << 1)

//#define VERBOSE (LOG_GENERAL | LOG_CMD)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(IBM5083_TABLET, ibm5083_tablet_device, "ibm5083_tablet", "IBM 5083 Tablet")

ibm5083_tablet_device::ibm5083_tablet_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: buffered_rs232_device(mconfig, IBM5083_TABLET, tag, owner, clock)
	, m_config(*this, "CONFIG")
	, m_x(*this, "X")
	, m_y(*this, "Y")
	, m_buttons(*this, "BUTTONS")
	, m_sample_timer(nullptr)
{
}

static INPUT_PORTS_START(ibm5083_tablet)
	PORT_START("CONFIG")
	PORT_CONFNAME(0xff, 0x14, "Model")
	PORT_CONFSETTING(0x14, "5083-12 Tablet")
	PORT_CONFSETTING(0x15, "5083-11 CursorPad")

	// the cursor (puck) position as an absolute pointer over the 5085 screen (MAME light gun axes, so run with
	// -lightgun to have the mouse pointer drive it); 0-1023 across the screen, top to bottom
	PORT_START("X")
	PORT_BIT(0x3ff, 0x200, IPT_LIGHTGUN_X) PORT_CROSSHAIR(X, 1.0, 0.0, 0) PORT_MINMAX(0, 1023) PORT_SENSITIVITY(100) PORT_KEYDELTA(8) PORT_NAME("Tablet X")
	PORT_START("Y")
	PORT_BIT(0x3ff, 0x200, IPT_LIGHTGUN_Y) PORT_CROSSHAIR(Y, 1.0, 0.0, 0) PORT_MINMAX(0, 1023) PORT_SENSITIVITY(100) PORT_KEYDELTA(8) PORT_NAME("Tablet Y")

	// the cursor's four buttons: mouse and light gun buttons only, so that they don't take keys from the 5085's
	// keyboard (MAME's default player buttons include Ctrl, Alt, Space and Shift)
	PORT_START("BUTTONS")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_BUTTON1) PORT_NAME("Tablet Cursor Button 1") PORT_CODE(MOUSECODE_BUTTON1) PORT_CODE(GUNCODE_BUTTON1)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_BUTTON2) PORT_NAME("Tablet Cursor Button 2") PORT_CODE(MOUSECODE_BUTTON2) PORT_CODE(GUNCODE_BUTTON2)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_BUTTON3) PORT_NAME("Tablet Cursor Button 3") PORT_CODE(MOUSECODE_BUTTON3)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_BUTTON4) PORT_NAME("Tablet Cursor Button 4") PORT_CODE(MOUSECODE_BUTTON4)
INPUT_PORTS_END

ioport_constructor ibm5083_tablet_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(ibm5083_tablet);
}

void ibm5083_tablet_device::device_start()
{
	m_sample_timer = timer_alloc(FUNC(ibm5083_tablet_device::sample), this);

	save_item(NAME(m_loopback));
	save_item(NAME(m_command));
	save_item(NAME(m_enabled));
	save_item(NAME(m_stream));
	save_item(NAME(m_param));
	save_item(NAME(m_last));
	save_item(NAME(m_pos));
}

void ibm5083_tablet_device::device_reset()
{
	set_data_frame(1, 8, PARITY_ODD, STOP_BITS_1);
	set_rate(9600);
	output_rxd(1);
	output_cts(0);
	output_dcd(0);

	m_loopback = false;
	m_command = 0;
	m_enabled = false;
	m_stream = true;
	std::fill(std::begin(m_param), std::end(m_param), 0);
	m_param[0x0a] = 0x3c;
	m_last = ~u32(0);
	set_sample_rate();
}

void ibm5083_tablet_device::update_position()
{
	// the pointer's screen position to tablet coordinates, inverting the microcode's mapping so the tracking
	// symbol lands under the pointer: 5083-12 screen = (v - 315) / 5 with y up ($1F79E, PLACEHOLDER range);
	// CursorPad screen = v / 2 (0-7FF, doubled and quartered by the microcode, PLACEHOLDER)
	int x = m_x->read(), y = m_y->read();

	// The light gun position spans the whole window, including the layout around the screen (the LED panel):
	// map it into the screen itself, as clickable layout items are.
	render_target *const target = machine().render().first_target();
	screen_device *const screen = screen_device_enumerator(machine().root_device()).first();
	if (target && screen && target->width() > 1 && target->height() > 1)
	{
		float sx, sy;
		s32 const tx = s32(x * (target->width() - 1) / 1023), ty = s32(y * (target->height() - 1) / 1023);
		target->map_point_container(tx, ty, screen->container(), sx, sy);
		x = std::clamp(int(sx * 1024), 0, 1023);
		y = std::clamp(int(sy * 1024), 0, 1023);
	}
	y = 1023 - y;
	if (m_config->read() == 0x15)
	{
		m_pos[0] = x * 2;
		m_pos[1] = y * 2;
	}
	else
	{
		m_pos[0] = 315 + x * 5;
		m_pos[1] = 315 + y * 5;
	}
}

void ibm5083_tablet_device::set_sample_rate()
{
	unsigned const rate = std::clamp<unsigned>(m_param[0x0a], 1, 100);
	m_sample_timer->adjust(attotime::from_hz(rate), 0, attotime::from_hz(rate));
}

TIMER_CALLBACK_MEMBER(ibm5083_tablet_device::sample)
{
	if (!m_enabled || !m_stream || m_loopback)
		return;

	// stream mode: report when the position or the buttons change
	update_position();
	u32 const state = (u32(m_pos[0]) << 18) | (u32(m_pos[1]) << 4) | m_buttons->read();
	if (state != m_last)
		send_report();
}

void ibm5083_tablet_device::send_report()
{
	update_position();
	unsigned const x = m_pos[0], y = m_pos[1];
	u8 const pressed = m_buttons->read();
	m_last = (u32(x) << 18) | (u32(y) << 4) | pressed;

	// the lowest numbered button held down
	u8 button = 0;
	for (unsigned i = 0; i < 4; i++)
		if (BIT(pressed, i))
		{
			button = i + 1;
			break;
		}

	transmit_byte(0x80 | 0x40 | 0x10 | 0x01);   // in proximity, button field valid
	transmit_byte(button << 3);
	transmit_byte(((x >> 6) & 0x7f) << 1);
	transmit_byte((x & 0x3f) << 2);
	transmit_byte(((y >> 6) & 0x7f) << 1);
	transmit_byte((y & 0x3f) << 2);
}

void ibm5083_tablet_device::received_byte(u8 data)
{
	LOGMASKED(LOG_CMD, "%10.4f command 0x%02x\n", machine().time().as_double(), data);

	// the argument of a two-byte setting
	if (m_command)
	{
		m_param[m_command & 0x0f] = data;
		if (m_command == 0x8d)
			m_stream = data == 0x00;
		else if (m_command == 0x8a)
			set_sample_rate();
		m_command = 0;
		return;
	}

	// loopback (the power-on test sends 0E, then expects every byte back until 0F or 01)
	if (m_loopback)
	{
		if (data == 0x0f || data == 0x01)
			m_loopback = false;
		else
			transmit_byte(data);
		return;
	}

	switch (data)
	{
	case 0x01: // reset
		m_enabled = false;
		m_stream = true;
		break;

	case 0x06: // read configuration: the device type
		transmit_byte(m_config->read());
		break;

	case 0x08: // enable
		m_enabled = true;
		m_last = ~u32(0);
		break;

	case 0x09: // disable
		m_enabled = false;
		break;

	case 0x0b: // read one report
		send_report();
		break;

	case 0x0e: // loopback on
		m_loopback = true;
		break;

	case 0x0f: // loopback off
		break;

	default:
		if (data >= 0x80 && data < 0x90)
			m_command = data;   // a setting, the argument follows
		else
			LOG("unknown command 0x%02x\n", data);
		break;
	}
}
