
#include "emu.h"
#include "ibm5085_pca.h"
#include "rtpc_kbd.h"

#include <bit>

#define LOG_TRAFFIC (1U << 1)   // every byte between the AP, the PCA and the keyboard, with the time
//#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(IBM5085_PCA, ibm5085_pca_device, "ibm5085_pca", "IBM 5085 Peripheral Connector Assembly")

ibm5085_pca_device::ibm5085_pca_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: buffered_rs232_device(mconfig, IBM5085_PCA, tag, owner, clock)
	, m_kbdc(*this, "kbdc")
	, m_rts_timer(nullptr)
	, m_state(IDLE)
	, m_shift(0)
	, m_bit(0)
	, m_loopback(false)
	, m_config(0x80)
{
}

static void pca_kbd_devices(device_slot_interface &device)
{
	device.option_add("keyboard", RTPC_KBD);
}

void ibm5085_pca_device::device_add_mconfig(machine_config &config)
{
	RTPC_KBDC(config, m_kbdc, pca_kbd_devices, "keyboard");
	m_kbdc->out_clock_cb().set(FUNC(ibm5085_pca_device::kbd_clock_w));
}

void ibm5085_pca_device::device_start()
{
    m_rts_timer = timer_alloc(FUNC(ibm5085_pca_device::kbd_request_to_send), this);
	m_queue_timer = timer_alloc(FUNC(ibm5085_pca_device::kbd_queue_next), this);
	save_item(NAME(m_kbd_args));
	save_item(NAME(m_kbd_break));

    save_item(NAME(m_state));
    save_item(NAME(m_shift));
    save_item(NAME(m_bit));
    save_item(NAME(m_loopback));
    save_item(NAME(m_config));
}

void ibm5085_pca_device::device_reset()
{
	set_data_frame(1, 8, PARITY_ODD, STOP_BITS_1);
	set_rate(9600);
	output_rxd(1);
	output_cts(0);
	output_dcd(0);

	m_loopback = false;
	m_config = 0x80;
	m_state = IDLE;
	m_kbd_args = 0;
	m_kbd_break = false;
	m_kbd_queue.clear();
}

// PCA commands from the AP. The PCA firmware isn't available: this follows ibm5085_kbd.py
// (worked out with a logic analyzer) and what the microcode's group 8 tests check.
//   01  reset (like 0F; no reply)          02/03  clear/set config bit 7
//   04/05  set/clear config bit 6          06  device id (11 = keyboard PCA)
//   0A  read config                        0B  status (bit 5 must be clear)
//   0C  wrap check, replies 55 AA          0E  loopback on: echo until 0F or 01
//   0F  reset                              16  reply 00            E6  port 2 device type
//   E0-FF (except E6) go to the keyboard, with the argument of ED/F0/F3
void ibm5085_pca_device::received_byte(u8 data)
{
	LOGMASKED(LOG_TRAFFIC, "%10.4f AP -> PCA 0x%02x\n", machine().time().as_double(), data);
	if (m_kbd_args)
	{
		m_kbd_args--;
		kbd_send(data);
		return;
	}

	if (m_loopback)
	{
		if (data == 0x0f || data == 0x01)
		{
			m_loopback = false;
			m_config = 0x80;
		}
		else
			transmit_byte(data);
		return;
	}

	switch (data)
	{
	case 0x01:
	case 0x0f: m_config = 0x80; break;
	case 0x02: m_config &= ~0x80; break;
	case 0x03: m_config |= 0x80; break;
	case 0x04: m_config |= 0x40; break;
	case 0x05: m_config &= ~0x40; break;
	case 0x06: transmit_byte(0x11); break;
	case 0x0a: transmit_byte(m_config); break;
	case 0x0b: transmit_byte(0x00); break;
	case 0x0c: transmit_byte(0x55); transmit_byte(0xaa); break;
	case 0x0e: m_loopback = true; break;
	case 0x16: transmit_byte(0x00); break;
	// Port 2's device is cabled through the PCA (the PCA switches it to the local host together with the
	// keyboard), and the PCA reports its type: power-on test $8D requires this to equal port 2's own
	// answer to 06.
	case 0xe6: transmit_byte(m_port2_type ? m_port2_type() : 0x00); break;
	default:
		if (data >= 0xe0)
		{
			if (data == 0xed || data == 0xf0 || data == 0xf3)
				m_kbd_args = 1;
			kbd_send(data);
		}
		else
			LOG("unknown PCA command 0x%02x\n", data);
		break;
	}
}

// Host -> keyboard: pull clock low to inhibit, then signal a request to send
void ibm5085_pca_device::kbd_send(u8 data)
{
	if (m_state != IDLE)
	{
		m_kbd_queue.push_back(data);    // sent when the link goes idle
		return;
	}

	// Frame after the start bit: D0-D7, odd parity, stop (1)
	bool const parity = !(std::popcount(data) & 1);
	m_shift = data | (parity << 8) | (1 << 9);
	m_bit = 0;

	m_state = TX_HOLD;
	m_kbdc->clock_write_from_mb(0);
	m_rts_timer->adjust(attotime::from_usec(100));
}

TIMER_CALLBACK_MEMBER(ibm5085_pca_device::kbd_request_to_send)
{
	// Start bit, then hand the clock to the keyboard
	m_kbdc->data_write_from_mb(0);
	m_state = TX;
	m_kbdc->clock_write_from_mb(1);
}

void ibm5085_pca_device::kbd_clock_w(int state)
{
	// The keyboard samples on the rising edge; the host changes data and samples on the falling edge
	if (state)
		return;

	switch (m_state)
	{
	case IDLE:
		// Keyboard start bit
		if (!m_kbdc->data_signal())
		{
			m_state = RX;
			m_shift = 0;
			m_bit = 0;
		}
		break;

	case RX:
		// Bits 0-7 data, 8 parity, 9 stop
		m_shift |= m_kbdc->data_signal() << m_bit;
		if (++m_bit == 10)
		{
			m_state = IDLE;
			if (!m_kbd_queue.empty()) m_queue_timer->adjust(attotime::from_usec(100));
			u8 const data = m_shift & 0xff;
			if (BIT(m_shift, 8) == BIT(std::popcount(data), 0))
				LOG("kbd rx parity error 0x%03x\n", m_shift);
			if (!BIT(m_shift, 9))
				LOG("kbd rx framing error 0x%03x\n", m_shift);
			kbd_received(data);
		}
		break;

	case TX_HOLD:
		// Our own clock_write_from_mb(0) echoes back here; ignore it
		break;

	case TX:
		if (m_bit < 10)
		{
			// Edges 1-10: D0-D7, parity, then release data for the stop bit
			m_kbdc->data_write_from_mb(BIT(m_shift, m_bit));
			m_bit++;
		}
		else
		{
			// Edge 11: keyboard pulls data low to acknowledge
			if (m_kbdc->data_signal())
				LOG("kbd tx no ack\n");
			m_state = IDLE;
			if (!m_kbd_queue.empty()) m_queue_timer->adjust(attotime::from_usec(100));
		}
		break;
	}
}

// Keyboard -> host: the PCA passes scan codes and command replies through
void ibm5085_pca_device::kbd_received(u8 data)
{
	LOGMASKED(LOG_TRAFFIC, "%10.4f kbd -> AP 0x%02x\n", machine().time().as_double(), data);
	// PLACEHOLDER: the RT PC keyboard sends a break (F0 xx) for every key, but the operational microcode
	// expects typing keys make-only, as on the 5080 keyboard (ibm5085_kbd.py sends them that way): with
	// breaks every digit is typed twice, and a break after a key locks the keyboard. Only the modifiers keep
	// their breaks (the AP tracks Alt in $CD9).
	if (m_kbd_break)
	{
		m_kbd_break = false;
		switch (data)
		{
		case 0x11: case 0x12: case 0x19: case 0x39: case 0x59:   // Ctrl, Shift, Alt (left/right)
			transmit_byte(0xf0);
			transmit_byte(data);
			break;
		default:
			break;
		}
		return;
	}
	if (data == 0xf0)
	{
		m_kbd_break = true;
		return;
	}
	// PLACEHOLDER: the 5080 keyboard's Enter is $58 (ibm5085_kbd.py); the RT PC keyboard's Enter sends $5A, which
	// the AP ignores. A break after a key locks the AP's keyboard ($DA62), so Enter must stay make-only.
	if (data == 0x5a)
		data = 0x58;
	transmit_byte(data);
}
TIMER_CALLBACK_MEMBER(ibm5085_pca_device::kbd_queue_next)
{
	if (m_state != IDLE || m_kbd_queue.empty())
		return;
	u8 const data = m_kbd_queue.front();
	m_kbd_queue.pop_front();
	kbd_send(data);
}
