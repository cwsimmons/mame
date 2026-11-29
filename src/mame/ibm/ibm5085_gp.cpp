// license:BSD-3-Clause
// copyright-holders:Christopher Simmons

/*
 * IBM 5085 display adapter.
 *
 * The manual describes a video processor built from four Am2903 bit slices which converts
 * vector graphics to raster. No schematics or firmware for it are available, so everything here
 * comes from the AP microcode's display tests (overlay group 9, LED 9x) and is PLACEHOLDER.
 *
 * F00000-F0FFFF  16-bit memory, two banks. The microcode loads it from disk: the display
 * F10000-F13FFF  memory checked on the low byte only, two banks; also loaded from disk
 *                processor's control store. Not accessible (bus error) while it runs.
 * F18000         write: start the display processor
 * F1C000         write: select bank 0 (and stop the processor)
 * F1E000         write: select bank 1 (and stop the processor)
 * FCE018         write D0=1: clear the level 3 request, D0=0: set it (test $3C)
 * FCE01C         write D0=0: doorbell to the display processor, D0=1: clear
 * F14000         write while running: stop the processor. Bus error while stopped (test $91
 *                probes it before starting the processor and writes it again to stop it).
 * Other addresses are not decoded.
 *
 * By default the display processor runs the microcode (ibm5085_dp.cpp, ported from the reverse
 * engineering simulator). The "Display processor" configuration setting selects instead the
 * original high level model of the host mailbox in AP storage: the AP puts a command at $A00 and rings the doorbell; the
 * processor answers at $A02 and requests level 3 (on hardware probably by writing 031FC4, which
 * U97 on the AP turns into the level 3 request).
 *   start          $A02 = 0
 *   command < $100 $A02 = command + 1
 *   command >= $100 (diagnostics) $A02 = 0 (passed)
 *   command $104   four interrupts about 226, 476, 776 and 1126 us after the doorbell, the AP
 *                  times them with the PTM (windows at $6312 in overlay 9)
 */

#include "emu.h"
#include "ibm5085_gp.h"

#define LOG_CMD (1U << 1)
//#define VERBOSE (LOG_GENERAL | LOG_CMD)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(IBM5085_GP, ibm5085_gp_device, "ibm5085_gp", "IBM 5085 display adapter")

static constexpr unsigned LIST_WORDS = 0x10000 / 2;
static constexpr unsigned BYTE_SIZE = 0x4000 / 2;

static constexpr offs_t MBOX_CMD = 0xa00 / 2;
static constexpr offs_t MBOX_RESP = 0xa02 / 2;

ibm5085_gp_device::ibm5085_gp_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, IBM5085_GP, tag, owner, clock)
	, m_dp(*this, "dp")
	, m_screen(*this, "screen")
	, m_config(*this, "CONFIG")
	, m_irq3_cb(*this)
	, m_bus_r(*this, 0xffff)
	, m_bus_w(*this)
{
}

static INPUT_PORTS_START(ibm5085_gp)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Display processor")
	PORT_CONFSETTING(0x00, "Run microcode")
	PORT_CONFSETTING(0x01, "High level model")
INPUT_PORTS_END

ioport_constructor ibm5085_gp_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(ibm5085_gp);
}

void ibm5085_gp_device::device_add_mconfig(machine_config &config)
{
	IBM5085_DP(config, m_dp);

	// PLACEHOLDER: 1024 x 1024 at 60 Hz (the raster timing fitted from test $110); the display shows
	// the pixel buffer selected by port $1003 bit 0 through the RAMDAC palette and read mask
	SCREEN(config, m_screen);
	m_screen->set_raw(107'500'000, 1600, 0, 1024, 1062, 0, 1024);   // PLACEHOLDER pixel clock
	m_screen->set_screen_update(FUNC(ibm5085_gp_device::screen_update));
	m_dp->irq3_callback().set([this] (int state) { m_irq3_cb(state); });
	m_dp->bus_read().set([this] (offs_t offset, u16 mem_mask) { return m_bus_r(offset, mem_mask); });
	m_dp->bus_write().set([this] (offs_t offset, u16 data, u16 mem_mask) { m_bus_w(offset, data, mem_mask); });
}

void ibm5085_gp_device::device_start()
{
	m_list = std::make_unique<u16[]>(LIST_WORDS * 2);
	m_byte = std::make_unique<u8[]>(BYTE_SIZE * 2);
	m_timer = timer_alloc(FUNC(ibm5085_gp_device::respond), this);

	save_pointer(NAME(m_list), LIST_WORDS * 2);
	save_pointer(NAME(m_byte), BYTE_SIZE * 2);
	save_item(NAME(m_bank));
	save_item(NAME(m_running));
	save_item(NAME(m_doorbell));
	save_item(NAME(m_command));
	save_item(NAME(m_pulses));
}

void ibm5085_gp_device::device_reset()
{
	m_hle = BIT(m_config->read(), 0);
	m_dp->set_control_store(m_list.get(), m_byte.get());
	m_bank = 0;
	m_running = false;
	m_doorbell = 1;
	m_pulses = 0;
	m_timer->adjust(attotime::never);
	m_irq3_cb(CLEAR_LINE);
}

// offsets relative to F00000; F00000-F13FFF is installed by the driver (bus error while running)
void ibm5085_gp_device::f0_map(address_map &map)
{
	map(0x18000, 0x18001).lw8(NAME([this] (u8 data) { start_w(data); }));
	map(0x1c000, 0x1c001).lw16(NAME([this] (u16 data) { select_bank(0); }));
	map(0x1e000, 0x1e001).lw16(NAME([this] (u16 data) { select_bank(1); }));
}

void ibm5085_gp_device::fce_map(address_map &map)
{
	map(0x018, 0x019).lw16(NAME([this] (u16 data) { m_irq3_cb(BIT(data, 0) ? CLEAR_LINE : ASSERT_LINE); }));
	map(0x01c, 0x01d).lw8(NAME([this] (u8 data) { doorbell_w(data); }));
	// The operational code rings with move.l #0,$FCE01C ($1FE2E), so the second word lands here and must not
	// bus-error. PLACEHOLDER: ignored (it may be a doorbell mirror; the data is 0 either way).
	map(0x01e, 0x01f).nopw();
}

u16 ibm5085_gp_device::cs_r(offs_t offset, u16 mem_mask)
{
	if (offset < LIST_WORDS)
		return m_list[m_bank * LIST_WORDS + offset];
	else
		return 0xff00 | m_byte[m_bank * BYTE_SIZE + ((offset - LIST_WORDS) & (BYTE_SIZE - 1))];   // PLACEHOLDER: upper byte floats
}

void ibm5085_gp_device::cs_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (offset < LIST_WORDS)
		COMBINE_DATA(&m_list[m_bank * LIST_WORDS + offset]);
	else if (ACCESSING_BITS_0_7)
		m_byte[m_bank * BYTE_SIZE + ((offset - LIST_WORDS) & (BYTE_SIZE - 1))] = data;
}

void ibm5085_gp_device::backplane_w(offs_t offset, u16 data)
{
	m_dp->backplane_w(offset, data);
}

void ibm5085_gp_device::select_bank(u8 bank)
{
	if (m_running)
		LOGMASKED(LOG_CMD, "stopped\n");
	m_bank = bank;
	m_running = false;
	m_dp->halt();
	m_pulses = 0;
	m_timer->adjust(attotime::never);
}

void ibm5085_gp_device::start_w(u8 data)
{
	LOGMASKED(LOG_CMD, "start (%s)\n", machine().describe_context());
	m_running = true;
	if (!m_hle)
	{
		m_dp->run();
		return;
	}
	m_command = 0xffff;     // initial report
	m_pulses = 1;
	m_timer->adjust(attotime::from_usec(100));   // PLACEHOLDER: start-up time
}

void ibm5085_gp_device::doorbell_w(u8 data)
{
	// writing 0 rings even if the last write was also 0: the processor clears the attention
	// itself when it takes the command (test $91 rings twice in a row)
	m_doorbell = data;
	if (!m_hle)
	{
		m_dp->set_attention(!BIT(data, 0));
		if (!BIT(data, 0))
			LOGMASKED(LOG_CMD, "command %04x (%s)\n", m_bus_r(MBOX_CMD, 0xffff), machine().describe_context());
		return;
	}
	if (BIT(data, 0) || !m_running)
		return;

	m_command = m_bus_r(MBOX_CMD, 0xffff);
	LOGMASKED(LOG_CMD, "command %04x (%s)\n", m_command, machine().describe_context());

	if (m_command == 0x104)
	{
		m_pulses = 4;
		m_timer->adjust(attotime::from_usec(226));
	}
	else
	{
		m_pulses = 1;
		m_timer->adjust(attotime::from_usec(50));   // PLACEHOLDER: command time
	}
}

TIMER_CALLBACK_MEMBER(ibm5085_gp_device::respond)
{
	if (!m_running || !m_pulses)
		return;

	if (--m_pulses)
	{
		// $104 timing test: intervals of 250, 300 and 350 us
		static constexpr unsigned gaps[3] = { 350, 300, 250 };
		m_timer->adjust(attotime::from_usec(gaps[m_pulses - 1]));
	}
	else if (m_command == 0xffff || m_command >= 0x100)
		m_bus_w(MBOX_RESP, 0x0000, 0xffff);
	else
		m_bus_w(MBOX_RESP, m_command + 1, 0xffff);

	m_irq3_cb(ASSERT_LINE);
}

u32 ibm5085_gp_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
{
	unsigned const buffer = m_dp->display_buffer();
	u8 const mask = m_dp->dac_read_mask();
	for (int y = cliprect.min_y; y <= cliprect.max_y; y++)
	{
		u32 *const line = &bitmap.pix(y);
		for (int x = cliprect.min_x; x <= cliprect.max_x; x++)
			line[x] = m_dp->dac_color(m_dp->pixel(buffer, x, 1023 - y) & mask);   // y-up: top line = y 1023 ($123)
	}

	// the Bt431 cursor / cross-hair on overlay plane 1 (overlay colour 2), when the Bt458 displays that plane
	if (m_dp->overlay1_enabled())
	{
		rgb_t const ol = m_dp->overlay_color(2);
		for (int y = cliprect.min_y; y <= cliprect.max_y; y++)
			for (int x = cliprect.min_x; x <= cliprect.max_x; x++)
				if (m_dp->bt431_screen(x, y))
					bitmap.pix(y, x) = ol;
	}
	return 0;
}
