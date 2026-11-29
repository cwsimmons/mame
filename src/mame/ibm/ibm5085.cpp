// license:BSD-3-Clause
// copyright-holders:Christopher Simmons

#include "emu.h"

#include "cpu/m68000/m68010.h"
#include "machine/z80sio.h"
#include "machine/6840ptm.h"
#include "machine/clock.h"
#include "machine/input_merger.h"
#include "bus/rs232/rs232.h"
#include "ibm5085_pca.h"
#include "ibm5085_tablet.h"

#include "ibm5085_si.h"
#include "ibm5085_gp.h"

#include "ibm5085.lh"

//#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

namespace {

static constexpr offs_t RAM_BASE = 0x000000;
static constexpr offs_t RAM_SIZE = 0x080000;

// Upper DRAM, reached through the backplane at 080000. The AP carries four 512 KB banks
// (U122 + U95 decode on the active-low EXT_A bus): bank 1 080000, bank 2 100000, bank 3 180000,
// bank 4 200000. Bits 6:5 of FFF004 report the population (U114 inverts net162/net161, which
// also enable U95's two 1 MB windows). Code 00 makes the microcode expect memory up to 480000,
// presumably a separate memory card. Parity on upper DRAM (J1 pin 3) is not modelled.
static constexpr offs_t UPPER_RAM_BASE = 0x080000;
static constexpr offs_t UPPER_RAM_MAX = 0x400000;
static constexpr offs_t PARITY_SPAN = UPPER_RAM_BASE + UPPER_RAM_MAX;   // lower and upper DRAM share PARITY_SELECTION

// error status byte bits (PLACEHOLDER positions: take the real ones from the '576 wiring)
static constexpr u8 ERR_TIMEOUT = 0x01;   // 15 us bus timeout (U76 counter, ##364)
static constexpr u8 ERR_J1      = 0x02;   // backplane error, J1 pin 3 (upper DRAM parity)
static constexpr u8 ERR_PARITY  = 0x04;   // lower DRAM parity (U112, ##363)
static constexpr u8 ERR_SOFT    = 0x00;   // software set via FFF00A D0=0 (no status bit known)

static constexpr u8 MASTER_AP   = 0b111;
static constexpr u8 MASTER_GP   = 0b011;   // PLACEHOLDER: display adapter bus master ID unknown
static constexpr u8 MASTER_SI   = 0b101;   // microcode test $48 expects status $5x for an SI DMA timeout

class ibm5085_state : public driver_device
{
public:
	ibm5085_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_att_cpu(*this, "att_cpu"),
		m_att_rom(*this, "att_rom"),
		m_bootvect(*this, "bootvect"),
		m_diag_leds(*this, "led%u", 0U),
		m_mcheck_led(*this, "mcheck_led"),
		m_uart_int(*this, "uart_int"),
		m_periph12_uart(*this, "periph12_uart"),
		m_periph34_uart(*this, "periph34_uart"),
		m_rs232_uart(*this, "rs232_uart"),
		m_baud(*this, "baud%u", 0U),
		m_ptm(*this, "ptm"),
		m_test_switch(*this, "SWITCHES"),
		m_config(*this, "CONFIG"),
		m_si_board(*this, "si_board"),
		m_gp(*this, "gp")
	{
    }

	void ibm50852a(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;

private:
	// Finders
	required_device<m68010_device> m_att_cpu;
	required_region_ptr<u16> m_att_rom;
	memory_view m_bootvect;
	output_finder<2> m_diag_leds;
	output_finder<> m_mcheck_led;
	required_device<input_merger_device> m_uart_int;
	required_device<i8274_device> m_periph12_uart;
	required_device<i8274_device> m_periph34_uart;
	required_device<i8274_device> m_rs232_uart;
	required_device_array<clock_device, 4> m_baud;
	required_device<ptm6840_device> m_ptm;
	required_ioport m_test_switch;
	required_ioport m_config;
	std::unique_ptr<u16[]> m_upper_ram;
	void install_upper_ram();
	required_device<ibm5085_si_device> m_si_board;
	required_device<ibm5085_gp_device> m_gp;

	emu_timer *m_boot_timer = nullptr;
	TIMER_CALLBACK_MEMBER(boot_timeout);
	emu_timer *m_nmi_timer = nullptr;
	TIMER_CALLBACK_MEMBER(nmi_check);

	void att_map(address_map &map) ATTR_COLD;
	void att_iack_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;

	// 0xFFF000 Block
	void parity_select_w(u16 data);
	void diag_led_w(u16 data);
	u16 gp_cs_r(offs_t offset, u16 mem_mask);
	void gp_cs_w(offs_t offset, u16 data, u16 mem_mask);
	u8 testsw_r();
	void periph_baud_w(u16 data);
	void rs232_baud_w(u16 data);
	void set_baud(unsigned n, u8 code);
	u8 err_latch_r();
	void err_latch_w(u16 data);
	u16 ext_bus_r(offs_t offset);

	u8 uart_iack_r();
	u16 berr_r(offs_t offset, u16 mem_mask);
	void berr_w(offs_t offset, u16 data, u16 mem_mask);
	bool ap_bus_error(offs_t address, u8 rw);

	// Musashi takes a bus error inside the access, then finishes the instruction.
	// These identify the faulting instruction so its leftover accesses can be dropped.
	offs_t m_berr_ppc = ~offs_t(0);
	offs_t m_berr_pc = ~offs_t(0);
	u64 m_berr_cycles = 0;

	u8 m_parity_even = 0;
	std::unique_ptr<u8[]> m_parity_bits;
	u32 m_parity_even_count = 0;
	bool m_parity_tap_active = false;
	memory_passthrough_handler m_parity_tap;
	offs_t m_parity_top = RAM_SIZE;     // end of installed DRAM, covered by the parity tap

	bool m_err_latch = false;   // U106 f13 (net344): set = error captured, further errors blocked
	u32 m_err_addr = 0;         // U100/U107/U115/U131 address snapshot
	u8 m_err_status = 0;        // status byte captured with the address
	bool m_err_type = false;    // what U106 drives onto D1 during the level 7 acknowledge
	bool m_flag = false;        // U97 pin 21 (net352): D0 of the last FFF004 write, cleared at power-on
	u8 m_bus_master = MASTER_AP;
	bool m_loopback = false;
	int m_port_rxd[6] = {1, 1, 1, 1, 1, 1};
	int m_uart_txd[6] = {1, 1, 1, 1, 1, 1};

	void parity_update_tap();
	void parity_tap_w(offs_t offset, u16 &data, u16 mem_mask);
	void parity_tap_r(offs_t offset, u16 &data, u16 mem_mask);

	template <u8> u16 sysbus_r(offs_t offset, u16 mem_mask);
	template <u8> void sysbus_w(offs_t offset, u16 data, u16 mem_mask);

	void error_event(u8 status_bits, offs_t address, bool gen_int);
	
	int m_si_int = 0;
	void si_int_w(int state);

	template <unsigned N> void port_rxd_w(int state);
	template <unsigned N> void uart_txd_w(int state);
	void update_rxd(unsigned n);

};

void ibm5085_state::machine_start()
{
	// the PCA on port 1 reports the type of the device on port 2, which is cabled through it
	if (auto *const pca = dynamic_cast<ibm5085_pca_device *>(subdevice<rs232_port_device>("port_a")->get_card_device()))
		pca->set_port2_type(
				[this] () -> u8
				{
					auto *const tablet = dynamic_cast<ibm5083_tablet_device *>(subdevice<rs232_port_device>("port_b")->get_card_device());
					return tablet ? tablet->device_id() : 0x00;
				});

	m_boot_timer = timer_alloc(FUNC(ibm5085_state::boot_timeout), this);
	m_nmi_timer = timer_alloc(FUNC(ibm5085_state::nmi_check), this);

	m_parity_bits = std::make_unique<u8[]>(PARITY_SPAN / 8);

	m_upper_ram = std::make_unique<u16[]>(UPPER_RAM_MAX / 2);
	save_pointer(NAME(m_upper_ram), UPPER_RAM_MAX / 2);

	save_item(NAME(m_parity_even));
	save_item(NAME(m_parity_even_count));
	save_pointer(NAME(m_parity_bits), PARITY_SPAN / 8);
	save_item(NAME(m_parity_top));

	save_item(NAME(m_err_latch));
	save_item(NAME(m_err_addr));
	save_item(NAME(m_err_status));
	save_item(NAME(m_err_type));
	save_item(NAME(m_flag));
	save_item(NAME(m_si_int));
	save_item(NAME(m_loopback));
	save_item(NAME(m_port_rxd));
	save_item(NAME(m_uart_txd));

}

void ibm5085_state::machine_reset()
{
	install_upper_ram();
	m_bootvect.select(0);
	m_boot_timer->adjust(attotime::from_usec(4));

	m_parity_even = 0;          // reset sets PARITY_SELECTION=1 (odd)
	parity_update_tap();

	m_err_latch = false;        // reset clears U106's latch
	m_flag = false;             // U97 holds pin 21 reset until its power-on counter runs out
	m_att_cpu->set_input_line(M68K_IRQ_7, CLEAR_LINE);

	m_loopback = false;
}

void ibm5085_state::device_post_load()
{
	m_parity_tap_active = false;
	m_parity_tap.remove();
	parity_update_tap();
}

void ibm5085_state::att_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(ibm5085_state::berr_r), FUNC(ibm5085_state::berr_w));

	map(0x000000, 0x7ffff).ram().share("ram_private");

	// Upper DRAM 080000 and up is installed at reset from the memory configuration

	// display adapter (PLACEHOLDER decode: F00000-F7FFFF and FCE000-FCEFFF)
	map(0xf00000, 0xf7ffff).m(m_gp, FUNC(ibm5085_gp_device::f0_map));
	map(0xf00000, 0xf13fff).rw(FUNC(ibm5085_state::gp_cs_r), FUNC(ibm5085_state::gp_cs_w));
	map(0xf14000, 0xf14001).lrw16(
			NAME([this] (offs_t offset, u16 mem_mask) { return m_gp->cs_accessible() ? berr_r(0xf14000 / 2, mem_mask) : u16(0); }),
			NAME([this] (offs_t offset, u16 data, u16 mem_mask) { if (m_gp->cs_accessible()) berr_w(0xf14000 / 2, data, mem_mask); else m_gp->stop(); }));
	map(0xfce000, 0xfcefff).m(m_gp, FUNC(ibm5085_gp_device::fce_map));
	map(0xfcf000, 0xfcffff).m(m_si_board, FUNC(ibm5085_si_device::host_map));

	map(0xfd0000, 0xfd7fff).rom().mirror(0x008000).region("att_rom", 0);
	map(0xfe0000, 0xfe7fff).rom().mirror(0x008000).region("att_rom", 0);

	map(0xff0000, 0xff00ff).mirror(0x00ff00).m(FUNC(ibm5085_state::io_map));

	map(0x000000, 0x000007).view(m_bootvect);
	m_bootvect[0](0x000000, 0x000007).rom().region("att_rom", 0);
}

void ibm5085_state::io_map(address_map &map)
{
	map(0x00, 0x01).mirror(0xb0).w(FUNC(ibm5085_state::parity_select_w)).nopr();
	map(0x02, 0x03).mirror(0xb0).w(FUNC(ibm5085_state::diag_led_w)).nopr();
	map(0x04, 0x05).mirror(0xb0).r(FUNC(ibm5085_state::testsw_r)).umask16(0x00ff);
	map(0x04, 0x05).mirror(0xb0).lw16(NAME([this] (u16 data) { m_flag = BIT(data, 0); }));   // U97 latches D0 at the end of the strobe
	map(0x06, 0x07).mirror(0xb0).w(FUNC(ibm5085_state::periph_baud_w)).nopr();
	map(0x08, 0x09).mirror(0xb0).w(FUNC(ibm5085_state::rs232_baud_w)).nopr();
	map(0x0a, 0x0b).mirror(0xb0).r(FUNC(ibm5085_state::err_latch_r)).umask16(0x00ff);
	map(0x0a, 0x0b).mirror(0xb0).w(FUNC(ibm5085_state::err_latch_w));
	map(0x0c, 0x0f).mirror(0xb0).r(FUNC(ibm5085_state::ext_bus_r)).nopw();

	map(0x40, 0x47).mirror(0x18).rw(m_periph12_uart, FUNC(i8274_device::ba_cd_r), FUNC(i8274_device::ba_cd_w)).umask16(0x00ff);
	map(0x60, 0x67).mirror(0x18).rw(m_periph34_uart, FUNC(i8274_device::ba_cd_r), FUNC(i8274_device::ba_cd_w)).umask16(0x00ff);
	map(0xC0, 0xC7).mirror(0x18).rw(m_rs232_uart, FUNC(i8274_device::ba_cd_r), FUNC(i8274_device::ba_cd_w)).umask16(0x00ff);

	// U53 6840 PTM on D0-D7 (VPA cycle). RS0/RS1 come from /A1 and /A2 and RS2 from U126,
	// so the register select is the inverse of A3-A1: FFxxEE is CR1/CR3, FFxxE0 is the timer 3 LSB.
	map(0xe0, 0xef).mirror(0x10).lrw8(
			NAME([this] (offs_t offset) { return m_ptm->read(7 - offset); }),
			NAME([this] (offs_t offset, u8 data) { m_ptm->write(7 - offset, data); })).umask16(0x00ff);

}

void ibm5085_state::att_iack_map(address_map &map)
{
	map(0xfffff7, 0xfffff7).lr8(NAME([] () { return m68000_base_device::autovector(3); }));
	map(0xfffff9, 0xfffff9).lr8(NAME([] () { return m68000_base_device::autovector(4); }));
	map(0xfffffb, 0xfffffb).r(FUNC(ibm5085_state::uart_iack_r));
	map(0xfffffd, 0xfffffd).lr8(NAME([this] () -> u8 { return m_si_board->host_iack(); }));   // SI board: $61 attention, $62 diskette
	// level 7 (error NMI): U106 drives D1 with the error type, other bits PLACEHOLDER (assumed floating high)
	map(0xffffff, 0xffffff).lr8(NAME([this] () -> u8 { m_att_cpu->set_input_line(M68K_IRQ_7, CLEAR_LINE); return 0xfd | (m_err_type ? 0x02 : 0x00); }));
}

void ibm5085_state::parity_select_w(u16 data) {
	m_parity_even = !BIT(data, 0);
	LOG("m_parity_even = %d\n", m_parity_even);
	parity_update_tap();
}

void ibm5085_state::diag_led_w(u16 data)
{
	static u8 const led_pattern[16] = {
		0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07,
		0x7f, 0x6f, 0x77, 0x7c, 0x39, 0x5e, 0x79, 0x71 };   // 0x71 = "F"

	data = data >> 8;

	if (!BIT(data, 4)) {		// Write to upper nibble
		m_diag_leds[1] = led_pattern[data & 0x0f];
	}
	if (!BIT(data, 5)) {		// Write to lower nibble
		m_diag_leds[0] = led_pattern[data & 0x0f];
	}
	
	// Update Machine Check LED
	m_mcheck_led = BIT(data, 6);

	bool const loopback = BIT(data, 7);
	if (loopback != m_loopback)
	{
		m_loopback = loopback;
		for (unsigned n = 0; n < 6; n++)
			update_rxd(n);
	}
}

void ibm5085_state::install_upper_ram()
{
	offs_t size = 0;
	switch (m_config->read() & 0x60)
	{
	case 0x60: size = 0;        break;
	case 0x20: size = 0x100000; break;
	case 0x40: size = 0x200000; break;
	case 0x00: size = 0x400000; break;
	}

	// the parity tap has to be re-applied over the new range
	if (m_parity_tap_active)
	{
		m_parity_tap.remove();
		m_parity_tap_active = false;
	}
	m_parity_top = UPPER_RAM_BASE + size;

	address_space &space = m_att_cpu->space(AS_PROGRAM);
	// berr_r/berr_w take offsets from address 0, installed handlers get them from the range start
	space.install_readwrite_handler(UPPER_RAM_BASE, UPPER_RAM_BASE + UPPER_RAM_MAX - 1,
			read16s_delegate(*this, NAME([this] (offs_t offset, u16 mem_mask) { return berr_r(offset + UPPER_RAM_BASE / 2, mem_mask); })),
			write16s_delegate(*this, NAME([this] (offs_t offset, u16 data, u16 mem_mask) { berr_w(offset + UPPER_RAM_BASE / 2, data, mem_mask); })));
	if (size)
		space.install_ram(UPPER_RAM_BASE, UPPER_RAM_BASE + size - 1, m_upper_ram.get());
}

u8 ibm5085_state::testsw_r()
{
	// bit 7: Test Switch (active high)
	// bit 6: ~net162, upper DRAM window 080000-17FFFF populated (see UPPER_RAM_BASE)
	// bit 5: ~net161 (W2 pin 4), upper DRAM windows 080000-27FFFF populated
	// bit 4: Always 1 (Same net as bit 1)
	// bit 3: Jumper W3 pins 1,2 (0 = installed, 1 = open), no hardware side effects
	// bit 2: Jumper W3 pins 3,4 (0 = installed, 1 = open), no hardware side effects
	// bit 1: Always 1 (Appears to be tied high)
	// bit 0: U97 pin 21 flag, read back through U114 (74ALS240)

	u8 data = 0x1E | (m_config->read() & 0x60) | (m_flag ? 0x01 : 0x00);
	data |= m_test_switch->read() & 0x80;

	return data;
}

// WD1943 dual baud rate generator, 5.0688 MHz crystal: output frequency for each 4-bit rate code
static constexpr u32 BAUD_XTAL = 5'068'800;
static constexpr u16 wd1943_divisor[16] = {
	6336, 4224, 2880, 2355, 2112, 1056, 528, 264, 176, 158, 132, 88, 66, 44, 33, 16 };

void ibm5085_state::set_baud(unsigned n, u8 code)
{
	u32 const clock = BAUD_XTAL / wd1943_divisor[code & 0x0f];
	if (m_baud[n]->unscaled_clock() != clock)
	{
		LOG("baud generator %u: code %X, %u baud\n", n, code & 0x0f, clock / 16);
		m_baud[n]->set_unscaled_clock(clock);
	}
}

// U89 (FFF006) feeds the peripheral ports' WD1943. The byte the 68010 writes appears on both halves
// of the bus, so take D0-D7. PLACEHOLDER: which nibble clocks which 8274 is not traced; the
// microcode always writes the same code to both nibbles ($EE = 9600 baud).
void ibm5085_state::periph_baud_w(u16 data)
{
	set_baud(0, data);          // U90, peripheral ports 1 and 2
	set_baud(1, data >> 4);     // U111, peripheral ports 3 and 4
}

// U69 (FFF008) feeds the RS-232 ports' WD1943. PLACEHOLDER nibble assignment as above.
void ibm5085_state::rs232_baud_w(u16 data)
{
	set_baud(2, data);          // U133 channel A
	set_baud(3, data >> 4);     // U133 channel B
}

u8 ibm5085_state::err_latch_r()
{
	// U94's decode doesn't check R/W, so on hardware a read also clocks D0 into the latch.
	// What D0 holds during a read is unknown (floating bus); for now reads have no effect.
	return 0xff;
}

void ibm5085_state::err_latch_w(u16 data)
{
	if (BIT(data, 0))
	{
		// D0=1: clear and re-arm
		m_err_latch = false;
		m_att_cpu->set_input_line(M68K_IRQ_7, CLEAR_LINE);   // the latch drives the level 7 request
	}
	else
	{
		// D0=0: software set. The capture registers see the address of this access.
		error_event(ERR_SOFT | (m_bus_master << 4), 0xfff00a, false);

	}
}

u16 ibm5085_state::ext_bus_r(offs_t offset)
{
	if (offset == 0) {
		return (((u16) m_err_status) << 8) | ((m_err_addr >> 16) & 0x00ff);
	} else {
		return m_err_addr & 0xffff;
	}
}

// Level 3 reaches the AP from J1-50, or from U97 pin 18, which latches J1-13 when another bus
// master writes external address 031FC4 (U122 pin 15 + U119 pin 17). The display adapter's
// FCE018 request is modelled as driving it directly.

// display processor control store: bus error while the processor runs (test $91)
u16 ibm5085_state::gp_cs_r(offs_t offset, u16 mem_mask)
{
	if (m_gp->cs_accessible())
		return m_gp->cs_r(offset, mem_mask);
	return berr_r(offset + 0xf00000 / 2, mem_mask);
}

void ibm5085_state::gp_cs_w(offs_t offset, u16 data, u16 mem_mask)
{
	u32 const address = 0xf00000 + (offset << 1);
	if (m_gp->cs_accessible())
		m_gp->cs_w(offset, data, mem_mask);
	else if (address >= 0xf10016 && address <= 0xf10020)
	{
		// PLACEHOLDER (decode not traced): while the display processor runs, the AP writes the VC's backplane
		// latches here to move the tablet tracking cursor (movem.w D2-D7,$F10016 at $1F3AE in the operational
		// microcode). Unlike the DP's own writes ($110/$121), these are not taken as display-list FIFO pushes.
		m_gp->backplane_w((address - 0xf10016) >> 1, data);
	}
	else
		berr_w(offset + 0xf00000 / 2, data, mem_mask);
}

u8 ibm5085_state::uart_iack_r()
{
	device_z80daisy_interface *const chain[] = { m_rs232_uart.target(), m_periph12_uart.target(), m_periph34_uart.target() };

	for (device_z80daisy_interface *uart : chain)
	{
		int const state = uart->z80daisy_irq_state();
		if (state & Z80_DAISY_INT)
			return uart->z80daisy_irq_ack();   // same as inta_r(); marks that source in service
		if (state & Z80_DAISY_IEO)
			break;                             // in service: its /IPO blocks the chips below
	}
	return 0xff;                               // nobody drove the bus
}

u16 ibm5085_state::berr_r(offs_t offset, u16 mem_mask)
{
	if (!machine().side_effects_disabled())
	{
		offs_t const address = (offset << 1) | (ACCESSING_BITS_8_15 ? 0 : 1);
		u8 const status = ERR_TIMEOUT | (m_bus_master << 4);

		if (m_bus_master == MASTER_AP)
		{
			if (ap_bus_error(address, 1))   // 1 = read
				error_event(status, address, false);
		}
		else
		{
			error_event(status, address, true);
		}
	}
	return 0xffff;
}

// Returns false for an access left over from an instruction that has already taken its bus error.
// On hardware the 68010 aborts that instruction at the first faulting cycle, so the access never happens.
bool ibm5085_state::ap_bus_error(offs_t address, u8 rw)
{
	// The leftover accesses run with no further cycles counted; once the handler executes an
	// instruction the cycle count moves on, so the same code faulting again later (memory sizing
	// run by successive overlays at the same address) still takes its bus error.
	if (m_att_cpu->pcbase() == m_berr_ppc && m_att_cpu->pc() == m_berr_pc && m_att_cpu->total_cycles() == m_berr_cycles)
	{
		LOG("Dropping access at %06x after bus error (%s)\n", address, machine().describe_context());
		return false;
	}

	m_att_cpu->set_buserror_details(address, rw, m_att_cpu->get_fc());
	m_att_cpu->set_input_line(M68K_LINE_BUSERROR, ASSERT_LINE);

	// CURPC is still the faulting instruction; PC is now the handler's first instruction
	m_berr_ppc = m_att_cpu->pcbase();
	m_berr_pc = m_att_cpu->pc();
	m_berr_cycles = m_att_cpu->total_cycles();
	return true;
}

void ibm5085_state::berr_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (!machine().side_effects_disabled())
	{
		offs_t const address = (offset << 1) | (ACCESSING_BITS_8_15 ? 0 : 1);
		u8 const status = ERR_TIMEOUT | (m_bus_master << 4);

		if (m_bus_master == MASTER_AP)
		{
			if (ap_bus_error(address, 0))   // 0 = write
				error_event(status, address, false);
		}
		else
		{
			error_event(status, address, true);
		}
	}
}

// the tap is only needed while something can mismatch: even mode selected, or even bytes still in RAM
void ibm5085_state::parity_update_tap()
{
	bool const needed = m_parity_even || m_parity_even_count;

	if (needed && !m_parity_tap_active)
	{
		m_parity_tap = m_att_cpu->space(AS_PROGRAM).install_readwrite_tap(RAM_BASE, m_parity_top - 1, "parity",
				[this] (offs_t offset, u16 &data, u16 mem_mask) { parity_tap_r(offset, data, mem_mask); },
				[this] (offs_t offset, u16 &data, u16 mem_mask) { parity_tap_w(offset, data, mem_mask); },
				&m_parity_tap);
		m_parity_tap_active = true;
	}
	else if (!needed && m_parity_tap_active)
	{
		m_parity_tap.remove();
		m_parity_tap_active = false;
	}
}

void ibm5085_state::parity_tap_w(offs_t offset, u16 &data, u16 mem_mask)
{
	for (unsigned b = 0; b < 2; b++)
	{
		if (!(mem_mask & (0xff00 >> (b * 8))))
			continue;                               // this byte wasn't written

		offs_t const index = (offset & ~1) + b - RAM_BASE;
		bool const was_even = BIT(m_parity_bits[index >> 3], index & 7);
		if (was_even != bool(m_parity_even))
		{
			m_parity_bits[index >> 3] ^= 1 << (index & 7);
			m_parity_even_count += m_parity_even ? 1 : -1;
		}
	}
	parity_update_tap();                            // removes the tap once everything is even again
}

void ibm5085_state::parity_tap_r(offs_t offset, u16 &data, u16 mem_mask)
{
	if (machine().side_effects_disabled())
		return;

	if (m_bootvect.entry().has_value() && offset < 0x08)
		return;

	for (unsigned b = 0; b < 2; b++)
	{
		if (!(mem_mask & (0xff00 >> (b * 8))))
			continue;

		offs_t const index = (offset & ~1) + b - RAM_BASE;
		if (BIT(m_parity_bits[index >> 3], index & 7) != m_parity_even)
		{
			// lower DRAM parity comes from U112, upper DRAM parity reaches U106 through J1 pin 3
			offs_t const address = (offset & ~1) + b;
			error_event(((address < RAM_SIZE) ? ERR_PARITY : ERR_J1) | (m_bus_master << 4), address, true);
			return;
		}
	}
}

template <u8 Master> u16 ibm5085_state::sysbus_r(offs_t offset, u16 mem_mask)
{
	u8 const prev = m_bus_master;
	m_bus_master = Master;
	u16 const data = m_att_cpu->space(AS_PROGRAM).read_word(offset << 1, mem_mask);
	m_bus_master = prev;
	return data;
}

template <u8 Master> void ibm5085_state::sysbus_w(offs_t offset, u16 data, u16 mem_mask)
{
	u8 const prev = m_bus_master;
	m_bus_master = Master;
	m_att_cpu->space(AS_PROGRAM).write_word(offset << 1, data, mem_mask);
	m_bus_master = prev;
}

void ibm5085_state::error_event(u8 status_bits, offs_t address, bool gen_int)
{
	if (m_err_latch)
	{
		// Only the first error's address and master are captured until FFF00A is written with 1,
		// but later error types still accumulate in the status byte. The diskette's backplane test
		// ($6152) expects a timeout bit alongside an earlier parity error.
		LOG("Accumulating Bus Error 0x%02x at %06x (%s)\n", status_bits, address, machine().describe_context());
		m_err_status |= status_bits & 0x0f;
		return;
	}

	LOG("Latching Bus Error 0x%02x at %06x (%s)\n", status_bits, address, machine().describe_context());

	m_err_latch = true;
	m_err_addr = address;
	m_err_status = status_bits;
	m_err_type = (status_bits & (ERR_PARITY | ERR_J1)) == 0;   // D1=0 for parity errors (vector $FD); the microcode hooks $3F4 for upper DRAM parity too

	if (gen_int)
	{
		// The 68010 only takes level 7 if it is still requested at the end of the instruction.
		// Software can clear the latch within the same instruction (parity test at $52B6), which
		// withdraws the request; Musashi would latch the edge regardless, so check afterwards.
		m_nmi_timer->adjust(attotime::zero);
		m_att_cpu->abort_timeslice();
	}
}

template <unsigned N> void ibm5085_state::port_rxd_w(int state)
{
	m_port_rxd[N] = state;
	update_rxd(N);
}

template <unsigned N> void ibm5085_state::uart_txd_w(int state)
{
	m_uart_txd[N] = state;
	if (m_loopback)
		update_rxd(N);
}

void ibm5085_state::update_rxd(unsigned n)
{
	int const state = m_loopback ? m_uart_txd[n] : m_port_rxd[n];
	i8274_device &uart = (n < 2) ? *m_periph12_uart : (n < 4) ? *m_periph34_uart : *m_rs232_uart;
	if (n & 1)
		uart.rxb_w(state);
	else
		uart.rxa_w(state);
}

TIMER_CALLBACK_MEMBER(ibm5085_state::nmi_check)
{
	if (m_err_latch)
		m_att_cpu->set_input_line(M68K_IRQ_7, ASSERT_LINE);
}

void ibm5085_state::si_int_w(int state)
{
	m_si_int = state;
	m_att_cpu->set_input_line(M68K_IRQ_6, state ? ASSERT_LINE : CLEAR_LINE);
}

TIMER_CALLBACK_MEMBER(ibm5085_state::boot_timeout)
{
	m_bootvect.disable();
}

static INPUT_PORTS_START(ibm5085)
	PORT_START("CONFIG")
	PORT_CONFNAME( 0x60, 0x40, "Upper DRAM" )
	PORT_CONFSETTING( 0x60, "None" )
	PORT_CONFSETTING( 0x20, "1 MB (banks 1-2)" )
	PORT_CONFSETTING( 0x40, "2 MB (banks 1-4)" )
	PORT_CONFSETTING( 0x00, "4 MB" )

	PORT_START("SWITCHES")
	PORT_BIT( 0x80, IP_ACTIVE_HIGH, IPT_OTHER ) PORT_NAME("Test Switch") PORT_TOGGLE
	PORT_BIT( 0x7f, IP_ACTIVE_HIGH, IPT_UNUSED )
INPUT_PORTS_END

static void periph_devices(device_slot_interface &device)
{
	default_rs232_devices(device);           // so you can still pick null_modem etc.
	device.option_add("pca", IBM5085_PCA);
	device.option_add("tablet", IBM5083_TABLET);
}

void ibm5085_state::ibm50852a(machine_config &config)
{
	M68010(config, m_att_cpu, 8'000'000);
	m_att_cpu->set_addrmap(AS_PROGRAM, &ibm5085_state::att_map);
	m_att_cpu->set_addrmap(m68000_base_device::AS_CPU_SPACE, &ibm5085_state::att_iack_map);

	IBM5085_GP(config, m_gp);
	m_gp->irq3_callback().set_inputline(m_att_cpu, M68K_IRQ_3);
	m_gp->bus_read().set(FUNC(ibm5085_state::sysbus_r<MASTER_GP>));
	m_gp->bus_write().set(FUNC(ibm5085_state::sysbus_w<MASTER_GP>));

	IBM5085_SI(config, m_si_board);
	m_si_board->int_callback().set(FUNC(ibm5085_state::si_int_w));
	m_si_board->bus_read().set(FUNC(ibm5085_state::sysbus_r<MASTER_SI>));
	m_si_board->bus_write().set(FUNC(ibm5085_state::sysbus_w<MASTER_SI>));

	INPUT_MERGER_ANY_HIGH(config, m_uart_int).output_handler().set_inputline(m_att_cpu, M68K_IRQ_5);

	// E = CPU clock / 10. The microcode's baud rate test times characters with timer 1 against
	// windows that assume 800 kHz. C1-C3, G1-G3 and O1-O3 are not traced; the self tests only
	// use the internal clock, so the external clocks are left at 0 (gates default enabled).
	PTM6840(config, m_ptm, 8'000'000 / 10);
	m_ptm->irq_callback().set_inputline(m_att_cpu, M68K_IRQ_4);

	I8274(config, m_periph12_uart, 4'000'000);
	m_periph12_uart->out_int_callback().set(m_uart_int, FUNC(input_merger_device::in_w<0>));

	I8274(config, m_periph34_uart, 4'000'000);
	m_periph34_uart->out_int_callback().set(m_uart_int, FUNC(input_merger_device::in_w<1>));

	I8274(config, m_rs232_uart, 4'000'000);
	m_rs232_uart->out_int_callback().set(m_uart_int, FUNC(input_merger_device::in_w<2>));

	// Baud clocks from the two WD1943s, programmed through the FFF006/FFF008 latches.
	// Power-on value of the '374 latches is undefined; start at 9600 baud (x16).
	CLOCK(config, m_baud[0], 9600 * 16);
	m_baud[0]->signal_handler().set(m_periph12_uart, FUNC(i8274_device::rxca_w));
	m_baud[0]->signal_handler().append(m_periph12_uart, FUNC(i8274_device::txca_w));
	m_baud[0]->signal_handler().append(m_periph12_uart, FUNC(i8274_device::rxtxcb_w));

	CLOCK(config, m_baud[1], 9600 * 16);
	m_baud[1]->signal_handler().set(m_periph34_uart, FUNC(i8274_device::rxca_w));
	m_baud[1]->signal_handler().append(m_periph34_uart, FUNC(i8274_device::txca_w));
	m_baud[1]->signal_handler().append(m_periph34_uart, FUNC(i8274_device::rxtxcb_w));

	CLOCK(config, m_baud[2], 9600 * 16);
	m_baud[2]->signal_handler().set(m_rs232_uart, FUNC(i8274_device::rxca_w));
	m_baud[2]->signal_handler().append(m_rs232_uart, FUNC(i8274_device::txca_w));

	CLOCK(config, m_baud[3], 9600 * 16);
	m_baud[3]->signal_handler().set(m_rs232_uart, FUNC(i8274_device::rxtxcb_w));

	// U90 Port A
	rs232_port_device &port_a(RS232_PORT(config, "port_a", periph_devices, "pca"));
	port_a.rxd_handler().set(FUNC(ibm5085_state::port_rxd_w<0>));
	port_a.cts_handler().set(m_periph12_uart, FUNC(i8274_device::ctsa_w));
	port_a.dcd_handler().set(m_periph12_uart, FUNC(i8274_device::dcda_w));
	m_periph12_uart->out_txda_callback().set(port_a, FUNC(rs232_port_device::write_txd));
	m_periph12_uart->out_txda_callback().append(FUNC(ibm5085_state::uart_txd_w<0>));
	m_periph12_uart->out_rtsa_callback().set(port_a, FUNC(rs232_port_device::write_rts));
	m_periph12_uart->out_dtra_callback().set(port_a, FUNC(rs232_port_device::write_dtr));

	// U90 Port B
	rs232_port_device &port_b(RS232_PORT(config, "port_b", periph_devices, nullptr));
	port_b.rxd_handler().set(FUNC(ibm5085_state::port_rxd_w<1>));
	port_b.cts_handler().set(m_periph12_uart, FUNC(i8274_device::ctsb_w));
	port_b.dcd_handler().set(m_periph12_uart, FUNC(i8274_device::dcdb_w));
	m_periph12_uart->out_txdb_callback().set(port_b, FUNC(rs232_port_device::write_txd));
	m_periph12_uart->out_txdb_callback().append(FUNC(ibm5085_state::uart_txd_w<1>));
	m_periph12_uart->out_rtsb_callback().set(port_b, FUNC(rs232_port_device::write_rts));
	m_periph12_uart->out_dtrb_callback().set(port_b, FUNC(rs232_port_device::write_dtr));

	// U111 Port A
	rs232_port_device &port_c(RS232_PORT(config, "port_c", periph_devices, nullptr));
	port_c.rxd_handler().set(FUNC(ibm5085_state::port_rxd_w<2>));
	port_c.cts_handler().set(m_periph34_uart, FUNC(i8274_device::ctsa_w));
	port_c.dcd_handler().set(m_periph34_uart, FUNC(i8274_device::dcda_w));
	m_periph34_uart->out_txda_callback().set(port_c, FUNC(rs232_port_device::write_txd));
	m_periph34_uart->out_txda_callback().append(FUNC(ibm5085_state::uart_txd_w<2>));
	m_periph34_uart->out_rtsa_callback().set(port_c, FUNC(rs232_port_device::write_rts));
	m_periph34_uart->out_dtra_callback().set(port_c, FUNC(rs232_port_device::write_dtr));

	// U111 Port B
	rs232_port_device &port_d(RS232_PORT(config, "port_d", default_rs232_devices, nullptr));
	port_d.rxd_handler().set(FUNC(ibm5085_state::port_rxd_w<3>));
	port_d.cts_handler().set(m_periph34_uart, FUNC(i8274_device::ctsb_w));
	port_d.dcd_handler().set(m_periph34_uart, FUNC(i8274_device::dcdb_w));
	m_periph34_uart->out_txdb_callback().set(port_d, FUNC(rs232_port_device::write_txd));
	m_periph34_uart->out_txdb_callback().append(FUNC(ibm5085_state::uart_txd_w<3>));
	m_periph34_uart->out_rtsb_callback().set(port_d, FUNC(rs232_port_device::write_rts));
	m_periph34_uart->out_dtrb_callback().set(port_d, FUNC(rs232_port_device::write_dtr));

	// U133 Port A
	rs232_port_device &serial1(RS232_PORT(config, "serial1", default_rs232_devices, nullptr));
	serial1.rxd_handler().set(FUNC(ibm5085_state::port_rxd_w<4>));
	serial1.cts_handler().set(m_rs232_uart, FUNC(i8274_device::ctsa_w));
	serial1.dcd_handler().set(m_rs232_uart, FUNC(i8274_device::dcda_w));
	m_rs232_uart->out_txda_callback().set(serial1, FUNC(rs232_port_device::write_txd));
	m_rs232_uart->out_txda_callback().append(FUNC(ibm5085_state::uart_txd_w<4>));
	m_rs232_uart->out_rtsa_callback().set(serial1, FUNC(rs232_port_device::write_rts));
	m_rs232_uart->out_dtra_callback().set(serial1, FUNC(rs232_port_device::write_dtr));

	// U133 Port B
	rs232_port_device &serial2(RS232_PORT(config, "serial2", default_rs232_devices, nullptr));
	serial2.rxd_handler().set(FUNC(ibm5085_state::port_rxd_w<5>));
	serial2.cts_handler().set(m_rs232_uart, FUNC(i8274_device::ctsb_w));
	serial2.dcd_handler().set(m_rs232_uart, FUNC(i8274_device::dcdb_w));
	m_rs232_uart->out_txdb_callback().set(serial2, FUNC(rs232_port_device::write_txd));
	m_rs232_uart->out_txdb_callback().append(FUNC(ibm5085_state::uart_txd_w<5>));
	m_rs232_uart->out_rtsb_callback().set(serial2, FUNC(rs232_port_device::write_rts));
	m_rs232_uart->out_dtrb_callback().set(serial2, FUNC(rs232_port_device::write_dtr));

	config.set_default_layout(layout_ibm5085);

}

ROM_START(ibm50852a)
	ROM_REGION16_BE(0x8000, "att_rom", 0)
	ROM_LOAD16_BYTE("6002904p009.bin", 0x00000, 0x4000, CRC(9fadd77f) SHA1(d03036abc57d09748eac3a73e8cc9b8da18d1d53))
	ROM_LOAD16_BYTE("6002904p010.bin", 0x00001, 0x4000, CRC(99e7fd02) SHA1(adc35b570b4089b4992e06916922e9847371585d))
ROM_END

} // anonymous namespace

/*   YEAR   NAME       PARENT  COMPAT  MACHINE    INPUT   CLASS          INIT         COMPANY                             FULLNAME               FLAGS */
COMP(1986,  ibm50852a, 0,      0,      ibm50852a, ibm5085,ibm5085_state, empty_init,  "International Business Machines",  "IBM 5085 2A",         MACHINE_NOT_WORKING | MACHINE_NO_SOUND)
