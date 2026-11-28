// license:BSD-3-Clause
// copyright-holders:Christopher Simmons

#include "emu.h"
#include "ibm5085_si.h"

#define LOG_LATCH (1U << 1)   // line latch changes (one per transmitted frame)

//#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(IBM5085_SI, ibm5085_si_device, "ibm5085_si", "IBM 5085 SI Board")

ibm5085_si_device::ibm5085_si_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, IBM5085_SI, tag, owner, clock)
	, m_cpu(*this, "cpu")       // tags are relative to this device: full path is ":<device tag>:cpu"
	, m_rom(*this, "rom")
	, m_sram(*this, "sram")
	, m_page0_bank(*this, "page0_bank")
	, m_ff8_bank(*this, "ff8_bank")
    , m_bootvect(*this, "bootvect")
	, m_fdc(*this, "fdc")
	, m_floppy(*this, "fdc:2")
	, m_int_cb(*this)
    , m_udc(*this, "udc")
    , m_bus_r(*this, 0xffff)
	, m_bus_w(*this)
	, m_dma(*this, "dma")
	, m_sdlc(*this, "sdlc")
	, m_link(*this, "link")
	, m_config(*this, "CONFIG")
{
}

static void si_floppies(device_slot_interface &device)
{	
	device.option_add("35dd", FLOPPY_35_DD);
}

void ibm5085_si_device::device_add_mconfig(machine_config &config)
{
	M68010(config, m_cpu, 8'000'000);   // PLACEHOLDER clock
	m_cpu->set_addrmap(AS_PROGRAM, &ibm5085_si_device::cpu_map);
	m_cpu->reset_cb().set(FUNC(ibm5085_si_device::reset_peripherals));

	UPD765A(config, m_fdc, 8'000'000, true, true);
	m_fdc->intrq_wr_callback().set(FUNC(ibm5085_si_device::fdc_int_w));
	FLOPPY_CONNECTOR(config, m_floppy, si_floppies, "35dd", floppy_image_device::default_pc_floppy_formats);

    Z8016(config, m_udc, 4'000'000);
    for (unsigned s = z8016_device::IO; s <= z8016_device::NORMAL_MEM; s++)
        m_udc->set_addrmap(s, &ibm5085_si_device::dma_map);

    m_fdc->drq_wr_callback().set(m_udc, FUNC(z8016_device::dreq_w<0>)).invert();
    m_udc->flyby_byte_r<0>().set(m_fdc, FUNC(upd765a_device::dma_r));
    m_udc->flyby_byte_w<0>().set(m_fdc, FUNC(upd765a_device::dma_w));
    m_udc->out_eop().set(m_fdc, FUNC(upd765a_device::tc_line_w)).invert();

	// Host link, the same arrangement as the 5080 Attachment Adapter at the other end of the coax.
	// The 6844's 16-bit addresses select FFxxxx in the SI processor's space: the firmware's
	// transmit/receive buffers are at 8000/8400 (FF8000 SRAM) and C800/CC00 (FFC000 SRAM).
	MC6844(config, m_dma, 2'000'000);   // PLACEHOLDER clock
	m_dma->in_memr_callback().set([this] (offs_t offset) { return m_cpu->space(AS_PROGRAM).read_byte(0xff0000 | (offset & 0xffff)); });
	m_dma->out_memw_callback().set([this] (offs_t offset, u8 data) { m_cpu->space(AS_PROGRAM).write_byte(0xff0000 | (offset & 0xffff), data); });
	m_dma->out_iow_callback<0>().set([this] (u8 data) { m_sdlc->write(3, data); });   // transmit holding register
	m_dma->in_ior_callback<2>().set([this] () { return m_sdlc->read(4); });           // receive holding register
	m_dma->out_txak_callback().set([this] (u8 data) { m_dma_channel = data; });
	m_dma->out_dend_callback().set([this] (int state) { if (state && m_dma_channel == 0) m_sdlc->eob_w(1); });
	// PLACEHOLDER: the 6844 interrupt output is left unconnected, as on the attachment adapter;
	// the firmware's wrap test handler only services the WD1935

	WD1935(config, m_sdlc, 1'000'000);  // PLACEHOLDER bit rate
	m_sdlc->out_intrq().set_inputline(m_cpu, M68K_IRQ_6);
	m_sdlc->out_drqo().set(m_dma, FUNC(mc6844_device::dreq_w<0>));
	m_sdlc->out_drqi().set(m_dma, FUNC(mc6844_device::dreq_w<2>));
	m_sdlc->out_dtr().set([this] (int state) { m_dtr = state; update_modem(); });
	m_sdlc->set_frame_tx_callback(FUNC(ibm5085_si_device::link_tx));
	// wrapped, the line output loops back; otherwise the characters go onto the link as they are sent
	m_sdlc->out_line().set([this] (u16 data) { if (wrapped()) m_sdlc->line_w(data); else if (!m_split) m_linkio->stream_line(data); });

	BITBANGER(config, m_link, 0);
}

void ibm5085_si_device::cpu_map(address_map &map)
{
	// Everything the board doesn't decode itself goes out on the backplane as a bus master (the SI
	// firmware posts the received broadcast and the link counters into AP memory, e.g. $21E6A)
	map(0x000800, 0xfeffff).lrw16(
		NAME([this] (offs_t offset, u16 mem_mask) { return m_bus_r(offset + 0x800 / 2, mem_mask); }),
		NAME([this] (offs_t offset, u16 data, u16 mem_mask) { m_bus_w(offset + 0x800 / 2, data, mem_mask); }));

    map(0xfcf000, 0xfcf001).w(FUNC(ibm5085_si_device::doorbell_w)).umask16(0x00ff);

	map(0xff0000, 0xff3fff).rom().region("rom", 0);

	map(0xffc000, 0xffffff).ram().share(m_sram);
	map(0xff8000, 0xff8fff).bankrw(m_ff8_bank);
	map(0xffb000, 0xffb001).w(FUNC(ibm5085_si_device::attention_w));

	// The 6844 sits on an inverted data bus: the firmware writes complemented addresses and counts
	// (7FFF for buffer 8000) and control values (priority FA enables channels 0 and 2).
	map(0xff9000, 0xff901f).lrw8(
		NAME([this] (offs_t offset) { return u8(~m_dma->read(offset)); }),
		NAME([this] (offs_t offset, u8 data) { m_dma->write(offset, ~data); }));
	// WD1935 with register select inverted, as on the attachment adapter: FFA000 CR1, FFA001 CR2,
	// FFA002 CR3, FFA003 address, FFA004 interrupt/transmit holding, FFA005 status
	map(0xffa000, 0xffa007).lrw8(
		NAME([this] (offs_t offset) { return m_sdlc->read(7 - offset); }),
		NAME([this] (offs_t offset, u8 data) { m_sdlc->write(7 - offset, data); }));
	map(0xffa008, 0xffa00f).w(FUNC(ibm5085_si_device::latch_w));

	// Page 0: 000-7FF is local SRAM (vectors, variables, the reset stack at $700; the power-on test
	// covers exactly this range). From 800 up it is the backplane: the SI firmware's host mailbox is
	// at $B00-$B45, where the AP microcode posts commands ($B40) in its own lower DRAM and reads
	// results ($B00, $B20).
	map(0x000000, 0x0007ff).bankrw(m_page0_bank);

    map(0x000000, 0x000007).view(m_bootvect);
	m_bootvect[0](0x000000, 0x000007).rom().region("rom", 0);
}

void ibm5085_si_device::host_map(address_map &map)
{
	// The 68000 drives a byte write on both halves of the data bus, so the doorbell sees the data from
	// either byte. The AP's link start (code BF, $2EF0C) writes the even byte: move.b #2,$FCF000.
	map(0x000, 0x001).lw16(NAME([this] (u16 data, u16 mem_mask) {
		doorbell_w(ACCESSING_BITS_0_7 ? (data & 0xff) : (data >> 8));
	}));
	map(0xe00, 0xe00).rw(m_fdc, FUNC(upd765a_device::fifo_r), FUNC(upd765a_device::fifo_w));
	map(0xe01, 0xe01).r(m_fdc, FUNC(upd765a_device::msr_r));
    map(0xe02, 0xe02).lw8(NAME([this] (u8 data) { m_udc->addr_w(data); }));
    map(0xe04, 0xe05).rw(m_udc, FUNC(z8016_device::data_r), FUNC(z8016_device::data_w));
	map(0xe06, 0xe06).w(FUNC(ibm5085_si_device::motor_w));
}

void ibm5085_si_device::dma_map(address_map &map)
{
    map(0x000000, 0xffffff).lrw16(
        NAME([this] (offs_t offset, u16 mem_mask) {
             return m_bus_r(offset, mem_mask);
        }),
        NAME([this] (offs_t offset, u16 data, u16 mem_mask) {
            m_bus_w(offset, data, mem_mask);
        })
    );
}

void ibm5085_si_device::device_start()
{
	// PLACEHOLDER (fitted to the firmware and measured with CATIA 2026-11-27, the SRAM decode is not traced): page 0
	// is the bottom 2K of the 16K SRAM, and the receive ring starts just above it. With the 16K part ($3CB set by the
	// $FF8800/$FF8000 probe) the receive ring runs $FFC802-$FFF000 with no length limit on the 6844, so a frame
	// starting below $F000 may run on to $FFFFFF (CATIA's write frames are 4098 bytes; the 6844 address stops at
	// $FFFF). Replies are built just below the receive pointer; after a ring wrap they dip under $FFC802 into the top
	// of page 0 (at most 260 bytes, usually a 7-byte status at $FFC7FA). The 82S147 decode PROMs U47/U48
	// (1915500P1/P2, not dumped) would settle it.
	m_page0_bank->set_base(&m_sram[0]);
	m_ff8_bank->set_base(&m_sram[0x0000 / 2]);

    m_boot_timer = timer_alloc(FUNC(ibm5085_si_device::boot_timeout), this);

	save_item(NAME(m_fdc_int));
	save_item(NAME(m_fdc_pending));
	save_item(NAME(m_attention));
	save_item(NAME(m_latch));
	save_item(NAME(m_dtr));
	save_item(NAME(m_dma_channel));
	save_item(NAME(m_link_connected));

	m_poll = timer_alloc(FUNC(ibm5085_si_device::link_poll), this);
	m_linkio = std::make_unique<sdlc_bitbanger_link>(*m_link);
	m_stand_in = std::make_unique<sdlc_primary_stand_in>(*m_link, machine(),
			[this] (std::vector<u8> const &frame) { if (!wrapped()) m_sdlc->rx_frame(frame.data(), frame.size()); },
			[this] (std::string const &text) { LOG("%s", text); });

    // HACK: MAME's 68010 doesn't implement instruction continuation when returning
	// from a format $8 frame. The CPU check at FF35EE relies on it: its 68010 path
	// rewrites the fault address so the rerun of tst.w $1 succeeds. Make that path
	// skip the faulting instruction instead (clr.l ($a,a7) -> addq.l #4,($2,a7)).
	if (m_rom[0x3616 / 2] == 0x42af && m_rom[0x3618 / 2] == 0x000a)
	{
		m_rom[0x3616 / 2] = 0x58af;
		m_rom[0x3618 / 2] = 0x0002;
        m_rom[0x3ffe / 2] = 0x93ab;     // New checksum
	}
}

void ibm5085_si_device::device_post_load()
{
	m_linkio->wait_peer();
	m_stand_in->reset();
}

void ibm5085_si_device::device_reset()
{
    m_bootvect.select(0);
	m_boot_timer->adjust(attotime::from_usec(4));

	m_attention = false;
	update_host_int();

	m_latch = 0;
	m_dma_channel = 0;
	m_dma->dgrnt_w(1);
	update_modem();

	// the 5088 protocol expects quick responses, poll the link often
	m_poll->adjust(attotime::from_usec(25), 0, attotime::from_usec(25));
	m_split = (m_config->read() & 3) == 2;
	m_linkio->reset();
	m_linkio->set_sync(!m_split && BIT(m_config->read(), 0));
	m_stand_in->reset();
	m_stand_in->set_char_time(attotime::from_hz(m_sdlc->clock()) * 8);
}

static INPUT_PORTS_START(ibm5085_si)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x03, 0x02, "Link")
	PORT_CONFSETTING(0x02, "Local acknowledgement")
	PORT_CONFSETTING(0x01, "Raw frames, timing locked to the RT PC emulator")
	PORT_CONFSETTING(0x00, "Raw frames, free running")
INPUT_PORTS_END

ioport_constructor ibm5085_si_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(ibm5085_si);
}

// RESET instruction resets the link peripherals
void ibm5085_si_device::reset_peripherals(int state)
{
	if (state)
	{
		m_dma->reset();
		m_sdlc->reset();
		m_dma->dgrnt_w(1);
		m_latch = 0;
		update_modem();
	}
}

// Addressable latch at FFA008-FFA00F: A2-A0 select the bit, D7 is the data. Inferred from the
// firmware's wrap tests (FF1CAC-FF1E14): with bit 2 set the line is wrapped, bit 1 then reads back
// as RI, bit 3 as CD, and DTR as DSR. The other bits are unknown.
void ibm5085_si_device::latch_w(offs_t offset, u8 data)
{
	u8 const old = m_latch;
	if (BIT(data, 7))
		m_latch |= 1 << offset;
	else
		m_latch &= ~(1 << offset);

	if (old != m_latch)
	{
		LOGMASKED(LOG_LATCH, "line latch %02x (%s)\n", m_latch, machine().describe_context());
		update_modem();
	}
}

void ibm5085_si_device::update_modem()
{
	if (wrapped())
	{
		// PLACEHOLDER: wrap path inferred from the firmware's tests
		m_sdlc->dsr_w(m_dtr);
		m_sdlc->cd_w(BIT(m_latch, 3));
		m_sdlc->ri_w(BIT(m_latch, 1));
	}
	else
	{
		// PLACEHOLDER: the coax interface's modem inputs are unknown. Asserting DSR and CD while a link
		// is attached fails the AP's group 5 line test (LED 50), so leave them off.
		m_sdlc->dsr_w(0);
		m_sdlc->cd_w(0);
		m_sdlc->ri_w(0);
	}
}

void ibm5085_si_device::link_tx(std::vector<u8> const &frame)
{
	if (m_split && !wrapped())
		m_stand_in->tx_frame(frame);
	// otherwise the characters were already streamed onto the link (out_line)
}

TIMER_CALLBACK_MEMBER(ibm5085_si_device::link_poll)
{
	bool const connected = m_link->exists();
	if (connected != m_link_connected)
	{
		m_link_connected = connected;
		update_modem();
	}

	if (m_split)
	{
		m_stand_in->poll();
		return;
	}

	m_linkio->poll_stream(
			[this] (u8 data) { if (!wrapped()) m_sdlc->rx_byte(data); },
			[this] () { if (!wrapped()) m_sdlc->rx_end(); },
			[this] () { if (!wrapped()) m_sdlc->rx_abort(); });
}

void ibm5085_si_device::doorbell_w(u8 data)
{
    if (!BIT(data, 0))
    {
        LOG("Set IRQ4\n");
        m_cpu->set_input_line(M68K_IRQ_4, ASSERT_LINE);
    } else
    {
        LOG("Clear IRQ4\n");
        m_cpu->set_input_line(M68K_IRQ_4, CLEAR_LINE);
    }
}

void ibm5085_si_device::motor_w(u8 data)
{
	if (floppy_image_device *f = m_floppy->get_device())
		f->mon_w(!BIT(data, 0));
}

void ibm5085_si_device::fdc_int_w(int state)
{
	if (state && !m_fdc_int)
		m_fdc_pending = true;
	m_fdc_int = state;
	update_host_int();
}

// The SI firmware writes FFB000 after posting a result in the mailbox. The microcode expects a
// level 6 interrupt with vector $61 for it (test $50); the diskette controller uses $62.
void ibm5085_si_device::attention_w(u16 data)
{
	LOG("attention to host (%s)\n", machine().describe_context());
	m_attention = true;
	update_host_int();
}

void ibm5085_si_device::update_host_int()
{
	m_int_cb((m_attention || m_fdc_pending) ? ASSERT_LINE : CLEAR_LINE);
}

u8 ibm5085_si_device::host_iack()
{
	u8 vector = 0x0f;                   // PLACEHOLDER: nothing pending (uninitialised interrupt vector)
	if (m_attention)
	{
		m_attention = false;
		vector = 0x61;
	}
	else if (m_fdc_pending)
	{
		m_fdc_pending = false;
		vector = 0x62;
	}
	if (!machine().side_effects_disabled())
		update_host_int();
	return vector;
}

TIMER_CALLBACK_MEMBER(ibm5085_si_device::boot_timeout)
{
	m_bootvect.disable();
}

ROM_START(ibm5085_si)
	ROM_REGION16_BE(0x4000, "rom", 0)
	ROM_LOAD16_BYTE("1915517p099.bin", 0x0000, 0x2000, CRC(f13a9475) SHA1(01a0e50f9cac3592d5d3a701d208fb7a9672a380))
	ROM_LOAD16_BYTE("1915517p098.bin", 0x0001, 0x2000, CRC(d646a1f0) SHA1(a6d97cbae98a0d4e81293c65c51349289285da0a))
ROM_END

tiny_rom_entry const *ibm5085_si_device::device_rom_region() const
{
	return ROM_NAME(ibm5085_si);
}
