
#ifndef MAME_IBM_IBM5085_SI_H
#define MAME_IBM_IBM5085_SI_H

#pragma once

#include "cpu/m68000/m68010.h"
#include "machine/upd765.h"
#include "imagedev/floppy.h"
#include "machine/am9516.h"
#include "machine/mc6844.h"
#include "machine/sdlc_link.h"
#include "machine/sdlc_split.h"
#include "machine/wd1933.h"
#include "imagedev/bitbngr.h"

class ibm5085_si_device : public device_t
{
public:
	ibm5085_si_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);
	void host_map(address_map &map) ATTR_COLD;
	auto int_callback() { return m_int_cb.bind(); }

	// level 6 acknowledge from the host: returns the vector and drops that request
	u8 host_iack();
    
    auto bus_read()  { return m_bus_r.bind(); }
	auto bus_write() { return m_bus_w.bind(); }

protected:
	// device_t implementation
	virtual tiny_rom_entry const *device_rom_region() const override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_post_load() override;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

private:
	void cpu_map(address_map &map) ATTR_COLD;

	required_device<m68010_device> m_cpu;
	required_region_ptr<u16> m_rom;
	required_shared_ptr<u16> m_sram;
	memory_bank_creator m_page0_bank;  // 000000-0007FF -> SRAM offset 0x3800
	memory_bank_creator m_ff8_bank;    // FF8000-FF8FFF -> SRAM offset 0x0000
    memory_view m_bootvect;
	required_device<upd765a_device> m_fdc;
	required_device<floppy_connector> m_floppy;
	devcb_write_line m_int_cb;
    required_device<z8016_device> m_udc;
    devcb_read16  m_bus_r;
	devcb_write16 m_bus_w;

	emu_timer *m_boot_timer = nullptr;
	TIMER_CALLBACK_MEMBER(boot_timeout);

    void doorbell_w(u8 data);
	void motor_w(u8 data);
	void fdc_int_w(int state);
	void attention_w(u16 data);
	void update_host_int();

	int m_fdc_int = 0;
	bool m_fdc_pending = false;     // FDC request latched on its rising edge
	bool m_attention = false;       // set by the SI CPU writing FFB000
    void dma_map(address_map &map) ATTR_COLD;

	// host link: WD1935 SDLC controller fed by an MC6844 DMA controller
	required_device<mc6844_device> m_dma;
	required_device<wd1935_device> m_sdlc;
	required_device<bitbanger_device> m_link;
	required_ioport m_config;
	emu_timer *m_poll = nullptr;

	u8 m_latch = 0;             // line control latch FFA008-FFA00F
	int m_dtr = 0;              // WD1935 DTR output
	u8 m_dma_channel = 0;       // channel of the current 6844 transfer
	bool m_link_connected = false;
	std::unique_ptr<sdlc_bitbanger_link> m_linkio;
	std::unique_ptr<sdlc_primary_stand_in> m_stand_in;
	bool m_split = false;

	void latch_w(offs_t offset, u8 data);
	bool wrapped() const { return BIT(m_latch, 2); }
	void update_modem();
	void reset_peripherals(int state);
	void link_tx(std::vector<u8> const &frame);
	TIMER_CALLBACK_MEMBER(link_poll);
};

DECLARE_DEVICE_TYPE(IBM5085_SI, ibm5085_si_device)

#endif // MAME_IBM_IBM5085_SI_H
