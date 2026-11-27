// license:BSD-3-Clause
// copyright-holders:Chris Simmons

#ifndef MAME_IBM_RTPC_AFPA_H
#define MAME_IBM_RTPC_AFPA_H

#pragma once

#include "cpu/romp/romp.h"

class rtpc_afpa_device
	: public device_t
	, public romp_fpa_interface
{
public:
	rtpc_afpa_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

	// romp_fpa_interface implementation
	virtual bool fpa_load(offs_t address, u32 &data, bool unprivileged) override;
	virtual bool fpa_store(offs_t address, u32 data, bool unprivileged) override;
	virtual bool fpa_dma(offs_t address, u32 data, bool unprivileged,
		std::function<bool(offs_t, u32 &)> mem_load, std::function<bool(offs_t, u32)> mem_store) override;

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	u32 &reg(unsigned r) { return m_regs[(m_task << 6) | (r & 63)]; }
	double get_long(unsigned r);
	void set_long(unsigned r, double v);
	float get_short(unsigned r) { u32 const v = reg(r); return std::bit_cast<float>(v); }
	void set_short(unsigned r, float v) { reg(r) = std::bit_cast<u32>(v); }

	bool execute(u32 command, u32 *data, bool store, bool unprivileged);
	bool arithmetic(u8 opcode, unsigned op1, unsigned op2);
	void compare(double a, double b);
	s32 to_word(double v, int mode);
	void set_rounding();

	u32 m_regs[32 * 64];        // 32 register sets of 64 registers
	u32 m_status[32];           // FPASR per register set
	u32 m_fpir[32];             // instruction register per register set
	u64 m_cs[4096];             // control store (loaded by the VRM, not executed: commands are emulated)
	u8 m_task;                  // task ID register
	u8 m_dma_length;            // DMA length register (multiple transfers), 0 = 64 words
	bool m_locked;
	bool m_cs_access;           // control store access mode (until DISCS)
	bool m_diagnostic;          // POST diagnostic microcode loaded (until the first LOCKFP)
	unsigned m_logged;
	unsigned m_mode_logged;
};

DECLARE_DEVICE_TYPE(RTPC_AFPA, rtpc_afpa_device)

#endif // MAME_IBM_RTPC_AFPA_H
