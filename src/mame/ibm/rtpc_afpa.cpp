// license:BSD-3-Clause
// copyright-holders:Chris Simmons

/*
 * IBM RT PC Advanced Floating-Point Accelerator (AFPA, also sold as the EAFPA on the enhanced models).
 *
 * Sources:
 *   - IBM RT PC Hardware Technical Reference Volume I, 75X0232, TNL SN20-9844 (March 1987), section 4
 *
 * The board (ADSP-3210 multiplier, ADSP-3221 ALU, ADSP-1401 sequencer and a 4096 x 64 writable control store)
 * decodes commands from the address of a ROMP load or store in segment FF (PIO); segment FE is enhanced DMA,
 * only with the Advanced Processor Card. Address bits (IBM numbering, bit 0 = MSB):
 *   8-9 OP1 extension, 10-11 OP2 extension, 12-13 data source (01 immediate to OP2, 10 to OP1),
 *   14-21 opcode, 22-25 OP1, 26-29 OP2, 30-31 TS.
 * The register file holds 32 sets of 64 32-bit registers; the task ID register (TSKSWU) selects the set.
 * Long operands occupy an even/odd register pair, high word first.
 *
 * This is a high-level model: the control store is kept (WCS/RCS) but not executed, and the documented
 * commands are performed with host IEEE arithmetic.
 *
 * TODO:
 *   - numeric exceptions (TFT, program check on the following command), trapping compares
 *   - FPIR contents on exceptions
 */

#include "emu.h"
#include "rtpc_afpa.h"

#include <cfenv>
#include <cmath>

#define LOG_CMD     (1U << 1)
#define LOG_UNKNOWN (1U << 2)
#define LOG_MODE    (1U << 3)
#define LOG_CS      (1U << 4)

#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(RTPC_AFPA, rtpc_afpa_device, "rtpc_afpa", "IBM RT PC Advanced Floating-Point Accelerator")

namespace {

// status register bits (IBM bit n = 1 << (31 - n))
enum status_mask : u32
{
	ST_KILL = 0x8000'0000, // 0: user traps enabled
	ST_XCP  = 0x4000'0000, // 1: any flag set
	ST_CO   = 0x0000'8000, // 16: conforming operation
	ST_AB   = 0x0000'4000, // 17: aborted command
	ST_BE   = 0x0000'2000, // 18: bus exception
	ST_TX   = 0x0000'1000, // 19: task exception
	ST_PCD  = 0x0000'0800, // 20: program check disable
	ST_N    = 0x0000'0400, // 21: compare result
	ST_Z    = 0x0000'0200, // 22: compare result
	ST_RM   = 0x0000'0180, // 23-24: rounding mode
	ST_UFE  = 0x0000'0008, // 28: underflow enable
	ST_TFT  = 0x0000'0007, // 29-31: task fault type
};

enum opcode : u8
{
	CWL = 0x03, CWS = 0x07, CLS = 0x16, CSL = 0x1b,
	RLW = 0x23, RSW = 0x27, TLW = 0x2b, TSW = 0x2f, FLW = 0x3b, FSW = 0x3f,
	WTSTR = 0x0f, RDSTR = 0x37,
	ADDL = 0x40, ADDS = 0x41, MODL = 0x42, COPL = 0x44, COPS = 0x45,
	COML = 0x48, COMS = 0x49, COMTL = 0x4a, COMTS = 0x4b,
	SUBL = 0x50, SUBS = 0x51, ATAN2L = 0x52, NEGL = 0x54, NEGS = 0x55, LOGBL = 0x56,
	DIVL = 0x60, DIVS = 0x61, REML = 0x62, SQRL = 0x64, SQRS = 0x65,
	MULL = 0x70, MULS = 0x71, SCALBL = 0x72, ABSL = 0x74, ABSS = 0x75,
	TSKSWU = 0x8f, WTFR = 0x94, LOCKFP = 0x9c, TSKSWD = 0x9d, NOOP = 0x9f,
	RDSCX = 0xb7, WTIR = 0xbb, RDFR = 0xbc, RDIR = 0xbf,
	SINL = 0xc0, COSL = 0xc2, TANL = 0xc4, INTL = 0xca, ATANL = 0xd4, EXPL = 0xd8, LOGL = 0xdc, LOG10L = 0xde,
};

} // anonymous namespace

rtpc_afpa_device::rtpc_afpa_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, RTPC_AFPA, tag, owner, clock)
	, romp_fpa_interface(mconfig, *this)
{
}

void rtpc_afpa_device::device_start()
{
	save_item(NAME(m_regs));
	save_item(NAME(m_status));
	save_item(NAME(m_fpir));
	save_item(NAME(m_cs));
	save_item(NAME(m_task));
	save_item(NAME(m_dma_length));
	save_item(NAME(m_locked));
	save_item(NAME(m_cs_access));
	save_item(NAME(m_diagnostic));

	std::fill(std::begin(m_regs), std::end(m_regs), 0);
	std::fill(std::begin(m_cs), std::end(m_cs), 0);
	m_logged = 0;
	m_mode_logged = 0;
}

void rtpc_afpa_device::device_reset()
{
	std::fill(std::begin(m_status), std::end(m_status), ST_UFE);
	std::fill(std::begin(m_fpir), std::end(m_fpir), 0);
	m_task = 0;
	m_dma_length = 0;
	m_locked = true;        // power on state is locked
	m_cs_access = true;
	m_diagnostic = true;
}

double rtpc_afpa_device::get_long(unsigned r)
{
	r &= 62;
	return std::bit_cast<double>((u64(reg(r)) << 32) | reg(r + 1));
}

void rtpc_afpa_device::set_long(unsigned r, double v)
{
	r &= 62;
	u64 const bits = std::bit_cast<u64>(v);
	reg(r) = u32(bits >> 32);
	reg(r + 1) = u32(bits);
}

void rtpc_afpa_device::set_rounding()
{
	static constexpr int modes[] = { FE_TONEAREST, FE_TOWARDZERO, FE_DOWNWARD, FE_UPWARD };
	std::fesetround(modes[(m_status[m_task] & ST_RM) >> 7]);
}

s32 rtpc_afpa_device::to_word(double v, int mode)
{
	double r;
	switch (mode)
	{
	case 0: set_rounding(); r = std::nearbyint(v); std::fesetround(FE_TONEAREST); break;  // round
	case 1: r = std::trunc(v); break;
	default: r = std::floor(v); break;
	}
	if (std::isnan(r))
		return s32(0x8000'0000);
	if (r >= 2147483647.0)
		return 0x7fff'ffff;
	if (r <= -2147483648.0)
		return s32(0x8000'0000);
	return s32(r);
}

void rtpc_afpa_device::compare(double a, double b)
{
	// N,Z: 00 source < destination, 01 equal, 10 greater, 11 unordered
	u32 &st = m_status[m_task];
	st &= ~(ST_N | ST_Z);
	if (std::isnan(a) || std::isnan(b))
		st |= ST_N | ST_Z;
	else if (a == b)
		st |= ST_Z;
	else if (a > b)
		st |= ST_N;
}

bool rtpc_afpa_device::arithmetic(u8 op, unsigned op1, unsigned op2)
{
	set_rounding();
	bool ok = true;
	switch (op)
	{
	case ABSS: set_short(op2, std::fabs(get_short(op1))); break;
	case ABSL: set_long(op2, std::fabs(get_long(op1))); break;
	case ADDS: set_short(op2, get_short(op2) + get_short(op1)); break;
	case ADDL: set_long(op2, get_long(op2) + get_long(op1)); break;
	case SUBS: set_short(op2, get_short(op2) - get_short(op1)); break;
	case SUBL: set_long(op2, get_long(op2) - get_long(op1)); break;
	case MULS: set_short(op2, get_short(op2) * get_short(op1)); break;
	case MULL: set_long(op2, get_long(op2) * get_long(op1)); break;
	case DIVS: set_short(op2, get_short(op2) / get_short(op1)); break;
	case DIVL: set_long(op2, get_long(op2) / get_long(op1)); break;
	case NEGS: set_short(op2, -get_short(op1)); break;
	case NEGL: set_long(op2, -get_long(op1)); break;
	case COPS: reg(op2) = reg(op1); break;
	case COPL: { u32 const hi = reg(op1 & 62), lo = reg((op1 & 62) + 1); reg(op2 & 62) = hi; reg((op2 & 62) + 1) = lo; } break;
	case COMS: case COMTS: compare(get_short(op1), get_short(op2)); break;
	case COML: case COMTL: compare(get_long(op1), get_long(op2)); break;
	case CSL: set_long(op2, double(get_short(op1))); break;
	case CLS: set_short(op2, float(get_long(op1))); break;
	case CWS: set_short(op2, float(s32(reg(op1)))); break;
	case CWL: set_long(op2, double(s32(reg(op1)))); break;
	case RSW: reg(op2) = u32(to_word(get_short(op1), 0)); break;
	case RLW: reg(op2) = u32(to_word(get_long(op1), 0)); break;
	case TSW: reg(op2) = u32(to_word(get_short(op1), 1)); break;
	case TLW: reg(op2) = u32(to_word(get_long(op1), 1)); break;
	case FSW: reg(op2) = u32(to_word(get_short(op1), 2)); break;
	case FLW: reg(op2) = u32(to_word(get_long(op1), 2)); break;
	case SQRS: set_short(op2, std::sqrt(get_short(op1))); break;
	case SQRL: set_long(op2, std::sqrt(get_long(op1))); break;
	case MODL: set_long(op2, std::fmod(get_long(op2), get_long(op1))); break;
	case REML: set_long(op2, std::remainder(get_long(op2), get_long(op1))); break;
	case SCALBL: set_long(op2, std::ldexp(get_long(op2), int(get_long(op1)))); break;
	case LOGBL: set_long(op2, std::logb(get_long(op1))); break;
	case INTL: set_long(op2, std::trunc(get_long(op1))); break;
	case SINL: set_long(op2, std::sin(get_long(op1))); break;
	case COSL: set_long(op2, std::cos(get_long(op1))); break;
	case TANL: set_long(op2, std::tan(get_long(op1))); break;
	case ATANL: set_long(op2, std::atan(get_long(op1))); break;
	case ATAN2L: set_long(op2, std::atan2(get_long(op1), get_long(op2))); break;   // PLACEHOLDER: operand order
	case EXPL: set_long(op2, std::exp(get_long(op1))); break;
	case LOGL: set_long(op2, std::log(get_long(op1))); break;
	case LOG10L: set_long(op2, std::log10(get_long(op1))); break;
	default: ok = false; break;
	}
	std::fesetround(FE_TONEAREST);
	if (ok)
		m_status[m_task] |= ST_CO;
	return ok;
}

bool rtpc_afpa_device::execute(u32 command, u32 *data, bool store, bool unprivileged)
{
	unsigned const op1 = (BIT(command, 22, 2) << 4) | BIT(command, 6, 4);
	unsigned const op2 = (BIT(command, 20, 2) << 4) | BIT(command, 2, 4);
	unsigned const ds = BIT(command, 18, 2);
	u8 const op = BIT(command, 10, 8);

	if (ds != 3 || (VERBOSE & LOG_CS))
	LOGMASKED(LOG_CMD, "%s %06x op %02x ds %d op1 %02x op2 %02x data %08x (%s)\n", store ? "st" : "ld",
		command, op, ds, op1, op2, store ? *data : 0, machine().describe_context());

	m_fpir[m_task] = (store ? 0x4000'0000 : 0) | 0x2000'0000 | 0x0400'0000 | (unprivileged ? 0x0200'0000 : 0) | 0x0100'0000 | command;

	// control store access: DS = 11, OP2 extension = 01, address in bits 14-29, bit 31 selects the half
	if (ds == 3)
	{
		if (unprivileged)
			return false;
		unsigned const address = BIT(command, 2, 16) & 0xfff;
		unsigned const shift = BIT(command, 0) ? 0 : 32;
		if (store)
			m_cs[address] = (m_cs[address] & ~(u64(0xffff'ffffU) << shift)) | (u64(*data) << shift);
		else
			*data = u32(m_cs[address] >> shift);
		return true;
	}

	// privileged commands, valid while locked
	switch (op)
	{
	case TSKSWU:
	case TSKSWD:
		if (!store || unprivileged)
			break;
		if (m_mode_logged < 50)
		{
			m_mode_logged++;
			LOGMASKED(LOG_MODE, "%s task %d (%s)\n", op == TSKSWU ? "TSKSWU" : "TSKSWD", *data & 31, machine().describe_context());
		}
		m_task = *data & 31;
		m_locked = false;
		return true;
	case LOCKFP:
		if (!store || unprivileged)
			break;
		// PLACEHOLDER: AIX locks the board for processes without a register set and expects the exception
		// from their first command to reach its FPA handler (which allocates a set); the VRM reports that
		// exception as a memory fault here (how real hardware identifies it is not yet known), so LOCKFP
		// does not lock and such commands use the current register set
		LOGMASKED(LOG_MODE, "LOCKFP ignored%s (%s)\n", m_diagnostic ? ", diagnostic commands no longer accepted" : "", machine().describe_context());
		m_diagnostic = false;
		return true;
	case RDSCX:
		if (store || unprivileged)
			break;
		*data = m_status[m_task];
		m_status[m_task] &= ~(ST_AB | ST_BE | ST_TX | ST_TFT);
		return true;
	case NOOP:
		if (!store)
		{
			// DISCS: leave control store access mode
			if (unprivileged)
				break;
			LOGMASKED(LOG_MODE, "DISCS (%s)\n", machine().describe_context());
			m_cs_access = false;
			*data = 0;
			return true;
		}
		break;
	}

	if (m_locked && !m_diagnostic)
	{
		LOGMASKED(LOG_UNKNOWN, "%s %06x while locked (%s)\n", store ? "st" : "ld", command, machine().describe_context());
		m_status[m_task] = (m_status[m_task] & ~ST_TFT) | ST_TX | 7;
		return false;
	}

	if (!store)
	{
		switch (op)
		{
		case RDFR: *data = reg(op1); return true;
		case RDSTR: *data = m_status[m_task]; return true;
		case RDIR: *data = m_fpir[m_task]; return true;
		default: break;
		}
	}
	else
	{
		switch (op)
		{
		case WTFR: reg(op2) = *data; return true;
		case WTSTR: m_status[m_task] = (m_status[m_task] & ~0xffc0'07e8U) | (*data & 0xffc0'07e8U); return true;
		case WTIR: m_fpir[m_task] = *data; return true;
		case NOOP:
			if (ds == 2)
				reg(op1) = *data;
			return true;
		default:
			// immediate data, high half of a long operand
			if (ds == 1)
				reg(op2) = *data;
			else if (ds == 2)
				reg(op1) = *data;
			if (arithmetic(op, op1, op2))
				return true;
			break;
		}
	}

	// PLACEHOLDER: the VRM POST (lfloat) loads diagnostic microcode which implements undocumented commands
	// (opcodes 01, 03, 05, 06, 07, 15, 98); ignore those until the POST locks the board after initialising
	// every register set, rather than raising a program check
	if (m_diagnostic)
	{
		if (m_logged < 200)
		{
			m_logged++;
			LOGMASKED(LOG_UNKNOWN, "diagnostic %s %06x op %02x data %08x ignored (%s)\n", store ? "st" : "ld",
				command, op, *data, machine().describe_context());
		}
		return true;
	}

	if (m_logged < 200)
	{
		m_logged++;
		LOGMASKED(LOG_UNKNOWN, "unknown %s %06x op %02x ds %d op1 %02x op2 %02x (%s)\n", store ? "st" : "ld",
			command, op, ds, op1, op2, machine().describe_context());
	}
	m_status[m_task] = (m_status[m_task] & ~ST_TFT) | ST_TX | 7;
	return false;
}

bool rtpc_afpa_device::fpa_load(offs_t address, u32 &data, bool unprivileged)
{
	data = 0;

	// enhanced dma segment: the I/O interface module on the Advanced Processor Card decodes the transfer
	// control bits (OP2 extension and DS); 0111 with LL = 11 reads its length register, and any other load
	// is passed through to the processor channel as a normal request (Technical Reference, appendix B)
	if ((address >> 24) == 0xfe && BIT(address, 18, 4) == 0b0111 && BIT(address, 0, 2) == 3)
	{
		data = m_dma_length;
		return true;
	}

	return execute(address & 0x00ff'ffffU, &data, false, unprivileged);
}

bool rtpc_afpa_device::fpa_store(offs_t address, u32 data, bool unprivileged)
{
	return execute(address & 0x00ff'ffffU, &data, true, unprivileged);
}

bool rtpc_afpa_device::fpa_dma(offs_t address, u32 data, bool unprivileged,
	std::function<bool(offs_t, u32 &)> mem_load, std::function<bool(offs_t, u32)> mem_store)
{
	u32 const command = address & 0x00ff'ffffU;
	unsigned const op1 = (BIT(command, 22, 2) << 4) | BIT(command, 6, 4);
	unsigned const op2 = (BIT(command, 20, 2) << 4) | BIT(command, 2, 4);
	unsigned const ds = BIT(command, 18, 2);
	u8 const op = BIT(command, 10, 8);
	unsigned const ts = BIT(command, 0, 2);

	LOGMASKED(LOG_CMD, "dma %06x op %02x ds %d op1 %02x op2 %02x ts %d address %08x (%s)\n",
		command, op, ds, op1, op2, ts, data, machine().describe_context());

	// write length register: OP2 extension 01, DS 11, opcode 9F, TS 11; the data is the length
	if (ds == 3 && BIT(command, 20, 2) == 1 && op == NOOP)
	{
		m_dma_length = data & 0x3f;
		return true;
	}

	unsigned const words = (ts == 1) ? 1 : (ts == 2) ? 2 : m_dma_length ? m_dma_length : 64;
	if (!ts)
		return false;

	// read register sequential: OP2 extension 11, DS 11, opcode 9F (registers from OP1 to memory)
	if (ds == 3 && op == NOOP)
	{
		for (unsigned i = 0; i < words; i++)
			if (!mem_store(data + i * 4, reg(op1 + i)))
				return false;
		return true;
	}

	if (ds != 1 && ds != 2)
		return false;

	// write register sequential: operands from memory to OP2 (DS 01) or OP1 (DS 10), then the operation
	unsigned const target = (ds == 1) ? op2 : op1;
	u32 buffer[64];
	for (unsigned i = 0; i < words; i++)
		if (!mem_load(data + i * 4, buffer[i]))
			return false;
	for (unsigned i = 0; i < words; i++)
		reg(target + i) = buffer[i];

	if (op == NOOP)
		return true;
	if (m_locked && !m_diagnostic)
		return false;
	return arithmetic(op, op1, op2);
}
