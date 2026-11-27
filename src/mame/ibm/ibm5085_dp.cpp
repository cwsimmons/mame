// license:BSD-3-Clause
// copyright-holders:Christopher Simmons

/*
 * IBM 5085 display processor core.
 *
 * A port of the reverse engineering simulator dp/dpsim.py (decode v3), which passes every display
 * processor diagnostic the AP microcode issues ($101-$112, $125). The microword layout, the
 * sequencer and ALU decode are confirmed by those diagnostics; the units outside the ALU
 * (vector generator, pixel memory, line-style RAM, raster timing, ports) are fitted to the
 * diagnostics only and are PLACEHOLDER. See dp/NOTES.md for the evidence behind each rule.
 *
 * Microword (five host-visible fields, f0-f3 16 bits, f4 8 bits):
 *   f0[15:12] Am2910 instruction, f0[10:0] scratchpad address
 *   f1        DA bus immediate; Am2910 D = f1[15:4]
 *   f2        Am2903: [15:12] B address, [11:8] I8-I5, [7:4] I4-I1, [3] I0, [2] EA, [1] OEB_n,
 *             [0] OEY_n (U90 Q7: Y outputs off, register file loads the external Y bus)
 *   f3        [15:12] carry/shift link (PAL U110), [14] branch polarity, [11:9] DB source,
 *             [8] port access, [7] scratchpad pointer, [6] Y <- DB alignment, [5:1] condition,
 *             [0] register group
 *   f4        GG SSS LL W: strobe group and select, cycle length, wait
 *
 * Timing: one clock is 12.5 ns; a microcycle is 9/10/12/14 clocks (LL = 00/11/01/10).
 */

#include "emu.h"
#include "ibm5085_dp.h"

#define LOG_VEC   (1U << 1)   // vector generator starts
#define LOG_PORT  (1U << 2)   // peripheral port writes
#define LOG_ERR   (1U << 3)   // calls to the microcode error routine ($051)
#define LOG_PIX   (1U << 4)   // pixel writes
#define LOG_BUS   (1U << 5)   // host bus reads
#define LOG_BUSW  (1U << 6)   // host bus writes
#define VERBOSE (LOG_GENERAL | LOG_ERR)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(IBM5085_DP, ibm5085_dp_device, "ibm5085_dp", "IBM 5085 display processor")

namespace {

constexpr u16 M16 = 0xffff;


// raster timing (test $110 subtest 3, 60 Hz monitor): 1024 lines of 90 175 ns cycles after
// 2711 cycles of vertical blanking; port $1003 bit 1 is low for 2 us each line (hsync)
constexpr double LINE_NS = 90 * 175.0;
constexpr double VBLANK_NS = 30 * LINE_NS;   // 30 lines (2700 cycles; $110 measures 2711 +/- 45); whole lines keep the hsync phase per frame ($129)
constexpr int ACTIVE_LINES = 1024;
constexpr double HSYNC_PULSE_NS = 2000.0;
constexpr int LINE_CMP_BASE = 0x43;
constexpr double BEAM_ROW_SHIFT_NS = 14500.0;   // $123 reads at +5.5..13.75 us after the hsync edge

// vector generator busy time per step, keyed on control bit 10 (test $111 windows)
constexpr double UNIT_NS_PER_COUNT[2] = { 118.0, 53.0 };

constexpr unsigned FIFO_DEPTH = 16;

// offset of step k of n along a vector component d, rounded to the nearest pixel, exact halves away from zero
// (fitted: test 9A's circle matches exactly; no other tie rule reproduces the 4-connected check 2)
inline int vec_step(int k, int d, int n)
{
	if (!n)
		return 0;
	int const a = std::abs(2 * k * d) + n;
	int const r = a / (2 * n);
	return (k * d < 0) ? -r : r;
}

// visit the pixel offsets of a vector (dx, dy); with four_conn set, every diagonal step is split into a
// major-axis step and then a minor-axis step ($45 bit 8, test 9A check 2)
template <typename F>
void vec_pixels(int dx, int dy, bool four_conn, F &&f)
{
	int const n = std::max(std::abs(dx), std::abs(dy));
	bool const xmajor = std::abs(dx) >= std::abs(dy);
	int px = 0, py = 0;
	for (int k = 0; k <= n; k++)
	{
		int const x = vec_step(k, dx, n), y = vec_step(k, dy, n);
		if (four_conn && k && x != px && y != py)
		{
			if (xmajor)
				f(x, py);
			else
				f(px, y);
		}
		f(x, y);
		px = x;
		py = y;
	}
}

constexpr double DAC_ACCESS_NS = 250.0;

inline u16 add(u16 x, u16 y, u8 ci, u8 &c)
{
	u32 const t = u32(x) + y + ci;
	c = t >> 16;
	return t;
}

inline int sx12(u16 v) { return (v & 0x800) ? int(v & 0xfff) - 0x1000 : int(v & 0xfff); }
inline s32 sx16(u16 v) { return s16(v); }

} // anonymous namespace


ibm5085_dp_device::ibm5085_dp_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, IBM5085_DP, tag, owner, clock)
	, device_execute_interface(mconfig, *this)
	, device_state_interface(mconfig, *this)
	, m_irq3_cb(*this)
	, m_bus_r(*this, 0xffff)
	, m_bus_w(*this)
{
}

void ibm5085_dp_device::device_start()
{
	m_ports = std::make_unique<u16[]>(0x10000);
	m_lrt = std::make_unique<u16[]>(2 * 0x10000);
	std::fill_n(m_lrt.get(), 2 * 0x10000, 0);
	m_lrt_addr = 0;
	m_cur_count = 0;
	m_hit_x = m_hit_y = 0;
	m_rd_x = 0;
	m_wr_x = 0;
	m_vpm = std::make_unique<u8[]>(2 * VPM_W * VPM_H);
	std::fill_n(m_vpm.get(), 2 * VPM_W * VPM_H, 0);
	std::fill_n(m_sp, std::size(m_sp), 0);
	std::fill_n(m_fb, std::size(m_fb), 0);
	std::fill_n(m_ls, std::size(m_ls), 0);
	m_tags.clear();
	m_tag_hit = false;
	std::fill(std::begin(m_bp_regs), std::end(m_bp_regs), 0);
	m_bp_window = false;
	std::fill_n(&m_dac_pal[0][0], 256 * 3, 0);
	std::fill_n(&m_dac_ovl[0][0], 4 * 3, 0);
	std::fill_n(m_dac_ctl, 256, 0);
	m_dac_addr = m_dac_rgb = m_dac_latch = m_dac_pend = 0;
	m_dac_pending = false;
	m_dac_pend_t = 0.0;
	std::fill_n(m_ports.get(), 0x10000, 0);
	m_p1003_written = false;
	m_port_data = 0;
	m_ns = 0.0;
	m_cycles = 0;
	reset_core();

	set_icountptr(m_icount);

	state_add(STATE_GENPC, "GENPC", m_exec_pc).noshow();
	state_add(STATE_GENPCBASE, "CURPC", m_exec_pc).noshow();
	state_add(0, "PC", m_exec_pc).formatstr("%04X");
	state_add(1, "FETCH", m_fetch).formatstr("%04X");
	state_add(2, "CNT", m_cnt).formatstr("%03X");
	state_add(3, "Q", m_q).formatstr("%04X");
	state_add(4, "Y", m_y).formatstr("%04X");
	state_add(30, "TRACE", m_trace).formatstr("%1X");   // bit 0 microwords, 1 host bus reads/writes, 2 scratchpad traffic, 3 registers
	for (int i = 0; i < 16; i++)
		state_add(5 + i, util::string_format("R%d", i).c_str(), m_r[i]).formatstr("%04X");

	save_item(NAME(m_running));
	save_item(NAME(m_attention));
	save_item(NAME(m_pc));
	save_item(NAME(m_fetch));
	save_item(NAME(m_cnt));
	save_item(NAME(m_dispsel));
	save_item(NAME(m_copy_active));
	save_item(NAME(m_copy_done));
	save_item(NAME(m_pend9f));
	save_item(NAME(m_linebuf));
	save_item(NAME(m_stack));
	save_item(NAME(m_depth));
	save_item(NAME(m_taken));
	save_item(NAME(m_taken_op));
	save_item(NAME(m_exec_pc));
	save_item(NAME(m_r));
	save_item(NAME(m_q));
	save_item(NAME(m_y));
	save_item(NAME(m_db));
	save_item(STRUCT_MEMBER(m_flags, z));
	save_item(STRUCT_MEMBER(m_flags, c));
	save_item(STRUCT_MEMBER(m_flags, n));
	save_item(STRUCT_MEMBER(m_flags, v));
	save_item(STRUCT_MEMBER(m_flags, f));
	save_item(NAME(m_link));
	save_item(NAME(m_sp));
	save_item(NAME(m_spbank));
	save_item(NAME(m_spp));
	save_item(NAME(m_ureg));
	save_item(NAME(m_ureg_valid));
	save_item(NAME(m_clip_code));
	save_item(NAME(m_clip_prev));
	save_item(NAME(m_clip_out));
	save_item(NAME(m_mx));
	save_item(NAME(m_my));
	save_item(NAME(m_msigned));
	save_item(NAME(m_mp));
	save_item(NAME(m_macc));
	save_item(NAME(m_cycles));
	save_item(NAME(m_ns));
	save_item(NAME(m_ctl45));
	save_item(NAME(m_unit_busy_until));
	save_item(NAME(m_fb));
	save_item(NAME(m_fb_addr));
	save_item(NAME(m_ls));
	save_item(NAME(m_ls_addr));
	save_item(NAME(m_tag_hit));
	save_item(NAME(m_bp_regs));
	save_item(NAME(m_bp_window));
	save_item(NAME(m_dac_addr));
	save_item(NAME(m_dac_rgb));
	save_item(NAME(m_dac_latch));
	save_item(NAME(m_dac_pend));
	save_item(NAME(m_dac_pending));
	save_item(NAME(m_dac_pend_t));
	save_item(NAME(m_dac_pal));
	save_item(NAME(m_dac_ovl));
	save_item(NAME(m_dac_ctl));
	save_pointer(NAME(m_lrt), 2 * 0x10000);
	save_item(NAME(m_lrt_addr));
	save_item(NAME(m_cur_bytes));
	save_item(NAME(m_cur_count));
	save_item(NAME(m_hit_x));
	save_item(NAME(m_hit_y));
	save_item(NAME(m_rd_x));
	save_item(NAME(m_wr_x));
	save_pointer(NAME(m_ports), 0x10000);
	save_item(NAME(m_p1003_written));
	save_item(NAME(m_port));
	save_item(NAME(m_port_data));
	save_item(NAME(m_fifo));
	save_item(NAME(m_fifo_count));
	save_item(NAME(m_vg_pos));
	save_item(NAME(m_vg_start));
	save_item(NAME(m_vg_dy));
	save_item(NAME(m_vg_code));
	save_item(NAME(m_win));
	save_item(NAME(m_win_hit));
	save_item(NAME(m_win_out));
	save_item(NAME(m_ylat));
	save_item(NAME(m_db_driven));
	save_item(NAME(m_alo));
	save_item(NAME(m_rdata));
	save_item(NAME(m_wdata));
	save_item(NAME(m_ahi));
	save_item(NAME(m_pending));
}

void ibm5085_dp_device::device_reset()
{
	m_running = false;
	m_attention = false;
	reset_core();
	suspend(SUSPEND_REASON_HALT, true);
}

// State the processor starts with (dpsim.DP.__init__). The RAMs (scratchpad, pixel memory,
// line-style RAM) and the port registers keep their contents.
void ibm5085_dp_device::reset_core()
{
	m_pc = 0;
	m_fetch = 1;
	m_cnt = 0;
	m_depth = 0;
	m_taken = false;
	m_taken_op = 14;
	m_exec_pc = 0;
	std::fill_n(m_r, 16, 0);
	m_q = 0;
	m_y = 0;
	m_db = M16;
	m_db_driven = false;
	m_flags = { 1, 0, 0, 0, 0 };
	m_cur = m_flags;
	m_link = 0;
	m_sflag_mask = 0;
	m_sflags = { 0, 0, 0, 0, 0 };
	m_spbank = 0;
	m_spp = 0;
	std::fill_n(m_ureg, 16, 0);
	m_ureg_valid = 0;
	m_clip_code = 0x3f;
	m_clip_prev = 0x3f;
	m_clip_out = 0;
	m_mx = m_my = 0;
	m_msigned = 0;
	m_mp = 0;
	m_macc = 0;
	m_ctl45 = 0;
	m_unit_busy_until = 0.0;
	m_fb_addr = 0;
	m_ls_addr = 0;
	m_port = 0;
	m_fifo_count = 0;
	m_vpm_rd = 0;
	m_vg_pos[0] = m_vg_pos[1] = 0;
	m_vg_start[0] = m_vg_start[1] = 0;
	m_vg_dy = 0;
	m_vg_code = 0xf;
	std::fill_n(&m_win[0][0], 8, 0);
	m_win_hit = false;
	m_win_out = false;
	m_ylat = m_alo = m_rdata = m_wdata = 0;
	m_ahi = 0;
	m_pending = -1;
}

void ibm5085_dp_device::run()
{
	reset_core();
	m_running = true;
	resume(SUSPEND_REASON_HALT);
}

void ibm5085_dp_device::halt()
{
	m_running = false;
	suspend(SUSPEND_REASON_HALT, true);
}

void ibm5085_dp_device::execute_run()
{
	while (m_icount > 0)
	{
		if (!m_running || !m_cs_fields)
		{
			m_icount = 0;
			return;
		}
		debugger_instruction_hook(m_pc);
		step();
	}
}

void ibm5085_dp_device::fetch_word(u16 a, u16 *f) const
{
	unsigned const bank = BIT(a, 13);
	unsigned const i = a & 0x1fff;
	for (int k = 0; k < 4; k++)
		f[k] = m_cs_fields[bank * 0x8000 + k * 0x2000 + i];
	// f4 = GG SSS LL W: LL (bits 2:1) only sets the cycle length and W = 0 only stalls the clock until the
	// host is ready, so the strobes are decoded with LL = 10 and W = 1. The operational microcode uses other
	// lengths ($47 = $45 control register, $17/$57 port strobes) and W = 0 on strobes ($58/$5E = page 0 on
	// the jumps back to the idle loop at $0250). The register group still needs W = 1 (f[5] bit 0).
	// f[5] keeps the raw byte for the cycle length.
	f[5] = m_cs_bytes[bank * 0x2000 + i];
	f[4] = (f[5] & 0xf8) | 0x05;
}


//**************************************************************************
//  Am2910 sequencer
//**************************************************************************

void ibm5085_dp_device::push(u16 v)
{
	// 9-word stack: a push when full overwrites the top
	if (m_depth < 9)
		m_stack[m_depth++] = v;
	else
		m_stack[8] = v;
}

u16 ibm5085_dp_device::pop()
{
	// popping an empty stack leaves the pointer at zero
	return m_depth ? m_stack[--m_depth] : 0;
}

void ibm5085_dp_device::step()
{
	// Two-stage pipeline: the word at m_pc executes while the word at m_fetch has already been
	// fetched, so the word after a branch (delay slot) always executes. Branches stay in the
	// fetched word's page (address bits 13:12) unless a page byte or $85 supplies one.
	u16 f[6];
	u16 const a = m_pc;
	m_exec_pc = a;
	fetch_word(a, f);
	u8 op = f[0] >> 12;
	u16 const page = m_fetch & 0x3000;
	u16 d = page | (f[1] >> 4);
	if (f[4] == 0x85)
	{
		// D <- internal data bus: scratchpad word, else the 2903 B port
		if (((f[3] >> 9) & 7) == 3)
			d = m_sp[sp_addr(f)] & 0x3fff;
		else
			d = m_r[f[2] >> 12] & 0x3fff;
	}
	else
	{
		static constexpr std::pair<u8, u8> page_bytes[] = { { 0x5d, 0 }, { 0x7d, 1 }, { 0xa5, 2 }, { 0xad, 3 } };
		for (auto const &[byte, p] : page_bytes)
			if (f[4] == byte)
				d = (p << 12) | (d & 0xfff);
	}

	m_cur = alu(f);
	bool const pas = cond(f);
	if (m_trace & 1)
		logerror("T %04x %04x %04x %04x %04x %02x Y=%04x R13=%04x %c\n", a, f[0], f[1], f[2], f[3], f[5], m_y, m_r[13], pas ? 'T' : '-');
	if (m_trace & 8)
		logerror("  R %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x Q=%04x DB=%04x\n",
				m_r[0], m_r[1], m_r[2], m_r[3], m_r[4], m_r[5], m_r[6], m_r[7], m_r[8], m_r[9], m_r[10], m_r[11], m_r[12], m_r[13], m_r[14], m_r[15], m_q, m_db);
	bus(f);

	u16 const upc = page | ((m_fetch + 1) & 0xfff);
	u16 nxt = upc;
	if (m_taken)
	{
		// delay slot of a taken branch: the next address is ignored, but LDCT still loads
		// the counter ($106, $112)
		if (op == 12)
			m_cnt = d & 0xfff;
		op = 14;
	}
	switch (op)
	{
	case 0:  // JZ
		nxt = page;
		m_depth = 0;
		break;
	case 1:  // CJS
		if (pas)
		{
			push(upc);
			nxt = d;
			if ((d & 0xfff) == 0x051)
				LOGMASKED(LOG_ERR, "error routine called from %04x\n", a);
		}
		break;
	case 2:  // JMAP
		nxt = d;
		break;
	case 3:  // CJP
		if (pas)
			nxt = d;
		break;
	case 4:  // PUSH
		push(upc);
		if (pas)
			m_cnt = d & 0xfff;
		break;
	case 5:  // JSRP
		push(upc);
		nxt = pas ? d : (page | m_cnt);
		break;
	case 6:  // CJV
		if (pas)
			nxt = d;
		break;
	case 7:  // JRP
		nxt = pas ? d : (page | m_cnt);
		break;
	case 8:  // RFCT
		if (m_cnt)
		{
			m_cnt--;
			nxt = top();
		}
		else
			pop();
		break;
	case 9:  // RPCT
		if (m_cnt)
		{
			m_cnt--;
			nxt = d;
		}
		break;
	case 10: // CRTN
		if (pas)
			nxt = pop();
		break;
	case 11: // CJPP
		if (pas)
		{
			nxt = d;
			pop();
		}
		break;
	case 12: // LDCT
		m_cnt = d & 0xfff;
		break;
	case 13: // LOOP
		if (pas)
			pop();
		else
			nxt = top();
		break;
	case 14: // CONT
		break;
	case 15: // TWB
		if (pas)
		{
			pop();
			if (m_cnt)
				m_cnt--;
		}
		else if (m_cnt)
		{
			m_cnt--;
			nxt = top();
		}
		else
		{
			pop();
			nxt = d;
		}
		break;
	}
	m_taken = (nxt & 0x3fff) != (upc & 0x3fff);
	m_taken_op = op;

	static constexpr int cycle_clocks[4] = { 9, 12, 14, 10 };   // LL = 00, 01, 10, 11
	int const clocks = cycle_clocks[(f[5] >> 1) & 3];
	m_cycles++;
	m_ns += clocks * 12.5;
	m_flags = m_cur;
	m_pc = m_fetch;
	m_fetch = nxt & 0x3fff;
	m_icount -= clocks;
}


//**************************************************************************
//  Am2903 x 4 and the data paths around it
//**************************************************************************

u16 ibm5085_dp_device::sp_addr(u16 const *f) const
{
	// 2 banks x 2K words: address f0[10:0], or the pointer when f3[7] is low
	u16 const a = BIT(f[3], 7) ? (f[0] & 0x7ff) : m_spp;
	return (m_spbank << 11) | a;
}

u16 ibm5085_dp_device::db_source(u8 sel, u16 spa) const
{
	switch (sel)
	{
	case 0: return m_rdata;              // host bus read data
	case 1: return m_mp >> 16;           // multiplier product, high word
	case 2: return m_mp & 0xffff;        // multiplier product, low word
	case 3: return m_sp[spa];            // scratchpad
	default: return M16;
	}
}

void ibm5085_dp_device::special(u8 dst, u16 r, u16 s, u8 cn, u16 &F, u16 &y, u16 &nq, u8 &c)
{
	// Am2903 special functions (I4-I0 = 0, selected by I8-I5)
	u16 const q = m_q;
	c = 0;
	m_sflag_mask = 0;
	switch (dst)
	{
	case 0:
	case 2:
	{
		// unsigned / two's complement multiply (Z = Q0)
		u16 const x = s, w = (q & 1) ? r : 0;
		F = add(x, w, cn, c);
		u8 const ov = (((x ^ F) & (w ^ F)) >> 15) & 1;
		y = (F >> 1) | ((dst == 0 ? c : ((F >> 15) ^ ov)) << 15);
		nq = (q >> 1) | ((F & 1) << 15);
		break;
	}
	case 6:
	{
		// two's complement multiply, last cycle
		u16 const x = s, w = (q & 1) ? u16(~r) : 0;
		F = add(x, w, cn, c);
		u8 const ov = (((x ^ F) & (w ^ F)) >> 15) & 1;
		y = (F >> 1) | (((F >> 15) ^ ov) << 15);
		nq = (q >> 1) | ((F & 1) << 15);
		break;
	}
	case 4:
		// increment by one or two
		F = add(s, 1, cn, c);
		y = F;
		nq = q;
		break;
	case 5:
		// sign/magnitude <-> two's complement, sign kept
		if (s & 0x8000)
			F = (add(~s, 0, cn, c) & 0x7fff) | 0x8000;
		else
			F = add(s, 0, cn, c);
		y = F;
		nq = q;
		break;
	case 8:
		// single length normalize: Q shifted up
		F = add(s, 0, cn, c);
		y = F;
		nq = q << 1;
		m_sflag_mask = 7;
		m_sflags.v = ((nq >> 15) ^ (nq >> 14)) & 1;
		m_sflags.n = nq >> 15;
		m_sflags.z = nq == 0;
		break;
	case 10:
		// double length normalize / first divide op
		F = add(s, 0, cn, c);
		y = (F << 1) | (q >> 15);
		nq = (q << 1) | (m_link == 0 ? (F >> 15) : 0);
		m_sflag_mask = 3;
		m_sflags.v = ((y >> 15) ^ (y >> 14)) & 1;
		m_sflags.n = y >> 15;
		break;
	case 12:
	case 14:
	{
		// two's complement divide step / correction (test $107)
		if ((s >> 15) ^ (r >> 15))
			F = add(s, r, 0, c);
		else
			F = add(s, ~r, 1, c);
		u16 qb = 1 ^ ((F >> 15) ^ (r >> 15));
		if (dst == 14)
			qb = 1;
		y = (dst == 12) ? u16((F << 1) | (q >> 15)) : F;
		nq = (q << 1) | qb;
		break;
	}
	default:
		F = s;
		y = s;
		nq = q;
		break;
	}
}

u16 ibm5085_dp_device::align(u16 v, u8 code)
{
	// DB -> Y alignment network (f2[0] = 1, f3[6] = 0), selected by the DA bus low nibble.
	// Fitted from test $106's eight reference subroutines; the hardware is unknown.
	auto sx = [] (u16 v, int bit) -> u16
	{
		u16 const m = (1 << (bit + 1)) - 1;
		v &= m;
		return BIT(v, bit) ? u16(v | ~m) : v;
	};
	auto asr = [] (u16 v, int n) -> u16 { return u16(s16(v) >> n); };
	switch (code)
	{
	case 0xb: return swapendian_int16(v);
	case 0xf: return asr(v, 1);
	case 0xd: return asr(v, 2);
	case 0xa: return asr(v, 5);
	case 0xe: return sx(v, 12);
	case 0x8: return asr(sx(v, 12), 2);
	case 0x9: return asr(sx(v, 7), 1);
	default:  return v;
	}
}

u16 ibm5085_dp_device::yext(u8 strobe) const
{
	// Y bus driven from outside the ALU with no DB source: the U115 line-style bit for $BD,
	// otherwise the pixel at the current address (test $112)
	if (strobe == 0xbd)
		return m_ls[m_ls_addr] << 15;
	return m_fb[m_fb_addr];
}

ibm5085_dp_device::flags_t ibm5085_dp_device::alu(u16 const *f)
{
	u16 const f2 = f[2], f3 = f[3];
	u8 const b = f2 >> 12;
	u8 const dst = (f2 >> 8) & 15;
	u8 const fn = (f2 >> 4) & 15;
	bool const i0 = BIT(f2, 3);
	bool const ea = BIT(f2, 2);
	u8 const k = (f3 >> 12) & 0xb;            // f3[15], f3[13], f3[12]
	u8 cn = (k == 0b1010) ? 1 : 0;
	u16 const R = ea ? f[1] : m_r[f[1] & 15];
	u16 const spa = sp_addr(f);
	u8 const dbsel = (f3 >> 9) & 7;
	bool const oeb_n = BIT(f2, 1);
	m_db = oeb_n ? db_source(dbsel, spa) : m_r[b];
	if ((m_trace & 4) && oeb_n && dbsel == 3)
		logerror("s %03x = %04x\n", spa, m_sp[spa]);
	m_db_driven = !oeb_n || dbsel <= 3;
	if (BIT(f3, 0) && BIT(f[5], 0) && (f[4] & 0x87) == 0x85 && f[4] != 0xfd && oeb_n)
	{
		m_db = ureg_r((f[4] >> 3) & 15);      // register group read onto DB
		m_db_driven = true;
	}
	u16 const S = i0 ? m_q : (oeb_n ? m_db : m_r[b]);
	u8 c = 0, v = 0;
	u16 const q = m_q;
	m_link = (BIT(f3, 15) << 1) | BIT(f3, 13);
	u16 F, y, nq;
	bool write;
	bool const spec = fn == 0 && !i0;

	if (spec)
	{
		if (k == 0b1000)                       // Cn <- 2903 Z pin (Q0, or the sign of S for 5)
			cn = (dst == 5) ? (S >> 15) : (q & 1);
		special(dst, R, S, cn, F, y, nq, c);
		write = dst == 0 || dst == 2 || dst == 4 || dst == 5 || dst == 6 || dst == 8 || dst == 10 || dst == 12 || dst == 14;
	}
	else
	{
		switch (fn)
		{
		case 0: F = M16; break;
		case 1: case 2: case 3: case 4: case 5: case 6: case 7:
		{
			u16 x, w;
			switch (fn)
			{
			case 1:  x = S; w = ~R; break;
			case 2:  x = R; w = ~S; break;
			case 3:  x = R; w = S; break;
			case 4:  x = S; w = 0; break;
			case 5:  x = ~S; w = 0; break;
			case 6:  x = R; w = 0; break;
			default: x = ~R; w = 0; break;
			}
			F = add(x, w, cn, c);
			v = (((x ^ F) & (w ^ F)) >> 15) & 1;
			break;
		}
		case 8:  F = 0; break;
		case 9:  F = ~R & S; break;
		case 10: F = ~(R ^ S); break;
		case 11: F = R ^ S; break;
		case 12: F = R & S; break;
		case 13: F = ~(R | S); break;
		case 14: F = ~(R & S); break;
		default: F = R | S; break;
		}
		nq = q;
		if (dst <= 3)
		{
			u16 msb;
			if (dst & 1)
				msb = (m_link == 0) ? (q & 1) : 0;    // link 0 rotates {F, Q} as one 32-bit word
			else
				msb = F >> 15;
			y = (F >> 1) | (msb << 15);
			if (dst >= 2)
				nq = (q >> 1) | ((F & 1) << 15);
		}
		else if (dst >= 8 && dst <= 11)
		{
			u16 const lsb = (dst >= 10) ? (q >> 15) : 0;
			y = (F << 1) | lsb;
			if (dst == 8 || dst == 10)               // arithmetic shift up keeps the sign bit
				y = (y & 0x7fff) | (F & 0x8000);
			if (dst >= 10)
				nq = (q << 1) | ((m_link == 0) ? (F >> 15) : 0);
		}
		else if (dst == 14)
			y = 0;                                   // SIO0 input, never seen high
		else
		{
			y = F;
			if (dst == 5)
				nq = q >> 1;
			else if (dst == 6 || dst == 7)
				nq = F;
			else if (dst == 13)
				nq = q << 1;
		}
		write = !(dst == 6 || dst >= 12);
	}

	if (!BIT(f3, 8) && (BIT(f3, 0) || !BIT(f3, 10)) && f[4] != 0x15 && f[4] != 0x55)
	{
		// port read: data enters through Y (FAFF, or FEFF for the read-back select)
		y = port_r(m_port, BIT(f3, 10));            // loads a register only if the destination writes
		                                            // (the FEFF read-backs after port writes use dst C)
	}
	else if (BIT(f2, 0) && write)
	{
		// Am2903 Y outputs off: the register file loads the external Y bus
		y = !BIT(f3, 6) ? align(m_db, f[1] & 15) : yext(f[4]);
	}
	// Scratchpad stores see the external Y bus whenever the Y outputs are off, also when the register file does
	// not load it: the operational microcode stores registers as "ALU 0, Y outputs off, DB = R[b]" with
	// dst C (909 words with strobe $19), e.g. the area-fill edge records at $1B82-$1B93. With F the edge table
	// was all zeros and the splash screen's first 2A9D (end area) never finished. Applying the rule to every
	// Y consumer breaks AP test 99 ($75/$45 words at $0D55-$0D8F in the diagnostics). Fitted 2026-11-25. PLACEHOLDER
	m_ysp = (BIT(f2, 0) && !BIT(f3, 6) && !(!BIT(f3, 8) && (BIT(f3, 0) || !BIT(f3, 10)) && f[4] != 0x15 && f[4] != 0x55))
			? align(m_db, f[1] & 15) : y;
	if (write)
		m_r[b] = y;
	m_q = nq;
	m_y = y;

	flags_t fl = { u8(F == 0), c, u8(F >> 15), v, F };
	if (spec && m_sflag_mask)
	{
		if (m_sflag_mask & 1) fl.v = m_sflags.v;
		if (m_sflag_mask & 2) fl.n = m_sflags.n;
		if (m_sflag_mask & 4) fl.z = m_sflags.z;
	}
	return fl;
}


//**************************************************************************
//  conditions
//**************************************************************************

int ibm5085_dp_device::beam_row() const
{
	// The displayed row (0 = top line) the DAC receives now, or -1 in vertical blanking. The row changes
	// BEAM_ROW_SHIFT_NS after the start of the line (the falling edge of the $1003 bit 1 pulse), i.e. during
	// horizontal blanking: $123 samples 5.5-13.75 us after the edge. The horizontal position is not modelled
	double const frame = VBLANK_NS + ACTIVE_LINES * LINE_NS;
	double const t = std::fmod(m_ns, frame) - VBLANK_NS - BEAM_ROW_SHIFT_NS;
	if (t < 0)
		return -1;
	int const row = int(t / LINE_NS);
	return (row < ACTIVE_LINES) ? row : -1;
}

u8 ibm5085_dp_device::beam_pixel() const
{
	// the pixel index the DAC receives now: the displayed buffer at the beam's row (y-up: top line = y 1023, $123)
	int const row = beam_row();
	return (row < 0) ? 0 : pixel(display_buffer(), 0, ACTIVE_LINES - 1 - row);
}

bool ibm5085_dp_device::bt431_out(int row) const
{
	// Bt431 cursor output at the beam row; drives Bt458 OL1 ($129 part 2). Only the cross-hair's horizontal line
	// is modelled: the vertical line and the 64x64 cursor need the horizontal beam position, which is not
	// modelled (PLACEHOLDER). The line is taken to cover the sample point whenever the row is inside the window.
	// Bt431 data sheet: Cy = screen y + V - 32. V = 29 is fitted to $129 part 2, whose cross-hair (Cy = $FFD)
	// must lie on the row it samples (row 0); V = 28 or 30 fail.
	constexpr int BT431_V = 29;
	auto const reg = [this] (int i) { return int(m_lrt[0x10000 + i]); };
	int const cmd = reg(0);
	if (!BIT(cmd, 5))                               // cross-hair enable
		return false;
	int cy = reg(3) | ((reg(4) & 15) << 8);
	if (cy >= 0xfc0)
		cy -= 0x1000;                               // $FC0-$FFF are negative (above the screen)
	int const line = cy + 32 - BT431_V;
	int const th = cmd & 3;                         // thickness 1/3/5/7 pixels = line +/- th
	int const wy = (reg(7) | ((reg(8) & 15) << 8)) - BT431_V;
	int const wh = reg(11) | ((reg(12) & 15) << 8);
	return std::abs(row - line) <= th && row >= wy && row <= wy + wh;
}

bool ibm5085_dp_device::raster(int &line) const
{
	double const frame = VBLANK_NS + ACTIVE_LINES * LINE_NS;
	double const t = std::fmod(m_ns, frame);
	if (t < VBLANK_NS)
	{
		line = -1;
		return true;
	}
	line = int((t - VBLANK_NS) / LINE_NS);
	return false;
}

bool ibm5085_dp_device::cond(u16 const *f)
{
	if (m_exec_pc == 0x020e && f[0] == 0x3fff && f[1] == 0x211f && f[2] == 0xfc87 && f[3] == 0xffe5)
	{
		// PLACEHOLDER (fitted 2026-11-25, operational microcode only): the move routine at $01C3 tests
		// $813 bit 3 at $020D/$020E and, when it is clear, runs the page 1 vector engine, which ends through
		// the last vector order's continuation ($A44). After an area fill (2A9D) that continuation is $0ABD
		// (2A05), which replays the stale $A45 and re-reads the 2A9D forever. The fall-through instead
		// returns to $01DB and leaves through $A51, which the 2A9D handler sets to $024F/$369B just before
		// ($1AF4/$1AF5) with R15 already on the next order ($3012): the whole splash then draws, and 2AD3's
		// call ($065D, with its own prefetch) also lands on the next order through $A51 = $0250. Why the
		// hardware does not take the branch is unknown: $813 (loaded from AP $21EAA, 0) bit 3 set, the
		// registered Z not latched by $020D, or condition $12 not being Z.
		return false;
	}
	u8 const sel = (f[3] >> 1) & 0x1f;
	u8 const pol = BIT(f[3], 14);
	u8 v;
	int line;
	if (sel < 0x10)
		// bit test on the DB bus; when nothing drives it, the bus holds the latched Y (fitted: $103's walking ones
		// test R0 on DB; the operational microcode polls a port value it put on DB in F = 0 words; the AP's
		// start-up probe tests an undriven DB, which must read the latched $0A02)
		v = BIT(m_db_driven ? m_db : m_ylat, sel);
	else switch (sel)
	{
	case 0x10: v = m_flags.v; break;
	case 0x11: v = m_flags.c; break;
	case 0x12: v = m_flags.z; break;
	case 0x13: v = m_flags.n; break;
	case 0x14: v = (m_macc < -0x80000000LL || m_macc > 0x7fffffffLL) ? 1 : 0; break;   // MAC overflow
	case 0x15: v = m_attention ? 0 : 1; break;       // no doorbell from the AP
	case 0x17: v = (m_ns >= m_unit_busy_until) ? 1 : 0; break;   // vector generator ready
	case 0x18: v = (m_depth < 9) ? 1 : 0; break;     // Am2910 FULL_n
	case 0x16:
		// one VC status line: in stream mode ($1003 bit 14) read data ready (the $15 read-back loops wait for
		// it; PLACEHOLDER: always ready), otherwise a vector crossed a tagged pixel ($11F, strobe $B clears)
		v = (BIT(m_ports[0x1003], 14) || m_tag_hit) ? 1 : 0;
		break;
	case 0x19: v = raster(line) ? 0 : 1; break;      // 1 = active display
	case 0x1a:
	{
		bool const vb = raster(line);                // line compare against port $1017
		int const n = m_ports[0x1017] & 0xfff;
		v = (!vb && line >= LINE_CMP_BASE - n) ? 1 : 0;
		break;
	}
	case 0x1b: v = m_cur.z; break;                   // live Z of the current word
	case 0x1c: v = m_cur.n; break;                   // live N of the current word
	case 0x1d:
		// U43 IO6 (PAL16P8) -> U34 E13: the list order-word detect. Confirmed by the U43 dump (DP_U43.JED):
		// o14 = /DB8 & DB11 & /DB12 & DB13 & /DB14 & /DB15 & /($45 bit 14), DB9/DB10 don't care
		v = ((((m_db_driven ? m_db : m_ylat) >> 8) & 0xf9) == 0x28 && !BIT(m_ctl45, 14)) ? 1 : 0;
		break;
	case 0x1e: v = BIT(m_clip_out, 13); break;       // clipper: trivial accept
	case 0x1f: v = 1; break;                         // constant: polarity 0 = never
	default:   v = 0; break;                         // $16: unknown
	}
	return v == pol;
}


//**************************************************************************
//  register group: barrel shifter (0-3) and 3-D clipper (4-14)
//**************************************************************************

void ibm5085_dp_device::ureg_w(u8 n, u16 v)
{
	if (n == 2)
		v &= 0x3f;
	m_ureg[n] = v;
	m_ureg_valid |= 1 << n;
	if (n >= 4 && n <= 6)
	{
		// The outcode follows every coordinate write; writing x starts a new point, so the last
		// point's code becomes the previous endpoint ($10E writes x, y, z per point; the init probe at
		// $B18 writes only 2-D points and expects the second one trivially accepted).
		if (n == 4)
			m_clip_prev = m_clip_code;
		auto reg = [this] (int i) { return BIT(m_ureg_valid, i) ? sx16(m_ureg[i]) : 0; };
		u16 code = 0;
		for (int i = 0; i < 3; i++)
		{
			s32 const p = reg(4 + i), lo = reg(8 + 2 * i), hi = reg(9 + 2 * i);
			code |= ((p < lo) << (2 * i)) | ((p > hi) << (2 * i + 1));
		}
		u16 const prev = m_clip_prev;
		m_clip_code = code;
		m_clip_out = code | (((prev & code) != 0) << 12) | (((prev | code) == 0) << 13)
				| ((code == 0) << 14) | ((prev == 0) << 15);
	}
}

u16 ibm5085_dp_device::ureg_r(u8 n)
{
	auto reg = [this] (int i, u16 dflt) { return BIT(m_ureg_valid, i) ? m_ureg[i] : dflt; };
	if (n <= 1)
	{
		u64 x = (u64(reg(1, 0)) << 16) | reg(0, 0);
		int const k = reg(2, 0) & 0x3f;
		if (k & 0x20)                               // signed count: negative = arithmetic right
			x = u64(s64(s32(u32(x))) >> (64 - k)) & 0xffffffff;
		else
			x = (x << k) & 0xffffffff;
		return n == 0 ? (x & 0xffff) : (x >> 16);
	}
	if (n == 3)
	{
		// normalize count of register 1
		u16 v = reg(1, 0);
		int c = 0;
		while (c < 15 && (((v >> 15) ^ (v >> 14)) & 1) == 0)
		{
			v <<= 1;
			c++;
		}
		return c;
	}
	if (n == 7)
		return m_clip_out;                          // clipper outcode
	if (n == 14)
		return reg(4, 0);
	if (n >= 8 && n <= 13)
		return reg(n, 0);
	return reg(n, M16);
}


//**************************************************************************
//  strobes, peripheral ports and the host bus
//**************************************************************************

s64 ibm5085_dp_device::mul_product() const
{
	if (m_msigned)
		return s64(sx16(m_mx)) * sx16(m_my);
	return s64(m_mx) * m_my;
}

void ibm5085_dp_device::bus(u16 const *f)
{
	u8 const bf = f[4];
	u8 const sel = bf >> 4;
	u16 const f3 = f[3];

	if (BIT(f3, 0) && BIT(f[5], 0) && (bf & 7) == 5 && bf != 0xfd)
	{
		// internal register group: byte bit 7 = 0 writes register byte[6:3] from Y
		if (!BIT(bf, 7))
			ureg_w((bf >> 3) & 15, m_y);
		return;
	}

	if (!BIT(f3, 8))
	{
		// peripheral port access: $15 latches the port number, $55 writes
		if (sel == 1 && !BIT(bf, 3))
			m_port = m_y;
		else if (sel == 5 && !BIT(bf, 3) && !BIT(f3, 0))
			port_w(m_port, m_y);
	}
	else if (bf == 0x55 && !BIT(f3, 0))
		port_strobe(m_port);                        // f3[8] high: the port number goes to the VC with no data

	u16 const spa = sp_addr(f);
	bool const spw = sel == 1 && BIT(bf, 3);        // $1C/$1D: scratchpad <- Y
	if (spw)
	{
		m_sp[spa] = m_ysp;
		if (m_trace & 4)
			logerror("S %03x = %04x (%04x)\n", spa, m_ysp, m_exec_pc);
	}
	if ((spw || ((f3 >> 9) & 7) == 3) && !BIT(f3, 7))
		m_spp = (m_spp + 1) & 0x7ff;                // pointer post-increment
	if (sel == 2 && BIT(bf, 3))
		m_spp = m_db & 0x7ff;                       // $2C/$2D: pointer <- DB

	switch (bf)
	{
	case 0x3d:
		// multiplier: X <- Y bus, Y <- DB; f3[14] accumulates (pipelined), f3[5] signed
		m_mx = m_y;
		m_my = m_db;
		m_msigned = BIT(f3, 5);
		if (BIT(f3, 14))
		{
			m_mp = u32(m_macc);
			m_macc += mul_product();
		}
		break;
	case 0x05:
		m_macc = mul_product();
		m_mp = u32(m_macc);
		break;
	case 0x4d:
		// U115 (1K x 1) write: DIN = Y0, address advances
		m_ls[m_ls_addr] = m_y & 1;
		m_ls_addr = (m_ls_addr + 1) & 0x3ff;
		break;
	case 0x45:
		// control register (U127)
		m_ctl45 = m_y;
		if (!BIT(m_y, 2))   // font-store write mode: the $45 strobe clears the U129/U130 address counter
			m_fb_addr = 0;                          // fitted: entering pixel mode restarts the address
		break;
	case 0x6d:
		m_vg_dy = m_y;                              // vector generator dy
		// the $6D word's f1[7:4] tells the VC what to draw: polyline points use 6 (line), D (flag $8000:
		// endpoint only) and C (flag $C000: nothing); diagnostics use E/F (test 9A checks 4-6)
		m_vg_code = (f[1] >> 4) & 15;
		break;
	case 0x75:
	{
		// vector generator dx and start
		int dx = sx12(m_y), dy = sx12(m_vg_dy);
		if ((dy & 1) && !((m_ctl45 >> 9) & 3))
			dx = 0;                                 // control $98xx with odd dy: X does not move ($111)
		if (!vg_enabled())
			dx = dy = 0;
		m_ls_addr = 0;                              // a vector start restarts the line-style address
		if (!BIT(m_ctl45, 2))
		{
			// $45 bit 2 = 0: $75 writes Y to the font store (diagnostics $9220, operational command $0A $0000).
			// Every drawing mode ($9A24, $9C34, $9434, $B624, $B424) has bit 2 set. Fitted 2026-11-25.
			LOGMASKED(LOG_PIX, "pixel %04x = %04x\n", m_fb_addr, m_y);
			m_fb[m_fb_addr] = m_y;
			m_fb_addr = (m_fb_addr + 1) & 0x3fff;
		}
		bool is_char = false;
		if (BIT(m_ctl45, 5) && ((m_ctl45 >> 9) & 3) == 1 && BIT(m_ctl45, 2) && !BIT(m_ports[0x1003], 12) && !BIT(m_ports[0x1003], 14) && dx > 0 && dy == 0)
		{
			// $45 bits 10:9 = 01 outside read-back and stream mode: the span copies the line buffer that the last
			// stream writes ($11) filled. The 2A8D block fill (256-colour test) stream-writes one row and copies it
			// to the others with $B227 spans (code E). Fitted 2026-11-25, PLACEHOLDER: the buffer's real form and
			// whether other vector shapes use it are unknown.
			u8 const prot = m_ports[0x10];
			for (int i = 0; i < dx; i++)
			{
				int const x = (m_vg_pos[0] + i) & 0xfff, y = m_vg_pos[1] & 0xfff;
				u8 &p = vpm(vpm_addr(x, y));
				p = (p & prot) | (rop(p, m_linebuf[x & 0x7ff]) & ~prot);
			}
		}
		if (BIT(m_ctl45, 5) && BIT(m_ctl45, 10) && !BIT(m_ports[0x1003], 12))   // $1003 bit 12 = read-back mode, no drawing ($121)
		{
			// draw the vector's pixels in the colour in port $11, planes protected by port $10 ($117 subtest 6).
			// $45 bits 10:9 = 11 line, 10 rectangle; 01 ($9220 pixel writes, $B224 read-back spans) draws
			// nothing. $45 bit 5 = 0 draws nothing (test 9A check 7, $B604). Bit 13 is not a draw enable:
			// $127 clears the screen with $9C34.
			u8 const prot = m_ports[0x10];
			u8 const col = m_ports[0x11];
			// vectors draw into the buffer selected by $1003 bit 0, like stream writes and reads (double
			// buffering: see port_w and dp/NOTES.md "Double buffering, second attempt")
			// with $1003 bit 13 set, drawing is clipped to the window latched by ports $C/$D ($114 read-back)
			bool const clip = BIT(m_ports[0x1003], 13);
			int const wx0 = std::min(m_win[0][0], m_win[1][0]), wx1 = std::max(m_win[0][0], m_win[1][0]);
			int const wy0 = std::min(m_win[0][1], m_win[1][1]), wy1 = std::max(m_win[0][1], m_win[1][1]);
			auto const plot = [this, prot, col, clip, wx0, wx1, wy0, wy1] (int ox, int oy) {
				int const x = (m_vg_pos[0] + ox) & 0xfff, y = (m_vg_pos[1] + oy) & 0xfff;
				if (clip && (x < wx0 || x > wx1 || y < wy0 || y > wy1))
					return;
				advance_copy();
				u8 &p = vpm(vpm_addr(x, y));
				p = (p & prot) | (rop(p, col) & ~prot);
			};
			if (m_vg_code == 0xc)
			{
				// code C is a character: the operational 2A45 text order sends EBCDIC codes this way ($B625/$B626),
				// and the splash's 2A44 copyright line uses font bank 0 ($B624). PLACEHOLDER: with $45 bits 1:0 = 0
				// it also moves by (dx, dy) like a move ($111 and $117 use $B624 + code C as moves, with the font
				// store still empty, so no glyph is drawn there)
				draw_char(dx & 0xff, plot);
				is_char = (m_ctl45 & 3) != 0;
			}
			else if (!BIT(m_vg_code, 1))
			{
				if (BIT(m_vg_code, 0))
					plot(dx, dy);
			}
			else if (BIT(m_vg_code, 0))
			{
				draw_char(dx & 0xff, plot);
				is_char = true;
			}
			else if (((m_ctl45 >> 9) & 3) == 2)
			{
				// $45 bits 10:9 = 10: fill the rectangle with the vector as its diagonal (test 9A check 3, $B424)
				for (int oy = std::min(0, dy); oy <= std::max(0, dy); oy++)
					for (int ox = std::min(0, dx); ox <= std::max(0, dx); ox++)
						plot(ox, oy);
			}
			else
				vec_pixels(dx, dy, BIT(m_ctl45, 8), plot);
		}
		if (BIT(m_ports[0x13], 5))
		{
			// pick detection: record the X of every pixel of this vector ($126)
			m_hits.clear();
			vec_pixels(dx, dy, BIT(m_ctl45, 8), [this] (int ox, int oy) { m_hits.push_back((m_vg_pos[0] + ox) & 0xfff); });
			m_hit_x = m_vg_pos[0];
			m_hit_y = m_vg_pos[1];
		}
		if (BIT(m_ports[0x1003], 2))
		{
			// hit detection ($11F): does the vector cross a pixel tagged with bit 15 set?
			vec_pixels(dx, dy, BIT(m_ctl45, 8), [this] (int ox, int oy) {
				auto const t = m_tags.find(tag_key(m_vg_pos[0] + ox, m_vg_pos[1] + oy));
				if (t != m_tags.end() && BIT(t->second, 15))
					m_tag_hit = true;
			});
		}
		{
			// $1003 bit 4 ($124), fitted to its 24 subtests. PLACEHOLDER. Band = x in [C.x, D.x], y in
			// [C.y, D.y - 1] (D.y exclusive here, although $114's clipping includes it).
			//  - $1003 bit 2 clear: 1 if no pixel of the vector, start included, is inside the band;
			//  - bit 2 set: 1 if the end point's y is outside [C.y, D.y - 1] (x not compared).
			int const x0 = std::min(m_win[0][0], m_win[1][0]), x1 = std::max(m_win[0][0], m_win[1][0]);
			int const y0 = std::min(m_win[0][1], m_win[1][1]), y1 = std::max(m_win[0][1], m_win[1][1]);
			if (BIT(m_ports[0x1003], 2))
			{
				int const ye = (m_vg_pos[1] + dy) & 0xfff;
				m_win_out = !(ye >= y0 && ye < y1);
			}
			else
			{
				m_win_out = true;
				vec_pixels(dx, dy, BIT(m_ctl45, 8), [this, x0, x1, y0, y1] (int ox, int oy) {
					int const x = (m_vg_pos[0] + ox) & 0xfff, y = (m_vg_pos[1] + oy) & 0xfff;
					if (y >= y0 && y < y1 && x >= x0 && x <= x1)
						m_win_out = false;
				});
			}
		}
		{
			// window test ($114): does any pixel of this vector, not counting its start pixel, fall inside
			// the window latched by the strobes to ports $C/$D? (the vector after a hit starts on the
			// window and must miss)
			int const x0 = std::min(m_win[0][0], m_win[1][0]), x1 = std::max(m_win[0][0], m_win[1][0]);
			int const y0 = std::min(m_win[0][1], m_win[1][1]), y1 = std::max(m_win[0][1], m_win[1][1]);
			bool first = (dx || dy);
			m_win_hit = false;
			vec_pixels(dx, dy, BIT(m_ctl45, 8), [this, x0, x1, y0, y1, &first] (int ox, int oy) {
				if (first)
				{
					first = false;
					return;
				}
				int const x = (m_vg_pos[0] + ox) & 0xfff, y = (m_vg_pos[1] + oy) & 0xfff;
				if (x >= x0 && x <= x1 && y >= y0 && y <= y1)
					m_win_hit = true;
			});
		}
		m_vg_start[0] = m_vg_pos[0];
		m_vg_start[1] = m_vg_pos[1];
		m_rd_x = std::min<int>(m_vg_pos[0], (m_vg_pos[0] + dx) & 0xfff);   // port $15 read pointer: leftmost x ($121)
		if (!is_char)   // PLACEHOLDER: a character leaves the position unchanged
		{
			m_vg_pos[0] = (m_vg_pos[0] + dx) & 0xfff;
			m_vg_pos[1] = (m_vg_pos[1] + dy) & 0xfff;
		}
		if (dx || dy)
			LOGMASKED(LOG_VEC, "vector %03x,%03x -> %03x,%03x ctl %04x\n",
					m_vg_start[0], m_vg_start[1], m_vg_pos[0], m_vg_pos[1], m_ctl45);
		bool const fast = BIT(m_ctl45, 10);         // control bit 10 ($9C34/$9434/$B624 fast, $9A24 slow; $111)
		// busy for |dx| + |dy| steps ($111); a pixel write in mode $9220 is never busy ($112 subtest 2)
		int const steps = !BIT(m_ctl45, 2) ? 0 : std::abs(sx12(m_y)) + std::abs(sx12(m_vg_dy));
		m_unit_busy_until = m_ns + UNIT_NS_PER_COUNT[fast] * steps;
		break;
	}
	case 0xb5:
		// FIFO shift out (U114.25)
		if (m_fifo_count)
		{
			std::copy(m_fifo + 1, m_fifo + m_fifo_count, m_fifo);
			m_fifo_count--;
		}
		break;
	case 0x8d:
		m_spbank = 0;
		break;
	case 0x95:
		m_spbank = 1;
		break;
	}

	// host bus
	if (sel == 2 && !BIT(bf, 3))
		m_ahi = m_db & 0xff;                        // $24/$25: high address <- DB
	else if (sel == 9 && BIT(bf, 3))
		m_alo = m_db;                               // $9C/$9D: low address <- DB
	if (sel == 3)
		m_wdata = m_db;
	u32 const addr = (u32(m_ahi) << 16) | m_alo;
	bool const write_cyc = ((f3 >> 9) & 3) == 0 && BIT(f3, 11);
	bool const read_data = ((f3 >> 9) & 7) == 0;
	if (write_cyc)
		mem_w(addr, m_wdata);

	// $9D: read now. $9C: start a read that lands at the end of the next word that waits
	// (f0[11:8] = 7). Other strobes with bit 0 low: read the current address.
	bool have = false;
	u16 newdata = 0;
	bool const wait = ((f[0] >> 8) & 15) == 7;
	// Words with LL = 11 start no host read. The 2AAE/2AAF order handlers set up a scratch address ($0AF2/$0AF4)
	// with raw $9F/$26/$FE words and return to the list loop at $0250, which expects the read latch to still hold
	// the prefetched list word. The real prefetches ($0253, $024F) and the diagnostics' reads use LL = 10.
	// Fitted 2026-11-25 (PLACEHOLDER until the read-cycle decode is traced).
	bool const noread = (f[5] & 6) == 6;
	// A $9F word (address load with LL = 11) starts a read that lands at the end of the next word, unless that
	// word loads write data ($34-$37): almost every $9F sets the address of a write, and the 2AAE/2AAF handlers
	// must not disturb the read latch. The 2AD0 palette loop needs the read ($3C08 -> $3C0A writes the third
	// colour). Fitted 2026-11-25, PLACEHOLDER.
	if (m_pend9f >= 0)
	{
		if (!(sel == 3 && !BIT(f3, 0)))
			m_rdata = mem_r(m_pend9f);
		m_pend9f = -1;
	}
	if (m_pending >= 0 && wait)
	{
		newdata = mem_r(m_pending);
		have = true;
		m_pending = -1;
	}
	if (sel == 9 && BIT(bf, 3) && BIT(f[5], 0))
	{
		if (!noread)
		{
			newdata = mem_r(addr);
			have = true;
		}
		else
			m_pend9f = addr;
	}
	else if (sel == 9 && BIT(bf, 3))
		m_pending = addr;
	else if (!BIT(f[5], 0) && !noread)
	{
		newdata = mem_r(addr);
		have = true;
	}
	if (!BIT(f[2], 11) && !write_cyc && !read_data)
		m_ylat = m_y;
	if (have)
		m_rdata = newdata;
}

// The VC does not decode port-number bit 12 for the position and status registers: the operational microcode
// writes ports 0-3 and polls port 3 for hsync where the diagnostics use $1000-$1003. PLACEHOLDER: port 0
// reads stay the pick address ($126), which the diagnostics read as port 0.
static u16 port_canon(u16 port, bool write)
{
	if (port < 4 && (write || port != 0))
		return port | 0x1000;
	return port;
}

u16 ibm5085_dp_device::port_r(u16 port, bool alt)
{
	port = port_canon(port, false);
	u16 const data = port_r_value(port, alt);
	if (port != 0x1003)
		LOGMASKED(LOG_PORT, "port %04x%s -> %04x (%04x)\n", alt ? m_ports[0x1018] & 0x1f : port, alt ? " (read-back)" : "", data, m_exec_pc);
	return data;
}

// PLACEHOLDER, fitted to $126: one hit gives b0 | ((x >> 1) & 3) << 1 | a one-hot bit 4-7 chosen by x bits
// 0 and 3; several give 8 | b0 | ($1003 & 2) | the OR of the one-hot bits, with b0 = NOT $1003 bit 0.
// Reading clears it.
u16 ibm5085_dp_device::pick_report()
{
	auto onehot = [] (u16 x) { return u16(0x10 << ((x & 1) | (((x >> 3) & 1) << 1))); };
	if (m_hits.empty())
		return 0;
	u16 const p = m_ports[0x1003];
	u16 const b0 = BIT(p, 0) ? 0 : 1;
	u16 v;
	if (m_hits.size() == 1)
		v = b0 | (((m_hits[0] >> 1) & 3) << 1) | onehot(m_hits[0]);
	else
	{
		v = 8 | b0 | (p & 2);
		for (u16 x : m_hits)
			v |= onehot(x);
	}
	m_hits.clear();
	return v;
}

u8 ibm5085_dp_device::dac_fetch(u16 port)
{
	u8 v;
	switch (port)
	{
	case 0x1c: return m_dac_addr;
	case 0x1d: v = m_dac_pal[m_dac_addr][m_dac_rgb]; dac_step(); return v;
	case 0x1e:
		if (m_dac_addr == 7 && (m_dac_ctl[7] & 7))
		{
			// Bt458 test register ($123, $129): bits 2:0 select R/G/B, bit 3 the nibble (0 = high); the read
			// returns that nibble of the DAC input (the palette output) in D7:4
			u8 p = beam_pixel();
			// blink ($129 part 1): the blink-mask bits read 0 during the off phase; command bits 5:4 pick
			// 16/48, 16/16, 32/32 or 64/64 frames on/off (Bt458 data sheet)
			static constexpr int BLINK[4][2] = { { 16, 48 }, { 16, 16 }, { 32, 32 }, { 64, 64 } };
			int const *const bl = BLINK[(m_dac_ctl[6] >> 4) & 3];
			long const frame = long(m_ns / (VBLANK_NS + ACTIVE_LINES * LINE_NS));
			bool const blink_off = frame % (bl[0] + bl[1]) >= bl[0];
			if (blink_off)
				p &= ~m_dac_ctl[5];
			u8 const *c = m_dac_pal[p & m_dac_ctl[4]];
			// overlay plane 1 = the Bt431 cursor ($129 part 2), gated by port $1003 bit 11 (set only around that
			// test's samples; a guess at the cursor enable). Bt458 command D1 = OL1 display enable, D3 = OL1
			// blink enable; overlays bypass the read mask, and OL1:OL0 = 10 selects overlay colour 2
			int const row = beam_row();
			u8 const cmd = m_dac_ctl[6];
			if (row >= 0 && BIT(cmd, 1) && BIT(m_ports[0x1003], 11) && bt431_out(row) && !(BIT(cmd, 3) && blink_off))
				c = m_dac_ovl[2];
			p = BIT(m_dac_ctl[7], 0) ? c[0] : BIT(m_dac_ctl[7], 1) ? c[1] : c[2];
			return ((BIT(m_dac_ctl[7], 3) ? (p & 15) : (p >> 4)) << 4) | (m_dac_ctl[7] & 15);
		}
		return m_dac_ctl[m_dac_addr];
	default:   v = m_dac_ovl[m_dac_addr & 3][m_dac_rgb]; dac_step(); return v;
	}
}

void ibm5085_dp_device::dac_step()
{
	if (++m_dac_rgb == 3)
	{
		m_dac_rgb = 0;
		m_dac_addr++;
	}
}

void ibm5085_dp_device::dac_w(u16 port, u8 data)
{
	switch (port)
	{
	case 0x1c: m_dac_addr = data; m_dac_rgb = 0; break;
	case 0x1d: m_dac_pal[m_dac_addr][m_dac_rgb] = data; dac_step(); break;
	case 0x1e: m_dac_ctl[m_dac_addr] = data; break;
	default:   m_dac_ovl[m_dac_addr & 3][m_dac_rgb] = data; dac_step(); break;
	}
}

// A slow VC read (RAMDAC, line tables): an access of about 250 ns; a read returns the last completed
// access, and a read during an access waits for it and returns its data without starting another
template <typename F> u16 ibm5085_dp_device::slow_read(F &&fetch)
{
	if (m_dac_pending && m_ns < m_dac_pend_t)
	{
		m_dac_pending = false;
		m_dac_latch = m_dac_pend;
		return m_dac_latch;
	}
	if (m_dac_pending)
		m_dac_latch = m_dac_pend;
	u16 const v = m_dac_latch;
	m_dac_pend = fetch();
	m_dac_pending = true;
	m_dac_pend_t = m_ns + DAC_ACCESS_NS;
	return v;
}

u16 ibm5085_dp_device::port_r_value(u16 port, bool alt)
{
	if (alt)
	{
		// FEFF read: the source picked by the read-back select at port $1018
		u8 const sel = m_ports[0x1018] & 0x1f;
		if (sel == 0x1f)
			return m_fifo_count ? u16(~m_fifo[0]) : M16;   // FIFO head, inverted
		if (sel == 0x00)
			return m_port_data & 0xff;                  // last data written to a port (bus latch; init $140, $116)
		if (sel == 0x14)
			return m_ports[0x1000] & 0xfff;
		if (sel == 0x15)
			return m_ports[0x1001] & 0xfff;
		return 0;
	}
	switch (port)
	{
	case 0x1003:
		// bit 1: low for 2 us each line (horizontal sync)
		// bit 0: vertical blanking (AP test 9A command $0C waits for it, then for the first line)
	{
		int line;
		u16 v = ((std::fmod(m_ns, LINE_NS) < HSYNC_PULSE_NS) ? 0x0000 : 0x0002) | (raster(line) ? 0x0001 : 0x0000);
		// bits 7:6 (fitted to diagnostic $113, PLACEHOLDER): with port $A = $FFFF, $40 if the X position was
		// marked by a $1002 write (writing port $A clears the marks), else $80; 0 otherwise. Keyed on X
		// because $113 marks (2k, 2k+1) and expects reads at (2k, 2k) to hit.
		if (m_ports[0xa] == 0xffff)
			v |= m_tags.count(tag_key(m_vg_pos[0], m_vg_pos[1])) ? 0x40 : 0x80;
		if (m_win_out)
			v |= 0x0010;                            // bit 4: the last vector missed the status window ($124)
		// bits 7:6 ($121, PLACEHOLDER): the position is inside the cursor compare window loaded through $F1001C-$F10020
		if (m_ports[0xa] != 0xffff && m_bp_window)
		{
			unsigned const cx = ~m_bp_regs[3] & 0xfff, cy = ~m_bp_regs[4] & 0xfff, sz = m_bp_regs[5];
			unsigned const x = m_vg_pos[0] & 0xfff, y = m_vg_pos[1] & 0xfff;
			if (x >= cx && x <= cx + sz)
				v |= 0x40;
			if (y >= cy && y <= cy + sz)
				v |= 0x80;
		}
		// bit 2 (with $1003 bit 13 set): the last vector missed the window ($114)
		if (BIT(m_ports[0x1003], 13) && !m_win_hit)
			v |= 0x0004;
		return v;
	}
	case 0x1c: case 0x1d: case 0x1e: case 0x1f:
		return slow_read([this, port] () -> u16 { return dac_fetch(port); });
	case 0x1a: case 0x1b:
		return slow_read([this, port] () -> u16
		{
			u16 const v = m_lrt[bt431_index(port, m_lrt_addr)];
			m_lrt_addr++;
			return v;
		});
	case 0x7:
		return pick_report();
	case 0x0:
		// hit address ($126): bits 15:14 = y bits 9:8, 13:8 = x / 16, 7:0 = y bits 7:0
		return ((m_hit_y >> 8) & 3) << 14 | ((m_hit_x >> 4) & 0x3f) << 8 | (m_hit_y & 0xff);
	case 0x4:
		return m_lrt_addr & 0xff;                   // line table address (init probe at $136 sets $A04 bit 2)
	case 0x19:
		return m_lrt_addr >> 8;
	case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x16: case 0x17:
		return (m_ports[port] & 0xff) * 0x101;      // VC byte registers, read in both halves ($117)
	case 0x15:
	{
		// the two pixels at the start of the last vector, first in the low byte; swapped with $1003 bit 12
		advance_copy();
		u16 const a = vpm(vpm_addr(m_rd_x, m_vg_start[1]));
		u16 const b = vpm(vpm_addr(m_rd_x + 1, m_vg_start[1]));
		LOGMASKED(LOG_PIX, "read15 %03x,%03x = %02x %02x\n", m_rd_x, m_vg_start[1], a, b);
		return BIT(m_ports[0x1003], 12) ? ((a << 8) | b) : ((b << 8) | a);
	}
	case 0x18:
		return m_ports[port];
	case 0x8: case 0x9:
		return m_vg_pos[port - 0x8] & 0xfff;        // vector generator position
	case 0xa: case 0xb:
		return m_vg_start[port - 0xa] & 0xfff;      // start of the last vector
	case 0x1004:
	{
		// VC pixel memory read: the next two pixels of the read stream, the first in the low byte
		if (m_vpm_rd == VPM_NONE)
			return 0;                               // row outside the stored rows
		advance_copy();
		u16 const data = vpm(m_vpm_rd) | (vpm(m_vpm_rd + 1) << 8);
		m_vpm_rd += 2;
		return data;
	}
	default:
		return 0x0002;                              // PLACEHOLDER
	}
}

template <typename F>
void ibm5085_dp_device::draw_char(u8 code, F &&plot)
{
	// Character generator (code F, test 9B). The glyph is a byte string in the font store that command
	// $10 loads (m_fb holds each AP word twice, so byte a is the high byte of m_fb[a] for even a, the
	// low byte for odd a). Each byte: b7 = pen down, b6:4 = direction, b3:0 = steps; plot after each
	// step; a zero byte ends the glyph. b5:4 = 00 (1,-1), 01 (0,1), 10 (1,0), 11 (1,1); b6 negates.
	// All eight 9B references match exactly.
	// $45 bit 14 (or bit 3: the test sets both) rotates 90 degrees counter-clockwise.
	// Glyph address (traced 2026-11-24): U129/U130 ('AS867) are a 14-bit byte counter on the font RAM
	// (U123 = $0000-$1FFF, U117 = $2000-$3FFF, selected by U129 Q_F). They load from the PROMs on the Y
	// bus (the $75 operand, i.e. the character code): U121 (27S185, 2K x 4) -> bits 13:10, U128 (27S291,
	// 2K x 8) -> bits 9:2; U130 A/B are grounded, so bits 1:0 load 0. Then they count up one byte per fetch.
	// The $45 strobe drives S1, so with S0 low it clears the counter (font load from 0).
	// PROM A7:A0 = Y7:Y0, A8/A9 = U127 1Q/2Q ($45 bits 0/1), A10 = U127 6Q ($45 bit 14: the only bit
	// that differs between $10B's $9A24 and $DA24, and U43 gates condition $1D with 6Q). Traced 2026-11-25.
	// PLACEHOLDER: the PROMs are not dumped; only the entries 9B uses (character $40) are known.
	struct cg_entry { u16 index; u8 u121, u128; };
	// PLACEHOLDER: banks 0-3 generated from the operational font (glyphs stored in EBCDIC order), see dp/NOTES.md
	static constexpr cg_entry CG_PROM[] = {
		{ 0x040, 0x0, 0x00 },
		{ 0x04a, 0x0, 0x17 },
		{ 0x04b, 0x0, 0x1c },
		{ 0x04c, 0x0, 0x1e },
		{ 0x04d, 0x0, 0x20 },
		{ 0x04e, 0x0, 0x22 },
		{ 0x04f, 0x0, 0x25 },
		{ 0x050, 0x0, 0x27 },
		{ 0x05a, 0x0, 0x42 },
		{ 0x05b, 0x0, 0x46 },
		{ 0x05c, 0x0, 0x4b },
		{ 0x05d, 0x0, 0x4f },
		{ 0x05e, 0x0, 0x51 },
		{ 0x05f, 0x0, 0x54 },
		{ 0x060, 0x0, 0x56 },
		{ 0x061, 0x0, 0x57 },
		{ 0x06a, 0x0, 0x58 },
		{ 0x06b, 0x0, 0x5b },
		{ 0x06c, 0x0, 0x5d },
		{ 0x06d, 0x0, 0x61 },
		{ 0x06e, 0x0, 0x62 },
		{ 0x06f, 0x0, 0x63 },
		{ 0x079, 0x0, 0x66 },
		{ 0x07a, 0x0, 0x6a },
		{ 0x07b, 0x0, 0x6d },
		{ 0x07c, 0x0, 0x72 },
		{ 0x07d, 0x0, 0x77 },
		{ 0x07e, 0x0, 0x78 },
		{ 0x07f, 0x0, 0x7a },
		{ 0x081, 0x0, 0x7c },
		{ 0x082, 0x0, 0x80 },
		{ 0x083, 0x0, 0x83 },
		{ 0x084, 0x0, 0x86 },
		{ 0x085, 0x0, 0x8a },
		{ 0x086, 0x0, 0x8e },
		{ 0x087, 0x0, 0x91 },
		{ 0x088, 0x0, 0x95 },
		{ 0x089, 0x0, 0x98 },
		{ 0x091, 0x0, 0xab },
		{ 0x092, 0x0, 0xaf },
		{ 0x093, 0x0, 0xb3 },
		{ 0x094, 0x0, 0xb6 },
		{ 0x095, 0x0, 0xba },
		{ 0x096, 0x0, 0xbc },
		{ 0x097, 0x0, 0xbe },
		{ 0x098, 0x0, 0xc1 },
		{ 0x099, 0x0, 0xc5 },
		{ 0x0a1, 0x0, 0xd0 },
		{ 0x0a2, 0x0, 0xd4 },
		{ 0x0a3, 0x0, 0xd9 },
		{ 0x0a4, 0x0, 0xdd },
		{ 0x0a5, 0x0, 0xe0 },
		{ 0x0a6, 0x0, 0xe5 },
		{ 0x0a7, 0x0, 0xe8 },
		{ 0x0a8, 0x0, 0xeb },
		{ 0x0a9, 0x0, 0xef },
		{ 0x0c0, 0x1, 0x0a },
		{ 0x0c1, 0x1, 0x0f },
		{ 0x0c2, 0x1, 0x11 },
		{ 0x0c3, 0x1, 0x15 },
		{ 0x0c4, 0x1, 0x18 },
		{ 0x0c5, 0x1, 0x1b },
		{ 0x0c6, 0x1, 0x1d },
		{ 0x0c7, 0x1, 0x1f },
		{ 0x0c8, 0x1, 0x22 },
		{ 0x0c9, 0x1, 0x24 },
		{ 0x0ca, 0x1, 0x2a },
		{ 0x0d0, 0x1, 0x2f },
		{ 0x0d1, 0x1, 0x34 },
		{ 0x0d2, 0x1, 0x37 },
		{ 0x0d3, 0x1, 0x39 },
		{ 0x0d4, 0x1, 0x3a },
		{ 0x0d5, 0x1, 0x3d },
		{ 0x0d6, 0x1, 0x3f },
		{ 0x0d7, 0x1, 0x42 },
		{ 0x0d8, 0x1, 0x44 },
		{ 0x0d9, 0x1, 0x48 },
		{ 0x0da, 0x1, 0x4b },
		{ 0x0db, 0x1, 0x4e },
		{ 0x0dc, 0x1, 0x51 },
		{ 0x0dd, 0x1, 0x53 },
		{ 0x0e0, 0x1, 0x56 },
		{ 0x0e2, 0x1, 0x5b },
		{ 0x0e3, 0x1, 0x60 },
		{ 0x0e4, 0x1, 0x62 },
		{ 0x0e5, 0x1, 0x64 },
		{ 0x0e6, 0x1, 0x68 },
		{ 0x0e7, 0x1, 0x6b },
		{ 0x0e8, 0x1, 0x6e },
		{ 0x0e9, 0x1, 0x71 },
		{ 0x0ea, 0x1, 0x76 },
		{ 0x0eb, 0x1, 0x7c },
		{ 0x0ec, 0x1, 0x7e },
		{ 0x0ed, 0x1, 0x80 },
		{ 0x0f0, 0x1, 0x84 },
		{ 0x0f1, 0x1, 0x88 },
		{ 0x0f2, 0x1, 0x8a },
		{ 0x0f3, 0x1, 0x8c },
		{ 0x0f4, 0x1, 0x8f },
		{ 0x0f5, 0x1, 0x92 },
		{ 0x0f6, 0x1, 0x95 },
		{ 0x0f7, 0x1, 0x99 },
		{ 0x0f8, 0x1, 0x9c },
		{ 0x0f9, 0x1, 0xa1 },
		{ 0x0fa, 0x1, 0xa7 },
		{ 0x0fb, 0x1, 0xa9 },
		{ 0x0fc, 0x1, 0xac },
		{ 0x0fd, 0x1, 0xae },
		{ 0x140, 0x1, 0xb1 },
		{ 0x14a, 0x1, 0xcc },
		{ 0x14b, 0x1, 0xd2 },
		{ 0x14c, 0x1, 0xd5 },
		{ 0x14d, 0x1, 0xd7 },
		{ 0x14e, 0x1, 0xd9 },
		{ 0x14f, 0x1, 0xdb },
		{ 0x150, 0x1, 0xdd },
		{ 0x15a, 0x1, 0xfb },
		{ 0x15b, 0x2, 0x01 },
		{ 0x15c, 0x2, 0x07 },
		{ 0x15d, 0x2, 0x0a },
		{ 0x15e, 0x2, 0x0c },
		{ 0x15f, 0x2, 0x12 },
		{ 0x160, 0x2, 0x14 },
		{ 0x161, 0x2, 0x15 },
		{ 0x16a, 0x2, 0x16 },
		{ 0x16b, 0x2, 0x1b },
		{ 0x16c, 0x2, 0x1f },
		{ 0x16d, 0x2, 0x23 },
		{ 0x16e, 0x2, 0x24 },
		{ 0x16f, 0x2, 0x25 },
		{ 0x179, 0x2, 0x29 },
		{ 0x17a, 0x2, 0x2d },
		{ 0x17b, 0x2, 0x32 },
		{ 0x17c, 0x2, 0x38 },
		{ 0x17d, 0x2, 0x3d },
		{ 0x17e, 0x2, 0x3e },
		{ 0x17f, 0x2, 0x40 },
		{ 0x181, 0x2, 0x42 },
		{ 0x182, 0x2, 0x46 },
		{ 0x183, 0x2, 0x49 },
		{ 0x184, 0x2, 0x4c },
		{ 0x185, 0x2, 0x50 },
		{ 0x186, 0x2, 0x54 },
		{ 0x187, 0x2, 0x57 },
		{ 0x188, 0x2, 0x5b },
		{ 0x189, 0x2, 0x5e },
		{ 0x191, 0x2, 0x72 },
		{ 0x192, 0x2, 0x76 },
		{ 0x193, 0x2, 0x7a },
		{ 0x194, 0x2, 0x7d },
		{ 0x195, 0x2, 0x81 },
		{ 0x196, 0x2, 0x84 },
		{ 0x197, 0x2, 0x87 },
		{ 0x198, 0x2, 0x8a },
		{ 0x199, 0x2, 0x8e },
		{ 0x1a1, 0x2, 0x9a },
		{ 0x1a2, 0x2, 0x9f },
		{ 0x1a3, 0x2, 0xa3 },
		{ 0x1a4, 0x2, 0xa8 },
		{ 0x1a5, 0x2, 0xab },
		{ 0x1a6, 0x2, 0xb2 },
		{ 0x1a7, 0x2, 0xb5 },
		{ 0x1a8, 0x2, 0xb8 },
		{ 0x1a9, 0x2, 0xbc },
		{ 0x1c0, 0x2, 0xd8 },
		{ 0x1c1, 0x2, 0xde },
		{ 0x1c2, 0x2, 0xe0 },
		{ 0x1c3, 0x2, 0xe4 },
		{ 0x1c4, 0x2, 0xe7 },
		{ 0x1c5, 0x2, 0xea },
		{ 0x1c6, 0x2, 0xec },
		{ 0x1c7, 0x2, 0xee },
		{ 0x1c8, 0x2, 0xf2 },
		{ 0x1c9, 0x2, 0xf5 },
		{ 0x1ca, 0x2, 0xfc },
		{ 0x1d0, 0x3, 0x01 },
		{ 0x1d1, 0x3, 0x08 },
		{ 0x1d2, 0x3, 0x0b },
		{ 0x1d3, 0x3, 0x0d },
		{ 0x1d4, 0x3, 0x0f },
		{ 0x1d5, 0x3, 0x12 },
		{ 0x1d6, 0x3, 0x15 },
		{ 0x1d7, 0x3, 0x18 },
		{ 0x1d8, 0x3, 0x1b },
		{ 0x1d9, 0x3, 0x1f },
		{ 0x1da, 0x3, 0x22 },
		{ 0x1db, 0x3, 0x26 },
		{ 0x1dc, 0x3, 0x29 },
		{ 0x1dd, 0x3, 0x2b },
		{ 0x1e0, 0x3, 0x2e },
		{ 0x1e2, 0x3, 0x34 },
		{ 0x1e3, 0x3, 0x38 },
		{ 0x1e4, 0x3, 0x3a },
		{ 0x1e5, 0x3, 0x3d },
		{ 0x1e6, 0x3, 0x44 },
		{ 0x1e7, 0x3, 0x48 },
		{ 0x1e8, 0x3, 0x4b },
		{ 0x1e9, 0x3, 0x4e },
		{ 0x1ea, 0x3, 0x53 },
		{ 0x1eb, 0x3, 0x59 },
		{ 0x1ec, 0x3, 0x5b },
		{ 0x1ed, 0x3, 0x5d },
		{ 0x1f0, 0x3, 0x61 },
		{ 0x1f1, 0x3, 0x65 },
		{ 0x1f2, 0x3, 0x67 },
		{ 0x1f3, 0x3, 0x69 },
		{ 0x1f4, 0x3, 0x6c },
		{ 0x1f5, 0x3, 0x6f },
		{ 0x1f6, 0x3, 0x72 },
		{ 0x1f7, 0x3, 0x76 },
		{ 0x1f8, 0x3, 0x7a },
		{ 0x1f9, 0x3, 0x7f },
		{ 0x1fa, 0x3, 0x85 },
		{ 0x1fb, 0x3, 0x87 },
		{ 0x1fc, 0x3, 0x8b },
		{ 0x1fd, 0x3, 0x8e },
		{ 0x240, 0x5, 0x78 },
		{ 0x24a, 0x5, 0x8e },
		{ 0x24b, 0x5, 0x93 },
		{ 0x24c, 0x5, 0x95 },
		{ 0x24d, 0x5, 0x97 },
		{ 0x24e, 0x5, 0x99 },
		{ 0x24f, 0x5, 0x9b },
		{ 0x250, 0x5, 0x9d },
		{ 0x25a, 0x5, 0xb6 },
		{ 0x25b, 0x5, 0xba },
		{ 0x25c, 0x5, 0xbf },
		{ 0x25d, 0x5, 0xc2 },
		{ 0x25e, 0x5, 0xc4 },
		{ 0x25f, 0x5, 0xc8 },
		{ 0x260, 0x5, 0xca },
		{ 0x261, 0x5, 0xcb },
		{ 0x26a, 0x5, 0xcc },
		{ 0x26b, 0x5, 0xcf },
		{ 0x26c, 0x5, 0xd2 },
		{ 0x26d, 0x5, 0xd6 },
		{ 0x26e, 0x5, 0xd7 },
		{ 0x26f, 0x5, 0xd8 },
		{ 0x279, 0x5, 0xdb },
		{ 0x27a, 0x5, 0xde },
		{ 0x27b, 0x5, 0xe1 },
		{ 0x27c, 0x5, 0xe6 },
		{ 0x27d, 0x5, 0xea },
		{ 0x27e, 0x5, 0xeb },
		{ 0x27f, 0x5, 0xed },
		{ 0x281, 0x5, 0xef },
		{ 0x282, 0x5, 0xf3 },
		{ 0x283, 0x5, 0xf5 },
		{ 0x284, 0x5, 0xf8 },
		{ 0x285, 0x5, 0xfb },
		{ 0x286, 0x5, 0xfe },
		{ 0x287, 0x6, 0x01 },
		{ 0x288, 0x6, 0x05 },
		{ 0x289, 0x6, 0x08 },
		{ 0x291, 0x6, 0x1b },
		{ 0x292, 0x6, 0x1f },
		{ 0x293, 0x6, 0x22 },
		{ 0x294, 0x6, 0x25 },
		{ 0x295, 0x6, 0x29 },
		{ 0x296, 0x6, 0x2c },
		{ 0x297, 0x6, 0x2e },
		{ 0x298, 0x6, 0x30 },
		{ 0x299, 0x6, 0x33 },
		{ 0x2a1, 0x6, 0x3e },
		{ 0x2a2, 0x6, 0x42 },
		{ 0x2a3, 0x6, 0x45 },
		{ 0x2a4, 0x6, 0x49 },
		{ 0x2a5, 0x6, 0x4c },
		{ 0x2a6, 0x6, 0x50 },
		{ 0x2a7, 0x6, 0x53 },
		{ 0x2a8, 0x6, 0x56 },
		{ 0x2a9, 0x6, 0x5a },
		{ 0x2c0, 0x6, 0x75 },
		{ 0x2c1, 0x6, 0x79 },
		{ 0x2c2, 0x6, 0x7b },
		{ 0x2c3, 0x6, 0x7f },
		{ 0x2c4, 0x6, 0x82 },
		{ 0x2c5, 0x6, 0x85 },
		{ 0x2c6, 0x6, 0x87 },
		{ 0x2c7, 0x6, 0x89 },
		{ 0x2c8, 0x6, 0x8d },
		{ 0x2c9, 0x6, 0x8f },
		{ 0x2ca, 0x6, 0x95 },
		{ 0x2d0, 0x6, 0x9a },
		{ 0x2d1, 0x6, 0x9f },
		{ 0x2d2, 0x6, 0xa2 },
		{ 0x2d3, 0x6, 0xa5 },
		{ 0x2d4, 0x6, 0xa6 },
		{ 0x2d5, 0x6, 0xa9 },
		{ 0x2d6, 0x6, 0xab },
		{ 0x2d7, 0x6, 0xad },
		{ 0x2d8, 0x6, 0xb0 },
		{ 0x2d9, 0x6, 0xb4 },
		{ 0x2da, 0x6, 0xb7 },
		{ 0x2db, 0x6, 0xbb },
		{ 0x2dc, 0x6, 0xbe },
		{ 0x2dd, 0x6, 0xc0 },
		{ 0x2e0, 0x6, 0xc3 },
		{ 0x2e2, 0x6, 0xc8 },
		{ 0x2e3, 0x6, 0xcc },
		{ 0x2e4, 0x6, 0xce },
		{ 0x2e5, 0x6, 0xd0 },
		{ 0x2e6, 0x6, 0xd4 },
		{ 0x2e7, 0x6, 0xd7 },
		{ 0x2e8, 0x6, 0xda },
		{ 0x2e9, 0x6, 0xdd },
		{ 0x2ea, 0x6, 0xe3 },
		{ 0x2eb, 0x6, 0xe8 },
		{ 0x2ec, 0x6, 0xea },
		{ 0x2ed, 0x6, 0xec },
		{ 0x2f0, 0x6, 0xf0 },
		{ 0x2f1, 0x6, 0xf3 },
		{ 0x2f2, 0x6, 0xf5 },
		{ 0x2f3, 0x6, 0xf7 },
		{ 0x2f4, 0x6, 0xfa },
		{ 0x2f5, 0x6, 0xfd },
		{ 0x2f6, 0x7, 0x00 },
		{ 0x2f7, 0x7, 0x04 },
		{ 0x2f8, 0x7, 0x06 },
		{ 0x2f9, 0x7, 0x0b },
		{ 0x2fa, 0x7, 0x12 },
		{ 0x2fb, 0x7, 0x14 },
		{ 0x2fc, 0x7, 0x17 },
		{ 0x2fd, 0x7, 0x19 },
		{ 0x340, 0x3, 0x9e },
		{ 0x34a, 0x3, 0xb8 },
		{ 0x34b, 0x3, 0xbd },
		{ 0x34c, 0x3, 0xbf },
		{ 0x34d, 0x3, 0xc1 },
		{ 0x34e, 0x3, 0xc3 },
		{ 0x34f, 0x3, 0xc6 },
		{ 0x350, 0x3, 0xc8 },
		{ 0x35a, 0x3, 0xe4 },
		{ 0x35b, 0x3, 0xe9 },
		{ 0x35c, 0x3, 0xee },
		{ 0x35d, 0x3, 0xf2 },
		{ 0x35e, 0x3, 0xf4 },
		{ 0x35f, 0x3, 0xf9 },
		{ 0x360, 0x3, 0xfb },
		{ 0x361, 0x3, 0xfc },
		{ 0x36a, 0x3, 0xfd },
		{ 0x36b, 0x4, 0x01 },
		{ 0x36c, 0x4, 0x05 },
		{ 0x36d, 0x4, 0x09 },
		{ 0x36e, 0x4, 0x0a },
		{ 0x36f, 0x4, 0x0b },
		{ 0x379, 0x4, 0x0f },
		{ 0x37a, 0x4, 0x13 },
		{ 0x37b, 0x4, 0x17 },
		{ 0x37c, 0x4, 0x1c },
		{ 0x37d, 0x4, 0x21 },
		{ 0x37e, 0x4, 0x22 },
		{ 0x37f, 0x4, 0x24 },
		{ 0x381, 0x4, 0x26 },
		{ 0x382, 0x4, 0x2a },
		{ 0x383, 0x4, 0x2d },
		{ 0x384, 0x4, 0x30 },
		{ 0x385, 0x4, 0x34 },
		{ 0x386, 0x4, 0x38 },
		{ 0x387, 0x4, 0x3b },
		{ 0x388, 0x4, 0x3f },
		{ 0x389, 0x4, 0x42 },
		{ 0x391, 0x4, 0x56 },
		{ 0x392, 0x4, 0x5a },
		{ 0x393, 0x4, 0x5d },
		{ 0x394, 0x4, 0x60 },
		{ 0x395, 0x4, 0x64 },
		{ 0x396, 0x4, 0x67 },
		{ 0x397, 0x4, 0x6a },
		{ 0x398, 0x4, 0x6d },
		{ 0x399, 0x4, 0x71 },
		{ 0x3a1, 0x4, 0x7e },
		{ 0x3a2, 0x4, 0x82 },
		{ 0x3a3, 0x4, 0x87 },
		{ 0x3a4, 0x4, 0x8b },
		{ 0x3a5, 0x4, 0x8e },
		{ 0x3a6, 0x4, 0x93 },
		{ 0x3a7, 0x4, 0x96 },
		{ 0x3a8, 0x4, 0x99 },
		{ 0x3a9, 0x4, 0x9d },
		{ 0x3c0, 0x4, 0xb9 },
		{ 0x3c1, 0x4, 0xbe },
		{ 0x3c2, 0x4, 0xc0 },
		{ 0x3c3, 0x4, 0xc4 },
		{ 0x3c4, 0x4, 0xc7 },
		{ 0x3c5, 0x4, 0xca },
		{ 0x3c6, 0x4, 0xcc },
		{ 0x3c7, 0x4, 0xce },
		{ 0x3c8, 0x4, 0xd2 },
		{ 0x3c9, 0x4, 0xd5 },
		{ 0x3ca, 0x4, 0xdc },
		{ 0x3d0, 0x4, 0xe1 },
		{ 0x3d1, 0x4, 0xe7 },
		{ 0x3d2, 0x4, 0xea },
		{ 0x3d3, 0x4, 0xec },
		{ 0x3d4, 0x4, 0xed },
		{ 0x3d5, 0x4, 0xf2 },
		{ 0x3d6, 0x4, 0xf5 },
		{ 0x3d7, 0x4, 0xf8 },
		{ 0x3d8, 0x4, 0xfb },
		{ 0x3d9, 0x4, 0xff },
		{ 0x3da, 0x5, 0x02 },
		{ 0x3db, 0x5, 0x06 },
		{ 0x3dc, 0x5, 0x09 },
		{ 0x3dd, 0x5, 0x0b },
		{ 0x3e0, 0x5, 0x0e },
		{ 0x3e2, 0x5, 0x13 },
		{ 0x3e3, 0x5, 0x18 },
		{ 0x3e4, 0x5, 0x1a },
		{ 0x3e5, 0x5, 0x1c },
		{ 0x3e6, 0x5, 0x22 },
		{ 0x3e7, 0x5, 0x25 },
		{ 0x3e8, 0x5, 0x28 },
		{ 0x3e9, 0x5, 0x2b },
		{ 0x3ea, 0x5, 0x30 },
		{ 0x3eb, 0x5, 0x36 },
		{ 0x3ec, 0x5, 0x38 },
		{ 0x3ed, 0x5, 0x3a },
		{ 0x3f0, 0x5, 0x3e },
		{ 0x3f1, 0x5, 0x41 },
		{ 0x3f2, 0x5, 0x43 },
		{ 0x3f3, 0x5, 0x45 },
		{ 0x3f4, 0x5, 0x48 },
		{ 0x3f5, 0x5, 0x4b },
		{ 0x3f6, 0x5, 0x4e },
		{ 0x3f7, 0x5, 0x52 },
		{ 0x3f8, 0x5, 0x55 },
		{ 0x3f9, 0x5, 0x5a },
		{ 0x3fa, 0x5, 0x60 },
		{ 0x3fb, 0x5, 0x62 },
		{ 0x3fc, 0x5, 0x66 },
		{ 0x3fd, 0x5, 0x68 },
		{ 0x440, 0x7, 0xef },
		{ 0x540, 0x7, 0xef },
		{ 0x640, 0xb, 0x91 },
		{ 0x740, 0xe, 0x74 },
	};
	bool const rot = BIT(m_ctl45, 14) || BIT(m_ctl45, 3);
	LOGMASKED(LOG_VEC, "character %02x ctl %04x\n", code, m_ctl45);
	u16 const index = (BIT(m_ctl45, 14) << 10) | ((m_ctl45 & 3) << 8) | code;
	cg_entry const *e = nullptr;
	for (auto const &c : CG_PROM)
		if (c.index == index)
			e = &c;
	if (!e)
		return;
	u16 a = (e->u121 << 10) | (e->u128 << 2);
	int x = 0, y = 0;
	for (int n = 0; n < 256; n++, a = (a + 1) & 0x3fff)
	{
		u8 const b = BIT(a, 0) ? (m_fb[a] & 0xff) : (m_fb[a] >> 8);
		if (!b)
			break;
		static constexpr int DX[4] = { 1, 0, 1, 1 }, DY[4] = { -1, 1, 0, 1 };
		int sx = DX[(b >> 4) & 3], sy = DY[(b >> 4) & 3];
		if (BIT(b, 6))
		{
			sx = -sx;
			sy = -sy;
		}
		if (rot)
		{
			int const t = sx;
			sx = -sy;
			sy = t;
		}
		for (int k = 0; k < (b & 15); k++)
		{
			x += sx;
			y += sy;
			if (BIT(b, 7))
				plot(x, y);
		}
	}
}

u8 ibm5085_dp_device::rop(u8 d, u8 s) const
{
	// raster operation selected by port $13 (list attribute register 7), fitted to test 9C:
	// 01 AND, 02 OR, 04 XOR, 08 invert (only tested with source $FF), 10 (dest == port $14) ? source :
	// port $12, 40 (dest == port $14) ? source : dest, 00 replace. Bit 5 is the pick enable ($126).
	// PLACEHOLDER: combinations of mode bits are untested; the lowest bit wins here
	u8 const m = m_ports[0x13] & 0x5f;
	if (BIT(m, 0)) return d & s;
	if (BIT(m, 1)) return d | s;
	if (BIT(m, 2)) return d ^ s;
	if (BIT(m, 3)) return ~d;
	if (BIT(m, 4)) return (d == (m_ports[0x14] & 0xff)) ? s : m_ports[0x12];
	if (BIT(m, 6)) return (d == (m_ports[0x14] & 0xff)) ? s : d;
	return s;
}

void ibm5085_dp_device::port_strobe(u16 port)
{
	// byte $55 with f3[8] high: a port strobe without data (the microcode uses ports 8-F, $16 and $1002)
	if (port == 0xa)
		m_tags.clear();                             // $11F starts with strobes A, B, B
	else if (port == 0xb)
		m_tag_hit = false;
	if (port >= 0xc && port <= 0xf)
	{
		// PLACEHOLDER: latch the current position; $C and $D are the window corners ($114)
		m_win[port - 0xc][0] = m_vg_pos[0] & 0xfff;
		m_win[port - 0xc][1] = m_vg_pos[1] & 0xfff;
		m_win_out = false;
	}
}

void ibm5085_dp_device::advance_copy()
{
	// Read-back copy (fitted, PLACEHOLDER): while $1003 bit 12 (read-back mode) is set, each line the video
	// refresh reads from the displayed buffer is also written into the other buffer, presumably through the
	// 74ALS645s between the paired pixel ASICs, whose direction is the display select. $127 relies on it: it
	// draws into one buffer, swaps right after vertical blanking and reads the image back from the other
	// buffer, trailing the beam. The other tests hold read-back mode for microseconds only.
	if (!m_copy_active)
		return;
	double const frame = VBLANK_NS + ACTIVE_LINES * LINE_NS;
	unsigned const disp = display_buffer();
	double t = m_copy_done;
	for (;;)
	{
		// the next line start at or after t
		double const f = std::floor(t / frame);
		double const tf = t - f * frame;
		int line = 0;
		double next = f * frame + VBLANK_NS;
		if (tf > VBLANK_NS)
		{
			line = int(std::ceil((tf - VBLANK_NS) / LINE_NS));
			if (line >= ACTIVE_LINES)
			{
				line = 0;
				next = (f + 1) * frame + VBLANK_NS;
			}
			else
				next = f * frame + VBLANK_NS + line * LINE_NS;
		}
		if (next > m_ns)
			break;
		unsigned const y = ACTIVE_LINES - 1 - line;   // the top line is y = 1023
		std::copy_n(&m_vpm[disp * VPM_W * VPM_H + y * VPM_W], VPM_W, &m_vpm[(disp ^ 1) * VPM_W * VPM_H + y * VPM_W]);
		t = next + 1.0;
	}
	m_copy_done = m_ns;
}

void ibm5085_dp_device::port_w(u16 port, u16 data)
{
	advance_copy();
	port = port_canon(port, true);
	if (port == 0x1003)
	{
		// Double buffering (fitted to $117, $121, $123, $127, $129 and AP tests 99/9A):
		// - drawing, clears, stream writes and reads all use the buffer selected by bit 0;
		// - the display shows the other buffer. The display select loads from writes with bit 5 set
		//   (PLACEHOLDER gate: $123/$129 sample the screen with $0802, bit 0 = 0, and must keep the image; the
		//   splash and setup frames write $0864-$0867, the link screen $0B64-$0B67, so bit 9 is not it);
		//   on the board it is held by the central VC ASIC that drives the "A half" LED;
		// - bit 12 enables the read-back copy (advance_copy).
		if (BIT(data, 5))
			m_dispsel = !BIT(data, 0);
		if (BIT(data, 12) && !m_copy_active)
		{
			m_copy_active = true;
			m_copy_done = m_ns;
		}
		else if (!BIT(data, 12))
			m_copy_active = false;
	}
	LOGMASKED(LOG_PORT, "port %04x = %04x (%04x)\n", port, data, m_exec_pc);
	m_ports[port] = data;
	m_port_data = data;
	if (port == 0x15)
		m_rd_x = (m_rd_x + 2) & 0xfff;              // next pixel pair (9A $24 read loop)
	if (port == 0x1000)
		m_wr_x = data & 0xfff;                      // stream write pointer
	if (port == 0x1001 && (data & 0xfff) == 0x3ff && BIT(m_ports[0x1003], 1))
	{
		// PLACEHOLDER: writing Y = $3FF with $1003 bit 1 set clears the selected buffer (each $28 list in
		// test 9A starts like this; the plane walk then needs the old pixels to be 0)
		LOGMASKED(LOG_PIX, "clear buffer %d\n", BIT(m_ports[0x1003], 0));
		std::fill_n(&m_vpm[BIT(m_ports[0x1003], 0) * VPM_W * VPM_H], VPM_W * VPM_H, 0);
	}
	if (port == 0x11 && BIT(m_ports[0x1003], 14))
	{
		// stream mode ($1003 bit 14, 9A $22): store the low byte at the current position, X advances
		u8 const prot = m_ports[0x10];
		u8 &p = vpm(vpm_addr(m_wr_x, m_vg_pos[1]));
		p = (p & prot) | (rop(p, data) & ~prot);
		m_linebuf[m_wr_x & 0x7ff] = data;           // also kept for mode 01 spans
		LOGMASKED(LOG_PIX, "stream %03x,%03x = %02x\n", m_wr_x, m_vg_pos[1], p);
		m_wr_x = (m_wr_x + 1) & 0xfff;              // own pointer: a $75 span set-up does not move it
	}
	if (port >= 0x1c && port <= 0x1f)
		dac_w(port, data);
	else if (port == 0x1a || port == 0x1b)
		m_lrt[bt431_index(port, m_lrt_addr++)] = data & 0xff;   // Bt431 write, the address advances
	else if (port == 0x8)
	{
		// packed cursor position; the third byte loads Bt431 registers 1-4 ($126). PLACEHOLDER: the byte
		// counter's reset is unknown
		m_cur_bytes[m_cur_count++] = data;
		if (m_cur_count == 3)
		{
			m_cur_count = 0;
			m_lrt[0x10001] = m_cur_bytes[0];
			m_lrt[0x10002] = m_cur_bytes[2] & 15;
			m_lrt[0x10003] = m_cur_bytes[1];
			m_lrt[0x10004] = m_cur_bytes[2] >> 4;
		}
	}
	else if (port == 0x4)
		m_lrt_addr = (m_lrt_addr & 0xff00) | (data & 0xff);
	else if (port == 0x19)
		m_lrt_addr = (m_lrt_addr & 0x00ff) | ((data & 0xff) << 8);
	if (port == 0x000a)
		m_tags.clear();                                         // $113: writing port $A clears the tags
	else if (port == 0x1002)
		m_tags[tag_key(m_vg_pos[0], m_vg_pos[1])] = data;       // tag the current pixel ($113, $11F)
	if (port == 0x1003)
		m_p1003_written = true;
	if ((port == 0x1000 || port == 0x1001) && vg_enabled())
		m_vg_pos[port - 0x1000] = m_vg_start[port - 0x1000] = data & 0xfff;
	if (port == 0x1000 || port == 0x1001)
		m_vpm_rd = vpm_row(m_vg_pos[0], m_vg_pos[1]);   // read stream restarts at row Y, column X
	if (port == 0x1005 && !BIT(m_ports[0x1003], 1))
	{
		// pixel write at the current position; high byte bits clear those planes (test 9A plane walk:
		// $01FF over $FF must read back $FE). PLACEHOLDER: could also be a plane enable with a reset.
		vpm(vpm_addr(m_vg_pos[0], m_vg_pos[1])) = data & ~(data >> 8) & 0xff;
	}
}

u16 ibm5085_dp_device::mem_r(u32 addr)
{
	// The bus model reads speculatively (every word with strobe bit 0 low reads the current
	// address, mostly into a latch nobody uses), e.g. FC0A02 between setting the high byte for
	// FCE018 and the next low address. The hardware does not make those cycles, or they would
	// time out and raise level 7 on the AP, so reads are done without side effects. PLACEHOLDER
	// until the read cycle decode is known.
	auto dis = machine().disable_side_effects();
	u16 const data = m_bus_r((addr & 0xfffffe) >> 1, 0xffff);
	LOGMASKED(LOG_BUS, "read %06x = %04x (%04x)\n", addr & 0xfffffe, data, m_exec_pc);
	if (m_trace & 2)
		logerror("R %06x = %04x (%04x)\n", addr & 0xfffffe, data, m_exec_pc);
	return data;
}

void ibm5085_dp_device::mem_w(u32 addr, u16 data)
{
	u32 const a = addr & 0xfffffe;
	if (a == 0xfce01c)
	{
		// attention acknowledge
		if (BIT(data, 0))
			m_attention = false;
		return;
	}
	if (addr >= 0xf10016 && addr <= 0xf10021)
	{
		// PLACEHOLDER ($121): the VC also latches the backplane words at $F10016-$F10020. The first three,
		// inverted, are the packed cursor bytes (as port 8: x low, y low, y high << 4 | x high); $F1001C and
		// $F1001E (inverted) and $F10020 are the cursor compare window x, y and size ($1003 bits 7:6). A write
		// to $F10020 clears the FIFO ($121's FIFO check expects only the 16 pushes after it)
		unsigned const r = ((addr & 0x3e) - 0x16) >> 1;
		m_bp_regs[r] = data & 0xfff;
		if (r == 2)
		{
			u8 const xl = ~m_bp_regs[0] & 0xff, yl = ~m_bp_regs[1] & 0xff, hi = ~data & 0xff;
			m_lrt[0x10001] = xl;
			m_lrt[0x10002] = hi & 15;
			m_lrt[0x10003] = yl;
			m_lrt[0x10004] = hi >> 4;
		}
		if (r == 5)
		{
			m_bp_window = true;
			m_fifo_count = 0;
			return;
		}
	}
	if (addr >= 0xf10010 && addr <= 0xf1001f)
	{
		// display-list FIFO on the backplane (3 x SN74LS224A, 16 x 12). $110 writes $F10016-$F1001E and
		// $121 $F10016-$F10020. PLACEHOLDER: the real decode range is unknown
		if (m_fifo_count < FIFO_DEPTH)
			m_fifo[m_fifo_count++] = data & 0xfff;
		return;
	}
	if (a == 0xfce018)
	{
		m_irq3_cb(BIT(data, 0) ? CLEAR_LINE : ASSERT_LINE);
		return;
	}
	LOGMASKED(LOG_BUSW, "write %06x = %04x (%04x)\n", a, data, m_exec_pc);
	if (m_trace & 2)
		logerror("W %06x = %04x (%04x)\n", a, data, m_exec_pc);
	m_bus_w(a >> 1, data, 0xffff);
}
