// license:BSD-3-Clause
// copyright-holders:Christopher Simmons

#ifndef MAME_IBM_IBM5085_DP_H
#define MAME_IBM_IBM5085_DP_H

#pragma once

#include <unordered_map>

// IBM 5085 display processor: Am2910 sequencer, four Am2903 slices and the units around them,
// running the microcode the AP loads into the control store. Ported from the reverse engineering
// simulator (dp/dpsim.py, decode v3), which passes every display processor diagnostic. Much of the
// unit behaviour is fitted to those diagnostics and is PLACEHOLDER (see dp/NOTES.md).
class ibm5085_dp_device : public device_t, public device_execute_interface, public device_state_interface
{
public:
	ibm5085_dp_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 80'000'000);

	auto irq3_callback() { return m_irq3_cb.bind(); }
	auto bus_read() { return m_bus_r.bind(); }      // host memory, word offsets
	auto bus_write() { return m_bus_w.bind(); }

	// control store: four 16-bit fields of 8K words and one byte field per bank (host layout)
	void set_control_store(u16 const *fields, u8 const *bytes) { m_cs_fields = fields; m_cs_bytes = bytes; }

	void run();                       // F18000: start from address 0
	void halt();                      // bank select / F14000
	bool running() const { return m_running; }
	void set_attention(bool state) { m_attention = state; }   // FCE01C doorbell
	void backplane_w(unsigned r, u16 data);                    // VC latches for $F10016-$F10020 (r = 0-5)
	// for the screen: the Bt431 cursor / cross-hair output at a screen pixel (row 0 = top), and the Bt458 overlay
	bool bt431_screen(int x, int row) const;
	bool overlay1_enabled() const { return BIT(m_dac_ctl[6], 1); }   // Bt458 command D1: OL1 display enable
	rgb_t overlay_color(int i) const { return rgb_t(m_dac_ovl[i][0], m_dac_ovl[i][1], m_dac_ovl[i][2]); }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual tiny_rom_entry const *device_rom_region() const override ATTR_COLD;

	virtual u32 execute_min_cycles() const noexcept override { return 9; }
	virtual u32 execute_max_cycles() const noexcept override { return 14; }
	virtual void execute_run() override;

private:
	struct flags_t { u8 z, c, n, v; u16 f; };

	required_region_ptr<u8> m_cgprom;   // character start PROMs: U121 (27S185) at 0, U128 (27S291) at 0x800

	void reset_core();
	void fetch_word(u16 a, u16 *f) const;
	void step();
	flags_t alu(u16 const *f);
	void special(u8 dst, u16 r, u16 s, u8 cn, u16 &F, u16 &y, u16 &nq, u8 &c);
	enum { U110_SIO3, U110_QIO3, U110_SIO0, U110_QIO0 };
	u8 u110_link(int pin, u16 F, u16 q) const;
	bool cond(u16 const *f);
	void bus(u16 const *f);
	u16 sp_addr(u16 const *f) const;
	u16 db_source(u8 sel, u16 spa) const;
	s64 mul_product() const;
	void ureg_w(u8 n, u16 v);
	u16 ureg_r(u8 n);
	u16 port_r(u16 port, bool alt);
	u16 port_r_value(u16 port, bool alt);
	void port_strobe(u16 port);
	u8 rop(u8 d, u8 s) const;
	int beam_row() const;
	u8 beam_pixel() const;
	bool bt431_out(int row) const;
	template <typename F> void draw_char(u8 code, F &&plot);
	void port_w(u16 port, u16 data);
	u16 mem_r(u32 addr);
	void mem_w(u32 addr, u16 data);
	u16 yext(u8 strobe) const;
	static u16 align(u16 v, u8 code);
	bool vg_enabled() const { return m_p1003_written ? BIT(m_ports[0x1003], 5) : 1; }
	bool raster(int &line) const;
	void push(u16 v);
	u16 pop();
	u16 top() const { return m_depth ? m_stack[m_depth - 1] : 0; }

	devcb_write_line m_irq3_cb;
	devcb_read16 m_bus_r;
	devcb_write16 m_bus_w;

	u16 const *m_cs_fields = nullptr;
	u8 const *m_cs_bytes = nullptr;
	int m_icount = 0;
	bool m_running = false;
	bool m_attention = false;
	u8 m_trace = 0;                   // debug: log every microword (set TRACE from Lua or the debugger)

	// sequencer
	u16 m_pc, m_fetch, m_cnt;
	u16 m_stack[9];
	u8 m_depth;
	bool m_taken;
	u8 m_taken_op;
	u16 m_exec_pc;

	// ALU
	u16 m_r[16];
	u16 m_q, m_y, m_db;
	u16 m_ysp = 0;                    // Y as a scratchpad store sees it (external Y when the 2903 outputs are off)
	// double buffering (see port_w): displayed buffer, and the read-back copy of the displayed buffer
	unsigned m_dispsel = 1;
	u8 m_linebuf[0x800] = {};         // stream-written line, copied by mode 01 spans
	s32 m_pend9f = -1;                // $9F read landing at the end of the next word
	bool m_copy_active = false;
	double m_copy_done = 0;
	void advance_copy();
	flags_t m_flags, m_cur;
	u8 m_link;
	u8 m_u110;                        // f3[15:12] of the current word (shift-link PAL U110 inputs)
	u8 m_sflag_mask;                  // special function flag overrides: 1 = v, 2 = n, 4 = z
	u8 m_div_z = 0;                   // Am2903 Z between divide ops: sign(F) != sign(R) of the last op (not saved: only
	                                  // live across one divide sequence; a save item would break existing states)
	flags_t m_sflags;

	// scratchpad
	u16 m_sp[0x1000];
	u8 m_spbank;
	u16 m_spp;

	// register group (barrel shifter, clipper)
	u16 m_ureg[16];
	u16 m_ureg_valid;
	u16 m_clip_code, m_clip_prev, m_clip_out;

	// multiplier-accumulator
	u16 m_mx, m_my;
	u8 m_msigned;
	u32 m_mp;
	s64 m_macc;
	s64 m_mbase;                      // accumulator base latched by the last $3D

	// timing
	u64 m_cycles;
	double m_ns;
	u16 m_ctl45;
	double m_unit_busy_until;

	// pixel memory and line-style RAM (fitted)
	u16 m_fb[0x4000];
	u16 m_fb_addr;
	u8 m_ls[0x400];
	// tag plane written through $1002, keyed (x, y >> 1) (PLACEHOLDER: $113 tags (2k, 2k+1) and expects
	// reads at (2k, 2k) to hit). Not saved in save states.
	std::unordered_map<u32, u16> m_tags;
	u16 m_bp_regs[6];                 // backplane words at $F10016-$F10020 latched by the VC ($121, PLACEHOLDER)
	bool m_bp_window;
	bool m_tag_hit;                   // a vector crossed a tag with bit 15 set while $1003 bit 2 was set ($11F)
	static u32 tag_key(unsigned x, unsigned y) { return ((x & 0xfff) << 12) | ((y & 0xfff) >> 1); }
	u16 m_ls_addr;

	// VC board pixel memory (PLACEHOLDER: fitted to AP test 9A). 8-bit pixels; row y is stored skewed
	// right by 4 * (y & 3) pixels (16-bank interleave: a 4x4 block falls in 16 different banks). A $1004
	// read streams two stored pixels from row Y, column X as set by $1000/$1001, without the skew, so the
	// microcode skips 4 * (Y & 3) pixels first. Two buffers, selected for reads and writes by port $1003
	// bit 0 (command $0C toggles it).
	static constexpr unsigned VPM_W = 2048, VPM_H = 2048;
	std::unique_ptr<u8[]> m_vpm;
	u32 m_vpm_rd;
	// X and Y are decoded in full (12 bits): $800-$FFF do not alias 0-$7FF (test 9A checks 8 and 9 draw across
	// $400/$800/$C00/$1000 and expect only the last near 0). They are not stored here; writes to them
	// are dropped and reads return 0. PLACEHOLDER: the real height of the pixel memory is unknown.
	static constexpr u32 VPM_NONE = ~u32(0);
	static u32 vpm_row(unsigned x, unsigned y) { return ((y & 0xfff) < VPM_H) ? (y & 0xfff) * VPM_W + (x % VPM_W) : VPM_NONE; }
	static u32 vpm_addr(unsigned x, unsigned y) { return ((x & 0xfff) < VPM_W) ? vpm_row(x + 4 * (y & 3), y) : VPM_NONE; }
	u8 m_vpm_dummy;
	u8 &vpm(u32 addr) { return vpm_buf(BIT(m_ports[0x1003], 0), addr); }
	u8 &vpm_buf(unsigned buf, u32 addr)
	{
		if (addr == VPM_NONE)
			return m_vpm_dummy = 0;
		return m_vpm[buf * VPM_W * VPM_H + addr % (VPM_W * VPM_H)];
	}


	// Bt458-style RAMDAC at ports $1C-$1F (diagnostic $115): $1C address, $1D palette (R, G, B, then the
	// address advances), $1E control registers, $1F overlay colours. A read starts an access of about
	// 250 ns and returns the last completed one; a read during an access waits for it (PLACEHOLDER timing).
	u8 m_dac_addr, m_dac_rgb;
	u16 m_dac_latch, m_dac_pend;
	bool m_dac_pending;
	double m_dac_pend_t;
	u8 m_dac_pal[256][3], m_dac_ovl[4][3], m_dac_ctl[256];
	u8 dac_fetch(u16 port);
	template <typename F> u16 slow_read(F &&fetch);

	// Line tables at ports $1A/$1B (diagnostic $116), addressed by a 16-bit counter in ports 4 (low byte)
	// and $19 (high byte); each table access advances the address. PLACEHOLDER: probably the line
	// reference table the AP's status codes mention ("Build LRT").
	std::unique_ptr<u16[]> m_lrt;      // [2][0x10000] Bt431: $1A cursor RAM (addr & $1FF), $1B registers (addr & $F)
	u16 m_lrt_addr;
	static u32 bt431_index(u16 port, u16 addr) { return (port == 0x1a) ? (addr & 0x1ff) : (0x10000 + (addr & 0xf)); }

	// Port 8: packed cursor position (x low, y low, (y high << 4) | x high), loading Bt431 registers 1-4
	u8 m_cur_bytes[3];
	u8 m_cur_count;

	// Pick detection ($126, PLACEHOLDER): pixels of the last vector drawn with port $13 bit 5 set
	std::vector<u16> m_hits;
	u16 m_hit_x, m_hit_y;
	u16 m_rd_x;                       // port $15 pixel-pair read pointer
	u16 m_wr_x;                       // port $11 stream write pointer (set by $1000)
	u16 pick_report();
	void dac_step();
	void dac_w(u16 port, u8 data);

public:
	// for the screen: palette entry and RAMDAC registers
	rgb_t dac_color(u8 index) const { return rgb_t(m_dac_pal[index][0], m_dac_pal[index][1], m_dac_pal[index][2]); }
	u8 dac_read_mask() const { return m_dac_ctl[4]; }
	u8 pixel(unsigned buffer, unsigned x, unsigned y) const { u32 const a = vpm_addr(x, y); return (a == VPM_NONE) ? 0 : m_vpm[buffer * VPM_W * VPM_H + a]; }
	unsigned display_buffer() const { return m_dispsel; }

private:
	// peripheral ports
	std::unique_ptr<u16[]> m_ports;
	bool m_p1003_written;
	u16 m_port;
	u16 m_port_data;                  // last data written to a port (read-back select 0)
	u16 m_fifo[16];
	u8 m_fifo_count;
	u16 m_vg_pos[2], m_vg_start[2], m_vg_dy;
	u8 m_vg_code;
	u16 m_win[4][2];             // positions latched by the strobes to ports $C-$F (window test, $114)
	bool m_win_hit;              // the last vector touched the window
	bool m_win_out;              // the last vector missed the status window ($1003 bit 4, $124)                // f1[7:4] of the $6D word: what the next vector draws

	// host bus
	u16 m_ylat, m_alo, m_rdata, m_wdata;
	bool m_db_driven;            // something drives the DB bus this word (else bit tests see m_ylat)
	u8 m_ahi;
	s32 m_pending;                    // -1: none
};

DECLARE_DEVICE_TYPE(IBM5085_DP, ibm5085_dp_device)

#endif // MAME_IBM_IBM5085_DP_H
