/*
 *  Copyright (C) 2026  Anders Gavare and contributors.  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *  2. Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *  3. The name of the author may not be used to endorse or promote products
 *     derived from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 *  ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *  ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 *  FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 *  OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 *  HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 *  OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 *  SUCH DAMAGE.
 *
 *
 *  Motorola DSP56001 interpreter (see dsp56k.h).
 *
 *  Everything here follows the DSP56000/DSP56001 User's Manual (1990):
 *  section 6 (program controller), section 8 (processing states and
 *  interrupts), section 11 (port C: SCI and SSI) and appendix A
 *  (instruction encodings and condition codes).
 *
 *  Timing is approximate: one instruction cycle per program word, plus
 *  one for a change of flow.  Instruction pipeline effects (such as
 *  the one-instruction delay after loading an address register) are
 *  not modelled; programs are written so that they do not depend on
 *  them.
 */

#include <stdio.h>
#include <string.h>

#include "dsp56k.h"


#define	M24		0xffffffu
#define	M56		0x00ffffffffffffffULL
#define	SEXT24(v)	((int32_t)((uint32_t)(v) << 8) >> 8)
#define	SEXT56(v)	((int64_t)((uint64_t)(v) << 8) >> 8)

/*  Status register bits  */
#define	SR_C		0x0001
#define	SR_V		0x0002
#define	SR_Z		0x0004
#define	SR_N		0x0008
#define	SR_U		0x0010
#define	SR_E		0x0020
#define	SR_L		0x0040
#define	SR_I0		0x0100
#define	SR_I1		0x0200
#define	SR_S0		0x0400
#define	SR_S1		0x0800
#define	SR_T		0x2000
#define	SR_LF		0x8000
#define	SR_MASK		0xaf7f

/*  SSI status register bits  */
#define	SSISR_TUE	0x10
#define	SSISR_ROE	0x20
#define	SSISR_TDE	0x40
#define	SSISR_RDF	0x80

/*  SSI CRB bits  */
#define	CRB_TE		0x1000
#define	CRB_RE		0x2000
#define	CRB_TIE		0x4000
#define	CRB_RIE		0x8000

#define	SCR_TMIE	0x2000

static const uint16_t int_vector[DSP_NINT] = {
	0x00, 0x02, 0x3e, 0x06, 0x08, 0x0a, 0x0c, 0x10, 0x1c
};


/*****************************************************************************
 *
 *  Memory
 */

static uint32_t periph_read(struct dsp56k *d, uint16_t addr);
static void periph_write(struct dsp56k *d, uint16_t addr, uint32_t v);

static uint32_t mem_read(struct dsp56k *d, int space, uint16_t addr)
{
	switch (space) {
	case DSP_SPACE_P:
		if (addr < 0x200 && (d->omr & 3) != 3)
			return d->pram[addr];
		break;
	case DSP_SPACE_X:
		if (addr < 0x100)
			return d->xram[addr];
		if (addr >= 0xffc0)
			return periph_read(d, addr);
		break;
	case DSP_SPACE_Y:
		if (addr < 0x100)
			return d->yram[addr];
		break;
	}
	return d->ext_read(d->owner, space, addr) & M24;
}

static void mem_write(struct dsp56k *d, int space, uint16_t addr, uint32_t v)
{
	v &= M24;
	switch (space) {
	case DSP_SPACE_P:
		if (addr < 0x200 && (d->omr & 3) != 3) {
			d->pram[addr] = v;
			return;
		}
		break;
	case DSP_SPACE_X:
		if (addr < 0x100) {
			d->xram[addr] = v;
			return;
		}
		if (addr >= 0xffc0) {
			periph_write(d, addr, v);
			return;
		}
		break;
	case DSP_SPACE_Y:
		if (addr < 0x100) {
			d->yram[addr] = v;
			return;
		}
		break;
	}
	d->ext_write(d->owner, space, addr, v);
}


/*****************************************************************************
 *
 *  On-chip peripherals
 */

static uint32_t portb_value(struct dsp56k *d)
{
	uint32_t in = d->pbd_in;
	if (d->portb_read != NULL)
		in = d->portb_read(d->owner, d->pbd_out, d->pbddr);
	return ((d->pbd_out & d->pbddr) | (in & ~d->pbddr)) & 0x7fff;
}

static uint32_t periph_read(struct dsp56k *d, uint16_t addr)
{
	uint32_t v;

	switch (addr) {
	case 0xffff:	return d->ipr;
	case 0xfffe:	return d->bcr;
	case 0xffe0:	return d->pbc;
	case 0xffe1:	return d->pcc;
	case 0xffe2:	return d->pbddr;
	case 0xffe3:	return d->pcddr;
	case 0xffe4:	return portb_value(d);
	case 0xffe5:
		return ((d->pcd_out & d->pcddr) |
		    (d->pcd_in & ~d->pcddr)) & 0x1ff;
	case 0xffec:	return d->cra;
	case 0xffed:	return d->crb;
	case 0xffee:	return d->ssisr;
	case 0xffef:
		v = d->ssi_rx;
		d->ssisr &= ~(SSISR_RDF | SSISR_ROE);
		return v;
	case 0xfff0:	return d->scr;
	case 0xfff1:	return d->ssr;
	case 0xfff2:	return d->sccr;
	default:
		return 0;
	}
}

static void sci_timer_reload(struct dsp56k *d)
{
	int64_t div = ((d->sccr & 0xfff) + 1) * ((d->sccr & 0x2000)? 8 : 1);
	d->sci_timer_cycles = div * 2 * 16;
}

static void periph_write(struct dsp56k *d, uint16_t addr, uint32_t v)
{
	switch (addr) {
	case 0xffff:	d->ipr = v & 0xfc3f; break;
	case 0xfffe:	d->bcr = v & 0xffff; break;
	case 0xffe0:	d->pbc = v & 3; break;
	case 0xffe1:	d->pcc = v & 0x1ff; break;
	case 0xffe2:
		d->pbddr = v & 0x7fff;
		if (d->portb_write != NULL)
			d->portb_write(d->owner, d->pbd_out, d->pbddr);
		break;
	case 0xffe3:	d->pcddr = v & 0x1ff; break;
	case 0xffe4:
		d->pbd_out = v & 0x7fff;
		if (d->portb_write != NULL)
			d->portb_write(d->owner, d->pbd_out, d->pbddr);
		break;
	case 0xffe5:	d->pcd_out = v & 0x1ff; break;
	case 0xffec:	d->cra = v & 0xffff; break;
	case 0xffed:
		d->crb = v & 0xffff;
		break;
	case 0xffee:	break;		/*  read-only  */
	case 0xffef:
		d->ssi_tx = v;
		d->ssi_tx_full = 1;
		d->ssisr &= ~(SSISR_TDE | SSISR_TUE);
		break;
	case 0xfff0:
		if ((v & SCR_TMIE) && !(d->scr & SCR_TMIE))
			sci_timer_reload(d);
		d->scr = v & 0xffff;
		break;
	case 0xfff2:
		d->sccr = v & 0xffff;
		sci_timer_reload(d);
		break;
	default:
		break;
	}
}

/*  One transmit word: returns 1 if the transmitter is on (*tx set).  */
int dsp56k_ssi_tx(struct dsp56k *d, uint32_t *tx)
{
	if (d->halted || !(d->crb & CRB_TE))
		return 0;

	if (d->ssi_tx_full) {
		d->ssi_tx_full = 0;
		d->ssisr |= SSISR_TDE;
	} else {
		d->ssisr |= SSISR_TUE;
		d->ssi_tx_underruns ++;
	}
	*tx = d->ssi_tx;

	if (d->waiting && (d->crb & CRB_TIE))
		d->waiting = 0;
	return 1;
}

/*  One receive word: returns 1 if the receiver is on.  */
int dsp56k_ssi_rx(struct dsp56k *d, uint32_t rx)
{
	if (d->halted || !(d->crb & CRB_RE))
		return 0;

	if (d->ssisr & SSISR_RDF) {
		d->ssisr |= SSISR_ROE;
		d->ssi_rx_overruns ++;
	}
	d->ssi_rx = rx & M24;
	d->ssisr |= SSISR_RDF;

	if (d->waiting && (d->crb & CRB_RIE))
		d->waiting = 0;
	return 1;
}

/*  A synchronous frame: one word each way.  */
int dsp56k_ssi_frame(struct dsp56k *d, uint32_t rx, uint32_t *tx)
{
	return dsp56k_ssi_tx(d, tx) | (dsp56k_ssi_rx(d, rx) << 1);
}

void dsp56k_set_irqa(struct dsp56k *d, int level)
{
	/*  Edge triggered: latch on the asserting edge.  */
	if (level && !d->irqa_line && (d->ipr & 4))
		d->pending[DSP_INT_IRQA] = 1;
	d->irqa_line = level;
	if (level)
		d->waiting = 0;
}


/*****************************************************************************
 *
 *  Data ALU helpers
 */

static int scaling(struct dsp56k *d)
{
	return (d->sr >> 10) & 3;
}

/*  Sets E, U, N, Z for a 56-bit result.  */
static void ccr_euzn(struct dsp56k *d, int64_t r)
{
	uint64_t u = (uint64_t)r & M56;
	uint64_t top;
	int b1, b2;

	d->sr &= ~(SR_E | SR_U | SR_N | SR_Z);

	switch (scaling(d)) {
	case 1:		/*  scale down  */
		top = u >> 48; b1 = (u >> 48) & 1; b2 = (u >> 47) & 1;
		if (top != 0 && top != 0xff)
			d->sr |= SR_E;
		break;
	case 2:		/*  scale up  */
		top = u >> 46; b1 = (u >> 46) & 1; b2 = (u >> 45) & 1;
		if (top != 0 && top != 0x3ff)
			d->sr |= SR_E;
		break;
	default:
		top = u >> 47; b1 = (u >> 47) & 1; b2 = (u >> 46) & 1;
		if (top != 0 && top != 0x1ff)
			d->sr |= SR_E;
		break;
	}
	if (b1 == b2)
		d->sr |= SR_U;
	if (u >> 55)
		d->sr |= SR_N;
	if (u == 0)
		d->sr |= SR_Z;
}

/*  Stores a 56-bit result, setting V (and L) on overflow.  */
static int64_t fit56(struct dsp56k *d, int64_t r, int set_v)
{
	if (set_v) {
		d->sr &= ~SR_V;
		if (r != SEXT56(r))
			d->sr |= SR_V | SR_L;
	}
	return SEXT56(r);
}

/*  Shifter/limiter: the accumulator as it appears on a 24-bit bus.  */
static uint32_t acc_read24(struct dsp56k *d, int64_t a)
{
	int64_t s = a;
	switch (scaling(d)) {
	case 1:	s = a >> 1; break;
	case 2:	s = a * 2; break;
	}
	if (s > 0x7fffffffffffLL) {
		d->sr |= SR_L;
		return 0x7fffff;
	}
	if (s < -0x800000000000LL) {
		d->sr |= SR_L;
		return 0x800000;
	}
	return (uint32_t)(s >> 24) & M24;
}

/*  ... and as a 48-bit long word (hi:lo).  */
static void acc_read48(struct dsp56k *d, int64_t a, uint32_t *hi,
	uint32_t *lo)
{
	int64_t s = a;
	switch (scaling(d)) {
	case 1:	s = a >> 1; break;
	case 2:	s = a * 2; break;
	}
	if (s > 0x7fffffffffffLL) {
		d->sr |= SR_L;
		*hi = 0x7fffff; *lo = 0xffffff;
		return;
	}
	if (s < -0x800000000000LL) {
		d->sr |= SR_L;
		*hi = 0x800000; *lo = 0;
		return;
	}
	*hi = (uint32_t)(s >> 24) & M24;
	*lo = (uint32_t)s & M24;
}

static int64_t acc_from24(uint32_t v)
{
	return (int64_t)SEXT24(v) * (1LL << 24);
}

static int64_t acc_from48(uint32_t hi, uint32_t lo)
{
	return acc_from24(hi) | (lo & M24);
}

static int64_t *acc(struct dsp56k *d, int b)
{
	return b? &d->b : &d->a;
}

/*  Convergent rounding at the position given by the scaling mode.  */
static int64_t round_acc(struct dsp56k *d, int64_t v)
{
	int bit = 23;
	int64_t r, mask;
	switch (scaling(d)) {
	case 1: bit = 24; break;
	case 2: bit = 22; break;
	}
	mask = (1LL << (bit + 1)) - 1;
	r = v + (1LL << bit);
	if ((v & mask) == (1LL << bit))
		r &= ~(1LL << (bit + 1));	/*  tie: round to even  */
	r &= ~mask;
	return r;
}


/*****************************************************************************
 *
 *  Registers by their 5/6-bit codes
 */

static uint32_t reg_read(struct dsp56k *d, int code);
static void reg_write(struct dsp56k *d, int code, uint32_t v);

static void push(struct dsp56k *d, uint16_t hi, uint16_t lo)
{
	int p = (d->sp & 0xf) + 1;
	if (p > 15) {
		d->sp |= 0x10;
		d->pending[DSP_INT_STACK] = 1;
		p &= 0xf;
	}
	d->sp = (d->sp & 0x30) | p;
	d->ssh[p] = hi;
	d->ssl[p] = lo;
}

static void pull(struct dsp56k *d, uint16_t *hi, uint16_t *lo)
{
	int p = d->sp & 0xf;
	if (hi != NULL)
		*hi = d->ssh[p];
	if (lo != NULL)
		*lo = d->ssl[p];
	if (p == 0) {
		d->sp |= 0x30;
		d->pending[DSP_INT_STACK] = 1;
	}
	d->sp = (d->sp & 0x30) | ((p - 1) & 0xf);
}

static uint32_t reg_read(struct dsp56k *d, int code)
{
	uint16_t v;

	switch (code) {
	case 0x04: return d->x0;
	case 0x05: return d->x1;
	case 0x06: return d->y0;
	case 0x07: return d->y1;
	case 0x08: return (uint32_t)d->a & M24;
	case 0x09: return (uint32_t)d->b & M24;
	case 0x0a: return (uint32_t)(int32_t)(int8_t)(d->a >> 48) & M24;
	case 0x0b: return (uint32_t)(int32_t)(int8_t)(d->b >> 48) & M24;
	case 0x0c: return (uint32_t)(d->a >> 24) & M24;
	case 0x0d: return (uint32_t)(d->b >> 24) & M24;
	case 0x0e: return acc_read24(d, d->a);
	case 0x0f: return acc_read24(d, d->b);
	case 0x39: return d->sr;
	case 0x3a: return d->omr;
	case 0x3b: return d->sp;
	case 0x3c: pull(d, &v, NULL); return v;
	case 0x3d: return d->ssl[d->sp & 0xf];
	case 0x3e: return d->la;
	case 0x3f: return d->lc;
	}
	if (code >= 0x10 && code < 0x18)
		return d->r[code & 7];
	if (code >= 0x18 && code < 0x20)
		return d->n[code & 7];
	if (code >= 0x20 && code < 0x28)
		return d->m[code & 7];
	return 0;
}

static void reg_write(struct dsp56k *d, int code, uint32_t v)
{
	uint64_t u;
	v &= M24;

	switch (code) {
	case 0x04: d->x0 = v; return;
	case 0x05: d->x1 = v; return;
	case 0x06: d->y0 = v; return;
	case 0x07: d->y1 = v; return;
	case 0x08: d->a = SEXT56(((uint64_t)d->a & ~(uint64_t)M24) | v); return;
	case 0x09: d->b = SEXT56(((uint64_t)d->b & ~(uint64_t)M24) | v); return;
	case 0x0a:
		u = ((uint64_t)d->a & 0x0000ffffffffffffULL) |
		    ((uint64_t)(v & 0xff) << 48);
		d->a = SEXT56(u); return;
	case 0x0b:
		u = ((uint64_t)d->b & 0x0000ffffffffffffULL) |
		    ((uint64_t)(v & 0xff) << 48);
		d->b = SEXT56(u); return;
	case 0x0c:
		u = ((uint64_t)d->a & ~((uint64_t)M24 << 24)) |
		    ((uint64_t)v << 24);
		d->a = SEXT56(u); return;
	case 0x0d:
		u = ((uint64_t)d->b & ~((uint64_t)M24 << 24)) |
		    ((uint64_t)v << 24);
		d->b = SEXT56(u); return;
	case 0x0e: d->a = acc_from24(v); return;
	case 0x0f: d->b = acc_from24(v); return;
	case 0x39: d->sr = v & SR_MASK; return;
	case 0x3a: d->omr = v & 0xc7; return;
	case 0x3b: d->sp = v & 0x3f; return;
	case 0x3c: push(d, v, d->ssl[(d->sp + 1) & 0xf]); return;
	case 0x3d: d->ssl[d->sp & 0xf] = v; return;
	case 0x3e: d->la = v; return;
	case 0x3f: d->lc = v; return;
	}
	if (code >= 0x10 && code < 0x18) { d->r[code & 7] = v; return; }
	if (code >= 0x18 && code < 0x20) { d->n[code & 7] = v; return; }
	if (code >= 0x20 && code < 0x28) { d->m[code & 7] = v; return; }
}


/*****************************************************************************
 *
 *  Address generation unit
 */

static uint16_t bitrev16(uint16_t v)
{
	v = ((v >> 1) & 0x5555) | ((v & 0x5555) << 1);
	v = ((v >> 2) & 0x3333) | ((v & 0x3333) << 2);
	v = ((v >> 4) & 0x0f0f) | ((v & 0x0f0f) << 4);
	return (v >> 8) | (v << 8);
}

/*  Rn + delta, under the modifier Mn.  */
static uint16_t agu_add(struct dsp56k *d, int rn, int delta, int by_n)
{
	uint16_t r = d->r[rn], m = d->m[rn];

	if (m == 0xffff)
		return r + delta;

	if (m == 0) {
		/*  Reverse-carry addition (used with +/-Nn).  */
		if (!by_n)
			return r + delta;
		return bitrev16(bitrev16(r) + bitrev16((uint16_t)delta));
	}

	if (m <= 0x7fff) {
		uint32_t size = (uint32_t)m + 1, mask = 1, base;
		int32_t off;
		while (mask < size)
			mask <<= 1;
		base = r & ~(mask - 1);
		off = (int32_t)(r - base) + delta;
		while (off >= (int32_t)size)
			off -= size;
		while (off < 0)
			off += size;
		return (uint16_t)(base + off);
	}

	return r + delta;
}

/*
 *  Effective address for the 6-bit MMMRRR field.  *ext is the extension
 *  word (for absolute and immediate modes); returns the address, or sets
 *  *imm for immediate data.
 */
static uint16_t ea_calc(struct dsp56k *d, int mmmrrr, uint32_t ext, int *imm)
{
	int rn = mmmrrr & 7;
	uint16_t a;

	*imm = 0;
	switch (mmmrrr >> 3) {
	case 0:	a = d->r[rn]; d->r[rn] = agu_add(d, rn, -(int16_t)d->n[rn], 1);
		return a;
	case 1:	a = d->r[rn]; d->r[rn] = agu_add(d, rn, (int16_t)d->n[rn], 1);
		return a;
	case 2:	a = d->r[rn]; d->r[rn] = agu_add(d, rn, -1, 0); return a;
	case 3:	a = d->r[rn]; d->r[rn] = agu_add(d, rn, 1, 0); return a;
	case 4:	return d->r[rn];
	case 5:	return agu_add(d, rn, (int16_t)d->n[rn], 1);
	case 6:	if (rn == 4)
			*imm = 1;
		return (uint16_t)ext;
	case 7:	d->r[rn] = agu_add(d, rn, -1, 0); return d->r[rn];
	}
	return 0;
}

static int ea_has_ext(int mmmrrr)
{
	return (mmmrrr >> 3) == 6;
}


/*****************************************************************************
 *
 *  Condition codes
 */

static int cond(struct dsp56k *d, int cc)
{
	int c = d->sr & SR_C, v = (d->sr & SR_V) != 0, z = (d->sr & SR_Z) != 0;
	int n = (d->sr & SR_N) != 0, u = (d->sr & SR_U) != 0;
	int e = (d->sr & SR_E) != 0, l = (d->sr & SR_L) != 0;
	int r = 0;

	switch (cc & 7) {
	case 0: r = !c; break;
	case 1: r = !(n ^ v); break;
	case 2: r = !z; break;
	case 3: r = !n; break;
	case 4: r = !(z || (!u && !e)); break;
	case 5: r = !e; break;
	case 6: r = !l; break;
	case 7: r = !(z || (n ^ v)); break;
	}
	return (cc & 8)? !r : r;
}


/*****************************************************************************
 *
 *  Data ALU operations (the low byte of parallel-move instructions)
 */

static int64_t src_operand(struct dsp56k *d, int jjj, int dst_b)
{
	switch (jjj) {
	case 0:
	case 1:	return dst_b? d->a : d->b;
	case 2:	return acc_from48(d->x1, d->x0);
	case 3:	return acc_from48(d->y1, d->y0);
	case 4:	return acc_from24(d->x0);
	case 5:	return acc_from24(d->y0);
	case 6:	return acc_from24(d->x1);
	default: return acc_from24(d->y1);
	}
}

static int64_t do_add(struct dsp56k *d, int64_t x, int64_t y, int carry_in)
{
	uint64_t ux = (uint64_t)x & M56, uy = (uint64_t)y & M56;
	uint64_t s = ux + uy + (carry_in? 1 : 0);
	int64_t r = x + y + (carry_in? 1 : 0);

	d->sr &= ~(SR_C | SR_V);
	if (s >> 56)
		d->sr |= SR_C;
	if (r != SEXT56(r))
		d->sr |= SR_V | SR_L;
	r = SEXT56(r);
	ccr_euzn(d, r);
	return r;
}

static int64_t do_sub(struct dsp56k *d, int64_t x, int64_t y, int borrow_in)
{
	uint64_t ux = (uint64_t)x & M56, uy = (uint64_t)y & M56;
	int64_t r = x - y - (borrow_in? 1 : 0);

	d->sr &= ~(SR_C | SR_V);
	if (ux < uy + (borrow_in? 1 : 0))
		d->sr |= SR_C;
	if (r != SEXT56(r))
		d->sr |= SR_V | SR_L;
	r = SEXT56(r);
	ccr_euzn(d, r);
	return r;
}

/*  Logical result in D1: N from bit 47, Z from D1, V cleared.  */
static void ccr_logic(struct dsp56k *d, uint32_t d1)
{
	d->sr &= ~(SR_N | SR_Z | SR_V);
	if (d1 & 0x800000)
		d->sr |= SR_N;
	if ((d1 & M24) == 0)
		d->sr |= SR_Z;
}

static void set_d1(int64_t *ac, uint32_t v)
{
	uint64_t u = ((uint64_t)*ac & ~((uint64_t)M24 << 24)) |
	    ((uint64_t)(v & M24) << 24);
	*ac = SEXT56(u);
}

static uint32_t get_d1(int64_t ac)
{
	return (uint32_t)(ac >> 24) & M24;
}

static void alu_op(struct dsp56k *d, uint32_t op)
{
	int db = (op >> 3) & 1;
	int64_t *D = acc(d, db);
	int64_t s, t;
	uint32_t s24, d1;

	if (op & 0x80) {
		/*  MPY, MPYR, MAC, MACR  */
		static const uint8_t q1[8] = { 4, 6, 5, 7, 4, 6, 5, 7 };
		static const uint8_t q2[8] = { 4, 6, 4, 6, 7, 4, 6, 5 };
		int qqq = (op >> 4) & 7;
		/*  QQQ: x0*x0 y0*y0 x1*x0 y1*y0 x0*y1 y0*x0 x1*y0 y1*x1  */
		uint32_t s1 = reg_read(d, q1[qqq]), s2 = reg_read(d, q2[qqq]);
		int64_t p = (int64_t)SEXT24(s1) * (int64_t)SEXT24(s2) * 2;
		if (op & 4)
			p = -p;
		t = (op & 2)? *D + p : p;
		d->sr &= ~SR_V;
		if (t != SEXT56(t))
			d->sr |= SR_V | SR_L;
		t = SEXT56(t);
		if (op & 1)
			t = SEXT56(round_acc(d, t));
		*D = t;
		ccr_euzn(d, t);
		return;
	}

	switch ((op >> 4) & 7) {
	case 0:
		s = db? d->a : d->b;
		switch (op & 7) {
		case 0:	/*  move  */
			return;
		case 1:	/*  tfr  */
			*D = s;
			return;
		case 2:	/*  addr  */
			*D = do_add(d, *D >> 1, s, 0);
			return;
		case 3:	/*  tst  */
			ccr_euzn(d, *D);
			d->sr &= ~SR_V;
			return;
		case 5:	/*  cmp  */
			do_sub(d, *D, s, 0);
			return;
		case 6:	/*  subr  */
			*D = do_sub(d, *D >> 1, s, 0);
			return;
		case 7:	/*  cmpm  */
			do_sub(d, *D < 0? SEXT56(-*D) : *D,
			    s < 0? SEXT56(-s) : s, 0);
			return;
		}
		break;
	case 1:
		s = db? d->a : d->b;
		switch (op & 7) {
		case 0:	*D = do_add(d, *D, s, 0); return;
		case 1:	/*  rnd  */
			t = round_acc(d, *D);
			*D = fit56(d, t, 1);
			ccr_euzn(d, *D);
			return;
		case 2:	/*  addl: 2*D + S  */
			t = *D;
			*D = do_add(d, t * 2, s, 0);
			if (((t >> 55) ^ (t >> 54)) & 1)
				d->sr |= SR_V | SR_L;
			return;
		case 3:	/*  clr  */
			*D = 0;
			d->sr &= ~(SR_E | SR_N | SR_V);
			d->sr |= SR_U | SR_Z;
			return;
		case 4:	*D = do_sub(d, *D, s, 0); return;
		case 6:	/*  subl: 2*D - S  */
			t = *D;
			*D = do_sub(d, t * 2, s, 0);
			if (((t >> 55) ^ (t >> 54)) & 1)
				d->sr |= SR_V | SR_L;
			return;
		case 7:	/*  not  */
			d1 = ~get_d1(*D) & M24;
			set_d1(D, d1);
			ccr_logic(d, d1);
			return;
		}
		break;
	case 2:
	case 3:
		switch (op & 7) {
		case 0:
		case 1:
		case 4:
		case 5:
			s = src_operand(d, (op >> 4) & 7, db);
			if (op & 4)
				*D = do_sub(d, *D, s, (op & 1) &&
				    (d->sr & SR_C));
			else
				*D = do_add(d, *D, s, (op & 1) &&
				    (d->sr & SR_C));
			return;
		}
		if ((op & 0x10) == 0) {
			switch (op & 7) {
			case 2:	/*  asr  */
				t = *D;
				d->sr &= ~(SR_C | SR_V);
				if (t & 1)
					d->sr |= SR_C;
				*D = t >> 1;
				ccr_euzn(d, *D);
				return;
			case 3:	/*  lsr  */
				d1 = get_d1(*D);
				d->sr &= ~SR_C;
				if (d1 & 1)
					d->sr |= SR_C;
				d1 >>= 1;
				set_d1(D, d1);
				ccr_logic(d, d1);
				return;
			case 6:	/*  abs  */
				t = *D < 0? -*D : *D;
				*D = fit56(d, t, 1);
				ccr_euzn(d, *D);
				return;
			case 7:	/*  ror  */
				d1 = get_d1(*D);
				s24 = (d->sr & SR_C)? 0x800000 : 0;
				d->sr &= ~SR_C;
				if (d1 & 1)
					d->sr |= SR_C;
				d1 = (d1 >> 1) | s24;
				set_d1(D, d1);
				ccr_logic(d, d1);
				return;
			}
		} else {
			switch (op & 7) {
			case 2:	/*  asl  */
				t = *D;
				d->sr &= ~(SR_C | SR_V);
				if ((t >> 55) & 1)
					d->sr |= SR_C;
				if (((t >> 55) ^ (t >> 54)) & 1)
					d->sr |= SR_V | SR_L;
				*D = SEXT56(t * 2);
				ccr_euzn(d, *D);
				return;
			case 3:	/*  lsl  */
				d1 = get_d1(*D);
				d->sr &= ~SR_C;
				if (d1 & 0x800000)
					d->sr |= SR_C;
				d1 = (d1 << 1) & M24;
				set_d1(D, d1);
				ccr_logic(d, d1);
				return;
			case 6:	/*  neg  */
				*D = fit56(d, -*D, 1);
				ccr_euzn(d, *D);
				return;
			case 7:	/*  rol  */
				d1 = get_d1(*D);
				s24 = (d->sr & SR_C)? 1 : 0;
				d->sr &= ~SR_C;
				if (d1 & 0x800000)
					d->sr |= SR_C;
				d1 = ((d1 << 1) | s24) & M24;
				set_d1(D, d1);
				ccr_logic(d, d1);
				return;
			}
		}
		break;
	default:
		/*  x0 y0 x1 y1 sources  */
		{
			static const uint8_t src[4] = { 4, 6, 5, 7 };
			s24 = reg_read(d, src[((op >> 4) & 7) - 4]);
		}
		s = acc_from24(s24);
		switch (op & 7) {
		case 0:	*D = do_add(d, *D, s, 0); return;
		case 1:	*D = s; return;			/*  tfr  */
		case 2:	d1 = get_d1(*D) | s24;		/*  or  */
			set_d1(D, d1); ccr_logic(d, d1); return;
		case 3:	d1 = get_d1(*D) ^ s24;		/*  eor  */
			set_d1(D, d1); ccr_logic(d, d1); return;
		case 4:	*D = do_sub(d, *D, s, 0); return;
		case 5:	do_sub(d, *D, s, 0); return;	/*  cmp  */
		case 6:	d1 = get_d1(*D) & s24;		/*  and  */
			set_d1(D, d1); ccr_logic(d, d1); return;
		case 7:	do_sub(d, *D < 0? SEXT56(-*D) : *D,	/*  cmpm  */
			    s < 0? -s : s, 0);
			return;
		}
	}

	d->illegal_count ++;
}


/*****************************************************************************
 *
 *  Parallel moves
 *
 *  The move's sources are read before the ALU operation and its
 *  destinations written after it (A.6: a parallel move uses the
 *  accumulator's value from before the ALU operation).
 */

#define	MAXMV	2
struct pmove {
	int	n;
	int	kind[MAXMV];		/*  0 = register, 1 = memory  */
	int	code[MAXMV];		/*  register code  */
	int	space[MAXMV];
	uint16_t addr[MAXMV];
	uint32_t val[MAXMV];
	int	l_move;			/*  L: move to a register pair  */
	int	l_code;
	uint32_t l_hi, l_lo;
};

static void pm_reg(struct pmove *p, int code, uint32_t v)
{
	p->kind[p->n] = 0; p->code[p->n] = code; p->val[p->n] = v; p->n ++;
}

static void pm_mem(struct pmove *p, int space, uint16_t addr, uint32_t v)
{
	p->kind[p->n] = 1; p->space[p->n] = space; p->addr[p->n] = addr;
	p->val[p->n] = v; p->n ++;
}

/*  Data ALU register codes for the ee/ff fields.  */
static const uint8_t ee_code[4] = { 0x04, 0x05, 0x0e, 0x0f };
static const uint8_t ff_code[4] = { 0x06, 0x07, 0x0e, 0x0f };

/*  L: register pairs (LLL).  */
static void l_read(struct dsp56k *d, int lll, uint32_t *hi, uint32_t *lo)
{
	switch (lll) {
	case 0:	*hi = (uint32_t)(d->a >> 24) & M24; *lo = (uint32_t)d->a & M24;
		break;
	case 1:	*hi = (uint32_t)(d->b >> 24) & M24; *lo = (uint32_t)d->b & M24;
		break;
	case 2:	*hi = d->x1; *lo = d->x0; break;
	case 3:	*hi = d->y1; *lo = d->y0; break;
	case 4:	acc_read48(d, d->a, hi, lo); break;
	case 5:	acc_read48(d, d->b, hi, lo); break;
	case 6:	*hi = acc_read24(d, d->a); *lo = acc_read24(d, d->b); break;
	case 7:	*hi = acc_read24(d, d->b); *lo = acc_read24(d, d->a); break;
	}
}

static void l_write(struct dsp56k *d, int lll, uint32_t hi, uint32_t lo)
{
	switch (lll) {
	case 0:
	case 4:	d->a = acc_from48(hi, lo); break;
	case 1:
	case 5:	d->b = acc_from48(hi, lo); break;
	case 2:	d->x1 = hi; d->x0 = lo; break;
	case 3:	d->y1 = hi; d->y0 = lo; break;
	case 6:	d->a = acc_from24(hi); d->b = acc_from24(lo); break;
	case 7:	d->b = acc_from24(hi); d->a = acc_from24(lo); break;
	}
}

/*
 *  Decodes and performs the read half of a parallel move.  Returns the
 *  number of extra words used.
 */
static int pmove_read(struct dsp56k *d, uint32_t op, uint32_t ext,
	struct pmove *p)
{
	int imm, w = 0, c;
	uint16_t a;

	p->n = 0;
	p->l_move = 0;

	if ((op >> 20) == 0) {
		/*  Class II X:R / R:Y with accumulator  */
		int db = (op >> 16) & 1;
		int m = (op >> 8) & 0x3f;
		w = ea_has_ext(m);
		a = ea_calc(d, m, ext, &imm);
		if (op & 0x8000) {
			/*  Y0 -> D, D -> Y:ea  */
			pm_mem(p, DSP_SPACE_Y, a, acc_read24(d, *acc(d, db)));
			pm_reg(p, db? 0x0f : 0x0e, d->y0);
		} else {
			/*  D -> X:ea, X0 -> D  */
			pm_mem(p, DSP_SPACE_X, a, acc_read24(d, *acc(d, db)));
			pm_reg(p, db? 0x0f : 0x0e, d->x0);
		}
		return w;
	}

	if (op & 0x800000) {
		/*  XY move  */
		int xreg = (op >> 8) & 7, xmm = (op >> 11) & 3;
		int yreg = ((op >> 13) & 3) | ((xreg & 4)? 0 : 4);
		int ymm = (op >> 20) & 3;
		static const uint8_t mm_to_m[4] = { 4, 1, 2, 3 };
		uint16_t ax = ea_calc(d, (mm_to_m[xmm] << 3) | xreg, 0, &imm);
		uint16_t ay = ea_calc(d, (mm_to_m[ymm] << 3) | yreg, 0, &imm);
		int e = (op >> 18) & 3, f = (op >> 16) & 3;
		if (op & 0x8000)
			pm_reg(p, ee_code[e], mem_read(d, DSP_SPACE_X, ax));
		else
			pm_mem(p, DSP_SPACE_X, ax, reg_read(d, ee_code[e]));
		if (op & 0x400000)
			pm_reg(p, ff_code[f], mem_read(d, DSP_SPACE_Y, ay));
		else
			pm_mem(p, DSP_SPACE_Y, ay, reg_read(d, ff_code[f]));
		return 0;
	}

	if (op & 0x400000) {
		int wr = (op >> 15) & 1;
		c = (op >> 8) & 0x3f;
		if (op & 0x340000) {
			/*  X: or Y: move  */
			int space = (op & 0x80000)? DSP_SPACE_Y : DSP_SPACE_X;
			int r = ((op >> 17) & 0x18) | ((op >> 16) & 7);
			if (op & 0x4000) {
				w = ea_has_ext(c);
				a = ea_calc(d, c, ext, &imm);
			} else {
				a = c;
				imm = 0;
			}
			if (wr) {
				pm_reg(p, r, imm? ext : mem_read(d, space, a));
			} else
				pm_mem(p, space, a, reg_read(d, r));
		} else {
			/*  L: move  */
			int lll = ((op >> 17) & 4) | ((op >> 16) & 3);
			uint32_t hi, lo;
			if (op & 0x4000) {
				w = ea_has_ext(c);
				a = ea_calc(d, c, ext, &imm);
			} else
				a = c;
			if (wr) {
				p->l_move = 1;
				p->l_code = lll;
				p->l_hi = mem_read(d, DSP_SPACE_X, a);
				p->l_lo = mem_read(d, DSP_SPACE_Y, a);
			} else {
				l_read(d, lll, &hi, &lo);
				pm_mem(p, DSP_SPACE_X, a, hi);
				pm_mem(p, DSP_SPACE_Y, a, lo);
			}
		}
		return w;
	}

	if (op & 0x200000) {
		if (op & 0x1c0000) {
			/*  #xx,D  */
			int r = (op >> 16) & 0x1f;
			uint32_t v = (op >> 8) & 0xff;
			if ((r >= 4 && r <= 7) || r == 0x0e || r == 0x0f)
				v <<= 16;
			pm_reg(p, r, v);
		} else if ((op & 0x3e000) == 0) {
			/*  no move  */
		} else if ((op & 0x3e000) == 0x4000) {
			/*  address register update  */
			int m5 = (op >> 8) & 0x1f;
			ea_calc(d, m5, 0, &imm);
		} else {
			/*  register to register  */
			pm_reg(p, (op >> 8) & 0x1f, reg_read(d, (op >> 13) & 0x1f));
		}
		return 0;
	}

	if (op & 0x100000) {
		/*  Class I X:R / R:Y  */
		int wr = (op >> 15) & 1;
		c = (op >> 8) & 0x3f;
		w = ea_has_ext(c);
		if (op & 0x4000) {
			/*  S1,D1 (A/B -> X0/X1)  Y:ea <-> ff  */
			int sb = (op >> 19) & 1, dx1 = (op >> 18) & 1;
			int f = (op >> 16) & 3;
			uint32_t v1 = acc_read24(d, *acc(d, sb));
			a = ea_calc(d, c, ext, &imm);
			if (wr)
				pm_reg(p, ff_code[f], imm? ext :
				    mem_read(d, DSP_SPACE_Y, a));
			else
				pm_mem(p, DSP_SPACE_Y, a, reg_read(d, ff_code[f]));
			pm_reg(p, dx1? 0x05 : 0x04, v1);
		} else {
			/*  X:ea <-> ee,  S2,D2 (A/B -> Y0/Y1)  */
			int e = (op >> 18) & 3;
			int sb = (op >> 17) & 1, dy1 = (op >> 16) & 1;
			uint32_t v2 = acc_read24(d, *acc(d, sb));
			a = ea_calc(d, c, ext, &imm);
			if (wr)
				pm_reg(p, ee_code[e], imm? ext :
				    mem_read(d, DSP_SPACE_X, a));
			else
				pm_mem(p, DSP_SPACE_X, a, reg_read(d, ee_code[e]));
			pm_reg(p, dy1? 0x07 : 0x06, v2);
		}
		return w;
	}

	return 0;
}

static void pmove_write(struct dsp56k *d, struct pmove *p)
{
	int i;
	for (i = 0; i < p->n; i++) {
		if (p->kind[i])
			mem_write(d, p->space[i], p->addr[i], p->val[i]);
		else
			reg_write(d, p->code[i], p->val[i]);
	}
	if (p->l_move)
		l_write(d, p->l_code, p->l_hi, p->l_lo);
}


/*****************************************************************************
 *
 *  Exceptions
 */

static void long_interrupt_entry(struct dsp56k *d)
{
	int lvl = d->fast_level + 1;
	if (lvl > 3)
		lvl = 3;
	push(d, d->fast_return, d->sr);
	d->sr &= ~(SR_LF | SR_T | SR_S0 | SR_S1 | SR_I0 | SR_I1);
	d->sr |= lvl << 8;
	d->fast_int = 0;
}

/*  IPL for a source, or -1 if disabled.  */
static int source_ipl(struct dsp56k *d, int src)
{
	int f;
	switch (src) {
	case DSP_INT_RESET:
	case DSP_INT_STACK:
	case DSP_INT_ILLEGAL:
	case DSP_INT_SWI:
		return 3;
	case DSP_INT_IRQA:
		f = d->ipr & 3; return f? f - 1 : -1;
	case DSP_INT_IRQB:
		f = (d->ipr >> 3) & 3; return f? f - 1 : -1;
	case DSP_INT_SSI_RX:
	case DSP_INT_SSI_TX:
		f = (d->ipr >> 12) & 3; return f? f - 1 : -1;
	case DSP_INT_SCI_TIMER:
		f = (d->ipr >> 14) & 3; return f? f - 1 : -1;
	}
	return -1;
}

static int source_pending(struct dsp56k *d, int src)
{
	switch (src) {
	case DSP_INT_IRQA:
		if (d->ipr & 4)
			return d->pending[src];
		return d->irqa_line;
	case DSP_INT_SSI_RX:
		return (d->crb & (CRB_RE | CRB_RIE)) == (CRB_RE | CRB_RIE) &&
		    (d->ssisr & SSISR_RDF);
	case DSP_INT_SSI_TX:
		return (d->crb & (CRB_TE | CRB_TIE)) == (CRB_TE | CRB_TIE) &&
		    (d->ssisr & SSISR_TDE);
	default:
		return d->pending[src];
	}
}

/*  Returns 1 if an interrupt was started.  */
static int arbitrate(struct dsp56k *d)
{
	int mask = (d->sr >> 8) & 3;
	int best = -1, best_ipl = -1, src, ipl;
	uint16_t vec;

	for (src = 0; src < DSP_NINT; src++) {
		if (!source_pending(d, src))
			continue;
		ipl = source_ipl(d, src);
		if (ipl < 0 || (ipl < 3 && ipl < mask))
			continue;
		if (ipl > best_ipl) {
			best = src;
			best_ipl = ipl;
		}
	}
	if (best < 0)
		return 0;

	vec = int_vector[best];
	switch (best) {
	case DSP_INT_SSI_RX:
		if (d->ssisr & SSISR_ROE)
			vec += 2;
		break;
	case DSP_INT_SSI_TX:
		if (d->ssisr & SSISR_TUE)
			vec += 2;
		break;
	case DSP_INT_IRQA:
		if (d->ipr & 4)
			d->pending[best] = 0;
		break;
	default:
		d->pending[best] = 0;
	}

	d->fast_int = 1;
	d->fast_vector = vec;
	d->fast_return = d->pc;
	d->fast_level = best_ipl;
	d->pc = vec;
	d->waiting = 0;
	return 1;
}


/*****************************************************************************
 *
 *  Instruction execution
 */

#define	FETCH(a)	mem_read(d, DSP_SPACE_P, (a))

/*  A jump to subroutine: handles the fast -> long interrupt conversion.  */
static void do_jsr(struct dsp56k *d, uint16_t ret, uint16_t target)
{
	if (d->fast_int)
		long_interrupt_entry(d);
	else
		push(d, ret, d->sr);
	d->pc = target;
}

static uint32_t bitop_operand_read(struct dsp56k *d, uint32_t op,
	uint32_t ext, int *words, int *is_reg, int *space, uint16_t *addr)
{
	int c = (op >> 8) & 0x3f, imm;
	*is_reg = 0;
	*space = (op & 0x40)? DSP_SPACE_Y : DSP_SPACE_X;
	switch (op & 0xc000) {
	case 0x0000:
		*addr = c;
		break;
	case 0x4000:
		if (ea_has_ext(c))
			(*words) ++;
		*addr = ea_calc(d, c, ext, &imm);
		break;
	case 0x8000:
		*addr = 0xffc0 | c;
		break;
	default:
		*is_reg = 1;
		return reg_read(d, c);
	}
	return mem_read(d, *space, *addr);
}

static void bitop_operand_write(struct dsp56k *d, uint32_t op, int is_reg,
	int space, uint16_t addr, uint32_t v)
{
	if (is_reg)
		reg_write(d, (op >> 8) & 0x3f, v);
	else
		mem_write(d, space, addr, v);
}

/*
 *  Executes one instruction at d->pc.  Returns the number of instruction
 *  cycles used.
 */
static int execute(struct dsp56k *d)
{
	uint16_t pc0 = d->pc;
	uint32_t op = FETCH(pc0), ext = 0;
	int words = 1, cyc = 0, imm;
	int g;

	/*  Most two-word forms need the next word; fetch it lazily.  */
#define	EXT()	(ext = FETCH((uint16_t)(pc0 + 1)))

	if ((op >> 20) != 0 || (op & 0x0e4000) == 0x080000) {
		struct pmove pm;
		uint32_t e2 = FETCH((uint16_t)(pc0 + 1));
		words += pmove_read(d, op, e2, &pm);
		alu_op(d, op & 0xff);
		pmove_write(d, &pm);
		d->pc = pc0 + words;
		return words;
	}

	g = (op >> 16) & 0xf;
	d->pc = pc0 + 1;

	switch (g) {
	case 0x0:
		switch (op & 0xff) {
		case 0x00:	/*  nop  */
			return 1;
		case 0x04: {	/*  rti  */
			uint16_t hi, lo;
			pull(d, &hi, &lo);
			d->pc = hi;
			d->sr = lo & SR_MASK;
			return 2;
		}
		case 0x05:	/*  illegal  */
			d->pending[DSP_INT_ILLEGAL] = 1;
			return 1;
		case 0x06:	/*  swi  */
			d->pending[DSP_INT_SWI] = 1;
			return 1;
		case 0x0c: {	/*  rts  */
			uint16_t hi;
			pull(d, &hi, NULL);
			d->pc = hi;
			return 2;
		}
		case 0x84:	/*  reset (peripherals)  */
			d->ipr = 0;
			d->crb = 0; d->cra = 0;
			d->scr = 0; d->sccr = 0;
			d->pbc = 0; d->pcc = 0; d->pbddr = 0; d->pcddr = 0;
			return 2;
		case 0x86:	/*  wait  */
			d->waiting = 1;
			return 1;
		case 0x87:	/*  stop  */
			d->waiting = 1;
			return 1;
		case 0x8c: {	/*  enddo  */
			uint16_t hi, lo;
			pull(d, NULL, &lo);		/*  PC:SR  */
			d->sr = (d->sr & ~SR_LF) | (lo & SR_LF);
			pull(d, &hi, &lo);		/*  LA:LC  */
			d->la = hi; d->lc = lo;
			return 1;
		}
		}
		if ((op & 0xfc) == 0xf8 || (op & 0xfc) == 0xb8) {
			/*  ori / andi  */
			uint32_t v = (op >> 8) & 0xff;
			int ori = (op & 0xfc) == 0xf8;
			switch (op & 3) {
			case 0:	/*  mr  */
				if (ori) d->sr |= v << 8;
				else d->sr &= (v << 8) | 0xff;
				d->sr &= SR_MASK;
				break;
			case 1:	/*  ccr  */
				if (ori) d->sr |= v;
				else d->sr &= v | 0xff00;
				d->sr &= SR_MASK;
				break;
			case 2:	/*  omr  */
				if (ori) d->omr |= v;
				else d->omr &= v;
				break;
			}
			return 1;
		}
		break;

	case 0x1:
		if ((op & 0xf8c7) == 0x8040) {
			/*  div  */
			static const uint8_t jj[4] = { 4, 6, 5, 7 };
			int db = (op >> 3) & 1;
			int64_t *D = acc(d, db), t = *D, s;
			uint32_t s24 = reg_read(d, jj[(op >> 4) & 3]);
			int c = (d->sr & SR_C)? 1 : 0;
			int64_t r;
			s = acc_from24(s24);
			r = t * 2 + c;
			if (((t >> 55) ^ (s24 >> 23)) & 1)
				r += s;
			else
				r -= s;
			d->sr &= ~(SR_C | SR_V);
			if (((t >> 55) ^ (t >> 54)) & 1)
				d->sr |= SR_V | SR_L;
			r = SEXT56(r);
			if (!((r >> 55) & 1))
				d->sr |= SR_C;
			*D = r;
			return 1;
		}
		if ((op & 0xf8f7) == 0xd815) {
			/*  norm Rn,D  */
			int rn = (op >> 8) & 7, db = (op >> 3) & 1;
			int64_t *D = acc(d, db);
			int e = (d->sr & SR_E) != 0, u = (d->sr & SR_U) != 0;
			int z = (d->sr & SR_Z) != 0;
			if (!e && u && !z) {
				alu_op(d, db? 0x3a : 0x32);	/*  asl  */
				d->r[rn] --;
			} else if (e) {
				alu_op(d, db? 0x2a : 0x22);	/*  asr  */
				d->r[rn] ++;
			}
			(void)D;
			return 1;
		}
		break;

	case 0x2:
	case 0x3: {
		/*  Tcc  */
		int jjjd = (op >> 3) & 0xf;
		if (cond(d, (op >> 12) & 0xf)) {
			int64_t v;
			switch (jjjd >> 1) {
			case 0:	v = (jjjd & 1)? d->a : d->b; break;
			case 4:	v = acc_from24(d->x0); break;
			case 5:	v = acc_from24(d->y0); break;
			case 6:	v = acc_from24(d->x1); break;
			case 7:	v = acc_from24(d->y1); break;
			default: d->illegal_count ++; return 1;
			}
			*acc(d, jjjd & 1) = v;
			if (g == 3)
				d->r[op & 7] = d->r[(op >> 8) & 7];
		}
		return 1;
	}

	case 0x4:
		if ((op & 0xe0) == 0) {
			/*  lua  */
			int m5 = (op >> 8) & 0x1f, rn = m5 & 7;
			uint16_t save = d->r[rn], v;
			ea_calc(d, m5, 0, &imm);
			v = d->r[rn];
			d->r[rn] = save;
			reg_write(d, op & 0x1f, v);
			return 1;
		}
		if ((op & 0xe0) == 0xa0) {
			/*  movec reg,reg  */
			if (op & 0x8000)
				reg_write(d, op & 0x3f,
				    reg_read(d, (op >> 8) & 0x3f));
			else
				reg_write(d, (op >> 8) & 0x3f,
				    reg_read(d, op & 0x3f));
			return 1;
		}
		break;

	case 0x5: {
		/*  movec  */
		int space = (op & 0x40)? DSP_SPACE_Y : DSP_SPACE_X;
		int m = (op >> 8) & 0x3f;
		uint16_t a;
		if (op & 0x80) {
			reg_write(d, op & 0x3f, (op >> 8) & 0xff);
			return 1;
		}
		if (op & 0x4000) {
			if (ea_has_ext(m)) {
				EXT();
				words = 2;
				d->pc = pc0 + 2;
			}
			a = ea_calc(d, m, ext, &imm);
		} else {
			a = m;
			imm = 0;
		}
		if (op & 0x8000)
			reg_write(d, op & 0x3f, imm? ext : mem_read(d, space, a));
		else
			mem_write(d, space, a, reg_read(d, op & 0x3f));
		return words;
	}

	case 0x6: {
		/*  do / rep  */
		uint32_t count;
		int c = (op >> 8) & 0x3f;
		uint16_t a;
		if (op & 0x80)
			count = ((op & 0xf) << 8) | ((op >> 8) & 0xff);
		else {
			int space = (op & 0x40)? DSP_SPACE_Y : DSP_SPACE_X;
			switch (op & 0xc000) {
			case 0x0000:
				count = mem_read(d, space, c);
				break;
			case 0x4000:
				a = ea_calc(d, c, 0, &imm);
				count = mem_read(d, space, a);
				break;
			case 0xc000:
				count = reg_read(d, c);
				break;
			default:
				d->illegal_count ++;
				return 1;
			}
		}
		count &= 0xffff;

		if (op & 0x20) {
			/*  rep: the next instruction, uninterruptibly  */
			uint16_t saved_lc = d->lc, ipc = d->pc;
			uint32_t n = count? count : 65536, i;
			int cycles = 1;
			for (i = 0; i < n; i++) {
				d->pc = ipc;
				d->lc = n - i;
				cycles += execute(d);
				if (d->pc != ipc + 1 && d->pc != ipc + 2)
					break;		/*  flow changed  */
			}
			d->lc = saved_lc;
			return cycles;
		}

		/*  do  */
		EXT();
		push(d, d->la, d->lc);
		d->la = ext;
		d->lc = count;
		d->pc = pc0 + 2;
		push(d, d->pc, d->sr);
		d->sr |= SR_LF;
		return 3;
	}

	case 0x7: {
		/*  movem  */
		int m = (op >> 8) & 0x3f;
		uint16_t a;
		if (op & 0x80) {
			if (ea_has_ext(m)) {
				EXT();
				words = 2;
				d->pc = pc0 + 2;
			}
			a = ea_calc(d, m, ext, &imm);
		} else {
			a = m;
			imm = 0;
		}
		if (op & 0x8000)
			reg_write(d, op & 0x3f, imm? ext :
			    mem_read(d, DSP_SPACE_P, a));
		else
			mem_write(d, DSP_SPACE_P, a, reg_read(d, op & 0x3f));
		return words + 1;
	}

	case 0x8:
	case 0x9: {
		/*  movep  */
		int pspace = (op & 0x10000)? DSP_SPACE_Y : DSP_SPACE_X;
		uint16_t pp = 0xffc0 | (op & 0x3f);
		int m = (op >> 8) & 0x3f;
		uint16_t a;
		uint32_t v;
		if (op & 0x80) {
			int space = (op & 0x40)? DSP_SPACE_Y : DSP_SPACE_X;
			if (ea_has_ext(m)) {
				EXT();
				words = 2;
				d->pc = pc0 + 2;
			}
			a = ea_calc(d, m, ext, &imm);
			if (op & 0x8000) {
				v = imm? ext : mem_read(d, space, a);
				mem_write(d, pspace, pp, v);
			} else {
				v = mem_read(d, pspace, pp);
				mem_write(d, space, a, v);
			}
			return words + 1;
		}
		if (op & 0x40) {
			if (ea_has_ext(m)) {
				EXT();
				words = 2;
				d->pc = pc0 + 2;
			}
			a = ea_calc(d, m, ext, &imm);
			if (op & 0x8000) {
				v = imm? ext : mem_read(d, DSP_SPACE_P, a);
				mem_write(d, pspace, pp, v);
			} else {
				v = mem_read(d, pspace, pp);
				mem_write(d, DSP_SPACE_P, a, v);
			}
			return words + 1;
		}
		if (op & 0x8000)
			mem_write(d, pspace, pp, reg_read(d, m));
		else
			reg_write(d, m, mem_read(d, pspace, pp));
		return 2;
	}

	case 0xa:
	case 0xb:
		if ((op & 0xc000) == 0xc000 && (op & 0x80)) {
			/*  jmp/jcc/jsr/jscc ea  */
			int m = (op >> 8) & 0x3f;
			uint16_t target;
			if (ea_has_ext(m)) {
				EXT();
				words = 2;
				d->pc = pc0 + 2;
			}
			target = ea_calc(d, m, ext, &imm);
			switch (op & 0x10020) {
			case 0x00000:
				d->pc = target;
				break;
			case 0x00020:
				if (cond(d, op & 0xf))
					d->pc = target;
				break;
			case 0x10000:
				do_jsr(d, d->pc, target);
				break;
			case 0x10020:
				if (cond(d, op & 0xf))
					do_jsr(d, d->pc, target);
				break;
			}
			return words + 1;
		} else {
			/*  bit manipulation  */
			int is_reg, space, bit = op & 0x1f, kind, set;
			uint16_t addr = 0;
			uint32_t v, target = 0;
			int absw = 0;

			/*  Absolute-address form uses a word of its own.  */
			if ((op & 0xc000) == 0x4000 &&
			    ea_has_ext((op >> 8) & 0x3f))
				absw = 1;
			if (absw)
				EXT();
			v = bitop_operand_read(d, op, ext, &words, &is_reg,
			    &space, &addr);
			if ((op & 0xc000) == 0xc000)
				kind = (op & 0x10060) >> 5;	/*  0..3, +0x800  */
			else
				kind = op & 0x100a0;
			set = (v >> bit) & 1;

			if ((op & 0xc000) == 0xc000) {
				/*  register: jclr jset bclr bset jsclr jsset
				    bchg btst  */
				switch (op & 0x10060) {
				case 0x00000: kind = 0x80; break;
				case 0x00020: kind = 0xa0; break;
				case 0x00040: kind = 0x00; break;
				case 0x00060: kind = 0x20; break;
				case 0x10000: kind = 0x10080; break;
				case 0x10020: kind = 0x100a0; break;
				case 0x10040: kind = 0x10000; break;
				case 0x10060: kind = 0x10020; break;
				}
			}

			switch (kind) {
			case 0x00000:	/*  bclr  */
			case 0x00020:	/*  bset  */
			case 0x10000:	/*  bchg  */
			case 0x10020:	/*  btst  */
				d->sr &= ~SR_C;
				if (set)
					d->sr |= SR_C;
				if (kind == 0x10020)
					break;
				if (kind == 0x00000)
					v &= ~(1u << bit);
				else if (kind == 0x00020)
					v |= 1u << bit;
				else
					v ^= 1u << bit;
				bitop_operand_write(d, op, is_reg, space,
				    addr, v);
				break;
			default: {
				/*  jclr jset jsclr jsset: target word  */
				uint16_t tpc = pc0 + 1 + absw;
				int want = (kind & 0x20)? 1 : 0;
				target = FETCH(tpc);
				words = 2 + absw;
				d->pc = pc0 + words;
				if (set == want) {
					if (kind & 0x10000)
						do_jsr(d, d->pc, target);
					else
						d->pc = target;
				}
				return words + 1;
			}
			}
			d->pc = pc0 + words;
			return words + 1;
		}

	case 0xc:	/*  jmp xxx  */
		d->pc = op & 0xfff;
		return 2;
	case 0xd:	/*  jsr xxx  */
		do_jsr(d, d->pc, op & 0xfff);
		return 2;
	case 0xe:	/*  jcc xxx  */
		if (cond(d, (op >> 12) & 0xf))
			d->pc = op & 0xfff;
		return 2;
	case 0xf:	/*  jscc xxx  */
		if (cond(d, (op >> 12) & 0xf))
			do_jsr(d, d->pc, op & 0xfff);
		return 2;
	}

	/*  Illegal instruction.  */
	if (d->trace || d->illegal_count < 20)
		fprintf(stderr, "[ dsp56k: illegal instruction %06x at "
		    "P:$%04x ]\n", op, pc0);
	d->illegal_count ++;
	d->pending[DSP_INT_ILLEGAL] = 1;
	return 1;
#undef EXT
}


/*****************************************************************************
 *
 *  Main loop
 */

static void loop_end_check(struct dsp56k *d, uint16_t last_word)
{
	if (!(d->sr & SR_LF) || last_word != d->la)
		return;

	if (d->lc != 1) {
		d->lc --;
		d->pc = d->ssh[d->sp & 0xf];
	} else {
		uint16_t hi, lo;
		pull(d, NULL, &lo);			/*  PC:SR  */
		d->sr = (d->sr & ~SR_LF) | (lo & SR_LF);
		pull(d, &hi, &lo);			/*  LA:LC  */
		d->la = hi; d->lc = lo;
		d->pc = last_word + 1;
	}
}

int64_t dsp56k_run(struct dsp56k *d, int64_t budget)
{
	int64_t start = d->cycles;

	d->run_break = 0;
	while (d->cycles - start < budget && !d->run_break) {
		uint16_t pc0;
		int c;

		if (d->halted)
			return budget;

		/*  SCI timer  */
		if (d->scr & SCR_TMIE) {
			if (d->sci_timer_cycles <= 0)
				sci_timer_reload(d);
		}

		if (!d->fast_int) {
			if (d->int_inhibit > 0)
				d->int_inhibit --;
			else if (arbitrate(d))
				d->int_inhibit = 0;
		}

		if (d->waiting) {
			/*  Sleep until the next timer event.  */
			int64_t step = budget - (d->cycles - start);
			if ((d->scr & SCR_TMIE) && d->sci_timer_cycles < step)
				step = d->sci_timer_cycles > 0?
				    d->sci_timer_cycles : 1;
			d->cycles += step;
			if (d->scr & SCR_TMIE) {
				d->sci_timer_cycles -= step;
				if (d->sci_timer_cycles <= 0) {
					d->pending[DSP_INT_SCI_TIMER] = 1;
					sci_timer_reload(d);
					d->waiting = 0;
				}
			}
			continue;
		}

		pc0 = d->pc;
		if (d->trace)
			fprintf(stderr, "dsp P:%04x %06x a=%014llx b=%014llx "
			    "x0=%06x x1=%06x y0=%06x y1=%06x sr=%04x\n", pc0,
			    FETCH(pc0), (unsigned long long)d->a & M56,
			    (unsigned long long)d->b & M56, d->x0, d->x1,
			    d->y0, d->y1, d->sr);

		c = execute(d);
		d->cycles += c;

		if (d->scr & SCR_TMIE) {
			d->sci_timer_cycles -= c;
			if (d->sci_timer_cycles <= 0) {
				d->pending[DSP_INT_SCI_TIMER] = 1;
				d->sci_timer_cycles += ((d->sccr & 0xfff) + 1) *
				    ((d->sccr & 0x2000)? 8 : 1) * 32;
			}
		}

		if (d->fast_int) {
			if (d->pc == d->fast_vector + 2) {
				d->pc = d->fast_return;
				d->fast_int = 0;
				d->int_inhibit = 1;
			} else if (d->pc < d->fast_vector ||
			    d->pc > d->fast_vector + 1) {
				/*  Jumped out: a long interrupt without
				    return address.  */
				d->fast_int = 0;
			}
			continue;
		}

		/*  End of DO loop?  (Only for sequential flow through LA.)  */
		if ((d->sr & SR_LF) && d->pc > pc0 && d->la >= pc0 &&
		    d->la < d->pc)
			loop_end_check(d, d->la);
	}

	return d->cycles - start;
}


/*****************************************************************************/


void dsp56k_reset(struct dsp56k *d, int mode)
{
	d->sr = SR_I0 | SR_I1;
	d->omr = mode & 3;
	d->sp = 0;
	d->la = d->lc = 0;
	d->ipr = 0;
	d->bcr = 0xffff;
	d->pbc = d->pcc = 0;
	d->pbddr = d->pcddr = 0;
	d->cra = d->crb = 0;
	d->ssisr = SSISR_TDE;
	d->ssi_tx_full = 0;
	d->scr = d->ssr = d->sccr = 0;
	memset(d->pending, 0, sizeof(d->pending));
	d->fast_int = 0;
	d->int_inhibit = 0;
	d->waiting = 0;
	d->halted = 0;
	d->pc = (mode & 3) == 2? 0xe000 : 0x0000;
	{
		int i;
		for (i = 0; i < 8; i++)
			d->m[i] = 0xffff;
	}
}


void dsp56k_init(struct dsp56k *d)
{
	void *owner = d->owner;
	uint32_t (*er)(void *, int, uint16_t) = d->ext_read;
	void (*ew)(void *, int, uint16_t, uint32_t) = d->ext_write;
	void (*pbw)(void *, uint32_t, uint32_t) = d->portb_write;
	uint32_t (*pbr)(void *, uint32_t, uint32_t) = d->portb_read;

	memset(d, 0, sizeof(*d));
	d->owner = owner;
	d->ext_read = er;
	d->ext_write = ew;
	d->portb_write = pbw;
	d->portb_read = pbr;
	d->halted = 1;
}


void dsp56k_dump(struct dsp56k *d)
{
	int i;
	fprintf(stderr, "dsp56k: pc=%04x sr=%04x omr=%02x sp=%02x la=%04x "
	    "lc=%04x cycles=%lld%s%s\n", d->pc, d->sr, d->omr, d->sp, d->la,
	    d->lc, (long long)d->cycles, d->halted? " HALTED" : "",
	    d->waiting? " WAIT" : "");
	fprintf(stderr, "  a=%014llx b=%014llx x=%06x:%06x y=%06x:%06x\n",
	    (unsigned long long)d->a & M56, (unsigned long long)d->b & M56,
	    d->x1, d->x0, d->y1, d->y0);
	for (i = 0; i < 8; i++)
		fprintf(stderr, "  r%d=%04x n%d=%04x m%d=%04x%s", i, d->r[i],
		    i, d->n[i], i, d->m[i], (i & 3) == 3? "\n" : "");
	fprintf(stderr, "  ipr=%04x crb=%04x ssisr=%02x scr=%04x sccr=%04x "
	    "pbd=%04x pbddr=%04x illegal=%u\n", d->ipr, d->crb, d->ssisr,
	    d->scr, d->sccr, d->pbd_out, d->pbddr, d->illegal_count);
	for (i = 1; i <= (d->sp & 0xf); i++)
		fprintf(stderr, "  ss[%d]=%04x:%04x\n", i, d->ssh[i], d->ssl[i]);
}
