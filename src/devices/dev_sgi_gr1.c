/*
 *  Copyright (C) 2026  Anders Gavare.  All rights reserved.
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
 *  COMMENT: SGI GR1 ("Eclipse") graphics of the Personal IRIS
 *
 *  The board set has:
 *
 *	o)  the HQ1, a microcoded sequencer that takes tokens and data from
 *	    the host through a FIFO.  The host loads its microcode (64-bit
 *	    words) and its data RAM.  It runs a Weitek WTL3132 floating
 *	    point data path (the "geometry engine", GE5),
 *	o)  the RE2 raster engine, which draws spans into the bitplanes
 *	    and moves pixels to and from the HQ1,
 *	o)  8 or 24 bitplanes for pixels, 4 overlay/underlay planes and
 *	    4 window ID planes (one 32-bit word per pixel here),
 *	o)  5 XMAP2 chips (one for every 5th pixel, loaded alike) with the
 *	    color map and the display mode of each window ID,
 *	o)  a Bt431 cursor chip (the board has room for a second cursor
 *	    plane), and
 *	o)  three Bt457 DACs with the gamma ramps.
 *
 *  This follows MAME's sgi_gr1.cpp, sgi_ge5.cpp, sgi_re2.cpp, sgi_xmap2.cpp
 *  and wtl3132.cpp (by Patrick Mackinlay), and IRIX's <sys/gr1hw.h>.  The
 *  HQ1's microcode format has no public description.
 *
 *  The board's registers are 32 KB at 0x1f000000 (see struct gr1_hw in
 *  IRIX's <sys/gr1hw.h>); dev_sgi_ip6.c passes accesses on as words.
 *
 *  What IRIX 4.0.5 (its kernel, X server and GL) needs, and which is not in
 *  MAME's devices:
 *
 *	o)  The display registers are the low byte of their words, and each
 *	    XMAP2 reads one of them back (that is how the kernel finds the
 *	    options: bitplanes, Z buffer, turbo, monitor).
 *	o)  A conditional branch or call, and an indirect branch, use what
 *	    the instruction before had on the bus.  A store of the FPU puts
 *	    its word on the bus two instructions later, for that one only.
 *	o)  "Store register" instructions put the register on the bus.  One
 *	    register has the address at which the kernel's context switch
 *	    token was read, which can be where data was expected.
 *	o)  The microcode gives words to the host with DMA cycles whose
 *	    destination is the bus; the host's graphics DMA channel (in
 *	    dev_sgi_ip6.c) takes them, or gives words through the FIFO.
 *	    Contexts of graphics processes are saved and loaded that way.
 *	o)  The raster engine's block write fills 4 lines; its X is 12
 *	    bits; lines have a stipple (X draws text with it).
 *	o)  The FPU's "C bus" operand (of the multiplier and of the ALU) is
 *	    the result of the instruction 3 before, not the word that was
 *	    loaded last.  IRIX's GL normalizes the edges of the polygons
 *	    that it culls by their facing with it (a Newton iteration for
 *	    1/sqrt, which otherwise does not converge: hills in "flight"
 *	    came out as huge triangles).
 *	o)  Pixel type 1 is RGB with 4 bits of each component for each of
 *	    two buffers (the GL's RGB mode with double buffer), and the
 *	    raster engine can dither it.  Pixel type 2 is a 12-bit color
 *	    index for each of two buffers; the index is the red register
 *	    alone.  (IRIX 3.3's shell windows were black after its window
 *	    system had drawn a grey whose green had a low digit other
 *	    than 0: the index got 0x500 more.)
 *	o)  The Z buffer: see re2_depth().  A shaded span stays on its
 *	    line, whatever the Y step register has.
 *	o)  The board has one cursor chip.  IRIX tests for a second one (a
 *	    register of it that keeps a value): IRIX 3.3 then takes the
 *	    board for a VGR2, the board of the multi-head Personal IRIS,
 *	    and installs and uses another driver, and IRIX 4 calls it a
 *	    GR1.2.  IRIX 3.3 gives a register number to the cursor chip in
 *	    both bytes of its address; only the low 4 bits select a
 *	    register.
 *
 *  TODO: antialiased lines, zoom, the turbo option.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <sys/time.h>

#include "cpu.h"
#include "device.h"
#include "devices.h"
#include "interrupt.h"
#include "machine.h"
#include "memory.h"
#include "misc.h"


#define	GR1_XSIZE		1280
#define	GR1_YSIZE		1024

/*  The video timing: active video starts this far into a line and
    a frame (the cursor chips count from there):  */
#define	GR1_HOFFSET		246
#define	GR1_VOFFSET		39

/*  The framebuffer device needs an address; nothing of the machine
    is there:  */
#define	GR1_FAKE_FB_ADDRESS	0x100000000ULL

#define	GR1_FIFO_SIZE		512


/*****************************************************************************/
/*  XMAP2, Bt457, Bt431  */


#define	XMAP_MODE_MC		0x3c00	/*  multimap constant  */
#define	XMAP_MODE_ME		0x0200	/*  multimap enable  */
#define	XMAP_MODE_UE		0x0100	/*  underlay enable  */
#define	XMAP_MODE_OE		0x00f0	/*  overlay enable  */
#define	XMAP_MODE_BS		0x0008	/*  buffer select  */
#define	XMAP_MODE_DM		0x0007	/*  display mode  */

struct xmap2 {
	uint16_t	addr;
	uint8_t		color[8192][3];		/*  red, green, blue  */
	uint8_t		overlay[16][3];
	uint16_t	mode[16];
	int		wid_aux;
};

struct bt457 {
	uint8_t		addr;
	uint8_t		ram[256];
	uint8_t		overlay[4];
	uint8_t		reg[4];		/*  read mask, blink mask, command,
					    test  */
};
#define	BT457_READ_MASK		0
#define	BT457_COMMAND		2

struct bt431 {
	uint16_t	addr;
	uint8_t		ram[512];
	uint8_t		reg[16];
};
#define	BT431_CMD		0
#define	BT431_CMD_BITMAP	0x40
#define	BT431_CMD_CROSS		0x20
#define	BT431_CMD_OR		0x10


/*****************************************************************************/
/*  WTL3132  */


/*  The 34 bits of an instruction:  */
#define	W_ENCN(c)	((int) ((c) & 3))		/*  condition select  */
#define	W_MBIN(c)	((int) (((c) >> 2) & 1))	/*  multiplier B in  */
#define	W_ADST(c)	((int) (((c) >> 3) & 3))	/*  ALU destination  */
#define	W_ABIN(c)	((int) (((c) >> 5) & 7))	/*  ALU B input  */
#define	W_DADD(c)	((int) (((c) >> 8) & 31))	/*  D port register  */
#define	W_IOCT(c)	((int) (((c) >> 13) & 3))	/*  I/O control  */
#define	W_CWEN(c)	((int) (((c) >> 15) & 1))	/*  C write enable-  */
#define	W_CADD(c)	((int) (((c) >> 16) & 31))
#define	W_BADD(c)	((int) (((c) >> 21) & 31))
#define	W_AADD(c)	((int) (((c) >> 26) & 31))
#define	W_F(c)		((int) (((c) >> 31) & 7))	/*  function  */
#define	W_S_ENCN	0
#define	W_S_IOCT	13
#define	W_M_CWEN	0x8000ULL
#define	W_CANCEL	0x8000000000000000ULL	/*  (pipeline flag)  */

#define	WF_MISC		0
#define	WF_FSUBR	1
#define	WF_FSUB		2
#define	WF_FADD		3
#define	WF_FMNA		5
#define	WF_FMNS		6
#define	WF_FMAC		7

#define	WMF_FCLSR	0
#define	WMF_FSTSR	1
#define	WMF_FMODE	3
#define	WMF_FABS	4
#define	WMF_FLOAT	5
#define	WMF_FIX		6
#define	WMF_FLUT	7

#define	WMODE_IBA	0x0001	/*  internal bypass A enable  */
#define	WMODE_RTN	0x0002	/*  round to nearest  */
#define	WMODE_IBP	0x0008	/*  input bypass enable  */
#define	WMODE_OBP	0x0010	/*  output bypass enable  */
#define	WMODE_FXO	0x0020	/*  fpex overflow enable  */
#define	WMODE_FXH	0x0100	/*  fpex active high  */
#define	WMODE_IBB	0x0800	/*  internal bypass B enable  */

struct wtl3132 {
	int		fpcn;		/*  the condition output  */

	uint64_t	c_port;
	uint32_t	x_port;
	uint32_t	c_in;		/*  the C bus, as an operand  */
	uint32_t	x_out;
	uint32_t	x_stored;	/*  what an fstore puts on the X port  */
	int		x_valid;	/*  ... during this cycle only  */

	int		neut;

	uint64_t	slot[4];
	unsigned int	head;

	uint16_t	mode;
	uint32_t	f[32];
	uint32_t	t1, t2, t3;
	int		cr, sr, zr;

	uint32_t	c_bus_data;
	unsigned int	c_bus_addr;
	int		c_bus_cwen;

	uint32_t	ma_in, mb_in, m_out;
	uint32_t	aa_in[2], ab_in[2];
	uint32_t	a_out;
};


/*****************************************************************************/
/*  RE2  */


#define	RE_ENABRGB	0x04
#define	RE_BIGENDIAN	0x05
#define	RE_FUNC		0x06
#define	RE_HADDR	0x07
#define	RE_NOPUP	0x08
#define	RE_XYFRAC	0x09
#define	RE_RGB		0x0a
#define	RE_YX		0x0b
#define	RE_PUPDATA	0x0c
#define	RE_PATL		0x0d
#define	RE_PATH		0x0e
#define	RE_DZI		0x0f
#define	RE_DZF		0x10
#define	RE_DR		0x11
#define	RE_DG		0x12
#define	RE_DB		0x13
#define	RE_Z		0x14
#define	RE_R		0x15
#define	RE_G		0x16
#define	RE_B		0x17
#define	RE_STIP		0x18
#define	RE_STIPCOUNT	0x19
#define	RE_DX		0x1a
#define	RE_DY		0x1b
#define	RE_NUMPIX	0x1c
#define	RE_X		0x1d
#define	RE_Y		0x1e
#define	RE_IR		0x1f
#define	RE_RWDATA	0x20
#define	RE_PIXMASK	0x21
#define	RE_AUXMASK	0x22
#define	RE_WIDDATA	0x23
#define	RE_UAUXDATA	0x24
#define	RE_RWMODE	0x25
#define	RE_READBUF	0x26
#define	RE_PIXTYPE	0x27
#define	RE_ASELECT	0x28
#define	RE_ALIGNPAT	0x29
#define	RE_ENABPAT	0x2a
#define	RE_ENABSTIP	0x2b
#define	RE_ENABDITH	0x2c
#define	RE_ENABWID	0x2d
#define	RE_CURWID	0x2e
#define	RE_DEPTHFN	0x2f
#define	RE_REPSTIP	0x30
#define	RE_ENABLWID	0x31
#define	RE_FBOPTION	0x32
#define	RE_TOPSCAN	0x33
#define	RE_TESTMODE	0x34
#define	RE_TESTDATA	0x35
#define	RE_ZBOPTION	0x36
#define	RE_XZOOM	0x37
#define	RE_UPACMODE	0x38
#define	RE_YMIN		0x39
#define	RE_YMAX		0x3a
#define	RE_XMIN		0x3b
#define	RE_XMAX		0x3c
#define	RE_COLORCMP	0x3d
#define	RE_MEGOPTION	0x3e

#define	RE_RWMODE_FB	0	/*  frame buffer bitplanes  */
#define	RE_RWMODE_PUP	1	/*  popup bitplanes  */
#define	RE_RWMODE_UAUX	2	/*  overlay/underlay bitplanes  */
#define	RE_RWMODE_ZB	3	/*  Z buffer bitplanes  */
#define	RE_RWMODE_WID	4	/*  window ID bitplanes  */
#define	RE_RWMODE_FB_P	6	/*  frame buffer port  */
#define	RE_RWMODE_ZB_P	7	/*  Z buffer port  */

#define	RE_IR_SHADED	1	/*  draw a shaded span  */
#define	RE_IR_FLAT	2	/*  draw a 1x5 flat span  */
#define	RE_IR_FLAT4	3	/*  draw a 1x20 flat span  */
#define	RE_IR_TOPLINE	4	/*  top of an antialiased line  */
#define	RE_IR_BOTLINE	5	/*  bottom of an antialiased line  */
#define	RE_IR_READBUF	6
#define	RE_IR_WRITEBUF	7

static const uint32_t re_regmask[64] = {
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000001, 0x00000001, 0x0000000f, 0x00000003,
	0x00000001, 0x0000000f, 0x07ffffff, 0x003fffff,
	0x00000003, 0x0000ffff, 0x0000ffff, 0x00ffffff,
	0x00003fff, 0x00ffffff, 0x000fffff, 0x000fffff,
	0x00ffffff, 0x007fffff, 0x0007ffff, 0x0007ffff,
	0x0000ffff, 0x000000ff, 0x0000ffff, 0x0000ffff,
	0x000007ff, 0x0000ffff, 0x000007ff, 0x00000007,

	0xffffffff, 0x00ffffff, 0x000001ff, 0x0000000f,
	0x0000000f, 0x00000007, 0x00000001, 0x00000003,
	0x0000003f, 0x00000001, 0x00000001, 0x00000001,
	0x00000001, 0x00000001, 0x0000000f, 0x0000000f,
	0x000000ff, 0x00000001, 0x00000003, 0x0003ffff,
	0x00000001, 0x00003fff, 0x00000001, 0x000000ff,
	0x00000003, 0x000007ff, 0x000007ff, 0x00000fff,
	0x00000fff, 0x00000001, 0x00000001, 0x00000000
};

enum { RE_IDLE, RE_DMA_R, RE_DMA_W };

struct re2 {
	int		state;
	int		rdy, drq;
	unsigned int	first_pix;	/*  the first pixel's place in the
					    first word of a packed write  */

	uint32_t	reg[64];

	/*  The command that is being done (latched from the buffered
	    registers):  */
	int		nopup;
	unsigned int	pupdata;
	uint32_t	pat;
	int32_t		dr, dg, db;
	int64_t		z, dz;		/*  (24 bits, and 14 of fraction)  */
	uint32_t	r, g, b;
	int32_t		dx, dy;
	unsigned int	numpix;
	uint32_t	x, y;
	unsigned int	ir;
	unsigned int	count;		/*  pixels done  */

	int		clip_x0, clip_x1, clip_y0, clip_y1;

	uint32_t	*vram;		/*  one word per pixel:  bits 0-23
					    pixel, 24-27 overlay/underlay,
					    28-31 window ID  */
	uint32_t	*zram;
};


/*****************************************************************************/
/*  HQ1 / GE5  */


enum { GE_STALL, GE_DECODE, GE_READ, GE_CONTROL, GE_WRITE, GE_COMPLETE };

/*  The token of the kernel's context switch (IRIX's GE_CTX0):  */
#define	GE_TOKEN_CTX		0xf0

#define	GE_CODE_WORDS		0x4000
#define	GE_DATA_WORDS		0x2000

struct ge5 {
	int		state;

	int		int_state;
	int		cwen;
	int		fpu_c_latch;

	uint8_t		mar;
	uint16_t	pc;
	unsigned int	sp;
	uint16_t	stack[8];
	uint8_t		reptr;
	uint16_t	memptr;
	uint16_t	memptr_temp;
	uint16_t	dma_count;
	uint32_t	finish[2];
	uint16_t	pcsave;		/*  where a context token was read  */
	int		bus_driven;	/*  a register is on the bus  */

	/*  The decoded instruction:  */
	unsigned int	source;
	int		inc_reptr;
	int		secondary;
	int		inc_memptr;
	unsigned int	destination;
	unsigned int	control;
	uint64_t	fpu;
	uint8_t		operation;
	uint16_t	immediate;

	uint64_t	bus;
	uint64_t	cond_bus;	/*  the bus of the instruction before  */

	uint64_t	*code;
	uint32_t	*data;

	struct wtl3132	fpu_chip;
};


/*****************************************************************************/


/*  The display registers are the low byte of their words.  Their status
    bits are active low.  */
#define	DR0_GRF1EN	0x01
#define	DR0_SMALLMON0	0x08
#define	DR0_WM		0xe7	/*  (bit 4 follows bit 2 on a PGR)  */
#define	DR1_TURBO	0x08
#define	DR1_WM		0xe7
#define	DR2_SCREENON	0x01
#define	DR2_BITPLANES	0x08	/*  extra bitplanes installed  */
#define	DR2_ZBUF	0x10	/*  Z buffer installed  */
#define	DR2_WM		0xe7
#define	DR3_FIFOEMPTY	0x08
#define	DR3_FIFOFULL	0x10	/*  (half full)  */
#define	DR3_WM		0xe7
#define	DR4_MEGOPT	0x08	/*  1M video RAMs  */
#define	DR4_GESTALL	0x10
#define	DR4_ACLKEN	0x20	/*  the video clock's enables  */
#define	DR4_SCLKEN	0x40
#define	DR4_MS		0x80	/*  select the upper 4K color map  */
#define	DR4_RM		0x9f
#define	DR4_WM		0xe7

struct sgi_gr1_data {
	struct machine	*machine;
	int		subsys;
	int		ge_subsys;	/*  a trace of the microcode  */

	struct interrupt irq_ge;
	struct interrupt irq_fifo;
	int		fifo_asserted;

	int		msb;		/*  the microcode address' top bit  */
	uint8_t		dr[5];
	int		reset;

	uint64_t	fifo[GR1_FIFO_SIZE];
	int		fifo_head, fifo_len;

	/*  A word for the host from a DMA cycle of the microcode: the
	    host reads it itself, or its DMA channel takes it.  */
	int		dma_out_valid;
	uint32_t	dma_out_word;

	struct ge5	ge;
	struct re2	re;
	struct xmap2	xmap[5];
	struct bt431	cursor;
	struct bt457	dac[3];

	/*  The display:  */
	struct vfb_data	*fb;
	int		dirty_y0, dirty_y1;	/*  screen lines to redraw  */
	int		cursor_y0, cursor_y1;	/*  lines the cursor is on  */
	struct timeval	last_redraw;
	long		last_frame;

	/*  To tell when the microcode does not go on:  */
	int		stuck_fifo_len;
	int		stuck_frames;
};


static void gr1_dirty(struct sgi_gr1_data *d, int y0, int y1)
{
	if (y0 < 0)
		y0 = 0;
	if (y1 >= GR1_YSIZE)
		y1 = GR1_YSIZE - 1;
	if (y0 > y1)
		return;
	if (y0 < d->dirty_y0)
		d->dirty_y0 = y0;
	if (y1 > d->dirty_y1)
		d->dirty_y1 = y1;
}

#define	gr1_dirty_all(d)	gr1_dirty((d), 0, GR1_YSIZE - 1)

/*  A change in memory (whose line 0 is the bottom one):  */
#define	gr1_dirty_mem(d,y)	gr1_dirty((d), GR1_YSIZE - 1 - (y), \
				    GR1_YSIZE - 1 - (y))


/*****************************************************************************/
/*  XMAP2  */


static uint8_t xmap2_read(struct sgi_gr1_data *d, struct xmap2 *x, int reg)
{
	int select = d->dr[4] & DR4_MS;
	int component = 3 - reg;	/*  registers 1 to 3: blue, green, red  */

	switch (reg) {
	case 1:
	case 2:
	case 3:	if (x->addr & 0x1000)
			return x->color[select? x->addr :
			    (x->addr & 0xfff)][component];
		if (x->addr < 0x10)
			return x->overlay[x->addr][component];
		break;
	case 5:	if (x->addr < 0x20) {
			uint16_t mode = x->mode[(x->addr >> 1) & 0xf];
			return x->addr & 1? mode >> 8 : mode & 0xff;
		}
		if (x->addr == 0x20)
			return x->wid_aux;
		/*  Each XMAP2 reads back one of the display registers,
		    with its status bits (this is how IRIX finds the
		    board's options):  */
		if (x->addr == 0x21)
			return d->dr[x - d->xmap];
		break;
	case 6:	return x->addr >> 8;
	case 7:	return x->addr & 0xff;
	}

	return 0;
}


static void xmap2_write(struct sgi_gr1_data *d, struct xmap2 *x, int reg,
	uint8_t data)
{
	int select = d->dr[4] & DR4_MS;
	int component = 3 - reg;

	switch (reg) {
	case 1:
	case 2:
	case 3:	if (x->addr & 0x1000)
			x->color[select? x->addr : (x->addr & 0xfff)]
			    [component] = data;
		else if (x->addr < 0x10)
			x->overlay[x->addr][component] = data;
		break;
	case 4:	x->addr = (x->addr + 1) & 0x1fff;
		return;
	case 5:	if (x->addr < 0x20) {
			uint16_t *mode = &x->mode[(x->addr >> 1) & 0xf];
			if (x->addr & 1)
				*mode = ((data & 0x3f) << 8) | (*mode & 0xff);
			else
				*mode = (*mode & 0x3f00) | data;
		} else if (x->addr == 0x20)
			x->wid_aux = data & 1;
		break;
	case 6:	x->addr = ((data & 0x1f) << 8) | (x->addr & 0xff);
		return;
	case 7:	x->addr = (x->addr & 0x1f00) | data;
		return;
	default:
		return;
	}

	if (x == &d->xmap[0])
		gr1_dirty_all(d);
}


/*****************************************************************************/
/*  Bt457 DAC  */


static uint8_t bt457_read(struct bt457 *b, int reg)
{
	switch (reg) {
	case 0:	return b->addr;
	case 1:	return b->ram[b->addr++];
	case 2:	return b->reg[b->addr & 3];
	default:
		return b->overlay[b->addr & 3];
	}
}


static void bt457_write(struct sgi_gr1_data *d, struct bt457 *b, int reg,
	uint8_t data)
{
	switch (reg) {
	case 0:	b->addr = data;
		return;
	case 1:	b->ram[b->addr++] = data;
		break;
	case 2:	b->reg[b->addr & 3] = data;
		break;
	default:
		b->overlay[b->addr & 3] = data;
	}

	gr1_dirty_all(d);
}


/*  What a DAC puts out for a pixel value and the cursor planes:  */
static inline uint8_t bt457_lookup(const struct bt457 *b, uint8_t pixel,
	int overlay)
{
	overlay &= b->reg[BT457_COMMAND] & 3;
	if (overlay)
		return b->overlay[overlay];
	if (b->reg[BT457_COMMAND] & 0x40)
		return b->ram[pixel & b->reg[BT457_READ_MASK]];
	return b->overlay[0];
}


/*****************************************************************************/
/*  Bt431 cursor  */


/*  The screen rectangle of a cursor chip's 64x64 bitmap:  */
static void bt431_bitmap_origin(const struct bt431 *c, int *x, int *y)
{
	int cx = c->reg[1] | ((c->reg[2] & 0xf) << 8);
	int cy = c->reg[3] | ((c->reg[4] & 0xf) << 8);
	int mux = c->reg[BT431_CMD] & 0x0c;

	cx += mux == 0x00? 37 : mux == 0x04? 52 : mux == 0x08? 57 : 0;
	if (cy >= 0xfc0)
		cy -= 0x1000;
	cy += 32;

	*x = cx - 31 - GR1_HOFFSET;
	*y = cy - 31 - GR1_VOFFSET;
}


static inline int bt431_pixel(const struct bt431 *c, int x, int y)
{
	int ox, oy;

	if (!(c->reg[BT431_CMD] & BT431_CMD_BITMAP))
		return 0;

	bt431_bitmap_origin(c, &ox, &oy);
	x -= ox;
	y -= oy;
	if (x < 0 || x > 63 || y < 0 || y > 63)
		return 0;

	return (c->ram[y * 8 + x / 8] >> (7 - (x & 7))) & 1;
}


static void gr1_cursor_moved(struct sgi_gr1_data *d)
{
	int x, y, y0 = GR1_YSIZE, y1 = -1;

	/*  Where the cursor was, and where it is now:  */
	gr1_dirty(d, d->cursor_y0, d->cursor_y1);

	if (d->cursor.reg[BT431_CMD] & BT431_CMD_BITMAP) {
		bt431_bitmap_origin(&d->cursor, &x, &y);
		y0 = y;
		y1 = y + 63;
	}

	d->cursor_y0 = y0;
	d->cursor_y1 = y1;
	gr1_dirty(d, y0, y1);
}


static uint8_t bt431_read(struct bt431 *c, int reg)
{
	uint8_t data = 0;


	switch (reg) {
	case 0:	return c->addr & 0xff;
	case 1:	return c->addr >> 8;
	case 2:	data = c->ram[c->addr & 0x1ff];
		break;
	default:
		if ((c->addr & 0xf) <= 12)
			data = c->reg[c->addr & 0xf];
	}

	c->addr = (c->addr + 1) & 0x1ff;
	return data;
}


static void bt431_write(struct sgi_gr1_data *d, struct bt431 *c, int reg,
	uint8_t data)
{
	if (reg != 2)
		debugmsg(d->subsys, "bt431", VERBOSITY_DEBUG,
		    "port %i, address 0x%03x: 0x%02x", reg, c->addr, data);

	switch (reg) {
	case 0:	c->addr = (c->addr & 0x100) | data;
		return;
	case 1:	c->addr = ((data & 1) << 8) | (c->addr & 0xff);
		return;
	case 2:	c->ram[c->addr & 0x1ff] = data;
		break;
	default:
		if ((c->addr & 0xf) <= 12)
			c->reg[c->addr & 0xf] = data;
	}

	c->addr = (c->addr + 1) & 0x1ff;
	gr1_cursor_moved(d);
}


/*****************************************************************************/
/*  WTL3132 floating point data path (after MAME's wtl3132.cpp)  */


static inline float w_f(uint32_t v)
{
	float f;
	memcpy(&f, &v, sizeof(f));
	return f;
}

static inline uint32_t w_u(float f)
{
	uint32_t v;
	memcpy(&v, &f, sizeof(v));
	return v;
}

static uint32_t w_fix(uint32_t v, int nearest)
{
	float f = w_f(v);
	double r = nearest? rint((double) f) : floor((double) f);
	int32_t i;

	if (isnan(f) || r >= 2147483648.0 || r < -2147483648.0)
		i = (int32_t) 0x80000000;
	else
		i = (int32_t) r;

	/*  (24 bits, sign extended)  */
	return (uint32_t) ((int32_t) ((uint32_t) i << 8) >> 8);
}


static void wtl3132_reset(struct wtl3132 *w)
{
	int i;

	w->neut = 1;
	w->fpcn = 1;

	/*  The pipeline starts with no-operations:  */
	for (i = 0; i < 4; i++)
		w->slot[i] = ((uint64_t) WF_FSUB << 31) | W_M_CWEN | 0xe0 |
		    0x18;
	w->head = 0;
	w->mode = 0;
}


static void wtl3132_stage1(struct wtl3132 *w, uint64_t code)
{
	uint32_t a_bus = w->f[W_AADD(code)];
	uint32_t b_bus = w->f[W_BADD(code)];

	/*  The bypasses from the C bus to the A and B buses:  */
	if ((w->mode & WMODE_IBA) && !w->c_bus_cwen &&
	    (unsigned) W_AADD(code) == w->c_bus_addr)
		a_bus = w->c_bus_data;
	if ((w->mode & WMODE_IBB) && !w->c_bus_cwen &&
	    (unsigned) W_BADD(code) == w->c_bus_addr)
		b_bus = w->c_bus_data;

	switch (W_IOCT(code)) {
	case 1:	/*  floadrc  */
		w->f[W_DADD(code)] = w->x_port;
		break;
	case 2:	/*  fstore  */
		if ((w->mode & WMODE_OBP) && !w->c_bus_cwen &&
		    (unsigned) W_DADD(code) == w->c_bus_addr)
			w->x_out = w->c_bus_data;
		else
			w->x_out = w->f[W_DADD(code)];
		break;
	case 3:	/*  fload  */
		w->f[W_DADD(code)] = w->x_port;
		if ((w->mode & WMODE_IBP) && W_AADD(code) == W_DADD(code))
			a_bus = w->x_port;
		break;
	}

	if (W_F(code) == WF_MISC)
		switch (W_BADD(code)) {
		case WMF_FCLSR:
			w->sr = 0;
			break;
		case WMF_FSTSR:
			w->x_port = w->sr;
			break;
		case WMF_FMODE:
			w->mode = (W_ABIN(code) << 10) | (W_CADD(code) << 5) |
			    W_AADD(code);
			if (!(w->mode & WMODE_FXO))
				w->sr = 0;
			break;
		}

	/*
	 *  The C bus as an operand (of the multiplier, or of the ALU) is
	 *  what the C bus has now: the result of the instruction 3 before
	 *  this one, or the word that this instruction loads with floadrc
	 *  (which goes to its register over the C bus).  IRIX's microcode
	 *  adds up products with it, and its square root code needs it.
	 */
	w->c_in = W_IOCT(code) == 1? w->x_port : w->c_bus_data;

	w->ma_in = a_bus;
	w->mb_in = W_MBIN(code)? w->c_in : b_bus;

	w->aa_in[0] = a_bus;
	w->ab_in[0] = b_bus;
}


static void wtl3132_stage2(struct wtl3132 *w, uint64_t code)
{
	w->aa_in[1] = (W_F(code) & 4)? w->m_out : w->aa_in[0];

	switch (W_ABIN(code)) {
	case 0:	w->ab_in[1] = w->c_in; break;
	case 1:	w->ab_in[1] = w->ab_in[0]; break;
	case 2:	w->ab_in[1] = w->t2; break;
	case 3:	w->ab_in[1] = w->t1; break;
	case 4:	w->ab_in[1] = w->t3; break;
	case 6:	w->ab_in[1] = w_u(2.0f); break;
	case 7:	w->ab_in[1] = w_u(0.0f); break;
	}

	switch (W_F(code)) {
	case WF_FMNA:
	case WF_FMNS:
		w->m_out = w_u(-(w_f(w->ma_in) * w_f(w->mb_in)));
		break;
	case WF_FMAC:
		w->m_out = w_u(w_f(w->ma_in) * w_f(w->mb_in));
		break;
	}

	if (W_IOCT(code) == 2) {
		w->x_stored = w->x_out;
		w->x_valid = 1;
	}
}


static void wtl3132_stage3(struct wtl3132 *w, uint64_t code)
{
	float aa = w_f(w->aa_in[1]), ab = w_f(w->ab_in[1]);
	float m = w_f(w->m_out), out;

	switch (W_F(code)) {
	case WF_MISC:
		switch (W_BADD(code)) {
		case WMF_FABS:
			w->a_out = w_u(aa < 0.0f? -aa : aa);
			if (w->mode & WMODE_RTN)
				w->cr = w_f(w->a_out) == 0.0f;
			break;
		case WMF_FLOAT:
			if ((w->mode & WMODE_RTN) && W_ENCN(code) == 1)
				w->cr = (w->aa_in[1] & 0xff000000) &&
				    (~w->aa_in[1] & 0xff000000);
			w->a_out = w_u((float) (int32_t) w->aa_in[1]);
			/*  (The GR1's DMA microcode needs this.)  */
			if (W_ENCN(code) == 2)
				w->cr = w_f(w->a_out) < 0.0f;
			break;
		case WMF_FIX:
			if ((w->mode & WMODE_RTN) && W_ENCN(code) == 1)
				w->cr = aa < -4194304.0f || 4194304.0f < aa;
			w->a_out = w_fix(w->aa_in[1], w->mode & WMODE_RTN);
			break;
		case WMF_FLUT:
			w->a_out = w_u(1.0f / aa);
			break;
		}
		return;
	case WF_FSUBR:
		w->a_out = w_u(ab - aa);
		break;
	case WF_FSUB:
		w->a_out = w_u(aa - ab);
		break;
	case WF_FADD:
		w->a_out = w_u(aa + ab);
		break;
	case WF_FMNA:
	case WF_FMAC:
		w->a_out = w_u(m + ab);
		break;
	case WF_FMNS:
		w->a_out = w_u(m - ab);
		break;
	default:
		return;
	}

	out = w_f(w->a_out);
	switch (W_ENCN(code)) {
	case 1:	w->cr = out <= 0.0f;
		w->zr = out == 0.0f;
		break;
	case 2:	w->cr = out < 0.0f;
		w->zr = out == 0.0f;
		break;
	case 3:	w->cr = out == 0.0f;
		w->zr = out == 0.0f;
		break;
	}

	if ((w->mode & WMODE_FXH) || !w->sr)
		w->sr = isinf(out) != 0;
}


static void wtl3132_stage4(struct wtl3132 *w, uint64_t code)
{
	w->c_bus_data = w->a_out;
	w->c_bus_addr = W_CADD(code);
	w->c_bus_cwen = W_CWEN(code);

	switch (W_ADST(code)) {
	case 0:	w->t3 = w->a_out; break;
	case 1:	w->t2 = w->a_out; break;
	case 2:	w->t1 = w->a_out; break;
	}

	w->fpcn = w->cr;
}


/*  One clock: the instruction on the C port enters the pipeline.  */
static void wtl3132_clock(struct wtl3132 *w)
{
	unsigned int i0 = w->head & 3, i1 = (w->head + 3) & 3;
	unsigned int i2 = (w->head + 2) & 3, i3 = (w->head + 1) & 3;

	w->slot[i0] = w->c_port;
	w->x_valid = 0;

	/*  The stages are done oldest first:  */
	if (!(w->slot[i3] & W_CANCEL))
		wtl3132_stage4(w, w->slot[i3]);
	if (!(w->slot[i2] & W_CANCEL))
		wtl3132_stage3(w, w->slot[i2]);
	if (!(w->slot[i1] & W_CANCEL))
		wtl3132_stage2(w, w->slot[i1]);
	if (!(w->slot[i0] & W_CANCEL))
		wtl3132_stage1(w, w->slot[i0]);

	/*  The register file is written after the first stage:  */
	if (!w->c_bus_cwen && !(w->slot[i3] & W_CANCEL))
		w->f[w->c_bus_addr] = w->c_bus_data;

	/*  NEUT- stops the previous instruction's result, but not its
	    I/O:  */
	if (!w->neut)
		w->slot[i1] |= W_CANCEL;

	w->head = i3;
}


/*****************************************************************************/
/*  RE2 raster engine (after MAME's sgi_re2.cpp, with more of the modes)  */


static void re2_reset(struct re2 *re)
{
	re->state = RE_IDLE;
	re->rdy = 1;
	re->drq = 0;
	memset(re->reg, 0, sizeof(re->reg));

	/*  (This value at reset tells an RE2 from an RE1.)  */
	re->reg[RE_DZF] = 0xffffffff;

	/*  Copy is the raster operation until one is loaded:  */
	re->reg[RE_FUNC] = 3;

	re->clip_x0 = re->clip_y0 = 0;
	re->clip_x1 = GR1_XSIZE - 1;
	re->clip_y1 = GR1_YSIZE - 1;
}


/*  The X registers count 5 pixels (one word of video RAM) in steps
    of 8, in 12 bits:  */
static inline int re2_x(uint32_t x)
{
	x &= 0xfff;
	return (x >> 3) * 5 + (x & 7);
}


static inline void re2_increment(struct re2 *re)
{
	re->x += re->dx;
	re->y += re->dy;
	re->z += re->dz;
	re->r += re->dr;
	re->g += re->dg;
	re->b += re->db;
}


/*  The window ID test: is the pixel one of the current window?  */
static inline int re2_wid(const struct re2 *re, uint32_t pixel, int line)
{
	unsigned int wid = pixel >> 28;

	if (!re->reg[RE_ENABWID])
		return 1;
	if (line && !re->reg[RE_ENABLWID])
		return 1;

	/*  2 or 4 window ID bitplanes:  */
	if (re->reg[RE_FBOPTION] & 1) {
		if (re->reg[RE_DEPTHFN] & 8)
			return (wid & 0xe) == (re->reg[RE_CURWID] & 0xe);
		return wid == (re->reg[RE_CURWID] & 0xf);
	}

	return (wid & 3) == (re->reg[RE_CURWID] & 3);
}


static inline int re2_pattern(const struct re2 *re, unsigned int x,
	unsigned int n)
{
	if (!re->reg[RE_ENABPAT])
		return 1;

	return (re->pat >> (31 - ((re->reg[RE_ALIGNPAT]? x : n) & 31))) & 1;
}


/*  Writes the bits of a pixel that the mask selects, with the raster
    operation (which is for the pixel planes only):  */
static inline void re2_put(struct sgi_gr1_data *d, int x, int y,
	uint32_t data, uint32_t mask)
{
	struct re2 *re = &d->re;
	uint32_t *p = &re->vram[y * GR1_XSIZE + x];
	uint32_t old = *p, src = data, result;
	unsigned int func = re->reg[RE_FUNC];

	if (func != 3) {
		uint32_t s = data & 0xffffff, t = old & 0xffffff, r = 0;

		if (func & 1) r |= s & t;
		if (func & 2) r |= s & ~t;
		if (func & 4) r |= ~s & t;
		if (func & 8) r |= ~s & ~t;
		src = (data & 0xff000000) | (r & 0xffffff);
	}

	result = (old & ~mask) | (src & mask);
	if (result != old) {
		*p = result;
		gr1_dirty_mem(d, y);
	}
}


/*  The mask and the overlay and window ID bits of what is drawn:  */
static void re2_aux(const struct re2 *re, uint32_t *aux, uint32_t *mask)
{
	*mask = (re->reg[RE_AUXMASK] << 24) | re->reg[RE_PIXMASK];
	*aux = re->nopup?
	    (re->reg[RE_WIDDATA] << 28) | (re->reg[RE_UAUXDATA] << 24) :
	    (re->reg[RE_WIDDATA] << 28) | ((re->reg[RE_UAUXDATA] & 3) << 26) |
	    (re->pupdata << 24);
}


/*
 *  A pixel's 24 bits, by the pixel type.  Double buffered pixels have the
 *  color twice, once for each buffer (the pixel mask then selects the
 *  buffer that is written):
 *
 *	1	RGB with 4 bits of each component, in both halves of the
 *		3 bytes (IRIX's GL: RGB mode with double buffer)
 *	2	a 12-bit color index, in bits 0-11 and 12-23 (IRIX's GL:
 *		color map mode with double buffer)
 *
 *  (Type 3 is taken to be as type 1.)
 */
static inline uint32_t re2_pixel(const struct re2 *re, uint32_t c)
{
	switch (re->reg[RE_PIXTYPE]) {
	case 2:	c &= 0xfff;
		return c | (c << 12);
	case 1:
	case 3:	return (c & 0xf0f0f0) | ((c >> 4) & 0x0f0f0f);
	}

	return c & 0xffffff;
}

/*
 *  The color of a drawn pixel.  With 4 bits for a component, the raster
 *  engine can dither: the 4 bits that are lost choose, with the pixel's
 *  place in a 4x4 matrix, between this level and the next one.  (The real
 *  matrix is not known; this is the usual ordered one.)
 */
static inline uint32_t re2_color_at(const struct re2 *re, int x, int y)
{
	static const uint8_t dither[4][4] = {
		{  0,  8,  2, 10 },
		{ 12,  4, 14,  6 },
		{  3, 11,  1,  9 },
		{ 15,  7, 13,  5 } };
	uint32_t c[3], t;
	int i;

	/*  A 12-bit color index is in the red register, which has 12
	    bits before its fraction (the green register has what the last
	    RGB color left there):  */
	if (re->reg[RE_PIXTYPE] == 2)
		return re2_pixel(re, (re->r >> 11) & 0xfff);

	c[0] = (re->r >> 11) & 0xff;
	c[1] = (re->g >> 11) & 0xff;
	c[2] = (re->b >> 11) & 0xff;

	if ((re->reg[RE_PIXTYPE] & 1) && re->reg[RE_ENABDITH]) {
		t = dither[y & 3][x & 3];
		for (i = 0; i < 3; i++) {
			uint32_t level = c[i] >> 4;
			if ((c[i] & 15) > t && level < 15)
				level ++;
			c[i] = level << 4;
		}
	}

	return re2_pixel(re, c[0] | (c[1] << 8) | (c[2] << 16));
}

static inline uint32_t re2_color(const struct re2 *re)
{
	return re2_color_at(re, 0, 0);
}


/*
 *  The Z buffer's test of a pixel that is drawn into the frame buffer.
 *  This is how IRIX's GL uses it (there is no description of it):
 *
 *	o)  Bit 3 of the depth function register enables the test; bits
 *	    0-2 are the function, with the GL's numbers (1 less, 2 equal,
 *	    4 greater, and their sums).
 *
 *	o)  The window ID then has 3 bits, and the lowest of the 4 window
 *	    ID bitplanes tells that a pixel's Z is cleared.  The GL clears
 *	    the Z buffer of a window by setting that bit, and each pixel
 *	    that it draws clears it.  A pixel with the bit set passes any
 *	    test.
 *
 *	o)  Bit 8 of the aux mask enables the write of the Z value.
 *
 *  Returns 1 if the pixel is to be drawn.
 */
static inline int re2_depth(struct re2 *re, int x, int y)
{
	uint32_t *zp, z;
	int32_t zo, zn;
	unsigned int fn = re->reg[RE_DEPTHFN];
	int pass;

	if (!(fn & 8) || !(re->reg[RE_ZBOPTION] & 1) ||
	    re->reg[RE_RWMODE] != RE_RWMODE_FB)
		return 1;

	zp = &re->zram[y * GR1_XSIZE + x];

	/*  (Z values are 24 bits with a sign; the GL's default range is
	    all of it.)  */
	z = (re->z >> 14) & 0xffffff;
	zo = (int32_t) (*zp << 8) >> 8;
	zn = (int32_t) (z << 8) >> 8;

	if (re->vram[y * GR1_XSIZE + x] & 0x10000000)
		pass = 1;
	else
		pass = (zn < zo && (fn & 1)) || (zn == zo && (fn & 2)) ||
		    (zn > zo && (fn & 4));

	if (pass && (re->reg[RE_AUXMASK] & 0x100))
		*zp = z;

	return pass;
}


/*  A span or a line: one pixel a step, along dx and dy.  */
static void re2_draw_span(struct sgi_gr1_data *d, int line)
{
	struct re2 *re = &d->re;
	uint32_t aux, mask;
	unsigned int n;

	re2_aux(re, &aux, &mask);

	for (n = 0; n < re->numpix; n++) {
		int x = re->x >> 14, y = re->y >> 14;
		int draw = x >= re->clip_x0 && x <= re->clip_x1 &&
		    y >= re->clip_y0 && y <= re->clip_y1;

		/*  A line's stipple: 16 bits, each for a number of pixels
		    (X's text is lines of the characters' rows).  */
		if (draw && line && re->reg[RE_ENABSTIP]) {
			unsigned int rep = re->reg[RE_REPSTIP];
			if (rep == 0)
				rep = 1;
			draw = (re->reg[RE_STIP] >> ((n / rep) & 15)) & 1;
		}

		if (draw && re2_pattern(re, x, n) &&
		    re2_wid(re, re->vram[y * GR1_XSIZE + x], line) &&
		    re2_depth(re, x, y))
			re2_put(d, x, y, aux | re2_color_at(re, x, y), mask);

		re2_increment(re);
	}
}


/*
 *  A flat span: numpix pixels to the right, in one color.  With 1M video
 *  RAMs, the "block write" form of it writes the group of 4 lines that the
 *  line is in (lines 4n to 4n+3) at once: IRIX's microcode fills a
 *  rectangle with single spans for 3 lines at its bottom and at its top,
 *  and with block writes at every 4th line between them.
 */
static void re2_draw_flat_span(struct sgi_gr1_data *d, int block)
{
	struct re2 *re = &d->re;
	uint32_t aux, mask, color = re2_color(re);
	int x0 = re->x >> 14, y0 = re->y >> 14, y1 = y0, y;
	int dither = (re->reg[RE_PIXTYPE] & 1) && re->reg[RE_ENABDITH];
	unsigned int i;

	re2_aux(re, &aux, &mask);

	if (block && (d->dr[4] & DR4_MEGOPT)) {
		y0 &= ~3;
		y1 = y0 + 3;
	}

	for (y = y0; y <= y1; y++) {
		if (y < re->clip_y0 || y > re->clip_y1)
			continue;

		for (i = 0; i < re->numpix; i++) {
			int x = x0 + i;

			if (x >= re->clip_x0 && x <= re->clip_x1 &&
			    re2_pattern(re, x, i) &&
			    re2_wid(re, re->vram[y * GR1_XSIZE + x], 0) &&
			    (block || re2_depth(re, x, y)))
				re2_put(d, x, y, aux | (dither?
				    re2_color_at(re, x, y) : color), mask);
		}
	}
}


/*  Reading pixels: the next one goes into the data register.  */
static void re2_read_buffer(struct sgi_gr1_data *d)
{
	struct re2 *re = &d->re;

	if (re->numpix > 0) {
		int x = re->x >> 14, y = re->y >> 14;
		uint32_t pixel = 0, z = 0;

		if (x >= 0 && x < GR1_XSIZE && y >= 0 && y < GR1_YSIZE) {
			pixel = re->vram[y * GR1_XSIZE + x];
			z = re->zram[y * GR1_XSIZE + x];
		}

		switch (re->reg[RE_RWMODE]) {
		case RE_RWMODE_FB:
			pixel &= 0xffffff;
			/*  One of the two buffers:  */
			if (re->reg[RE_PIXTYPE] == 2)
				pixel = (re->reg[RE_READBUF]? pixel >> 12 :
				    pixel) & 0xfff;
			break;
		case RE_RWMODE_PUP:
			pixel = (pixel >> 24) & 3;
			break;
		case RE_RWMODE_UAUX:
			pixel = (pixel >> 24) & 0xf;
			break;
		case RE_RWMODE_WID:
			pixel >>= 28;
			break;
		case RE_RWMODE_ZB:
		case RE_RWMODE_ZB_P:
			pixel = z;
			break;
		}

		re->reg[RE_RWDATA] = pixel;
		re2_increment(re);
		re->numpix --;
		re->state = RE_DMA_R;
	} else
		re->state = RE_IDLE;

	re->drq = re->state == RE_DMA_R;
}


/*  Writing pixels: each word in the data register has 1, 2 or 4.  */
static void re2_write_buffer(struct sgi_gr1_data *d)
{
	struct re2 *re = &d->re;
	unsigned int i, mode = re->reg[RE_UPACMODE];

	if (re->state == RE_DMA_W) {
		i = re->first_pix;
		re->first_pix = 0;
		for (; i <= mode && re->numpix > 0; i++) {
			int x = re->x >> 14, y = re->y >> 14;
			uint32_t data = re->reg[RE_RWDATA];
			uint32_t auxmask = re->reg[RE_AUXMASK];

			switch (mode) {
			case 1:	data = (data >> (16 * (1 - i))) & 0xffff;
				break;
			case 3:	data = (data >> (8 * (3 - i))) & 0xff;
				break;
			}

			if (x >= re->clip_x0 && x <= re->clip_x1 &&
			    y >= re->clip_y0 && y <= re->clip_y1 &&
			    re2_wid(re, re->vram[y * GR1_XSIZE + x], 0))
				switch (re->reg[RE_RWMODE]) {
				case RE_RWMODE_FB:
					re2_put(d, x, y, re2_pixel(re, data),
					    re->reg[RE_PIXMASK]);
					break;
				case RE_RWMODE_FB_P:
					re2_put(d, x, y, data,
					    (auxmask << 24) |
					    re->reg[RE_PIXMASK]);
					break;
				case RE_RWMODE_PUP:
					re2_put(d, x, y, (data & 3) << 24,
					    (auxmask & 3) << 24);
					break;
				case RE_RWMODE_UAUX:
					re2_put(d, x, y, data << 24, (auxmask &
					    (re->nopup? 0xf : 0xc)) << 24);
					break;
				case RE_RWMODE_WID:
					re2_put(d, x, y, data << 28,
					    (auxmask & 0xf0) << 24);
					break;
				case RE_RWMODE_ZB:
				case RE_RWMODE_ZB_P:
					re->zram[y * GR1_XSIZE + x] = data;
					break;
				}

			re2_increment(re);
			re->numpix --;
		}
	}

	else {
		/*  The half-word (or byte) address register tells where in
		    the first word the first pixel is: rows of a packed
		    image need not start on a word.  */
		if (mode == 1)
			re->first_pix = (re->reg[RE_HADDR] >> 1) & 1;
		else if (mode == 3)
			re->first_pix = re->reg[RE_HADDR] & 3;
		else
			re->first_pix = 0;
	}

	re->state = re->numpix > 0? RE_DMA_W : RE_IDLE;
	re->drq = re->state == RE_DMA_W;
}


/*  The instruction register was written: do the command.  */
static void re2_execute(struct sgi_gr1_data *d)
{
	struct re2 *re = &d->re;
	uint32_t *reg = re->reg;

	re->nopup = reg[RE_NOPUP];
	re->pupdata = reg[RE_PUPDATA];
	re->pat = (reg[RE_PATH] << 16) | reg[RE_PATL];
	re->dz = ((int64_t) ((uint64_t) reg[RE_DZI] << 40) >> 26) |
	    reg[RE_DZF];
	re->dr = (int32_t) (reg[RE_DR] << 8) >> 8;
	re->dg = (int32_t) (reg[RE_DG] << 12) >> 12;
	re->db = (int32_t) (reg[RE_DB] << 12) >> 12;
	re->z = (int64_t) ((uint64_t) reg[RE_Z] << 40) >> 26;
	re->r = reg[RE_R];
	re->g = reg[RE_G];
	re->b = reg[RE_B];
	re->dx = (int16_t) reg[RE_DX];
	re->dy = (int16_t) reg[RE_DY];
	re->numpix = reg[RE_NUMPIX];
	re->x = re2_x(reg[RE_X]) << 14;
	re->y = reg[RE_Y] << 14;
	re->ir = reg[RE_IR];

	debugmsg(d->subsys, "re2", VERBOSITY_DEBUG, "ir %i: x %i y %i "
	    "numpix %i dx 0x%x dy 0x%x color 0x%06x rwmode %i upac %i "
	    "pixmask 0x%06x auxmask 0x%03x func %i xyfrac %x haddr %x "
	    "pat %08x/%i/%i stip %04x/%i/%i/%i wid %i/%x/%x aux %x/%x "
	    "pixtype %i rgb %i dith %i readbuf %i fbopt %i depthfn %x "
	    "zbopt %x z %06x dz %06x.%04x",
	    re->ir, re->x >> 14,
	    re->y >> 14, re->numpix, re->dx, re->dy, re2_color(re),
	    reg[RE_RWMODE], reg[RE_UPACMODE], reg[RE_PIXMASK],
	    reg[RE_AUXMASK], reg[RE_FUNC], reg[RE_XYFRAC], reg[RE_HADDR],
	    re->pat, reg[RE_ENABPAT], reg[RE_ALIGNPAT], reg[RE_STIP],
	    reg[RE_ENABSTIP], reg[RE_REPSTIP], reg[RE_STIPCOUNT],
	    reg[RE_ENABWID], reg[RE_CURWID],
	    reg[RE_WIDDATA], reg[RE_UAUXDATA], reg[RE_PUPDATA],
	    reg[RE_PIXTYPE], reg[RE_ENABRGB], reg[RE_ENABDITH],
	    reg[RE_READBUF],
	    reg[RE_FBOPTION], reg[RE_DEPTHFN], reg[RE_ZBOPTION], reg[RE_Z],
	    reg[RE_DZI], reg[RE_DZF]);

	switch (re->ir) {
	case RE_IR_SHADED:
		/*  A span is on one line (the Y step register has what
		    the last line left in it: the GL's shaded polygons
		    come with any value there).  */
		re->dy = 0;
		re2_draw_span(d, 0);
		break;
	case RE_IR_FLAT:
		re2_draw_flat_span(d, 0);
		break;
	case RE_IR_FLAT4:
		re2_draw_flat_span(d, 1);
		break;
	case RE_IR_TOPLINE:
		re2_draw_span(d, 1);
		break;
	case RE_IR_BOTLINE:
		/*  (The other half of an antialiased line.)  */
		break;
	case RE_IR_READBUF:
		re2_read_buffer(d);
		break;
	case RE_IR_WRITEBUF:
		re2_write_buffer(d);
		break;
	}
}


static uint32_t re2_reg_read(struct sgi_gr1_data *d, int nr)
{
	struct re2 *re = &d->re;
	uint32_t data = re_regmask[nr];

	switch (nr) {
	case RE_RWDATA:
		if (re->state == RE_DMA_R) {
			data = re->reg[RE_RWDATA];
			re2_read_buffer(d);
		}
		break;
	case RE_DZI:
	case RE_DZF:
	case RE_STIP:
	case RE_STIPCOUNT:
		data = re->reg[nr];
		break;
	}

	if (nr != RE_RWDATA)
		debugmsg(d->subsys, "re2", VERBOSITY_DEBUG,
		    "read of register 0x%02x: 0x%x", nr, data);

	return data;
}


static void re2_reg_write(struct sgi_gr1_data *d, int nr, uint32_t data)
{
	struct re2 *re = &d->re;

	if (!re_regmask[nr]) {
		debugmsg(d->subsys, "re2", VERBOSITY_DEBUG,
		    "write to register 0x%02x: 0x%x", nr, data);
		return;
	}

	re->reg[nr] = data & re_regmask[nr];

	if (nr >= RE_DZI && nr <= RE_DZF)
		debugmsg(d->subsys, "re2", VERBOSITY_DEBUG,
		    "register 0x%02x: 0x%x", nr, data);

	switch (nr) {
	case RE_RGB:
		re->reg[RE_B] = (data & 0x000000ff) << 11;
		re->reg[RE_G] = (data & 0x0000ff00) << 3;
		re->reg[RE_R] = (data & 0x0fff0000) >> 5;
		break;
	case RE_YX:
		re->reg[RE_X] = data & 0x00000fff;
		re->reg[RE_Y] = (data & 0x007ff000) >> 12;
		break;
	case RE_IR:
		if (re->state == RE_IDLE)
			re2_execute(d);
		break;
	case RE_RWDATA:
		if (re->state == RE_DMA_W)
			re2_write_buffer(d);
		break;
	case RE_YMIN:
	case RE_YMAX:
	case RE_XMIN:
	case RE_XMAX:
		re->clip_x0 = re2_x(re->reg[RE_XMIN]);
		re->clip_x1 = re2_x(re->reg[RE_XMAX]);
		re->clip_y0 = re->reg[RE_YMIN];
		re->clip_y1 = re->reg[RE_YMAX];
		if (re->clip_x1 >= GR1_XSIZE)
			re->clip_x1 = GR1_XSIZE - 1;
		if (re->clip_y1 >= GR1_YSIZE)
			re->clip_y1 = GR1_YSIZE - 1;
		break;
	}
}


/*****************************************************************************/
/*  The FIFO between the host and the HQ1  */


static void gr1_fifo_update(struct sgi_gr1_data *d)
{
	int assert;

	/*  Display register 3 has "empty" and "half full", both active
	    low:  */
	d->dr[3] |= DR3_FIFOEMPTY | DR3_FIFOFULL;
	if (d->fifo_len == 0)
		d->dr[3] &= ~DR3_FIFOEMPTY;
	if (d->fifo_len > GR1_FIFO_SIZE / 2)
		d->dr[3] &= ~DR3_FIFOFULL;

	assert = d->fifo_len > GR1_FIFO_SIZE / 2;
	if (assert && !d->fifo_asserted) {
		debugmsg(d->subsys, "", VERBOSITY_DEBUG, "FIFO half full: "
		    "GE state %i pc 0x%04x source %i destination %i reptr "
		    "0x%02x, RE rdy %i drq %i", d->ge.state, d->ge.pc,
		    d->ge.source, d->ge.destination, d->ge.reptr, d->re.rdy,
		    d->re.drq);
		INTERRUPT_ASSERT(d->irq_fifo);
	}
	else if (!assert && d->fifo_asserted)
		INTERRUPT_DEASSERT(d->irq_fifo);
	d->fifo_asserted = assert;
}


static uint64_t gr1_fifo_get(struct sgi_gr1_data *d)
{
	uint64_t data = d->fifo[d->fifo_head];

	d->fifo_head = (d->fifo_head + 1) % GR1_FIFO_SIZE;
	d->fifo_len --;
	gr1_fifo_update(d);

	return data;
}


/*****************************************************************************/
/*  HQ1 sequencer (after MAME's sgi_ge5.cpp)  */


static void ge5_set_int(struct sgi_gr1_data *d, int state)
{
	if (state == d->ge.int_state)
		return;

	d->ge.int_state = state;
	if (state)
		INTERRUPT_ASSERT(d->irq_ge);
	else
		INTERRUPT_DEASSERT(d->irq_ge);
}


static void ge5_reset(struct sgi_gr1_data *d)
{
	struct ge5 *ge = &d->ge;

	ge->pc = 0;
	ge->sp = 0;
	ge->reptr = 0;
	ge->memptr = 0;
	ge->memptr_temp = 0;
	ge->state = GE_STALL;
	ge5_set_int(d, 0);

	wtl3132_reset(&ge->fpu_chip);
}


static void ge5_decode(struct ge5 *ge)
{
	uint64_t primary = ge->code[ge->pc & (GE_CODE_WORDS - 1)];

	ge->source = (primary >> 38) & 3;
	ge->inc_reptr = (primary >> 37) & 1;
	ge->secondary = (primary >> 36) & 1;
	ge->inc_memptr = (primary >> 35) & 1;
	ge->destination = (primary >> 33) & 3;
	ge->control = (primary >> 29) & 0xf;

	/*  The floating point instruction:  */
	ge->fpu = ((primary & 0x1ffff800ULL) << 5) |
	    ((primary & 0x000007ffULL) << 2) | (2ULL << W_S_ENCN);
	if (ge->cwen)
		ge->fpu |= W_M_CWEN;

	if (ge->secondary) {
		uint64_t secondary =
		    ge->code[(ge->pc + 1) & (GE_CODE_WORDS - 1)];

		ge->operation = (secondary >> 32) & 0xfe;
		ge->immediate = (secondary >> 19) & 0x3fff;
	}
}


static void ge5_secondary(struct sgi_gr1_data *d)
{
	struct ge5 *ge = &d->ge;

	switch (ge->operation) {
	case 0x3c:	/*  store a register: it is on the bus, not what
			    the instruction's source has  */
		switch (ge->immediate) {
		case 0:	ge->bus = ge->pcsave;
			break;
		case 1:	ge->bus = ge->memptr;
			break;
		case 2:	ge->bus = ge->reptr;
			break;
		}
		ge->bus_driven = 1;
		break;
	case 0x8c:	/*  load reptr  */
		ge->reptr = ge->bus & 0x3f;
		break;
	case 0x90:	/*  load memptr, set reptr  */
		ge->memptr = ge->bus & 0x7fff;
		ge->reptr = ge->immediate & 0x3f;
		break;
	case 0x9c:	/*  set reptr  */
		ge->reptr = ge->immediate & 0x3f;
		break;
	case 0xb0:	/*  load memptr  */
		ge->memptr = ge->bus & 0x7fff;
		break;
	case 0xb4:	/*  set memptr  */
		ge->memptr = ge->immediate & 0x7fff;
		break;
	case 0xb6:	/*  set memptr, set a finish flag  */
		ge->memptr = ge->immediate & 0x7fff;
		ge->finish[ge->immediate & 1] = 1;
		break;
	case 0xb8:	/*  set memptr for this instruction only  */
		ge->memptr_temp = ge->memptr | 0x8000;
		ge->memptr = ge->immediate & 0x7fff;
		break;
	case 0xbc:
		break;
	case 0xfc:	/*  DMA ready, or interrupt the host  */
		if (ge->immediate != 0)
			ge5_set_int(d, 1);
		else
			debugmsg(d->subsys, "ge5", VERBOSITY_DEBUG,
			    "DMA ready");
		break;
	case 0xfe:	/*  reset DMA, or load the DMA count  */
		if (ge->immediate != 0)
			ge->dma_count = ge->bus;
		else
			d->dma_out_valid = 0;
		debugmsg(d->subsys, "ge5", VERBOSITY_DEBUG,
		    ge->immediate? "DMA count %i" : "DMA reset",
		    ge->dma_count);
		break;
	default:
		debugmsg(d->subsys, "ge5", VERBOSITY_WARNING,
		    "unknown secondary operation 0x%02x at 0x%04x",
		    ge->operation, ge->pc);
	}
}


#define	GE_PUSH(ge)	do { (ge)->stack[(ge)->sp] = (ge)->pc; \
			     (ge)->sp = ((ge)->sp + 1) & 7; } while (0)

/*
 *  Runs microcode, until it waits for the host (for a word in the FIFO
 *  or to be started again), or for at most max_instrs instructions.
 */
static void ge5_run(struct sgi_gr1_data *d, int max_instrs)
{
	struct ge5 *ge = &d->ge;
	struct re2 *re = &d->re;
	struct wtl3132 *fpu = &ge->fpu_chip;

	/*  (The board does nothing while its reset line is asserted.)  */
	if (d->reset)
		return;

	while (max_instrs > 0) {
		switch (ge->state) {

		case GE_STALL:
			return;

		case GE_DECODE:
			/*  A conditional branch or call tests the word
			    that the instruction before it had on the bus
			    (IRIX's microcode reads a word from the FIFO or
			    from the raster engine, and branches in the next
			    instruction, which reads something else).  */
			ge->cond_bus = ge->bus;
			ge->bus_driven = 0;
			ge5_decode(ge);
			debugmsg(d->ge_subsys, "", VERBOSITY_DEBUG,
			    "pc 0x%04x: %010llx src %u dst %u ctl 0x%x%s "
			    "op 0x%02x imm 0x%04x, bus 0x%llx, fifo %i",
			    ge->pc, (unsigned long long)
			    ge->code[ge->pc & (GE_CODE_WORDS - 1)],
			    ge->source, ge->destination, ge->control,
			    ge->secondary? " (2)" : "", ge->operation,
			    ge->immediate, (unsigned long long) ge->cond_bus,
			    d->fifo_len);
			if (ge->secondary)
				ge5_secondary(d);
			if (ge->inc_memptr)
				ge->memptr = (ge->memptr + 1) & 0x7fff;
			if (ge->inc_reptr)
				ge->reptr = (ge->reptr + 1) & 0x3f;
			ge->pc += ge->secondary? 2 : 1;
			ge->state = GE_READ;
			/*  Fall through.  */

		case GE_READ:
			if (ge->bus_driven) {
				ge->state = GE_CONTROL;
				goto control;
			}

			switch (ge->source) {
			case 0:	/*  the raster engine  */
				/*
				 *  (The raster engine has its data at once
				 *  here, so there is no wait for it.  The
				 *  microcode also reads the data register
				 *  when no read is going on: its context
				 *  save does, when the process was stopped
				 *  while it wrote pixels.)
				 */
				ge->bus = re2_reg_read(d, ge->reptr);
				break;
			case 1:	/*  the FIFO  */
				if (d->fifo_len == 0)
					return;
				ge->bus = gr1_fifo_get(d);

				/*
				 *  The kernel's context switch token can
				 *  come where the microcode reads data (the
				 *  process that sent a command was stopped
				 *  in the middle of it).  The HQ1 then goes
				 *  to that token's code, with the address
				 *  of this instruction in a register:  the
				 *  code keeps it with the context, and goes
				 *  back to it when the context comes back.
				 *  A fetch is also done again then.
				 */
				if ((ge->bus >> 32) == GE_TOKEN_CTX) {
					ge->pcsave = ge->pc -
					    (ge->secondary? 2 : 1);
					if (ge->control != 0x8) {
						ge->pc = GE_TOKEN_CTX * 2;
						ge->state = GE_DECODE;
						max_instrs --;
						continue;
					}
				}

				break;
			case 2:	/*  data RAM  */
				ge->bus = ge->data[ge->memptr &
				    (GE_DATA_WORDS - 1)];
				break;
			case 3:	/*  the FPU: this instruction is a store,
				    whose word is on the bus two instructions
				    later.  The bus has the word of the
				    store two instructions ago; if that was
				    none, the bus keeps what it had (IRIX's
				    microcode tests a word of the raster
				    engine that way, to tell an RE2 from
				    an RE1).  */
				ge->fpu |= 2ULL << W_S_IOCT;
				if (fpu->x_valid)
					ge->bus = fpu->x_stored;
				break;
			}
			ge->state = GE_CONTROL;
			/*  Fall through.  */

		control:
		case GE_CONTROL:
			/*  A DMA cycle whose destination is the bus gives
			    a word to the host (other DMA cycles are only
			    counted loops, or take words from the FIFO).
			    It waits while the host has not taken the word
			    before.  */
			if (ge->control == 0xf && ge->destination == 1) {
				debugmsg(d->subsys, "ge5", VERBOSITY_DEBUG,
				    "DMA cycle at 0x%04x: source %i, "
				    "destination %i, bus 0x%08x, count %i%s",
				    ge->pc, ge->source, ge->destination,
				    (int) ge->bus, ge->dma_count,
				    d->dma_out_valid? " (waits)" : "");
				if (d->dma_out_valid)
					return;
				d->dma_out_word = ge->bus;
				d->dma_out_valid = 1;
			}

			ge->state = GE_WRITE;

			switch (ge->control) {
			case 0x0:	/*  next instruction  */
				break;
			case 0x1:	/*  branch  */
				ge->pc = ge->immediate;
				break;
			case 0x2:	/*  branch, FPU less than  */
				if (ge->fpu_c_latch)
					ge->pc = ge->immediate;
				break;
			case 0x3:	/*  branch, FPU greater or equal  */
				if (!ge->fpu_c_latch)
					ge->pc = ge->immediate;
				break;
			case 0x4:	/*  call  */
				GE_PUSH(ge);
				ge->pc = ge->immediate;
				break;
			case 0x5:	/*  call, FPU less than  */
				if (ge->fpu_c_latch) {
					GE_PUSH(ge);
					ge->pc = ge->immediate;
				}
				break;
			case 0x6:	/*  call, FPU greater or equal  */
				if (!ge->fpu_c_latch) {
					GE_PUSH(ge);
					ge->pc = ge->immediate;
				}
				break;
			case 0x7:	/*  return  */
				ge->sp = (ge->sp + 7) & 7;
				ge->pc = ge->stack[ge->sp];
				break;
			case 0x8:	/*  fetch: go to the token's code  */
				ge->pc = (ge->bus >> 31) & 0x1fe;
				debugmsg(d->subsys, "ge5", VERBOSITY_DEBUG,
				    "token 0x%02x", (int) (ge->bus >> 32));
				/*  The previous instruction's result is
				    not written:  */
				fpu->neut = 0;
				break;
			case 0x9:	/*  branch indirect (like the tests, to
					    what the instruction before had
					    on the bus)  */
				ge->pc = ge->cond_bus;
				break;
			case 0xa:	/*  branch, bus less than  */
				if (ge->cond_bus & 0x80000000ULL)
					ge->pc = ge->immediate;
				break;
			case 0xb:	/*  branch, bus greater or equal  */
				if (!(ge->cond_bus & 0x80000000ULL))
					ge->pc = ge->immediate;
				break;
			case 0xc:	/*  stall  */
				ge->state = GE_STALL;
				return;
			case 0xd:	/*  call, bus less than  */
				if (ge->cond_bus & 0x80000000ULL) {
					GE_PUSH(ge);
					ge->pc = ge->immediate;
				}
				break;
			case 0xe:	/*  call, bus greater or equal  */
				if (!(ge->cond_bus & 0x80000000ULL)) {
					GE_PUSH(ge);
					ge->pc = ge->immediate;
				}
				break;
			case 0xf:	/*  DMA cycle: again, count times  */
				if (--ge->dma_count)
					ge->pc -= ge->secondary? 2 : 1;
				break;
			}
			/*  Fall through.  */

		case GE_WRITE:
			switch (ge->destination) {
			case 0:	/*  the raster engine  */
				if (ge->reptr == 0x20 && !re->rdy && !re->drq)
					return;
				if (ge->reptr > 0x20 && !re->rdy)
					return;
				re2_reg_write(d, ge->reptr, ge->bus);
				break;
			case 1:	/*  only the bus  */
				break;
			case 2:	/*  data RAM  */
				ge->data[ge->memptr & (GE_DATA_WORDS - 1)] =
				    ge->bus;
				break;
			case 3:	/*  the FPU  */
				fpu->x_port = ge->bus;
				ge->fpu |= 3ULL << W_S_IOCT;
				break;
			}
			ge->state = GE_COMPLETE;
			/*  Fall through.  */

		case GE_COMPLETE:
			ge->state = GE_DECODE;

			if (ge->memptr_temp & 0x8000) {
				ge->memptr = ge->memptr_temp & 0x7fff;
				ge->memptr_temp = 0;
			}

			ge->fpu_c_latch = fpu->fpcn;

			fpu->c_port = ge->fpu;
			wtl3132_clock(fpu);
			fpu->neut = 1;

			max_instrs --;
			break;
		}
	}
}


/*****************************************************************************/
/*  The host's DMA channel  */


/*
 *  dev_sgi_gr1_dma_write():
 *
 *  A word from the host's DMA channel: it goes into the FIFO, as data.
 *  Returns 0 if the FIFO has no room now.
 */
int dev_sgi_gr1_dma_write(struct sgi_gr1_data *d, uint32_t word)
{
	if (d->fifo_len >= GR1_FIFO_SIZE - 16) {
		ge5_run(d, 100000);
		if (d->fifo_len >= GR1_FIFO_SIZE - 16)
			return 0;
	}

	d->fifo[(d->fifo_head + d->fifo_len) % GR1_FIFO_SIZE] = word;
	d->fifo_len ++;
	gr1_fifo_update(d);
	ge5_run(d, 100000);
	return 1;
}


/*
 *  dev_sgi_gr1_dma_read():
 *
 *  The host's DMA channel wants a word.  Returns 0 if the microcode has
 *  none yet (it gives one with each of its DMA cycles).
 */
int dev_sgi_gr1_dma_read(struct sgi_gr1_data *d, uint32_t *word)
{
	if (!d->dma_out_valid)
		ge5_run(d, 100000);

	if (!d->dma_out_valid)
		return 0;

	*word = d->dma_out_word;
	d->dma_out_valid = 0;
	ge5_run(d, 100000);
	return 1;
}


/*****************************************************************************/
/*  The display  */


/*
 *  Redraws screen lines y0 to y1 from the bitplanes: each pixel's window
 *  ID selects a display mode in the XMAP2, which gives a color, and the
 *  DACs' gamma ramps (or their overlay colors, for the cursor) give what
 *  is shown.
 */
static void gr1_redraw(struct sgi_gr1_data *d, int y0, int y1)
{
	const struct xmap2 *xm = &d->xmap[0];
	const uint8_t (*map)[3] = &xm->color[(d->dr[4] & DR4_MS)? 4096 : 0];
	int aux_mask = xm->wid_aux? 3 : 15;
	int x, y, cx0 = GR1_XSIZE, cx1 = -1, i;

	if (d->fb == NULL)
		return;

	if (d->cursor.reg[BT431_CMD] & BT431_CMD_BITMAP) {
		bt431_bitmap_origin(&d->cursor, &x, &y);
		cx0 = x;
		cx1 = x + 63;
	}

	for (y = y0; y <= y1; y++) {
		const uint32_t *row =
		    &d->re.vram[(GR1_YSIZE - 1 - y) * GR1_XSIZE];
		unsigned char *out = d->fb->framebuffer + y * GR1_XSIZE * 3;
		int cursor_line = y >= d->cursor_y0 && y <= d->cursor_y1;

		if (!(d->dr[2] & DR2_SCREENON)) {
			memset(out, 0, GR1_XSIZE * 3);
			continue;
		}

		for (x = 0; x < GR1_XSIZE; x++) {
			uint32_t data = row[x];
			unsigned int mode = xm->mode[data >> 28];
			const uint8_t *c;
			uint8_t rgb[3];
			int cursor = 0;

			if (((data >> 20) & mode & XMAP_MODE_OE) ||
			    ((mode & XMAP_MODE_UE) && !(data & 0xffffff)))
				c = xm->overlay[(data >> 24) & aux_mask];
			else switch (mode & XMAP_MODE_DM) {
			case 0:	/*  8 bits, color index  */
				c = map[(mode & XMAP_MODE_ME?
				    (mode & XMAP_MODE_MC) >> 2 : 0) |
				    (data & 0xff)];
				break;
			case 1:	/*  4 bits, double buffered  */
				c = map[(mode & XMAP_MODE_ME?
				    (mode & XMAP_MODE_MC) >> 2 : 0) |
				    ((mode & XMAP_MODE_BS? data >> 4 : data)
				    & 0xf)];
				break;
			case 2:	/*  12 bits, double buffered  */
				i = (mode & XMAP_MODE_BS? data >> 12 : data)
				    & 0xfff;
				if (mode & XMAP_MODE_ME)
					i = ((mode & XMAP_MODE_MC) >> 2) |
					    (i & 0xff);
				c = map[i];
				break;
			case 5:	/*  12 bits RGB, double buffered  */
				if (mode & XMAP_MODE_BS) {
					rgb[0] = (data & 0xf0) |
					    ((data >> 4) & 0x0f);
					rgb[1] = ((data >> 8) & 0xf0) |
					    ((data >> 12) & 0x0f);
					rgb[2] = ((data >> 16) & 0xf0) |
					    ((data >> 20) & 0x0f);
				} else {
					rgb[0] = ((data << 4) & 0xf0) |
					    (data & 0x0f);
					rgb[1] = ((data >> 4) & 0xf0) |
					    ((data >> 8) & 0x0f);
					rgb[2] = ((data >> 12) & 0xf0) |
					    ((data >> 16) & 0x0f);
				}
				c = rgb;
				break;
			default:	/*  24 bits RGB  */
				rgb[0] = data;
				rgb[1] = data >> 8;
				rgb[2] = data >> 16;
				c = rgb;
			}

			if (cursor_line && x >= cx0 && x <= cx1)
				cursor = bt431_pixel(&d->cursor, x, y);

			*out++ = bt457_lookup(&d->dac[0], c[0], cursor);
			*out++ = bt457_lookup(&d->dac[1], c[1], cursor);
			*out++ = bt457_lookup(&d->dac[2], c[2], cursor);
		}
	}

	/*  Tell the framebuffer what to show again:  */
	if (d->fb->update_x1 == -1 || d->fb->update_x1 > 0)
		d->fb->update_x1 = 0;
	if (d->fb->update_x2 == -1 || d->fb->update_x2 < GR1_XSIZE - 1)
		d->fb->update_x2 = GR1_XSIZE - 1;
	if (d->fb->update_y1 == -1 || d->fb->update_y1 > y0)
		d->fb->update_y1 = y0;
	if (d->fb->update_y2 == -1 || d->fb->update_y2 < y1)
		d->fb->update_y2 = y1;
}


/*
 *  dev_sgi_gr1_tick():
 *
 *  Called by the board's tick.  Returns 1 when a vertical retrace starts
 *  (60 a second of the host's time, while the video clock is on).
 */
int dev_sgi_gr1_tick(struct cpu *cpu, struct sgi_gr1_data *d)
{
	struct timeval tv;
	long frame, ms;

	/*  Microcode that has run for long goes on here:  */
	ge5_run(d, 200000);

	gettimeofday(&tv, NULL);

	ms = (tv.tv_sec - d->last_redraw.tv_sec) * 1000 +
	    (tv.tv_usec - d->last_redraw.tv_usec) / 1000;
	if (d->dirty_y0 <= d->dirty_y1 && (ms >= 30 || ms < 0)) {
		gr1_redraw(d, d->dirty_y0, d->dirty_y1);
		d->dirty_y0 = GR1_YSIZE;
		d->dirty_y1 = -1;
		d->last_redraw = tv;
	}

	frame = tv.tv_sec * 60 + tv.tv_usec * 60 / 1000000;
	if (frame == d->last_frame)
		return 0;

	d->last_frame = frame;

	/*  Microcode that leaves words in the FIFO for a second waits for
	    something that does not come: say what it is at.  */
	if (d->fifo_len > 0 && d->fifo_len == d->stuck_fifo_len) {
		if (++d->stuck_frames % 600 == 60) {
			static const char *state[] = { "stalled", "decode",
			    "read", "control", "write", "complete" };
			struct ge5 *ge = &d->ge;
			debugmsg(d->subsys, "ge5", VERBOSITY_WARNING,
			    "the microcode does not go on: %i words in the "
			    "FIFO, state %s, pc 0x%04x (code %010llx "
			    "%010llx), source %i, destination %i, control "
			    "0x%x, reptr 0x%02x; raster engine state %i, "
			    "ir %i, numpix %i, rdy %i, drq %i; host latch %s",
			    d->fifo_len, state[ge->state], ge->pc,
			    (long long) ge->code[(ge->pc - 2) &
			    (GE_CODE_WORDS - 1)], (long long) ge->code[
			    (ge->pc - 1) & (GE_CODE_WORDS - 1)],
			    ge->source, ge->destination, ge->control,
			    ge->reptr, d->re.state, d->re.ir, d->re.numpix,
			    d->re.rdy, d->re.drq,
			    d->dma_out_valid? "full" : "empty");
		}
	} else {
		d->stuck_fifo_len = d->fifo_len;
		d->stuck_frames = 0;
	}

	/*  No retrace without the video clock (after a reset):  */
	return (d->dr[4] & (DR4_ACLKEN | DR4_SCLKEN)) != 0;
}


/*****************************************************************************/
/*  The board's registers  */


static void gr1_reset(struct sgi_gr1_data *d)
{
	d->msb = 0;

	/*  The options (these status bits are active low): a large
	    monitor, the bitplane option (24 bitplanes, of 1M video RAMs),
	    and the Z buffer; no turbo option:  */
	d->dr[0] = DR0_GRF1EN | DR0_SMALLMON0;
	d->dr[1] = DR1_TURBO;
	d->dr[2] = 0;
	d->dr[3] = 0;
	d->dr[4] = DR4_MEGOPT;

	d->fifo_head = d->fifo_len = 0;
	d->dma_out_valid = 0;
	gr1_fifo_update(d);

	ge5_reset(d);
	re2_reset(&d->re);
}


/*
 *  dev_sgi_gr1_reset_line():
 *
 *  The board's reset line (active low; a bit of the CPU board's auxiliary
 *  control register).
 */
void dev_sgi_gr1_reset_line(struct sgi_gr1_data *d, int level)
{
	if (!d->reset && !level) {
		debugmsg(d->subsys, "", VERBOSITY_DEBUG, "reset");
		d->dr[0] &= ~DR0_WM;
		d->dr[1] &= ~DR1_WM;
		d->dr[2] &= ~DR2_WM;
		d->dr[3] &= ~DR3_WM;
		d->dr[4] &= ~DR4_WM;
		d->fifo_head = d->fifo_len = 0;
		d->dma_out_valid = 0;
		gr1_fifo_update(d);
		ge5_reset(d);
		re2_reset(&d->re);
		gr1_dirty_all(d);
	}

	d->reset = !level;
}


/*
 *  dev_sgi_gr1_read():
 *
 *  Reads the word at offset (0 to 0x7ffc) of the board's registers.
 */
uint32_t dev_sgi_gr1_read(struct cpu *cpu, struct sgi_gr1_data *d,
	uint32_t offset, uint32_t mask)
{
	struct ge5 *ge = &d->ge;
	int index = (offset & 0x3ff) >> 2;
	uint32_t odata = 0;

	switch (offset >> 10) {

	case 0x0000 >> 10:	/*  microcode: half a word  */
		ge->pc = index | ((ge->mar & 0x7f) << 8);
		odata = d->msb? ge->code[ge->pc & (GE_CODE_WORDS - 1)] >> 32 :
		    ge->code[ge->pc & (GE_CODE_WORDS - 1)];
		break;

	case 0x0400 >> 10:
		if (offset < 0x4a0)
			odata = xmap2_read(d, &d->xmap[(offset - 0x400) / 0x20],
			    index & 7);
		else if (offset < 0x4c0)
			odata = xmap2_read(d, &d->xmap[0], index & 7);
		else if (offset == 0x4c0)
			odata = d->dr[1];
		else if (offset == 0x4e0)
			odata = d->dr[0];
		else if (offset >= 0x500 && offset < 0x560 &&
		    !(offset & 0x10))
			odata = bt457_read(&d->dac[(offset - 0x500) / 0x20],
			    index & 3);
		else if (offset >= 0x560 && offset < 0x570)
			odata = bt431_read(&d->cursor, index & 3);
		else if (offset >= 0x580 && offset < 0x590)
			odata = 0;	/*  no second cursor chip  */
		else if (offset == 0x5a0)
			odata = (d->dr[4] | (ge->state == GE_STALL? 0 :
			    DR4_GESTALL)) & DR4_RM;
		else if (offset == 0x5c0)
			odata = d->dr[3];
		else if (offset == 0x5e0)
			odata = d->dr[2];
		else if (offset == 0x740)
			odata = ge->pc;
		else
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
			    "read of 0x%04x", offset);
		break;

	case 0x0800 >> 10:	/*  a word of a DMA cycle, or what the HQ1
				    has on its bus  */
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "host reads 0x%04x: %s 0x%08x", offset,
		    d->dma_out_valid? "DMA word" : "bus",
		    d->dma_out_valid? d->dma_out_word : (int) ge->bus);
		if (d->dma_out_valid) {
			odata = d->dma_out_word;
			d->dma_out_valid = 0;
			ge5_run(d, 100000);
		} else
			odata = ge->bus;
		break;

	case 0x1400 >> 10:	/*  data RAM  */
		ge->memptr = index | ((ge->mar & 0x3f) << 8);
		odata = ge->data[ge->memptr & (GE_DATA_WORDS - 1)];
		break;

	case 0x2000 >> 10:
		if (offset < 0x2008)
			odata = ge->finish[index];
		break;

	default:
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "read of 0x%04x", offset);
	}

	return odata;
}


/*
 *  dev_sgi_gr1_write():
 *
 *  Writes the bytes of mask to the word at offset.
 */
void dev_sgi_gr1_write(struct cpu *cpu, struct sgi_gr1_data *d,
	uint32_t offset, uint32_t idata, uint32_t mask)
{
	struct ge5 *ge = &d->ge;
	int index = (offset & 0x3ff) >> 2, i;
	uint64_t *code;

	switch (offset >> 10) {

	case 0x0000 >> 10:	/*  microcode: half a word  */
		ge->pc = index | ((ge->mar & 0x7f) << 8);
		code = &ge->code[ge->pc & (GE_CODE_WORDS - 1)];
		if (d->msb) {
			uint64_t m = (uint64_t) (mask & 0xff) << 32;

			/*  (MAME: "this is required, but not very
			    satisfactory": a secondary word's flag.)  */
			if ((idata & 0x100) && !(idata & 0x10))
				idata |= 0x10;
			*code = (*code & ~m) | (((uint64_t) idata << 32) & m);
		} else
			*code = (*code & ~(uint64_t) mask) | (idata & mask);
		break;

	case 0x0400 >> 10:
		if (offset == 0x4c0 || offset == 0x4e0 || offset == 0x5a0 ||
		    offset == 0x5c0 || offset == 0x5e0)
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
			    "display register at 0x%03x: 0x%02x", offset,
			    idata & 0xff);

		if (offset < 0x4a0)
			xmap2_write(d, &d->xmap[(offset - 0x400) / 0x20],
			    index & 7, idata);
		else if (offset < 0x4c0)
			for (i = 4; i >= 0; i--)
				xmap2_write(d, &d->xmap[i], index & 7, idata);
		else if (offset == 0x4c0) {
			d->dr[1] = (d->dr[1] & ~DR1_WM) | (idata & DR1_WM);
			ge->cwen = (idata >> 1) & 1;
		} else if (offset == 0x4e0)
			d->dr[0] = (d->dr[0] & ~DR0_WM) | (idata & DR0_WM);
		else if (offset >= 0x500 && offset < 0x560 &&
		    !(offset & 0x10))
			bt457_write(d, &d->dac[(offset - 0x500) / 0x20],
			    index & 3, idata);
		else if (offset >= 0x560 && offset < 0x570)
			bt431_write(d, &d->cursor, index & 3, idata);
		else if (offset >= 0x580 && offset < 0x590)
			;		/*  no second cursor chip  */
		else if (offset == 0x5a0) {
			d->dr[4] = (d->dr[4] & ~DR4_WM) | (idata & DR4_WM);
			gr1_dirty_all(d);
		} else if (offset == 0x5c0)
			d->dr[3] = (d->dr[3] & ~DR3_WM) | (idata & DR3_WM);
		else if (offset == 0x5e0) {
			d->dr[2] = (d->dr[2] & ~DR2_WM) | (idata & DR2_WM);
			gr1_dirty_all(d);
		} else if (offset == 0x640) {		/*  clear stall  */
			if (ge->state == GE_STALL && !d->reset)
				ge->state = GE_DECODE;
			ge5_run(d, 100000);
		} else if (offset == 0x780)		/*  clear interrupt  */
			ge5_set_int(d, 0);
		else
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
			    "write to 0x%04x: 0x%08x", offset, idata);
		break;

	case 0x0800 >> 10:	/*  the FIFO: a token and a word  */
		if (d->fifo_len >= GR1_FIFO_SIZE) {
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
			    "FIFO overflow");
			break;
		}
		d->fifo[(d->fifo_head + d->fifo_len) % GR1_FIFO_SIZE] =
		    ((uint64_t) index << 32) | idata;
		d->fifo_len ++;
		gr1_fifo_update(d);
		ge5_run(d, 100000);
		break;

	case 0x0c00 >> 10:
		if (offset < 0xe00)		/*  high address bits  */
			ge->mar = index & 0x7f;
		else if (offset == 0xe00)
			d->msb = 0;
		else if (offset == 0xe04)
			d->msb = 1;
		break;

	case 0x1400 >> 10:	/*  data RAM  */
		ge->memptr = index | ((ge->mar & 0x3f) << 8);
		ge->data[ge->memptr & (GE_DATA_WORDS - 1)] =
		    (ge->data[ge->memptr & (GE_DATA_WORDS - 1)] & ~mask) |
		    (idata & mask);
		break;

	case 0x2000 >> 10:
		if (offset < 0x2008)
			ge->finish[index] = idata;
		break;

	default:
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "write to 0x%04x: 0x%08x", offset, idata);
	}
}


/*
 *  dev_sgi_gr1_init():
 *
 *  irq_ge and irq_fifo are the paths of the board's two interrupts (the
 *  vertical retrace interrupt is the caller's, see dev_sgi_gr1_tick()).
 */
struct sgi_gr1_data *dev_sgi_gr1_init(struct machine *machine,
	struct memory *mem, const char *irq_ge, const char *irq_fifo)
{
	struct sgi_gr1_data *d;
	int i;

	CHECK_ALLOCATION(d = (struct sgi_gr1_data *) malloc(sizeof(*d)));
	memset(d, 0, sizeof(*d));
	d->machine = machine;
	d->subsys = debugmsg_register_subsystem("sgi_gr1");
	d->ge_subsys = debugmsg_register_subsystem("sgi_gr1_ge");

	INTERRUPT_CONNECT(irq_ge, d->irq_ge);
	INTERRUPT_CONNECT(irq_fifo, d->irq_fifo);

	CHECK_ALLOCATION(d->ge.code = (uint64_t *)
	    calloc(GE_CODE_WORDS, sizeof(uint64_t)));
	CHECK_ALLOCATION(d->ge.data = (uint32_t *)
	    calloc(GE_DATA_WORDS, sizeof(uint32_t)));
	CHECK_ALLOCATION(d->re.vram = (uint32_t *)
	    calloc(GR1_XSIZE * GR1_YSIZE, sizeof(uint32_t)));
	CHECK_ALLOCATION(d->re.zram = (uint32_t *)
	    calloc(GR1_XSIZE * GR1_YSIZE, sizeof(uint32_t)));

	/*  The DACs pass pixels on until they are loaded:  */
	for (i = 0; i < 3; i++)
		d->dac[i].reg[BT457_READ_MASK] = 0xff;

	d->reset = 1;
	gr1_reset(d);

	d->fb = dev_fb_init(machine, mem, GR1_FAKE_FB_ADDRESS, VFB_GENERIC,
	    GR1_XSIZE, GR1_YSIZE, GR1_XSIZE, GR1_YSIZE, 24, "SGI GR1");

	d->cursor_y0 = GR1_YSIZE;
	d->cursor_y1 = -1;
	d->dirty_y0 = 0;
	d->dirty_y1 = GR1_YSIZE - 1;

	return d;
}
