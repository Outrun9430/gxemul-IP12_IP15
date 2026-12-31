/*
 *  Copyright (C) 2026  Antoni Sawicki.  All rights reserved.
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
 *  COMMENT: SGI GT graphics ("Clover2") Graphics Manager, high level
 *
 *  The GT and GTX graphics of the POWER Series (and of the IRIS 4D/70 to
 *  4D/240) are a board set behind the GM, the Graphics Manager: a 68020
 *  board on the sync bus (ID 0xC) with its own PROM and DRAM.  The host
 *  does not draw: it gives the GM commands, and the GM's firmware (its
 *  PROM's at power-on, then gm.u, which IRIX's grcond loads from
 *  /etc/gl/ucode) draws the text console and runs the GL's tokens on the
 *  geometry engines (ge1-5.u), the polygon processor (pp.u) and the raster
 *  boards.  Neither the GM's PROM nor the formats of that microcode are
 *  available, so this is not an emulation of the boards: it does what the
 *  GM's firmware does for the host, in C.
 *
 *  How the host and the GM talk (the CPU board's PROM, sash, and IRIX's
 *  gm.o, gt_dev.o and gm_cons.o):
 *
 *	o)  The GM communication area: 8 KB of main memory at physical
 *	    0x1000 (GMCOMM_ADDR in <sys/IP5addrs.h>), which the GM reads
 *	    and writes over the sync bus:
 *
 *		0x000	busy: the host sets 1 with a command, the GM sets 0
 *			when it has done it
 *		0x004	the command
 *		0x008	the length of the string (with its NUL)
 *		0x00c	arguments: a string to print, the monitor type ...
 *		0x1400	0xbaad when the GM has started
 *		0x140c	not 0 when the GM's textport works
 *
 *	o)  The host tells the GM that there is a command with a sync bus
 *	    interrupt to ID 0xC (status 2); see dev_sgi_gm_doorbell().
 *
 *	o)  Registers at 0x17000000: a word written there resets the GM (0)
 *	    or lets it run (1); 0x17000008 has the board's type in bits
 *	    5-7 (lboot: 0xa0 is a GT, 0x00 a VGX), and so has a read of
 *	    0x17000000.
 *
 *  The commands, as the PROM and sash use them:
 *
 *	54	(after a reset) start: the GM writes 0xbaad at 0x1400
 *	52	start the textport (0x00c: the monitor type << 8)
 *	53	print the string at 0x00c
 *
 *  The textport is an 80 by 40 character window in the middle of the
 *  1280 by 1024 screen, with an ANSI terminal's control sequences.
 *
 *  IRIX adds (gt_gm_cmd(), gt_intr(), gt_switch_cx(), and grcond and
 *  initvideo in user space):
 *
 *	47	print a string (the kernel's own messages)
 *	48	a chunk of gm.u: [1, GM address, code]; 49 runs it, and
 *		the GM then writes 0xbeef at 0x1400 and sends message 56
 *	51, 55	requests of grcond's and initvideo's diagnostic layer,
 *		answered with data (see gm_diag())
 *
 *  The GM's messages go into a mailbox at 0x800 of the communication
 *  area (0x800 busy, 0x804 code, 0x808 length, 0x80c data), with a sync
 *  bus interrupt from ID 0xC; the host clears the busy word.  The status
 *  block at 0x1400 has, at +88, the physical addresses of 16 context
 *  buffers (12 KB each) that the GM answers GL readbacks in.
 *
 *  The GL and the kernel send tokens through the pipe window at
 *  0x17300000 (see GM_DRAM_OFFSET below for its format).  At the vertical
 *  retrace, message 55 tells the kernel which contexts' buffers were
 *  swapped; pixel DMAs are answered with message 63.  A context switch is
 *  a write of 8 to 0x17200000, answered with message 54.
 *
 *  Not done: drawing.  Tokens are decoded and the GM's commands are
 *  answered (readbacks with zeros, no RV video board), so IRIX's
 *  graphics and 4Sight (news_server, wsh) start up, but nothing they
 *  draw is shown yet.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>

#include "cpu.h"
#include "device.h"
#include "devices.h"
#include "machine.h"
#include "memory.h"
#include "misc.h"

void mips_pc_to_pointers(struct cpu *);
void mips32_pc_to_pointers(struct cpu *);


#define	GM_XSIZE		1280
#define	GM_YSIZE		1024

/*  The framebuffer device needs an address; nothing of the machine
    is there:  */
#define	GM_FAKE_FB_ADDRESS	0x100000000ULL

#define	GMCOMM_ADDR		0x1000
#define	GMCOMM_BUSY		0x000
#define	GMCOMM_CMD		0x004
#define	GMCOMM_LEN		0x008
#define	GMCOMM_ARG		0x00c
#define	GMCOMM_MSG		0x800	/*  the GM's messages to the host  */
#define	GMCOMM_ALIVE		0x1400
#define	GMCOMM_TXOK		0x140c

#define	GM_ALIVE_MAGIC		0xbaad	/*  the GM's PROM runs  */
#define	GM_UCODE_MAGIC		0xbeef	/*  the loaded microcode (gm.u) runs  */

#define	GMCMD_PRINT		47
#define	GMCMD_TXINIT		52
#define	GMCMD_TXPRINT		53
#define	GMCMD_START		54

#define	GM_REG_RESET		0x000
#define	GM_REG_TYPE		0x008
#define	GM_REG_CXSWITCH		0x200000	/*  8 = switch context  */

/*
 *  The pipe window at 0x17300000 (see below).  The kernel's current
 *  context is the token at +0x3120.
 */
#define	GM_DRAM_OFFSET		0x300000
#define	GM_DRAM_SIZE		0x100000
#define	GMDRAM_CX		0x3120
#define	GMSTAT_CXBUF		88	/*  16 context buffers (physical)  */
#define	GMSTAT_RVSTATE		172	/*  the raster board: 1 is the GT's
					    (RV1), as _RVsetHostGlobal() in
					    gm.u sets it; libgl asks IRIX for
					    it, and clears z only with it  */
#define	GMSTAT_STOREBUF		152	/*  store_cx_buf (physical), for 0xc7  */
#define	GMSTAT_STORESIZE	156	/*  its size (16384)  */
#define	GMSTAT_CURX		4	/*  the cursor's position (the kernel)  */
#define	GMSTAT_CURY		8
#define	GMSTAT_BLANK		80	/*  5.3: the kernel blanks the screen  */
#define	GMSTAT_CURSOR		256	/*  5.3's kernel: a byte unused, the
					    glyph's slot, the mode (0: no
					    cursor), another, and its colours
					    1 to 3, 0x00BBGGRR  */

/*
 *  The pipe.  The 0x17300000 window (mapped into GL processes at user
 *  address 0x1000) is not memory: every word written there is a part
 *  of a token, and the address says which.  Offset bits 6 and up are
 *  the token's opcode; bits 2-5 its format: 4 * type + (n - 1), for a
 *  token of n words (type 0: floats, 2: integers).  Words 1 to n-1 go
 *  to the data slots (opcode 0: +0x00, +0x04, +0x08 for floats, +0x20,
 *  +0x24, +0x28 for integers), and the last word, at the opcode's
 *  address, ends the token.  So move2i(x, y) is x at +0x20, then y at
 *  +0x524: opcode 0x14, two integers.
 *
 *  Opcodes 0x33 to 0x36 carry halfwords for the GM itself (1, 2, 3 or
 *  4 of them), and 0x37 is a GM command, with those as its arguments
 *  (gt_* in IRIX, and libgl's readbacks).
 */
#define	GM_TOKMAX		4
#define	GM_BOXMAX		128	/*  halfwords of a box  */
#define	GM_GMARGMAX		4096	/*  a pixel DMA list: up to 4090  */
#define	GM_NCX			16	/*  contexts with their own pipe state  */
#define	GMOP_NEWCX		0xc2	/*  pipe token: context n created  */
#define	GMOP_CX			0xc4	/*  pipe token: the current context  */
#define	GMOP_SAVECX		0xc5	/*  pipe token: before a context switch  */
#define	GM_NDMAFNS		59	/*  gm_dmafns[], with its end  */
#define	GMOP_GMARG1		0x33
#define	GMOP_GMARG4		0x36
#define	GMOP_GMCMD		0x37
#define	GMOP_GMARGXY		0x9c	/*  5.3, rectcopy(): see dev_sgi_gt.c  */
#define	GMCMD_READBACK		0x03	/*  GL readback: answer in the cx buffer  */
#define	GMFN_MAPCOLOR		0x23	/*  its argument 0: mapcolor  */
#define	GMFN_LOADWID		0x49	/*  gl_gmloadwid: cx, WID  */
#define	GMFN_LOADSTATE		0x40	/*  gl_loadstate()'s record 64: cx,
					    then the record (see 0xc7)  */
#define	GMFN_LOADSTATE2		0x41	/*  its record 65: cx, bytes, data  */
#define	GMFN_CURSORCOLOR	0x19	/*  gl_cursormapcolor  */
#define	GMFN_SWAP		0x0a	/*  swapbuffers (kernel): 0, mode, bank  */
/*  The microcode of IRIX 5.3 (gm2_7.u) only, see gm_command53():  */
#define	GMFN_ACTIVATE		0x8d	/*  its kernel's gtx_activate()  */
#define	GMFN_RETRACE		0x2b	/*  an id: message 67 at the retrace  */
#define	GMFN_XMAPMODE		0x33	/*  display ID, its mode (2)  */
#define	GMFN_SWAP53		0x34	/*  display ID, not before retrace
					    number (2), the new mode (2)  */
#define	GMFN_KILLSWAP		0x35	/*  display ID: don't wait for it  */
#define	GMFN_PAGETABLE		0x3d	/*  0, bytes (2), then the pages' physical
					    addresses (2 each)  */
#define	GMFN_LOADCX		0x3e	/*  context, bytes, 0: from there  */
#define	GMFN_INITCX		0x06	/*  5.3: _init_context()  */
#define	GMFN_INITCX2		0x07
#define	GMFN_BLANK		0x15	/*  5.3, blankscreen(): 0 blanks  */
#define	GMFN_BLINK		0x16	/*  5.3, blink(): retraces, index, its
					    other colour (2), its own (2)  */
#define	GMFN_CYCLEMAP		0x1b	/*  5.3, cyclemap(): retraces, map, the
					    next map  */
#define	GMFN_SETMON		0x29	/*  5.3, setvideo(): the video registers
					    0x18, 0x1a, 0x19, the cursor's
					    offsets  */
#define	GMFN_GETMON		0x48	/*  5.3, getvideo(): the same  */
#define	GMFN_GAMMA		0x1d	/*  256 values for r, for g, for b  */
#define	GMFN_GETMAP		0x09	/*  1: the aux planes', index, count  */
#define	GMFN_INPUTCX		0x46	/*  gl_gminputcontext: cx; no answer  */
#define	GMFN_AUXCOLOR		0x14	/*  gl_auxmapcolor (overlay)  */
#define	GMFN_AUXMODE		0x26	/*  gl_auxresolve: aux planes shown  */
#define	GMFN_LOADCURSOR		0x27	/*  gl_loadcursor: 0x400, glyph  */
#define	GMCMD_REGISTER		0x16	/*  reg, 0, value (hi, lo)  */
#define	GMCMD_MODE		0x07	/*  value (hi, lo): zbuffer() and more  */
#define	GMCMD_CZCLEAR		0x10	/*  the value to clear to, low byte first  */
#define	GMCMD_BITMAP		0x65	/*  a character's bitmap (charstr)  */
#define	GMCMD_VARIABLE		0x08	/*  a GM variable: number, value  */
#define	GMCMD_CLEAR		0x0d	/*  x0, y0+0x400, x1, y1+0x400, 0, 0  */
#define	GMCMD_PATTERN		0x0c	/*  2 + 16 words: a pattern; 0: none  */
#define	GMCMD_CHARMAP		0x13	/*  the same, from a font (outcharmap)  */
#define	GMCMD_CHARPOS		0x11	/*  x, y + 0x400: where getcpos() said
					    (gl_readscreen(), between reads)  */
#define	GMCMD_SCRMASK		0x0f	/*  x0 x1 y0 y1, y + 0x400  */
#define	GMCMD_PIXDMA_R		0x60	/*  pixel DMA: screen to host memory  */
#define	GMCMD_PIXDMA_W		0x61	/*  host memory to screen  */
#define	GMCMD_READPIX		0x0a	/*  readpixels(), readRGB(): n, 0/1,
					    bytes, 12 (indices) or 20 (RGB)  */
#define	GMCMD_RECTCOPY		0x09	/*  rectcopy(): x, y, rows, width, y
					    zoom, to x, y + 0x400, 0: from
					    the top row down (1: up), the
					    zoomed width, x zoom, the zoomed
					    height  */
#define	GMCMD_RECT_R		0x6d	/*  5.3: a pixel DMA's header; the
					    pixels go to the readback buffer,  */
#define	GMCMD_RECT_W		0x6e	/*  or come from there  */
#define	GMCMD_PATTERN_ON	0x71	/*  5.3: the last pattern (0xc) again  */
#define	GMCMD_PATTERN_OFF	0x72
#define	GMCMD_WRITEPIX		0x5d	/*  writepixels(), writeRGB(): n, 0,
					    then a word (two halfwords) for
					    each pixel  */
#define	GMFN_WRITEPIX		0x8c	/*  the same, longer rows: n, bytes;
					    the pixels are in the readback
					    buffer, 2 (indices) or 4 bytes  */
#define	GMOP_PIXELS		0x4b	/*  writepixels(): 4 pixels, packed as
					    halfwords in 2 words  */
/*
 *  The context readback buffers: IRIX's gm.o sets up 16 of them 0x3000
 *  bytes apart (its init loop adds 12288 per context while it fills the
 *  GMSTAT_CXBUF table), and libgl_s splits each in two halves, each with
 *  its own done word: at +0 (readbacks, readpixels) and at +0x1800
 *  (libgl's 0x0f010f40 picks one of the two).  So an answer in the first
 *  half must end before +0x1800.
 */
#define	GM_CXBUF_SIZE		0x3000	/*  per context, from gm.o  */
#define	GM_CXBUF_HALF		0x1800	/*  each half, from libgl_s  */
#define	GMMSG_DMADONE		63	/*  data: status (>= 0), bytes moved  */
#define	GM_TYPE_GT		0xa0

/*  Messages from the GM to the host (IRIX's gt_intr()):  */
#define	GMMSG_CXDONE		54	/*  a context switch is done  */
#define	GMMSG_CXWAKE		55	/*  data: a mask of contexts to wake  */
#define	GMMSG_UCODEUP		56	/*  the microcode runs: graphics usable  */
#define	GMMSG_CMDDONE		59	/*  a command that the host waits for  */
#define	GMMSG_CMDDATA		60	/*  the same, with data for the host  */
#define	GMMSG_FBDATA		61	/*  data: context, last; the kernel copies
					    buf[4] bytes from buf + 8 of the
					    context's readback buffer to the
					    feedback or select buffer  */
#define	GMMSG_CXDATA		62	/*  data: context, bytes; the kernel
					    copies that many bytes from host
					    memory at GM_CXDATA_ADDR  */
#define	GMMSG_CXMOVED		66	/*  data: bytes (5.3)  */
#define	GMMSG_RETRACE		67	/*  data: an id (5.3)  */
#define	GM_CXDATA_ADDR		0x00103ba8
#define	GM_STATE_MAGIC		0x4758	/*  in our saved state, see 0xc7  */

/*
 *  Command 51 carries a request from grcond's diagnostic layer: words
 *  [type, length, ...].  The reply goes back with message 60: word 0
 *  repeats the type, word 1 is a status (-1 is an error), and data
 *  that is read starts at word 3.
 */
#define	GMDIAG_WRDATA		4	/*  addr, ?, size, count, data  */
#define	GMDIAG_RDDATA		5	/*  addr, ?, size, count  */
#define	GMDIAG_WAITDATA		6	/*  addr, size, timeout, ...: 0 = ok  */
#define	GM_REPLY_MAX		2064
#define	GM_DIAGMEM		16384

#define	GM_MSGQ			16
#define	GM_RETRACE_HZ		60	/*  of the host's time  */
/*  At least this many ticks between two retraces.  The window is redrawn at
    them, which takes the time of some ticks: without a minimum, little would
    be left for a guest that draws nonstop.  */
#define	GM_RETRACE_TICKS	8

/*  Ticks (of the IP15's tick function) from a reset to 0xbaad:  */
#define	GM_START_TICKS		2

/*  The textport:  */
#define	TX_COLS			80
#define	TX_ROWS			40
#define	TX_FONTW		8
#define	TX_FONTH		16
#define	TX_BORDER		6
#define	TX_X0			((GM_XSIZE - TX_COLS * TX_FONTW) / 2)
#define	TX_Y0			((GM_YSIZE - TX_ROWS * TX_FONTH) / 2)

extern unsigned char font8x16[];

#define	GM_RQMAX		64
#define	GM_NSAVED		256	/*  contexts that programs wait for  */
#define	GM_CXBUF_SAVED		0x208	/*  as gm2_7.u saves of the buffer  */
#define	GM_NBLINK		20	/*  blinking colours, in gm2_7.u  */
#define	GM_NMAPS		16	/*  colour maps of multimap()  */
#define	GM_GLYPHS		16	/*  _cursorcache in gm2_7.u  */

struct sgi_gm_data {
	struct machine	*machine;
	int		subsys;
	struct vfb_data	*fb;

	int		running;	/*  the reset register's 1  */
	int		start_ticks;	/*  to 0xbaad  */
	int		ucode_ticks;	/*  to 0xbeef  */
	int		doorbell;	/*  a command to look at  */

	void		(*intr)(void *, int);
	void		*intr_extra;

	/*  The textport:  */
	int		tx_on;
	uint8_t		text[TX_ROWS][TX_COLS];
	uint8_t		attr[TX_ROWS][TX_COLS];	/*  1 = reverse  */
	int		cx, cy;
	int		cur_attr;
	int		esc;		/*  0, 1 (ESC), 2 (ESC [)  */
	int		esc_arg[8];
	int		esc_nargs;
	int		esc_priv;
	int		dirty_y0, dirty_y1;	/*  rows  */
	int		cursor_drawn_x, cursor_drawn_y;

	uint32_t	unknown_regs[16];

	uint8_t		*dram;		/*  GM_DRAM_SIZE bytes  */

	/*  The pipe: the token being written, and the GM's own command
	    stream (halfwords, see gm_pipe()):  */
	struct gm_pipestate {
		uint32_t	tok[GM_TOKMAX];
		int		tok_n;
		int		tok_int;	/*  bit i: word i went to an
						    int slot  */
		int		tok_half;	/*  bit i: +0x20 to +0x2f, not
						    the 32-bit ones after  */
		uint16_t	gmarg[GM_GMARGMAX];
		int		gmarg_n;
	} pipe[GM_NCX + 1], *p;	/*  per context, like the real GM: IRIX
				    can switch contexts between a GM
				    command's argument tokens and the
				    command itself.  (The last one: 5.3's
				    kernel, see GMFN_ACTIVATE.)  */
	int		pipecx;		/*  the context of the last 0xc4  */

	struct sgi_gt	*gt;		/*  the drawing (dev_sgi_gt.c)  */
	int		gfx_on;		/*  the GL owns the screen: no textport  */

	/*  Messages waiting for the host to take the one before:  */
	struct gm_msg {
		uint32_t	code;
		uint32_t	len;
		uint8_t		data[GM_REPLY_MAX];
	} msgq[GM_MSGQ];
	int		msgq_head, msgq_n;

	/*  Contexts whose swapbuffers() waits for the next vertical
	    retrace (bit n: context n), and the 1/60 second of the host's
	    time that the last one was in.  */
	uint32_t	swap_wait;
	int64_t		last_frame;
	int		retrace_ticks;	/*  since then, at most the minimum  */

	/*  IRIX 5.3's microcode runs (gm2_7.u), not 3.3.2's (gm.u): see
	    gm_command53().  */
	int		rel53;
	uint32_t	retraces;	/*  how many so far  */
	struct {
		uint16_t	a[6];	/*  the function and its arguments  */
	} rq[GM_RQMAX];			/*  what waits for the next one  */
	int		rq_n;
	uint16_t	glyphs[GM_GLYPHS][512];	/*  fn 0x27's cursors  */
	uint8_t		cursor[16];	/*  GMSTAT_CURSOR's bytes, as shown  */
	uint32_t	pages;		/*  fn 0x3d: the first page  */
	uint16_t	mon[5];		/*  fn 0x29, see gm_setmon()  */
	int		gl_blank;	/*  fn 0x15 blanked the screen  */
	uint32_t	kernel_blank;	/*  GMSTAT_BLANK, as last seen  */
	struct gm_blink {
		uint16_t	cx, rate, index, left;
		uint32_t	rgb[2];	/*  its own colour, the other one  */
		int		other;	/*  which one is shown  */
	} blink[GM_NBLINK];
	int		n_blink;
	struct gm_cycle {		/*  cyclemap(), per context  */
		uint16_t	len[GM_NMAPS], next[GM_NMAPS];
		uint16_t	map, left;
	} cycle[GM_NCX];
	int		cyclewid[GM_NCX];	/*  fn 0x49: its window ID  */
	struct gm_savedcx {		/*  see gm_storecx53()  */
		uint32_t	gen;	/*  0: free  */
		struct gm_pipestate pipe;
		struct gm_cycle	cycle;
		int		cyclewid;
		uint8_t		cxbuf[GM_CXBUF_SAVED];
		void		*gt;	/*  dev_sgi_gt.c's state  */
	} *saved[GM_NSAVED];
	uint32_t	savedgen;
	int		wake_hold;	/*  after a GM reset: wakes wait for
					    the microcode to be up again  */

	/*  What grcond wrote with diagnostic requests, by address:  */
	struct gm_diag_byte {
		uint32_t	addr;
		uint8_t		used, value;
	} diagmem[GM_DIAGMEM];

	/*  Per vertex DMA routine in gm_dmafns[]: 1 if its code after the
	    arm can be skipped (see gm_dma_skip()), -1 if not, 0 not known
	    yet.  */
	int8_t		dmafn_ok[GM_NDMAFNS];
};



/*****************************************************************************/
/*  Main memory, as the GM sees it  */


/*  Page by page: memory_rw() stops the emulator if a write crosses the end
    of one of its blocks of memory, and only looks for translated code to
    throw away in the first page.  */
static void gm_mem(struct sgi_gm_data *d, uint32_t paddr, void *buf,
	size_t len, int writeflag)
{
	struct cpu *cpu = d->machine->cpus[0];
	unsigned char *p = buf;

	while (len > 0) {
		size_t n = 0x1000 - (paddr & 0xfff);
		if (n > len)
			n = len;
		cpu->memory_rw(cpu, cpu->mem, paddr, p, n,
		    writeflag? MEM_WRITE : MEM_READ, PHYSICAL | NO_EXCEPTIONS);
		paddr += n;
		p += n;
		len -= n;
	}
}

static uint32_t gm_rd32(struct sgi_gm_data *d, uint32_t paddr)
{
	unsigned char b[4];

	gm_mem(d, paddr, b, 4, 0);
	return ((uint32_t) b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
}

static void gm_wr32(struct sgi_gm_data *d, uint32_t paddr, uint32_t v)
{
	unsigned char b[4];

	b[0] = v >> 24; b[1] = v >> 16; b[2] = v >> 8; b[3] = v;
	gm_mem(d, paddr, b, 4, 1);
}


/*****************************************************************************/
/*  The textport  */


static const uint8_t tx_bg[3] = { 0x00, 0x00, 0x00 };
static const uint8_t tx_fg[3] = { 0xd0, 0xd0, 0xd0 };
static const uint8_t tx_frame[3] = { 0x60, 0x60, 0x90 };

static void fb_rect(struct sgi_gm_data *d, int x0, int y0, int x1, int y1,
	const uint8_t *rgb)
{
	int x, y;

	for (y = y0; y < y1; y++) {
		unsigned char *p = d->fb->framebuffer + (y * GM_XSIZE + x0) * 3;
		for (x = x0; x < x1; x++, p += 3) {
			p[0] = rgb[0]; p[1] = rgb[1]; p[2] = rgb[2];
		}
	}
	if (d->fb->update_x1 == -1 || d->fb->update_x1 > x0)
		d->fb->update_x1 = x0;
	if (d->fb->update_x2 == -1 || d->fb->update_x2 < x1 - 1)
		d->fb->update_x2 = x1 - 1;
	if (d->fb->update_y1 == -1 || d->fb->update_y1 > y0)
		d->fb->update_y1 = y0;
	if (d->fb->update_y2 == -1 || d->fb->update_y2 < y1 - 1)
		d->fb->update_y2 = y1 - 1;
}

static void tx_dirty(struct sgi_gm_data *d, int row)
{
	if (row < d->dirty_y0)
		d->dirty_y0 = row;
	if (row > d->dirty_y1)
		d->dirty_y1 = row;
}

static void tx_draw_char(struct sgi_gm_data *d, int col, int row, int cursor)
{
	int ch = d->text[row][col], x, y;
	int rev = d->attr[row][col] ^ (cursor? 1 : 0);
	const uint8_t *fg = rev? tx_bg : tx_fg, *bg = rev? tx_fg : tx_bg;
	int px = TX_X0 + col * TX_FONTW, py = TX_Y0 + row * TX_FONTH;

	for (y = 0; y < TX_FONTH; y++) {
		uint8_t bits = font8x16[ch * TX_FONTH + y];
		unsigned char *p = d->fb->framebuffer +
		    ((py + y) * GM_XSIZE + px) * 3;
		for (x = 0; x < TX_FONTW; x++, p += 3) {
			const uint8_t *c = (bits & (0x80 >> x))? fg : bg;
			p[0] = c[0]; p[1] = c[1]; p[2] = c[2];
		}
	}
}

/*  Draws the rows that changed, and the cursor.  */
static void tx_refresh(struct sgi_gm_data *d)
{
	int row, col, y0, y1;

	if (!d->tx_on || d->fb == NULL || d->gfx_on)
		return;

	/*  (The cursor doesn't blink.)  */
	if (d->cursor_drawn_x != d->cx || d->cursor_drawn_y != d->cy) {
		if (d->cursor_drawn_y >= 0)
			tx_dirty(d, d->cursor_drawn_y);
		tx_dirty(d, d->cy);
	}

	if (d->dirty_y0 > d->dirty_y1)
		return;

	for (row = d->dirty_y0; row <= d->dirty_y1; row++)
		for (col = 0; col < TX_COLS; col++)
			tx_draw_char(d, col, row,
			    row == d->cy && col == d->cx);
	d->cursor_drawn_x = d->cx;
	d->cursor_drawn_y = d->cy;

	y0 = TX_Y0 + d->dirty_y0 * TX_FONTH;
	y1 = TX_Y0 + (d->dirty_y1 + 1) * TX_FONTH;
	if (d->fb->update_x1 == -1 || d->fb->update_x1 > TX_X0)
		d->fb->update_x1 = TX_X0;
	if (d->fb->update_x2 == -1 ||
	    d->fb->update_x2 < TX_X0 + TX_COLS * TX_FONTW - 1)
		d->fb->update_x2 = TX_X0 + TX_COLS * TX_FONTW - 1;
	if (d->fb->update_y1 == -1 || d->fb->update_y1 > y0)
		d->fb->update_y1 = y0;
	if (d->fb->update_y2 == -1 || d->fb->update_y2 < y1 - 1)
		d->fb->update_y2 = y1 - 1;

	d->dirty_y0 = TX_ROWS;
	d->dirty_y1 = -1;
}

static void tx_clear_rows(struct sgi_gm_data *d, int r0, int r1)
{
	int r;

	for (r = r0; r < r1; r++) {
		memset(d->text[r], ' ', TX_COLS);
		memset(d->attr[r], 0, TX_COLS);
		tx_dirty(d, r);
	}
}

static void tx_init(struct sgi_gm_data *d)
{
	d->tx_on = 1;
	d->cx = d->cy = 0;
	d->cur_attr = 0;
	d->esc = 0;
	d->cursor_drawn_y = -1;
	tx_clear_rows(d, 0, TX_ROWS);

	if (d->fb == NULL)
		return;
	fb_rect(d, 0, 0, GM_XSIZE, GM_YSIZE, tx_bg);
	fb_rect(d, TX_X0 - TX_BORDER, TX_Y0 - TX_BORDER,
	    TX_X0 + TX_COLS * TX_FONTW + TX_BORDER,
	    TX_Y0 + TX_ROWS * TX_FONTH + TX_BORDER, tx_frame);
	fb_rect(d, TX_X0, TX_Y0, TX_X0 + TX_COLS * TX_FONTW,
	    TX_Y0 + TX_ROWS * TX_FONTH, tx_bg);
}

static void tx_scroll(struct sgi_gm_data *d)
{
	memmove(d->text[0], d->text[1], (TX_ROWS - 1) * TX_COLS);
	memmove(d->attr[0], d->attr[1], (TX_ROWS - 1) * TX_COLS);
	tx_clear_rows(d, TX_ROWS - 1, TX_ROWS);
	d->dirty_y0 = 0;
	d->dirty_y1 = TX_ROWS - 1;
}

static void tx_newline(struct sgi_gm_data *d)
{
	if (++d->cy >= TX_ROWS) {
		d->cy = TX_ROWS - 1;
		tx_scroll(d);
	}
}

static int tx_arg(struct sgi_gm_data *d, int i, int def)
{
	if (i >= d->esc_nargs || d->esc_arg[i] == 0)
		return def;
	return d->esc_arg[i];
}

static void tx_csi(struct sgi_gm_data *d, int ch)
{
	int i, n;

	switch (ch) {
	case 'A':
		d->cy -= tx_arg(d, 0, 1);
		break;
	case 'B':
		d->cy += tx_arg(d, 0, 1);
		break;
	case 'C':
		d->cx += tx_arg(d, 0, 1);
		break;
	case 'D':
		d->cx -= tx_arg(d, 0, 1);
		break;
	case 'H':
	case 'f':
		d->cy = tx_arg(d, 0, 1) - 1;
		d->cx = tx_arg(d, 1, 1) - 1;
		break;
	case 'J':
		n = d->esc_nargs > 0? d->esc_arg[0] : 0;
		if (n == 0) {
			for (i = d->cx; i < TX_COLS; i++)
				d->text[d->cy][i] = ' ', d->attr[d->cy][i] = 0;
			tx_dirty(d, d->cy);
			tx_clear_rows(d, d->cy + 1, TX_ROWS);
		} else if (n == 1) {
			tx_clear_rows(d, 0, d->cy);
			for (i = 0; i <= d->cx && i < TX_COLS; i++)
				d->text[d->cy][i] = ' ', d->attr[d->cy][i] = 0;
			tx_dirty(d, d->cy);
		} else
			tx_clear_rows(d, 0, TX_ROWS);
		break;
	case 'K':
		n = d->esc_nargs > 0? d->esc_arg[0] : 0;
		for (i = 0; i < TX_COLS; i++)
			if ((n == 0 && i >= d->cx) || (n == 1 && i <= d->cx) ||
			    n == 2)
				d->text[d->cy][i] = ' ', d->attr[d->cy][i] = 0;
		tx_dirty(d, d->cy);
		break;
	case 'm':
		if (d->esc_nargs == 0)
			d->cur_attr = 0;
		for (i = 0; i < d->esc_nargs; i++) {
			if (d->esc_arg[i] == 0)
				d->cur_attr = 0;
			else if (d->esc_arg[i] == 7 || d->esc_arg[i] == 1)
				d->cur_attr = 1;
		}
		break;
	default:
		debugmsg(d->subsys, "textport", VERBOSITY_DEBUG,
		    "control sequence ESC [ %c not done", ch);
	}

	if (d->cx < 0) d->cx = 0;
	if (d->cx >= TX_COLS) d->cx = TX_COLS - 1;
	if (d->cy < 0) d->cy = 0;
	if (d->cy >= TX_ROWS) d->cy = TX_ROWS - 1;
}

static void tx_putc(struct sgi_gm_data *d, int ch)
{
	ch &= 0xff;

	if (d->esc == 1) {
		if (ch == '[') {
			d->esc = 2;
			d->esc_nargs = 0;
			d->esc_priv = 0;
			memset(d->esc_arg, 0, sizeof(d->esc_arg));
			return;
		}
		d->esc = 0;
		return;
	}
	if (d->esc == 2) {
		if (ch >= '0' && ch <= '9') {
			if (d->esc_nargs == 0)
				d->esc_nargs = 1;
			d->esc_arg[d->esc_nargs - 1] =
			    d->esc_arg[d->esc_nargs - 1] * 10 + ch - '0';
			return;
		}
		if (ch == ';') {
			if (d->esc_nargs == 0)
				d->esc_nargs = 1;
			if (d->esc_nargs < 8)
				d->esc_nargs++;
			return;
		}
		if (ch == '?') {
			d->esc_priv = 1;
			return;
		}
		d->esc = 0;
		tx_csi(d, ch);
		return;
	}

	switch (ch) {
	case 0:
	case 7:
		return;
	case 27:
		d->esc = 1;
		return;
	case '\r':
		d->cx = 0;
		return;
	case '\n':
		tx_newline(d);
		return;
	case '\b':
		if (d->cx > 0)
			d->cx--;
		return;
	case '\t':
		d->cx = (d->cx + 8) & ~7;
		if (d->cx >= TX_COLS)
			d->cx = TX_COLS - 1;
		return;
	case 12:
		tx_clear_rows(d, 0, TX_ROWS);
		d->cx = d->cy = 0;
		return;
	}

	if (ch < 32)
		return;

	if (d->cx >= TX_COLS) {
		d->cx = 0;
		tx_newline(d);
	}
	d->text[d->cy][d->cx] = ch;
	d->attr[d->cy][d->cx] = d->cur_attr;
	tx_dirty(d, d->cy);
	d->cx++;
}


/*****************************************************************************/
/*  Messages to the host  */


static void gm_msg(struct sgi_gm_data *d, uint32_t code, const void *data,
	uint32_t len)
{
	struct gm_msg *m;
	int i;

	/*  Context wakeups not yet taken by the host merge into one.  */
	if (code == GMMSG_CXWAKE && len == 4) {
		for (i = 0; i < d->msgq_n; i++) {
			m = &d->msgq[(d->msgq_head + i) % GM_MSGQ];
			if (m->code == GMMSG_CXWAKE && m->len == 4) {
				int j;
				for (j = 0; j < 4; j++)
					m->data[j] |= ((const uint8_t *) data)[j];
				return;
			}
		}
	}

	if (d->msgq_n >= GM_MSGQ) {
		debugmsg(d->subsys, "", VERBOSITY_ERROR,
		    "message %i lost", (int) code);
		return;
	}
	m = &d->msgq[(d->msgq_head + d->msgq_n++) % GM_MSGQ];
	m->code = code;
	if (len > sizeof(m->data))
		len = sizeof(m->data);
	m->len = len;
	if (len > 0)
		memcpy(m->data, data, len);
}

static uint32_t gm_cxbuf_of(struct sgi_gm_data *d, uint32_t cx);

/*
 *  A message 61 (context, last) is about to go to the host: the next
 *  piece of that context's hits goes to the first half of its readback
 *  buffer, with its byte count at +4 and the bytes from +8.  The kernel
 *  copies it to the pick buffer, as much as fits (it tells endpick() if
 *  not all did), before it takes another message.  Returns last: the one
 *  with nothing more to follow, which wakes the program.  Without a usable
 *  buffer the hits are dropped, and the message is the last.
 */
static int gm_fbdata(struct sgi_gm_data *d, uint32_t cx)
{
	uint8_t b[GM_CXBUF_HALF - 8];
	uint32_t buf = gm_cxbuf_of(d, cx);
	int n = 0, left = 0;

	if (d->gt != NULL && cx < GM_NCX) {
		n = dev_sgi_gt_takehits(d->gt, cx, b, sizeof(b), &left);
		if (buf == 0 || (uint64_t) buf + GM_CXBUF_HALF >
		    (uint64_t) d->machine->physical_ram_in_mb << 20) {
			while (left > 0)
				dev_sgi_gt_takehits(d->gt, cx, b, sizeof(b),
				    &left);
			n = 0;
		}
	}
	if (buf == 0)
		return 1;
	debugmsg(d->subsys, "", VERBOSITY_DEBUG, "context %i: %i bytes of "
	    "hits, %i more", (int) cx, n, left);
	if (n > 0)
		gm_mem(d, buf + 8, b, n, 1);
	gm_wr32(d, buf + 4, n);
	gm_wr32(d, buf, 1);
	return left == 0;
}

/*  Gives the host the next message, when it has taken the one before.  */
static void gm_msg_deliver(struct sgi_gm_data *d)
{
	uint32_t a = GMCOMM_ADDR + GMCOMM_MSG;
	struct gm_msg *m;
	int more = 0;

	if (d->msgq_n == 0 || gm_rd32(d, a) != 0)
		return;

	m = &d->msgq[d->msgq_head];
	d->msgq_head = (d->msgq_head + 1) % GM_MSGQ;
	d->msgq_n--;

	if (m->code == GMMSG_FBDATA) {
		m->data[7] = gm_fbdata(d, m->data[3]);
		more = !m->data[7];
	}
	gm_wr32(d, a + 4, m->code);
	gm_wr32(d, a + 8, m->len);
	if (m->len > 0)
		gm_mem(d, a + 12, m->data, m->len, 1);
	gm_wr32(d, a, 1);
	debugmsg(d->subsys, "", VERBOSITY_DEBUG, "message %i to the host",
	    (int) m->code);
	if (more) {
		uint8_t next[8];
		memcpy(next, m->data, sizeof(next));
		gm_msg(d, GMMSG_FBDATA, next, sizeof(next));
	}
	if (d->intr != NULL)
		d->intr(d->intr_extra, 2);
}


/*****************************************************************************/
/*  The GM's DRAM  */


static uint32_t dram_rd32(struct sgi_gm_data *d, uint32_t ofs)
{
	uint8_t *p = d->dram + (ofs & (GM_DRAM_SIZE - 4));
	return ((uint32_t) p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3];
}

static void dram_wr32(struct sgi_gm_data *d, uint32_t ofs, uint32_t v)
{
	uint8_t *p = d->dram + (ofs & (GM_DRAM_SIZE - 4));
	p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v;
}

/*
 *  A readback: the GL zeroes word 0 of its context buffer, asks, and
 *  spins until the word is non-zero; data follows at +8.  Nothing is
 *  known yet, so the answer is all zeros.
 */
/*
 *  The readback buffer of a context, from the table in the GM
 *  status block, or 0 if it is not one: 0 for a context that IRIX has not
 *  set up yet, where the writes would land on the exception vectors and
 *  crash the kernel.
 */
static uint32_t gm_cxbuf_of(struct sgi_gm_data *d, uint32_t cx)
{
	uint32_t buf;
	uint64_t ram = (uint64_t) d->machine->physical_ram_in_mb << 20;

	if (cx >= 16)
		return 0;
	buf = gm_rd32(d, GMCOMM_ADDR + GMCOMM_ALIVE + GMSTAT_CXBUF + 4 * cx);
	if (buf < 0x1000 || (uint64_t) buf + 8 + 4 * 16 > ram) {
		debugmsg(d->subsys, "", VERBOSITY_WARNING, "context %i's "
		    "readback buffer is at 0x%08x: nothing written", (int) cx,
		    buf);
		return 0;
	}
	return buf;
}

/*  The same, of the current context.  */
static uint32_t gm_cxbuf(struct sgi_gm_data *d)
{
	return gm_cxbuf_of(d, dram_rd32(d, GMDRAM_CX));
}

/*  Copies a whole context buffer, up to the end of RAM.  */
static void gm_cxbuf_copy(struct sgi_gm_data *d, uint32_t cx, uint8_t *p,
	size_t len, int writeflag)
{
	uint32_t buf = gm_cxbuf_of(d, cx);
	uint64_t ram = (uint64_t) d->machine->physical_ram_in_mb << 20;

	if (buf == 0)
		return;
	if (buf + (uint64_t) len > ram)
		len = ram - buf;
	gm_mem(d, buf, p, len, writeflag);
}

static void gm_readback(struct sgi_gm_data *d, uint32_t what)
{
	static const uint8_t zero[GM_CXBUF_HALF - 8];
	uint32_t buf = gm_cxbuf(d);
	uint64_t ram = (uint64_t) d->machine->physical_ram_in_mb << 20;
	size_t len = sizeof(zero);

	if (buf == 0)
		return;
	debugmsg(d->subsys, "", VERBOSITY_INFO, "readback 0x%x into 0x%08x",
	    what, buf);
	/*  What a readback does not answer reads as zeros, not as whatever
	    pick() or feedback() records gm_fbdata() last left in the buffer.
	    The first half only, and no further than RAM (gm_cxbuf() leaves
	    at least the 16 words after the header).  */
	if ((uint64_t) buf + 8 + len > ram)
		len = (size_t) (ram - buf - 8);
	gm_mem(d, buf + 8, (uint8_t *) zero, len, 1);
	if (what == 0x1e && d->gt != NULL) {
		/*  getcpos: the character position, screen x and y +
		    0x400, halfwords.  */
		int x, y;
		dev_sgi_gt_getcpos(d->gt, &x, &y);
		gm_wr32(d, buf + 8, ((uint32_t) (x & 0xffff) << 16) |
		    ((y + 0x400) & 0xffff));
	}
	if (what == 0x22 && d->gt != NULL) {
		/*  The colour and the writemask, 8 halfwords.  */
		uint16_t h[8];
		int i;
		dev_sgi_gt_getstate(d->gt, h);
		for (i = 0; i < 4; i++)
			gm_wr32(d, buf + 8 + 4 * i,
			    ((uint32_t) h[2 * i] << 16) | h[2 * i + 1]);
	}
	if (what == 0x4d && d->gt != NULL) {
		/*  getgpos: 4 floats.  */
		uint32_t f[4];
		int i;
		dev_sgi_gt_getgpos(d->gt, f);
		for (i = 0; i < 4; i++)
			gm_wr32(d, buf + 8 + 4 * i, f[i]);
	}
	if (what == 0x10 && d->gt != NULL) {
		/*  getmatrix: 16 floats, row by row, and then the normal
		    matrix's 9, which gl_getnormalmatrix() (0x0f01264c) reads
		    at +72.  mmode() does, when the projection has changed:
		    it reads every matrix of the stack, multiplies it, and
		    sends both kinds back.  */
		uint32_t m[25];
		int i;
		dev_sgi_gt_getmatrix(d->gt, m);
		for (i = 0; i < 25 && (uint64_t) buf + 12 + 4 * i <= ram; i++)
			gm_wr32(d, buf + 8 + 4 * i, m[i]);
	}
	gm_wr32(d, buf, 1);
}

/*
 *  readpixels() and readRGB() (GM command 0xa): n pixels from the
 *  character position to the right, which then moves past them, into
 *  the context's readback buffer: the byte count at +4, the pixels from
 *  +8 (colour indices as halfwords, or RGB as 0xAABBGGRR words).
 */
static void gm_readpix(struct sgi_gm_data *d)
{
	uint32_t buf = gm_cxbuf(d), w = 0;
	uint64_t ram = (uint64_t) d->machine->physical_ram_in_mb << 20;
	int n, rgb, i, x, y, sz;

	if (buf == 0 || d->p->gmarg_n < 4 || d->gt == NULL)
		return;
	n = d->p->gmarg[0];
	rgb = d->p->gmarg[3] == 20;
	sz = rgb? 4 : 2;
	/*  n is the guest's: no more than the first half holds after its
	    8-byte header (3068 indices or 1534 RGB pixels, more than a
	    1280-pixel row), so the second half is never overwritten.  */
	if (n * sz > GM_CXBUF_HALF - 8)
		n = (GM_CXBUF_HALF - 8) / sz;
	if ((uint64_t) buf + 8 + n * sz > ram)
		return;
	dev_sgi_gt_getcpos(d->gt, &x, &y);
	debugmsg(d->subsys, "", VERBOSITY_INFO, "read%s of %i pixels at "
	    "%i, %i", rgb? "RGB" : "pixels", n, x, y);
	for (i = 0; i < n; i++) {
		uint32_t v = dev_sgi_gt_readrow(d->gt, x + i, y, rgb);
		if (rgb)
			gm_wr32(d, buf + 8 + 4 * i, v);
		else {
			w = (i & 1)? w | v : v << 16;
			if (i & 1)
				gm_wr32(d, buf + 8 + 2 * (i - 1), w);
		}
	}
	if (!rgb && (n & 1))
		gm_wr32(d, buf + 8 + 2 * (n - 1), w);
	dev_sgi_gt_movecpos(d->gt, n);
	gm_wr32(d, buf + 4, n * sz);
	gm_wr32(d, buf, 1);
}

/*
 *  writepixels() and writeRGB(): n pixels from the character position to the
 *  right, which then moves past them.
 */
static void gm_writepix(struct sgi_gm_data *d, int dma)
{
	uint16_t *a = d->p->gmarg + (dma? 1 : 0);
	uint32_t buf = gm_cxbuf(d), v;
	uint64_t ram = (uint64_t) d->machine->physical_ram_in_mb << 20;
	uint8_t b[4];
	int i, x, y, sz = 4, n = a[0];

	if (d->gt == NULL)
		return;
	if (dma) {
		if (n > 0 && a[1] < 4 * n)
			sz = 2;
		if (n * sz > a[1])
			n = a[1] / sz;
		if (n * sz > GM_CXBUF_HALF - 8)
			n = (GM_CXBUF_HALF - 8) / sz;
		if (buf == 0 || (uint64_t) buf + 8 + n * sz > ram)
			return;
	} else if (n > (d->p->gmarg_n - 2) / 2)
		n = (d->p->gmarg_n - 2) / 2;
	if (!dev_sgi_gt_getcpos(d->gt, &x, &y))
		return;
	for (i = 0; i < n; i++) {
		if (dma) {
			gm_mem(d, buf + 8 + i * sz, b, sz, 0);
			v = sz == 2? (uint32_t) (b[0] << 8) | b[1] : ((uint32_t) b[0] << 24) |
			    (b[1] << 16) | (b[2] << 8) | b[3];
		} else
			v = ((uint32_t) a[2 + 2 * i] << 16) | a[3 + 2 * i];
		if (x + i < GM_XSIZE)
			dev_sgi_gt_writeraw(d->gt, x + i, y, v);
	}
	dev_sgi_gt_movecpos(d->gt, n);
}

/*
 *  A pixel DMA (lrectwrite(), rectwrite(), lrectread() ...): the arguments
 *  are a list of halfwords, made by IRIX's gt_rectop().  The header, 8: x,
 *  y + 0x400 (from the bottom), rows a band and pixels a row (both on the
 *  screen, zoomed), y zoom, x zoom (rectzoom()), the memory's rows a band
 *  and halfwords a row: twice the pixels if they are 32 bits (0xAABBGGRR),
 *  as many if they are 16 (colour indices).  Then up to 204 bands of 20,
 *  each whole rows up to about 8 KB: the first and the last row on the
 *  screen (+ 0x400) and three pieces of host memory, each its offset,
 *  physical address and length, two halfwords each; length 0: not used.
 *  0xffff ends the list.  The GM answers with message 63: status, bytes.
 */
#define	GM_BAND		20
static void gm_pixdma(struct sgi_gm_data *d, uint32_t code)
{
	uint32_t bytes = 0, paddr, len;
	uint8_t reply[8], px[4];
	uint16_t *a = d->p->gmarg;
	int i, j, x0 = (int16_t) a[0];
	int yz = a[4] > 0? a[4] : 1, xz = a[5] > 0? a[5] : 1;
	int w = a[3] / xz;		/*  pixels a row in memory  */
	int size = a[7] >= 2 * w? 4 : 2;

	/*  No more than the screen's pixels are moved from or to memory, or
	    drawn, by one command, so that a bad list cannot run the loops
	    below for minutes.  (IRIX's lists have no more.)  The pieces are
	    still counted in the reply.  */
	int left = GM_XSIZE * GM_YSIZE, draw = GM_XSIZE * GM_YSIZE, cut = 0;

	debugmsg(d->subsys, "", VERBOSITY_DEBUG, "pixel DMA %s: %i pixels a "
	    "row at %i, %i, %i bits, zoom %i, %i", code == GMCMD_PIXDMA_R?
	    "read" : "write", w, x0, (int) a[1] - 0x400, size * 8, xz, yz);

	for (i = 8; i + GM_BAND <= d->p->gmarg_n && a[i] != 0xffff;
	    i += GM_BAND) {
		int y0 = (int) a[i] - 0x400, y1 = (int) a[i + 1] - 0x400;
		int step = y1 < y0? -1 : 1, rows = (y1 - y0) * step + 1;
		int col = 0, row = 0;	/*  on the screen, from x0, y0  */

		for (j = i + 2; j < i + GM_BAND; j += 6) {
			uint32_t k;
			paddr = (a[j + 2] << 16) | a[j + 3];
			len = (a[j + 4] << 16) | a[j + 5];
			for (k = 0; k + size <= len && row < rows && w > 0 &&
			    !cut && d->gt != NULL; k += size) {
				int x = x0 + col, y = y0 + step * row, xx, yy;
				int n = rows - row < yz? rows - row : yz;

				if (left -- <= 0) {
					cut = 1;
					break;
				}
				if (code == GMCMD_PIXDMA_R) {
					if (size == 4)
						dev_sgi_gt_readpixel(d->gt,
						    x, y, px);
					else {
						unsigned v = dev_sgi_gt_readpix(
						    d->gt, x, y, 0);
						px[0] = v >> 8; px[1] = v;
					}
					gm_mem(d, paddr + k, px, size, 1);
				} else {
					gm_mem(d, paddr + k, px, size, 0);
					/*  Zoomed: a block of n rows.  */
					if (step < 0)
						y -= n - 1;
					for (yy = y < 0? 0 : y; yy < y + n &&
					    yy < GM_YSIZE; yy++)
						for (xx = x < 0? 0 : x; xx < x + xz &&
						    xx < GM_XSIZE; xx++) {
							if (draw -- <= 0) {
								cut = 1;
								break;
							}
							if (size == 4)
								dev_sgi_gt_writepixel(
								    d->gt, xx, yy, px);
							else
								dev_sgi_gt_writeindex(
								    d->gt, xx, yy,
								    (px[0] << 8) |
								    px[1]);
						}
				}
				col += xz;
				if (col >= w * xz) {
					col = 0;
					row += yz;
				}
			}
			bytes += len;
		}
	}

	if (cut)
		debugmsg(d->subsys, "", VERBOSITY_WARNING, "pixel DMA of more "
		    "than the screen's pixels: the rest is not moved");

	memset(reply, 0, sizeof(reply));
	reply[4] = bytes >> 24; reply[5] = bytes >> 16;
	reply[6] = bytes >> 8; reply[7] = bytes;
	gm_msg(d, GMMSG_DMADONE, reply, 8);
	gm_msg_deliver(d);
}

/*
 *  endpick() and the like (GM function 0x43): the hits, in one or more
 *  messages 61, see gm_fbdata().  (The real GM sends each record when it
 *  is made.)  libgl also ends picking for a moment around functions that
 *  read something back.  feedback()'s records come the same way.
 */
static void gm_endpick(struct sgi_gm_data *d)
{
	uint32_t cx = dram_rd32(d, GMDRAM_CX);
	uint8_t reply[8];

	/*  The message goes out even if there is no readback buffer, or the
	    program would sleep in the kernel for ever.  (IRIX has its own
	    pointers to the 16 buffers, set at boot with the GM's table.)  */
	if (cx >= GM_NCX)
		return;
	if (d->gt != NULL)
		dev_sgi_gt_names(d->gt, GT_FN_ENDPICK, 0);
	memset(reply, 0, sizeof(reply));
	reply[3] = cx;
	reply[7] = 1;
	gm_msg(d, GMMSG_FBDATA, reply, 8);
	gm_msg_deliver(d);
}

/*
 *  bbox2()'s answer (GM function 0x45; see gt_bbox() in dev_sgi_gt.c): the
 *  byte count at +4, the box's corners from +8, then the word at 0 that
 *  libgl spins on.
 */
static void gm_box(struct sgi_gm_data *d)
{
	uint32_t buf = gm_cxbuf(d);
	uint16_t h[GM_BOXMAX];
	uint64_t ram = (uint64_t) d->machine->physical_ram_in_mb << 20;
	int i, n;

	if (buf == 0 || (uint64_t) buf + 8 > ram)
		return;
	n = d->gt != NULL? dev_sgi_gt_box(d->gt, h, GM_BOXMAX) : 0;
	/*  No room: no corners, but an answer, since libgl waits for one.  */
	if ((uint64_t) buf + 8 + 2 * GM_BOXMAX > ram)
		n = 0;
	for (i = 0; i + 1 < n; i += 2)
		gm_wr32(d, buf + 8 + 2 * i, (uint32_t) h[i] << 16 | h[i + 1]);
	gm_wr32(d, buf + 4, 2 * n);
	gm_wr32(d, buf, 1);
}

/*  A GM command (opcode 0x37), with the halfwords sent before it.  */
/*
 *  Pixels between the screen and the context's readback buffer (GM commands
 *  0x6d and 0x6e, _frectread() and _fwriterect() in gm2_7.u): the header of
 *  a pixel DMA, x, y + 0x400, rows, pixels a row, 1, 1, rows, halfwords a
 *  row.  The rows go up from y, without gaps between them.
 */
static void gm_rect53(struct sgi_gm_data *d, int write)
{
	uint64_t ram = (uint64_t) d->machine->physical_ram_in_mb << 20;
	uint16_t *a = d->p->gmarg;
	uint32_t buf = gm_cxbuf(d), k;
	int w, h, size, x, y;
	uint8_t px[4];

	if (buf == 0 || d->p->gmarg_n < 8 || d->gt == NULL)
		return;
	h = a[2]; w = a[3];
	size = a[7] >= 2 * w? 4 : 2;
	/*  No more than the context's buffer holds.  */
	if (w == 0 || w > GM_XSIZE)
		w = h = 0;
	else if (h > (GM_CXBUF_SIZE - 8) / (w * size))
		h = (GM_CXBUF_SIZE - 8) / (w * size);
	if ((uint64_t) buf + 8 + (uint32_t) (w * h * size) > ram)
		return;
	for (k = buf + 8, y = 0; y < h; y++)
		for (x = 0; x < w; x++, k += size) {
			int sx = (int16_t) a[0] + x, sy = a[1] - 0x400 + y;
			if (write) {
				gm_mem(d, k, px, size, 0);
				if (size == 4)
					dev_sgi_gt_writepixel(d->gt, sx, sy, px);
				else
					dev_sgi_gt_writeindex(d->gt, sx, sy,
					    (px[0] << 8) | px[1]);
			} else {
				if (size == 4)
					dev_sgi_gt_readpixel(d->gt, sx, sy, px);
				else {
					unsigned v = dev_sgi_gt_readpix(d->gt,
					    sx, sy, 0);
					px[0] = v >> 8; px[1] = v;
				}
				gm_mem(d, k, px, size, 1);
			}
		}
	if (!write)
		gm_wr32(d, buf + 4, w * h * size);
	gm_wr32(d, buf, 1);
}

/*
 *  Contexts in main memory.  When a 17th GL program wants one, the kernel
 *  has the state of another copied to 32 KB of its memory (token 0xc7 after
 *  function 0x3d, gtx_store_pcx()) and later brings it back into some
 *  context (function 0x3e, gtx_load_pcx()); both are answered with message
 *  66 and the size.  The memory only gets a mark here; what a context is
 *  made of stays with us until it is loaded.  (The state of a program that
 *  is killed before that stays, too, until GM_NSAVED are waiting: then the
 *  oldest goes.)
 */
static void gm_cxmoved(struct sgi_gm_data *d, uint32_t bytes)
{
	uint8_t m[4];

	m[0] = bytes >> 24; m[1] = bytes >> 16; m[2] = bytes >> 8; m[3] = bytes;
	gm_msg(d, GMMSG_CXMOVED, m, 4);
	gm_msg_deliver(d);
}

static void gm_storecx53(struct sgi_gm_data *d, uint32_t cx)
{
	uint64_t ram = (uint64_t) d->machine->physical_ram_in_mb << 20;
	struct gm_savedcx *s;
	int i, slot = 0;

	if (cx >= GM_NCX || d->pages < 0x1000 || (uint64_t) d->pages + 8 > ram) {
		gm_cxmoved(d, 0);
		return;
	}
	for (i = 0; i < GM_NSAVED; i++) {
		if (d->saved[i] == NULL || d->saved[i]->gen == 0) {
			slot = i;
			break;
		}
		if (d->saved[i]->gen < d->saved[slot]->gen)
			slot = i;
	}
	s = d->saved[slot];
	if (s == NULL) {
		CHECK_ALLOCATION(s = (struct gm_savedcx *) malloc(sizeof(*s)));
		CHECK_ALLOCATION(s->gt = malloc(dev_sgi_gt_cxsize()));
		d->saved[slot] = s;
	}
	if (++d->savedgen == 0)
		d->savedgen = 1;
	s->gen = d->savedgen;
	s->pipe = d->pipe[cx];
	s->cycle = d->cycle[cx];
	s->cyclewid = d->cyclewid[cx];
	dev_sgi_gt_copycx(d->gt, cx, s->gt, 0);
	memset(s->cxbuf, 0, sizeof(s->cxbuf));
	gm_cxbuf_copy(d, cx, s->cxbuf, sizeof(s->cxbuf), 0);
	gm_wr32(d, d->pages, GM_STATE_MAGIC << 16 | slot);
	gm_wr32(d, d->pages + 4, s->gen);
	debugmsg(d->subsys, "", VERBOSITY_INFO, "context %i stored (%u)",
	    (int) cx, (unsigned) s->gen);
	gm_cxmoved(d, 8);
}

static void gm_loadcx53(struct sgi_gm_data *d, uint32_t cx, uint32_t bytes)
{
	uint64_t ram = (uint64_t) d->machine->physical_ram_in_mb << 20;
	uint32_t gen = 0, mark;
	struct gm_savedcx *s = NULL;

	if (d->pages >= 0x1000 && (uint64_t) d->pages + 8 <= ram &&
	    (mark = gm_rd32(d, d->pages)) >> 16 == GM_STATE_MAGIC &&
	    (mark & 0xffff) < GM_NSAVED) {
		gen = gm_rd32(d, d->pages + 4);
		s = d->saved[mark & 0xffff];
	}
	if (cx < GM_NCX && gen != 0 && s != NULL && s->gen == gen) {
		d->pipe[cx] = s->pipe;
		d->cycle[cx] = s->cycle;
		d->cyclewid[cx] = s->cyclewid;
		dev_sgi_gt_copycx(d->gt, cx, s->gt, 1);
		gm_cxbuf_copy(d, cx, s->cxbuf, sizeof(s->cxbuf), 1);
		s->gen = 0;
		debugmsg(d->subsys, "", VERBOSITY_INFO, "context %i loaded "
		    "(%u)", (int) cx, (unsigned) gen);
	} else
		debugmsg(d->subsys, "", VERBOSITY_WARNING, "context %i: the "
		    "state to load (%u) is not known", (int) cx, (unsigned) gen);
	gm_cxmoved(d, bytes);
}

/*
 *  The video registers (_setmon() and _getmon() in gm2_7.u): the timing and
 *  the sync (0x18), the clock (0x1a), and at 0x19 stereo and more, of which
 *  bit 0 shows the picture; then the cursor's offsets.  They are kept for
 *  getvideo() and getmonitor(), but only that bit does something here: a
 *  window on the host has no video timing.
 */
static void gm_setmon(struct sgi_gm_data *d, const uint16_t *a)
{
	d->mon[0] = a[0] & 0xff;
	d->mon[1] = a[1] & 0x9f;	/*  5 and 6 only strobe the clock  */
	d->mon[2] = a[2] & 0xff;
	if (a[3] != 0 || a[4] != 0) {
		d->mon[3] = a[3];
		d->mon[4] = a[4];
	}
	dev_sgi_gt_blank(d->gt, !(d->mon[2] & 1));
}

/*  _do_blank_screen() in gm2_7.u.  */
static void gm_blank53(struct sgi_gm_data *d)
{
	d->mon[2] &= ~1;
	if (!d->gl_blank && d->kernel_blank == 0)
		d->mon[2] |= 1;
	dev_sgi_gt_blank(d->gt, !(d->mon[2] & 1));
}

/*
 *  blink() (_blink() in gm2_7.u): a colour that changes to another and back
 *  every so many retraces.  0 retraces: no longer, and its own colour is
 *  back; 0xffff: the same for all of the context's.  One that blinks already
 *  gets the new rate and other colour, but keeps its own.
 */
static void gm_blink53(struct sgi_gm_data *d, uint16_t cx, const uint16_t *a)
{
	uint32_t other = (uint32_t) a[2] << 16 | a[3];
	struct gm_blink *b;
	int i, k = 0, found = 0;

	for (i = 0; i < d->n_blink; i++) {
		b = &d->blink[i];
		if (a[0] == 0xffff? b->cx == cx : b->index == a[1]) {
			found = 1;
			if (a[0] == 0 || a[0] == 0xffff) {
				dev_sgi_gt_mapcolor(d->gt, b->index, b->rgb[0]);
				continue;
			}
			b->rate = a[0];
			b->rgb[1] = other;
		}
		d->blink[k++] = *b;
	}
	d->n_blink = k;
	if (found || a[0] == 0 || a[0] == 0xffff || k >= GM_NBLINK)
		return;
	b = &d->blink[d->n_blink++];
	b->cx = cx;
	b->rate = b->left = a[0];
	b->index = a[1];
	b->rgb[0] = (uint32_t) a[4] << 16 | a[5];
	b->rgb[1] = other;
	b->other = 0;
}

/*  Colours that blink and maps that cycle, at the retrace (_do_cycle()).  */
static void gm_cycle53(struct sgi_gm_data *d)
{
	int i;

	for (i = 0; i < GM_NCX; i++) {
		struct gm_cycle *c = &d->cycle[i];
		if (c->left == 0 || --c->left != 0)
			continue;
		c->map = c->next[c->map] % GM_NMAPS;
		c->left = c->len[c->map];
		dev_sgi_gt_smallmap(d->gt, d->cyclewid[i], c->map);
	}
	for (i = 0; i < d->n_blink; i++) {
		struct gm_blink *b = &d->blink[i];
		if (--b->left != 0)
			continue;
		b->left = b->rate;
		b->other = !b->other;
		dev_sgi_gt_mapcolor(d->gt, b->index, b->rgb[b->other]);
	}
}

/*  5.3's microcode starts: what lasts from one command to the next.  */
static void gm_reset53(struct sgi_gm_data *d)
{
	d->gl_blank = d->kernel_blank = 0;
	d->n_blink = 0;
	memset(d->cycle, 0, sizeof(d->cycle));
	memset(d->cyclewid, 0, sizeof(d->cyclewid));
	/*  The 60 Hz monitor's, as setmonitor(HZ60) in 5.3's libgl.so sends
	    them.  (_gm_init() blanks the screen until X asks for it.  Here
	    the text console stays until X draws.)  */
	d->mon[0] = 0xf0;
	d->mon[1] = 0;
	d->mon[2] = 1;
	d->mon[3] = 0x12a;
	d->mon[4] = 0x405;
	if (d->gt != NULL)
		dev_sgi_gt_blank(d->gt, 0);
}

/*
 *  What IRIX 5.3's microcode for the GM (/usr/gfx/ucode/gm2_7.u, which has
 *  symbols) does otherwise than 3.3.2's gm.u.  Its kernel says that it is
 *  there with function 0x8d, which gm.u doesn't have.
 *
 *	o)  Message 55 says which display IDs were swapped, not which
 *	    contexts, and the number of the retrace.
 *	o)  The display mode (which bank, which aux planes) belongs to a
 *	    display ID, not to a context.
 *	o)  Functions 0x14, 0x15, 0x1d, 0x2b, 0x33 and 0x34 are done at the
 *	    next vertical retrace, in order (_retrace_functions).  (Here
 *	    0x14, 0x15, 0x1d and 0x33 are done at once.)
 *
 *  Returns 0 if the command is as in gm.u, 1 if it is done, 2 if its arguments
 *  are gone already.
 */
static int gm_command53(struct sgi_gm_data *d, uint32_t code)
{
	uint16_t *a = d->p->gmarg;
	int n = d->p->gmarg_n;

	switch (code) {
	case GMCMD_RECT_R:
	case GMCMD_RECT_W:
		gm_rect53(d, code == GMCMD_RECT_W);
		return 1;
	case GMCMD_PATTERN_ON:
	case GMCMD_PATTERN_OFF:
		dev_sgi_gt_pattern_on(d->gt, code == GMCMD_PATTERN_ON);
		return 1;
	case GMCMD_READBACK:
		break;
	default:
		return 0;
	}
	if (n < 1)
		return 1;

	switch (a[0]) {
	case GMFN_ACTIVATE:
		/*  _activate_cm(): the last thing that the kernel sends when
		    it switches contexts.  Only now does the GM go on with
		    what the process had sent of a command when it was
		    stopped, which must not be mixed with the kernel's own
		    commands since token 0xc5.  */
		d->p->gmarg_n = 0;
		d->p = &d->pipe[d->pipecx];
		gm_msg(d, GMMSG_CXDONE, NULL, 0);
		gm_msg_deliver(d);
		return 2;
	case GMFN_RETRACE:
	case GMFN_SWAP53:
		if (n < (a[0] == GMFN_SWAP53? 6 : 2))
			return 1;
		if (d->rq_n < GM_RQMAX)
			memcpy(d->rq[d->rq_n++].a, a, sizeof(d->rq[0].a));
		else
			debugmsg(d->subsys, "", VERBOSITY_WARNING,
			    "function 0x%x lost: too many for one retrace",
			    a[0]);
		return 1;
	case GMFN_KILLSWAP:
		if (n >= 2) {
			int i;
			for (i = 0; i < d->rq_n; i++)
				if (d->rq[i].a[0] == GMFN_SWAP53 &&
				    d->rq[i].a[1] == a[1]) {
					d->rq[i].a[2] = d->rq[i].a[3] = 0;
					break;
				}
		}
		return 1;
	case GMFN_PAGETABLE:
		d->pages = n >= 6? ((uint32_t) a[4] << 16 | a[5]) : 0;
		return 1;
	case GMFN_LOADCX:
		if (n >= 3)
			gm_loadcx53(d, a[1], a[2]);
		return 1;
	case GMFN_XMAPMODE:
		if (n >= 4)
			dev_sgi_gt_displaymode(d->gt, a[1], a[3]);
		return 1;
	case GMFN_GAMMA:
		if (n >= 1 + 3 * 256)
			dev_sgi_gt_gamma(d->gt, a + 1);
		return 1;
	case GMFN_LOADCURSOR:
		/*  Length, slot, glyph.  Which slot is shown the kernel
		    says in GMSTAT_CURSOR.  */
		if (n >= 3 + 512)
			memcpy(d->glyphs[a[2] % GM_GLYPHS], a + 3,
			    sizeof(d->glyphs[0]));
		gm_readback(d, GMFN_LOADCURSOR);
		return 1;
	case GMFN_BLANK:
		if (n >= 2) {
			d->gl_blank = a[1] == 0;
			gm_blank53(d);
		}
		return 1;
	case GMFN_BLINK:
		if (n >= 7)
			gm_blink53(d, dram_rd32(d, GMDRAM_CX), a + 1);
		return 1;
	case GMFN_CYCLEMAP:
		if (n >= 4 && dram_rd32(d, GMDRAM_CX) < GM_NCX) {
			struct gm_cycle *c = &d->cycle[dram_rd32(d, GMDRAM_CX)];
			c->map = a[2] % GM_NMAPS;
			c->len[c->map] = c->left = a[1];
			c->next[c->map] = a[3];
		}
		return 1;
	case GMFN_LOADWID:
		if (n >= 2 && dram_rd32(d, GMDRAM_CX) < GM_NCX)
			d->cyclewid[dram_rd32(d, GMDRAM_CX)] = a[1];
		return 1;	/*  only the WID, and no answer; 3.3.2's is
				    another function (cx, WID)  */
	case GMFN_INITCX: case GMFN_INITCX2:
		if (n >= 2 && a[1] < GM_NCX)
			memset(&d->cycle[a[1]], 0, sizeof(d->cycle[0]));
		return 1;
	case GMFN_SETMON:
		if (n >= 6)
			gm_setmon(d, a + 1);
		return 1;
	case GMFN_GETMON:
		{
			uint32_t buf = gm_cxbuf(d);
			gm_readback(d, GMFN_GETMON);
			if (buf != 0) {
				gm_wr32(d, buf + 8, (uint32_t) d->mon[0] << 16 |
				    d->mon[1]);
				gm_wr32(d, buf + 12, (uint32_t) d->mon[2] << 16 |
				    d->mon[3]);
				gm_wr32(d, buf + 16, (uint32_t) d->mon[4] << 16);
				gm_wr32(d, buf + 4, 10);
			}
		}
		return 1;
	case GMFN_GETMAP:
		if (n >= 4) {
			uint32_t buf = gm_cxbuf(d);
			int i, cnt = a[3];
			if (cnt > (GM_CXBUF_HALF - 8) / 4)
				cnt = (GM_CXBUF_HALF - 8) / 4;
			gm_readback(d, GMFN_GETMAP);
			for (i = 0; i < cnt && buf != 0; i++)
				gm_wr32(d, buf + 8 + 4 * i,
				    dev_sgi_gt_getmap(d->gt, a[2] + i, a[1]));
			if (buf != 0)
				gm_wr32(d, buf + 4, 4 * cnt);
		}
		return 1;
	case GMFN_AUXCOLOR: case GMFN_MAPCOLOR: case GMFN_WRITEPIX:
	case GT_FN_INITNAMES: case GT_FN_LOADNAME: case GT_FN_PUSHNAME:
	case GT_FN_POPNAME: case GT_FN_FEEDBACK: case GT_FN_PASSTHROUGH:
	case GT_FN_ENDPICK: case GT_FN_BOX: case GT_FN_ENDBOX:
	case 0x1e: case 0x1f: case 0x42:	/*  answered  */
		return 0;
	}
	/*  Not answered, or nothing we do.  */
	debugmsg(d->subsys, "", VERBOSITY_INFO, "function 0x%x (IRIX 5.3): "
	    "nothing done", a[0]);
	return 1;
}

/*  IRIX 5.3's microcode at the vertical retrace (_handle_hires_int()).  */
static void gm_retrace53(struct sgi_gm_data *d)
{
	uint32_t swapped = 0, comm = GMCOMM_ADDR + GMCOMM_ALIVE + GMSTAT_CURSOR;
	uint8_t c[16], m[8];
	uint32_t blank;
	int i, k = 0;

	d->retraces ++;
	gm_cycle53(d);
	blank = gm_rd32(d, GMCOMM_ADDR + GMCOMM_ALIVE + GMSTAT_BLANK);
	if (blank != d->kernel_blank) {
		/*  What the kernel turns on again is on, whatever X said.  */
		if (blank == 0)
			d->gl_blank = 0;
		d->kernel_blank = blank;
		gm_blank53(d);
	}
	for (i = 0; i < d->rq_n; i++) {
		uint16_t *a = d->rq[i].a;
		if (d->msgq_n >= GM_MSGQ - 1 || (a[0] == GMFN_SWAP53 &&
		    (((uint32_t) a[2] << 16) | a[3]) > d->retraces)) {
			d->rq[k++] = d->rq[i];		/*  not yet  */
			continue;
		}
		if (a[0] == GMFN_SWAP53) {
			dev_sgi_gt_displaymode(d->gt, a[1], a[5]);
			swapped |= 1U << (a[1] & 31);
		} else {
			m[0] = m[1] = 0;
			m[2] = a[1] >> 8; m[3] = a[1];
			gm_msg(d, GMMSG_RETRACE, m, 4);
		}
	}
	d->rq_n = k;
	if (swapped != 0) {
		for (i = 0; i < 4; i++) {
			m[i] = swapped >> (24 - 8 * i);
			m[4 + i] = d->retraces >> (24 - 8 * i);
		}
		gm_msg(d, GMMSG_CXWAKE, m, 8);
	}

	gm_mem(d, comm, c, sizeof(c), 0);
	if (memcmp(c, d->cursor, sizeof(c)) == 0)
		return;
	if (c[2] != 0 && (c[1] != d->cursor[1] || d->cursor[2] == 0))
		dev_sgi_gt_loadcursor(d->gt, d->glyphs[c[1] % GM_GLYPHS], 512);
	if (c[2] == 0)
		dev_sgi_gt_loadcursor(d->gt, NULL, 0);
	for (i = 0; i < 3; i++)
		dev_sgi_gt_cursorcolor(d->gt, i + 1, c[7 + 4 * i] |
		    c[6 + 4 * i] << 8 | (uint32_t) c[5 + 4 * i] << 16);
	memcpy(d->cursor, c, sizeof(c));
}

static void gm_gmcommand(struct sgi_gm_data *d, uint32_t code)
{
	uint32_t cx = dram_rd32(d, GMDRAM_CX);
	char args[120];
	int i, n = 0;

	args[0] = '\0';
	for (i = 0; i < d->p->gmarg_n && i < 12; i++)
		n += snprintf(args + n, sizeof(args) - n, " %x", d->p->gmarg[i]);
	debugmsg(d->subsys, "", VERBOSITY_INFO, "GM command 0x%x, context %i,"
	    " %i args:%s%s", code, (int) cx, d->p->gmarg_n, args,
	    d->p->gmarg_n > 12? " ..." : "");

	if (code == GMCMD_READBACK && d->p->gmarg_n == 1 &&
	    d->p->gmarg[0] == GMFN_ACTIVATE && !d->rel53) {
		debugmsg(d->subsys, "", VERBOSITY_INFO, "IRIX 5.3's "
		    "microcode");
		d->rel53 = 1;
		memset(d->cursor, 0, sizeof(d->cursor));
		gm_reset53(d);
		if (d->gt != NULL)
			dev_sgi_gt_rel53(d->gt, 1);
	}
	if (d->rel53 && d->gt != NULL && (n = gm_command53(d, code)) != 0) {
		if (n == 1)
			d->p->gmarg_n = 0;
		return;
	}

	switch (code) {
	case GMCMD_READBACK:
		/*  The kernel's swap with a program's arguments left in the
		    pipe before it?  It isn't done, but the kernel is woken,
		    or it would sleep forever.  (If it is something else, the
		    kernel ignores that.)  */
		n = d->p->gmarg_n - 4;
		if (!d->rel53 && n > 0 && d->p->gmarg[n] == GMFN_SWAP) {
			debugmsg(d->subsys, "", VERBOSITY_INFO,
			    "maybe a swap after %i other arguments", n);
			d->swap_wait |= cx < 16? 1 << cx : 0xffff;
		}
		/*  A GM function: the first argument says which.  */
		if (d->p->gmarg_n >= 2 + 512 && d->p->gmarg[0] == GMFN_LOADCURSOR) {
			if (d->gt != NULL)
				dev_sgi_gt_loadcursor(d->gt, d->p->gmarg + 2,
				    d->p->gmarg_n - 2);
			break;
		}
		if (d->p->gmarg_n >= 4 && d->p->gmarg[0] == GMFN_SWAP) {
			if (d->gt != NULL)
				dev_sgi_gt_swap(d->gt, d->p->gmarg[2],
				    d->p->gmarg[3] != 0);
			gm_readback(d, GMFN_SWAP);
			/*  The kernel sleeps (gfx_lock and the GL mode lock
			    held) until the swap is done, which is at the
			    next vertical retrace: woken at once, a program
			    that swaps in a loop gets them back before the
			    window manager can take them (insect froze
			    4Sight).  */
			d->swap_wait |= cx < 16? 1 << cx : 0xffff;
			break;
		}
		if (d->p->gmarg_n >= 2 && d->p->gmarg[0] == GMFN_INPUTCX)
			break;		/*  libgl doesn't wait  */
		if (d->p->gmarg_n >= 4 && d->p->gmarg[0] == GMFN_AUXCOLOR) {
			if (d->gt != NULL)
				dev_sgi_gt_auxcolor(d->gt, d->p->gmarg[1],
				    (d->p->gmarg[2] << 16) | d->p->gmarg[3]);
			break;
		}
		if (d->p->gmarg_n >= 2 && d->p->gmarg[0] == GMFN_AUXMODE &&
		    d->gt != NULL)
			dev_sgi_gt_auxmode(d->gt, d->p->gmarg[1]);
		if (d->p->gmarg_n >= 4 && d->p->gmarg[0] == GMFN_CURSORCOLOR) {
			if (d->gt != NULL)
				dev_sgi_gt_cursorcolor(d->gt, d->p->gmarg[1],
				    (d->p->gmarg[2] << 16) | d->p->gmarg[3]);
			break;
		}
		if (d->p->gmarg_n >= 3 && d->p->gmarg[0] == GMFN_LOADWID) {
			/*  The context, its WID.  */
			if (d->gt != NULL)
				dev_sgi_gt_loadwid(d->gt, d->p->gmarg[1],
				    d->p->gmarg[2]);
			break;
		}
		if (d->p->gmarg_n >= 1 && d->p->gmarg[0] == GMFN_LOADSTATE) {
			/*  Our record (see token 0xc7): the context to load,
			    the one whose state it is, GM_STATE_MAGIC, the
			    generation.  Anything else resets the context.  */
			uint16_t *a = d->p->gmarg;
			if (d->gt != NULL && d->p->gmarg_n >= 2) {
				if (d->p->gmarg_n >= 6 && a[3] == GM_STATE_MAGIC)
					dev_sgi_gt_loadcx(d->gt, a[1], a[2],
					    ((uint32_t) a[4] << 16) | a[5]);
				else
					dev_sgi_gt_loadcx(d->gt, a[1], -1, 0);
			}
			break;
		}
		if (d->p->gmarg_n >= 1 && d->p->gmarg[0] == GMFN_LOADSTATE2)
			break;		/*  never in our state  */
		if (d->p->gmarg_n >= 4 && d->p->gmarg[0] == GMFN_MAPCOLOR) {
			if (d->gt != NULL)
				dev_sgi_gt_mapcolor(d->gt, d->p->gmarg[1],
				    (d->p->gmarg[2] << 16) | d->p->gmarg[3]);
			break;
		}
		/*  (No readback for the first one: libgl would take that for
		    the answer.)  */
		if (d->p->gmarg_n > 0 && d->p->gmarg[0] == GT_FN_BOX) {
			if (d->gt != NULL)
				dev_sgi_gt_box(d->gt, NULL, 0);
			break;
		}
		if (d->p->gmarg_n > 0 && d->p->gmarg[0] == GT_FN_ENDBOX) {
			gm_box(d);
			break;
		}
		if (d->p->gmarg_n > 0 && d->p->gmarg[0] == GT_FN_ENDPICK) {
			gm_endpick(d);
			d->p->gmarg_n = 0;
			return;
		}
		if (d->p->gmarg_n > 0 && (d->p->gmarg[0] == GT_FN_INITNAMES ||
		    d->p->gmarg[0] == GT_FN_LOADNAME ||
		    d->p->gmarg[0] == GT_FN_PUSHNAME ||
		    d->p->gmarg[0] == GT_FN_POPNAME ||
		    d->p->gmarg[0] == GT_FN_FEEDBACK ||
		    d->p->gmarg[0] == GT_FN_PASSTHROUGH)) {
			if (d->gt != NULL)
				dev_sgi_gt_names(d->gt, d->p->gmarg[0],
				    d->p->gmarg_n > 1? d->p->gmarg[1] : 0);
			break;		/*  libgl doesn't wait  */
		}
		if (d->p->gmarg_n >= 3 && d->p->gmarg[0] == GMFN_WRITEPIX)
			gm_writepix(d, 1);
		gm_readback(d, d->p->gmarg_n > 0? d->p->gmarg[0] : 0);
		break;
	case GMCMD_WRITEPIX:
		if (d->p->gmarg_n >= 2)
			gm_writepix(d, 0);
		break;
	case GMCMD_REGISTER:
		if (d->p->gmarg_n >= 4 && d->gt != NULL)
			dev_sgi_gt_register(d->gt, d->p->gmarg[0],
			    (d->p->gmarg[2] << 16) | d->p->gmarg[3]);
		break;
	case GMCMD_MODE:
		if (d->p->gmarg_n >= 2 && d->gt != NULL)
			dev_sgi_gt_mode(d->gt,
			    (d->p->gmarg[0] << 16) | d->p->gmarg[1]);
		break;
	case GMCMD_CZCLEAR:
		if (d->p->gmarg_n >= 4 && d->gt != NULL)
			dev_sgi_gt_clearvalue(d->gt, (d->p->gmarg[0] & 0xff) |
			    (d->p->gmarg[1] & 0xff) << 8 |
			    (d->p->gmarg[2] & 0xff) << 16 |
			    (uint32_t) (d->p->gmarg[3] & 0xff) << 24);
		break;
	case GMCMD_BITMAP:
	case GMCMD_CHARMAP:
		if (d->gt != NULL)
			dev_sgi_gt_bitmap(d->gt, d->p->gmarg, d->p->gmarg_n);
		break;
	case GMCMD_CLEAR:
		if (d->p->gmarg_n >= 4 && d->gt != NULL)
			dev_sgi_gt_clear(d->gt, (int16_t) d->p->gmarg[0],
			    (int16_t) d->p->gmarg[1] - 0x400, (int16_t) d->p->gmarg[2],
			    (int16_t) d->p->gmarg[3] - 0x400);
		break;
	case GMCMD_VARIABLE:
		if (d->p->gmarg_n >= 2 && d->gt != NULL)
			dev_sgi_gt_variable(d->gt, d->p->gmarg[0], d->p->gmarg[1]);
		break;
	case GMCMD_PATTERN:
		if (d->gt != NULL)
			dev_sgi_gt_pattern(d->gt, d->p->gmarg, d->p->gmarg_n);
		break;
	case GMCMD_SCRMASK:
		if (d->p->gmarg_n >= 4 && d->gt != NULL)
			dev_sgi_gt_scrmask(d->gt, d->p->gmarg[0], d->p->gmarg[1],
			    d->p->gmarg[2], d->p->gmarg[3]);
		break;
	case GMCMD_CHARPOS:
		if (d->p->gmarg_n >= 2 && d->gt != NULL)
			dev_sgi_gt_setcpos(d->gt, (int16_t) d->p->gmarg[0],
			    (int16_t) d->p->gmarg[1] - 0x400);
		break;
	case GMCMD_READPIX:
		gm_readpix(d);
		break;
	case GMCMD_RECTCOPY:
		/*  (5.3's X server adds 0x400 to both y, c2HCopyRect();
		    3.3.2's libgl only to the second.  Inferred: that the
		    first is taken modulo 0x400.)  */
		if (d->rel53)
			d->p->gmarg[1] &= 0x3ff;
		if (d->p->gmarg_n >= 7 && d->gt != NULL)
			dev_sgi_gt_rectcopy(d->gt, (int16_t) d->p->gmarg[0],
			    (int16_t) d->p->gmarg[1], (int16_t) d->p->gmarg[3],
			    (int16_t) d->p->gmarg[2], (int16_t) d->p->gmarg[5],
			    (int16_t) d->p->gmarg[6] - 0x400,
			    d->p->gmarg_n >= 11? (int16_t) d->p->gmarg[9] : 1,
			    d->p->gmarg_n >= 11? (int16_t) d->p->gmarg[4] : 1,
			    d->p->gmarg_n >= 11? (int16_t) d->p->gmarg[10] : 0,
			    d->p->gmarg_n >= 11 && d->p->gmarg[7] == 0);
		break;
	case GMCMD_PIXDMA_W:
	case GMCMD_PIXDMA_R:
		gm_pixdma(d, code);
		d->p->gmarg_n = 0;
		return;
	}

	d->p->gmarg_n = 0;
	if (d->rel53)
		return;

	/*  No message says that a command is done: gm.u sends 55 only in the
	    vertical retrace, for the swaps (_vert_retrace()), and in the
	    kernel only swapbuffers() asks for it.  One sent here would end
	    the swap that the same program has just asked for too early.  */
	gm_msg_deliver(d);
}

/*
 *  Token 0xc7: gl_storestate() (sgigsc 113, from the window manager when
 *  it moves a program to another context; store_cx_buf is GM_CXDATA_ADDR)
 *  reads context w[0]'s state:
 *  IRIX sets flag 8 on that context, puts its number here and sleeps
 *  until message 62 (context, bytes), then copies that many bytes from
 *  store_cx_buf to the caller.  gl_loadstate() later sends them back as
 *  records (a halfword type, a halfword length in bytes, the data):
 *  types 12 to 16 are GE state, 64 and 65 GM state, and after a 64 it
 *  loads the window's WID with gmloadwid().  Our state is one record 64
 *  (all of whose halfwords gl_loadstate() sends): the context it came
 *  from, GM_STATE_MAGIC and a 32-bit generation, for GMFN_LOADSTATE,
 *  while dev_sgi_gt keeps the state itself.  (An answer of 0 bytes
 *  sends no record: the new context then keeps its old state.)
 */
static void gm_storestate(struct sgi_gm_data *d, uint32_t *w, int n,
	uint32_t fmt)
{
	uint64_t ram = (uint64_t) d->machine->physical_ram_in_mb << 20;
	uint32_t buf, size, gen, bytes = 0;
	uint8_t reply[8];

	if (n != 1 || (fmt >> 2) != 2)
		return;
	if (d->rel53) {
		gm_storecx53(d, w[0]);
		return;
	}
	buf = gm_rd32(d, GMCOMM_ADDR + GMCOMM_ALIVE + GMSTAT_STOREBUF);
	size = gm_rd32(d, GMCOMM_ADDR + GMCOMM_ALIVE + GMSTAT_STORESIZE);
	if (d->gt != NULL && w[0] < 16 && size >= 12 && buf >= 0x1000 &&
	    (uint64_t) buf + 12 <= ram) {
		gen = dev_sgi_gt_storecx(d->gt, w[0]);
		gm_wr32(d, buf, (GMFN_LOADSTATE << 16) | 8);
		gm_wr32(d, buf + 4, (w[0] << 16) | GM_STATE_MAGIC);
		gm_wr32(d, buf + 8, gen);
		bytes = 12;
	}
	debugmsg(d->subsys, "", VERBOSITY_INFO, "context %i's state asked "
	    "for: %i bytes", (int) w[0], (int) bytes);
	reply[0] = w[0] >> 24; reply[1] = w[0] >> 16;
	reply[2] = w[0] >> 8; reply[3] = w[0];
	reply[4] = bytes >> 24; reply[5] = bytes >> 16;
	reply[6] = bytes >> 8; reply[7] = bytes;
	gm_msg(d, GMMSG_CXDATA, reply, 8);
	gm_msg_deliver(d);
}

/*  A token (opcode, format, its words) from the pipe.  */
static void gm_token(struct sgi_gm_data *d, uint32_t op, uint32_t fmt,
	uint32_t *w, int n)
{
	int i;

	debugmsg(d->subsys, "token", VERBOSITY_DEBUG, "%03x/%x %08x %08x %08x "
	    "%08x (%i)", op, fmt, w[0], n > 1? w[1] : 0, n > 2? w[2] : 0,
	    n > 3? w[3] : 0, n);

	if (op >= GMOP_GMARG1 && op <= GMOP_GMARG4) {
		/*  Format 0xc (type 3) is a 32-bit word: two halfwords.  */
		for (i = 0; i < n && d->p->gmarg_n < GM_GMARGMAX - 1; i++) {
			if ((fmt >> 2) == 3 && !(d->rel53 &&
			    (d->p->tok_half & (1 << i))))
				d->p->gmarg[d->p->gmarg_n++] = w[i] >> 16;
			d->p->gmarg[d->p->gmarg_n++] = w[i];
		}
		return;
	}

	/*  5.3: x and y (with 0x400 or not), from the window's corner.  */
	if (op == GMOP_GMARGXY && fmt == 9 && n == 2 && d->rel53 &&
	    d->gt != NULL) {
		int o[2];
		dev_sgi_gt_origin(d->gt, &o[0], &o[1]);
		for (i = 0; i < 2 && d->p->gmarg_n < GM_GMARGMAX - 1; i++)
			d->p->gmarg[d->p->gmarg_n++] = w[i] + o[i];
		return;
	}

	/*  The GE makes a word of each pixel (inferred: writepixels() sends
	    the ones left over as words, and nothing else in the GM's command
	    tells writepixels() and writeRGB() apart).  */
	if (op == GMOP_PIXELS && fmt == 0xe) {
		for (i = 0; i < 2 * n && d->p->gmarg_n < GM_GMARGMAX - 1; i++) {
			d->p->gmarg[d->p->gmarg_n++] = 0;
			d->p->gmarg[d->p->gmarg_n++] = w[i / 2] >>
			    (i & 1? 0 : 16);
		}
		return;
	}

	if (d->gt != NULL) {
		dev_sgi_gt_token(d->gt, op, fmt, w, n, d->p->tok_int);
		d->gfx_on = 1;
	}

	switch (op) {
	case GMOP_GMCMD:
		gm_gmcommand(d, w[n - 1]);
		break;
	case 0x10:	/*  getmatrix  */
	case 0x22:	/*  getcolor, getwritemask, gl_dm_save  */
	case 0x4d:	/*  getgpos  */
		gm_readback(d, op);
		break;
	case 0xc7:
		gm_storestate(d, w, n, fmt);
		break;
	}
}

/*  A word written to the pipe at offset ofs.  */
static void gm_pipe(struct sgi_gm_data *d, uint32_t ofs, uint32_t v)
{
	uint32_t op = ofs >> 6, fmt = (ofs >> 2) & 15;
	struct gm_pipestate *ps = d->p;

	/*
	 *  Token 0xc2/8 n (from IRIX, once when context n is created), 0xc5/b
	 *  (before each context switch) and 0xc4/8 n (after it: the context
	 *  the tokens that follow are for; its slot is GMDRAM_CX) stand
	 *  alone: IRIX can write them while a process is half way through a
	 *  token or a GM command, whose words then belong to that process's
	 *  context, and it gets them back when it runs again.
	 */
	if ((op == GMOP_NEWCX || op == GMOP_CX || op == GMOP_SAVECX) &&
	    fmt != (op == GMOP_SAVECX? 0xb : 8) && fmt != 0) {
		/*  (Format 0 is the GM test at boot, which sends every op.)
		    Not the one-word form that IRIX 3.3.2 sends: treated as
		    an ordinary token.  */
		static int warned = 0;
		if (warned < 20) {
			warned ++;
			debugmsg(d->subsys, "", VERBOSITY_WARNING, "context "
			    "token %03x/%x: not the usual form%s", op, fmt,
			    warned == 20? " (no more of these)" : "");
		}
	}
	if (((op == GMOP_NEWCX || op == GMOP_CX) && fmt == 8) ||
	    (op == GMOP_SAVECX && fmt == 0xb)) {
		uint32_t w[1];
		w[0] = v;
		if (v < GM_NCX && op == GMOP_NEWCX) {
			d->pipe[v].tok_n = d->pipe[v].tok_int = 0;
			d->pipe[v].tok_half = 0;
			d->pipe[v].gmarg_n = 0;
			memset(&d->cycle[v], 0, sizeof(d->cycle[v]));
		}
		if (d->gt != NULL)
			dev_sgi_gt_token(d->gt, op, fmt, w, 1, 1);
		debugmsg(d->subsys, "token", VERBOSITY_DEBUG, "%03x/%x %08x",
		    op, fmt, v);
		if (op == GMOP_CX) {
			d->pipecx = v < GM_NCX? v : 0;
			d->p = &d->pipe[d->pipecx];
		}
		/*  5.3's kernel sends commands of its own after 0xc5
		    (gtx_deactivate()), until GMFN_ACTIVATE.  */
		if (d->rel53 && op != GMOP_NEWCX) {
			d->p = &d->pipe[GM_NCX];
			memset(d->p, 0, sizeof(*d->p));
		}
		return;
	}

	/*  A token's leading words go to float slots (+0x00..) or integer
	    slots (+0x20..), one by one; its last word is an integer if
	    the format's type is 2.  */
	if (ps->tok_n < GM_TOKMAX) {
		if (op != 0? (fmt >> 2) == 2 : (ofs & 0x20) != 0)
			ps->tok_int |= 1 << ps->tok_n;
		if (op == 0 && (ofs & 0x30) == 0x20)
			ps->tok_half |= 1 << ps->tok_n;
		ps->tok[ps->tok_n++] = v;
	}
	if (op != 0) {
		gm_token(d, op, fmt, ps->tok, ps->tok_n);
		ps->tok_n = 0;
		ps->tok_int = 0;
		ps->tok_half = 0;
	}
}

/*
 *  The GT's vertex DMA.
 *
 *  In immediate mode, IRIX 3.3.2's libgl_s sends v3f(), n3f(), c3f(),
 *  bgntmesh() and the like through small routines that store to user
 *  address 0x5000 (physical 0x18000000, which arms the GT) and then store
 *  a halfword, (GE operation << 8) | count, at the address of the data;
 *  the GT takes the data from there.  The bus snooping is not emulated:
 *  the store to 0x18000000 is recognized by its routine in libgl_s, and
 *  the data is read from the caller's arguments.  (The halfword stores
 *  after the arm are skipped: see gm_dma_skip().)
 */
enum { DMA_VERT, DMA_NORMAL, DMA_COLOR, DMA_OP };
enum { T_F, T_I, T_D, T_S };
static const struct gm_dmafn {
	uint32_t	start;		/*  the routine in libgl_s  */
	uint8_t		kind, type, n;	/*  n: coordinates, or the GE op  */
} gm_dmafns[] = {
	{ 0x0f0442f8, DMA_COLOR, T_F, 3 },	/*  c3f  */
	{ 0x0f044310, DMA_COLOR, T_I, 3 },	/*  c3i  */
	{ 0x0f044328, DMA_COLOR, T_F, 4 },	/*  c4f  */
	{ 0x0f044340, DMA_COLOR, T_I, 4 },	/*  c4i  */
	{ 0x0f044358, DMA_NORMAL, T_F, 3 },	/*  n3f  */
	{ 0x0f044370, DMA_VERT, T_D, 2 },	/*  v2d  */
	{ 0x0f0443b4, DMA_VERT, T_F, 2 },	/*  v2f  */
	{ 0x0f0443f8, DMA_VERT, T_I, 2 },	/*  v2i  */
	{ 0x0f04443c, DMA_VERT, T_D, 3 },	/*  v3d  */
	{ 0x0f044490, DMA_VERT, T_F, 3 },	/*  v3f  */
	{ 0x0f0444d4, DMA_VERT, T_I, 3 },	/*  v3i  */
	{ 0x0f044518, DMA_VERT, T_D, 4 },	/*  v4d  */
	{ 0x0f04456c, DMA_VERT, T_F, 4 },	/*  v4f  */
	{ 0x0f0445b0, DMA_VERT, T_I, 4 },	/*  v4i  */
	{ 0x0f0445f4, DMA_OP, 0, 0x1c },	/*  endpolygon  */
	{ 0x0f04460c, DMA_OP, 0, 0x1a },	/*  bgnclosedline  */
	{ 0x0f044624, DMA_OP, 0, 0x1d },	/*  endclosedline  */
	{ 0x0f04463c, DMA_OP, 0, 0x1b },	/*  bgnline  */
	{ 0x0f044654, DMA_OP, 0, 0x1e },	/*  endline  */
	{ 0x0f04466c, DMA_OP, 0, 0x43 },	/*  bgnpoint  */
	{ 0x0f044684, DMA_OP, 0, 0x3f },	/*  endpoint  */
	{ 0x0f04469c, DMA_OP, 0, 0x40 },	/*  bgntmesh  */
	{ 0x0f0446b4, DMA_OP, 0, 0x3e },	/*  endtmesh  */
	{ 0x0f0446cc, DMA_OP, 0, 0x48 },	/*  swaptmesh  */
	{ 0x0f0446e4, DMA_OP, 0, 0x40 },	/*  bgnqstrip  */
	{ 0x0f0446fc, DMA_OP, 0, 0x3e },	/*  endqstrip  */
	{ 0x0f044714, 0xff, 0, 0 },		/*  v2s ... v4s: the pipe  */
	{ 0x0f0447b0, DMA_COLOR, T_S, 3 },	/*  c3s  */
	{ 0x0f0447f4, DMA_COLOR, T_S, 4 },	/*  c4s  */
	/*  The same for callobj(): see gm_dma_objadv().  */
	{ 0x0f044838, DMA_COLOR, T_F, 3 },	/*  c3f  */
	{ 0x0f044854, DMA_COLOR, T_I, 3 },	/*  c3i  */
	{ 0x0f044870, DMA_COLOR, T_F, 4 },	/*  c4f  */
	{ 0x0f04488c, DMA_COLOR, T_I, 4 },	/*  c4i  */
	{ 0x0f0448a8, DMA_NORMAL, T_F, 3 },	/*  n3f  */
	{ 0x0f0448c4, DMA_VERT, T_F, 2 },	/*  v2f  */
	{ 0x0f044910, DMA_VERT, T_I, 2 },	/*  v2i  */
	{ 0x0f04495c, DMA_VERT, T_F, 3 },	/*  v3f  */
	{ 0x0f0449a8, DMA_VERT, T_I, 3 },	/*  v3i  */
	{ 0x0f0449f4, DMA_VERT, T_F, 4 },	/*  v4f  */
	{ 0x0f044a40, DMA_VERT, T_I, 4 },	/*  v4i  */
	{ 0x0f044a8c, DMA_VERT, T_F, 2 },	/*  v2d (kept as floats)  */
	{ 0x0f044ad8, DMA_VERT, T_F, 3 },	/*  v3d (same)  */
	{ 0x0f044b24, DMA_VERT, T_F, 4 },	/*  v4d (same)  */
	{ 0x0f044b70, DMA_OP, 0, 0x1c },	/*  endpolygon  */
	{ 0x0f044b8c, DMA_OP, 0, 0x1a },	/*  bgnclosedline  */
	{ 0x0f044ba8, DMA_OP, 0, 0x1d },	/*  endclosedline  */
	{ 0x0f044bc4, DMA_OP, 0, 0x1b },	/*  bgnline  */
	{ 0x0f044be0, DMA_OP, 0, 0x1e },	/*  endline  */
	{ 0x0f044bfc, DMA_OP, 0, 0x43 },	/*  bgnpoint  */
	{ 0x0f044c18, DMA_OP, 0, 0x3f },	/*  endpoint  */
	{ 0x0f044c34, DMA_OP, 0, 0x40 },	/*  bgntmesh  */
	{ 0x0f044c50, DMA_OP, 0, 0x3e },	/*  endtmesh  */
	{ 0x0f044c6c, DMA_OP, 0, 0x48 },	/*  swaptmesh  */
	{ 0x0f044c88, DMA_OP, 0, 0x40 },	/*  bgnqstrip  */
	{ 0x0f044ca4, DMA_OP, 0, 0x3e },	/*  endqstrip  */
	{ 0x0f044cc0, 0xff, 0, 0 },	/*  v2s ... v4s: the pipe  */
	{ 0x0f044d68, DMA_COLOR, T_S, 3 },	/*  c3s  */
	{ 0x0f044db4, DMA_COLOR, T_S, 4 },	/*  c4s  */
	{ 0x0f044e00, 0xff, 0, 0 }
};
typedef char gm_dmafns_count[sizeof(gm_dmafns) / sizeof(gm_dmafns[0])
    == GM_NDMAFNS? 1 : -1];
#define	GM_DMA_OBJFNS		0x0f044838	/*  the first of callobj()'s  */
#define	GM_DMA_FIRSTFLAG	0x0f40f48c	/*  set by bgnpolygon()  */
#define	GM_DMA_ARM		0xac005000	/*  sw zero,0x5000(zero)  */

/*  callobj()'s routines return the address after their data, a0 + this
    (shorts are padded to 8 bytes).  -1: not one of them.  */
static int gm_dma_objadv(const struct gm_dmafn *f)
{
	if (f->start < GM_DMA_OBJFNS)
		return -1;
	return f->kind == DMA_OP? 0 : f->type == T_S? 8 : 4 * f->n;
}

static int gm_vread(struct cpu *cpu, uint64_t a, unsigned char *b, int len)
{
	return cpu->memory_rw(cpu, cpu->mem, a, b, len, MEM_READ,
	    CACHE_DATA | NO_EXCEPTIONS);
}

/*
 *  The halfword stores after the arm would change the caller's own data:
 *  the low half of a word gets (GE op << 8) | count, which for integer
 *  arrays (v3i(), c3i() ...) changes the coordinates for good.  On the GT
 *  the snooping takes them; here they would be plain RAM writes.  So once
 *  the arm is handled, the routine is left at once, as by its "jr ra":
 *  what else it does after the arm (the stores, a second arm in v3d() and
 *  v4d(), clearing bgnpolygon()'s flag) is done here or not needed.
 *
 *  That holds for IRIX 3.3.2's libgl_s.  So that another one is not
 *  skipped wrongly, a routine is skipped only if everything it can run
 *  after an arm (both ways at each branch, up to its "jr ra" and that
 *  one's delay slot) is of the kinds below; this is checked once, the
 *  first time the routine is used.  Otherwise it runs on as before.
 */
#define	GM_DMAFN_OK		1	/*  can be skipped  */
#define	GM_DMAFN_FLAG		2	/*  ... and it clears the flag  */
#define	GM_DMAFN_MAXI		64	/*  instructions in a routine  */

static int gm_dma_insn(struct cpu *cpu, uint64_t pc, uint32_t *iw)
{
	unsigned char b[4];

	if (!gm_vread(cpu, pc, b, 4))
		return 0;
	*iw = ((uint32_t) b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
	return 1;
}

/*  A beq/bne with a zero operand: its target, else 0.  */
static uint64_t gm_dma_branch(uint64_t pc, uint32_t iw)
{
	uint32_t op = iw >> 26, rs = (iw >> 21) & 31, rt = (iw >> 16) & 31;

	if ((op != 0x04 && op != 0x05) || (rs != 0 && rt != 0))
		return 0;
	return pc + 4 + (int64_t) (int16_t) (iw & 0xffff) * 4;
}

static int gm_dma_checkfn(struct cpu *cpu, const struct gm_dmafn *f)
{
	uint64_t todo[GM_DMAFN_MAXI * 2], pc;
	uint8_t seen[GM_DMAFN_MAXI];	/*  1: on the way, 2: as the last  */
	int ntodo = 0, narm = 0, res = GM_DMAFN_OK, n, i;
	int nret = 0, nadv = 0;
	uint32_t iw;

	n = (f[1].start - f->start) / 4;
	if (n <= 0 || n > GM_DMAFN_MAXI)
		return -1;
	memset(seen, 0, sizeof(seen));

	/*  Where the code goes after each arm: the next instruction, and
	    if the arm is a branch's delay slot, that branch's target.  */
	for (i = 0; i < n; i++) {
		uint64_t t;
		pc = f->start + i * 4;
		if (!gm_dma_insn(cpu, pc, &iw))
			return 0;
		if (iw != GM_DMA_ARM)
			continue;
		narm ++;
		todo[ntodo++] = pc + 4;
		if (i > 0) {
			if (!gm_dma_insn(cpu, pc - 4, &iw))
				return 0;
			if ((t = gm_dma_branch(pc - 4, iw)) != 0)
				todo[ntodo++] = t;
		}
	}
	if (narm == 0)
		return -1;

	while (ntodo > 0) {
		uint32_t op, rs, rt;
		uint64_t t;
		int stop;
		pc = todo[--ntodo];
		stop = 0;
		if (pc & 1) {			/*  a "jr ra"'s delay slot  */
			pc &= ~(uint64_t) 1;
			stop = 1;
		}
		if (pc < f->start || pc >= f[1].start)
			return -1;		/*  out of the routine  */
		i = (pc - f->start) / 4;
		if (stop? seen[i] != 0 : (seen[i] & 1) != 0)
			continue;
		seen[i] |= stop? 2 : 1;
		if (!gm_dma_insn(cpu, pc, &iw))
			return 0;
		op = iw >> 26; rs = (iw >> 21) & 31; rt = (iw >> 16) & 31;

		if (iw == 0 || iw == GM_DMA_ARM)
			;				/*  nop, a second arm  */
		else if (iw == 0x03e00008) {		/*  jr ra  */
			if (stop)
				return -1;
			if (ntodo + 1 > GM_DMAFN_MAXI * 2)
				return -1;
			nret ++;
			todo[ntodo++] = (pc + 4) | 1;
			continue;
		} else if ((op == 0x0d || op == 0x09) && rs == 0 &&
		    ((rt >= MIPS_GPR_T0 && rt <= MIPS_GPR_T7) ||
		    rt == MIPS_GPR_T8 || rt == MIPS_GPR_T9))
			;				/*  ori, addiu tN,zero  */
		else if (op == 0x09 && rs == MIPS_GPR_A0 && rt == MIPS_GPR_V0
		    && (int) (iw & 0xffff) == gm_dma_objadv(f))
			nadv ++;			/*  addiu v0,a0,adv  */
		else if (op == 0x29 && (rs == MIPS_GPR_A0 || rs == MIPS_GPR_SP))
			;				/*  sh x,(a0|sp)  */
		else if (op == 0x21 && rs == MIPS_GPR_A0 &&
		    ((rt >= MIPS_GPR_T0 && rt <= MIPS_GPR_T7) ||
		    rt == MIPS_GPR_T8 || rt == MIPS_GPR_T9))
			;				/*  lh tN,(a0)  */
		else if (op == 0x0f && (rt == MIPS_GPR_AT || rt == MIPS_GPR_T1)
		    && (iw & 0xffff) == (GM_DMA_FIRSTFLAG + 0x8000) >> 16)
			;				/*  lui at|t1  */
		else if (op == 0x23 && rs == MIPS_GPR_T1 && rt == MIPS_GPR_T1 &&
		    (iw & 0xffff) == (GM_DMA_FIRSTFLAG & 0xffff))
			;				/*  lw t1,flag(t1)  */
		else if (op == 0x2b && rs == MIPS_GPR_AT && rt == 0 &&
		    (iw & 0xffff) == (GM_DMA_FIRSTFLAG & 0xffff))
			res |= GM_DMAFN_FLAG;		/*  sw zero,flag(at)  */
		else if ((t = gm_dma_branch(pc, iw)) != 0) {
			if (stop || ntodo + 2 > GM_DMAFN_MAXI * 2)
				return -1;
			todo[ntodo++] = t;		/*  beq, bne  */
		} else
			return -1;

		if (!stop) {
			if (ntodo + 1 > GM_DMAFN_MAXI * 2)
				return -1;
			todo[ntodo++] = pc + 4;
		}
	}
	/*  callobj()'s set v0 on each way out.  */
	if (gm_dma_objadv(f) >= 0 && nadv != nret)
		return -1;
	return res;
}

/*  Leaves the routine, as by its "jr ra".  */
static void gm_dma_return(struct cpu *cpu);

static void gm_dma_skip(struct cpu *cpu, struct sgi_gm_data *d,
	const struct gm_dmafn *f)
{
	int i = f - gm_dmafns;
	unsigned char b[4];

	if (d->dmafn_ok[i] == 0) {
		d->dmafn_ok[i] = gm_dma_checkfn(cpu, f);
		if (d->dmafn_ok[i] < 0)
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
			    "vertex DMA routine at 0x%08x is not IRIX 3.3.2's:"
			    " its halfword stores reach memory",
			    (uint32_t) f->start);
	}
	if (d->dmafn_ok[i] <= 0)
		return;

	/*  The vertex routines clear the flag of a polygon's first vertex;
	    if that write cannot be done here, the routine runs on.  */
	if (d->dmafn_ok[i] & GM_DMAFN_FLAG) {
		if (!gm_vread(cpu, GM_DMA_FIRSTFLAG, b, 4))
			return;
		if ((b[0] | b[1] | b[2] | b[3]) != 0) {
			memset(b, 0, 4);
			if (!cpu->memory_rw(cpu, cpu->mem, GM_DMA_FIRSTFLAG,
			    b, 4, MEM_WRITE, CACHE_DATA | NO_EXCEPTIONS))
				return;
		}
	}

	if (gm_dma_objadv(f) >= 0)
		cpu->cd.mips.gpr[MIPS_GPR_V0] =
		    cpu->cd.mips.gpr[MIPS_GPR_A0] + gm_dma_objadv(f);

	gm_dma_return(cpu);
}

static void gm_dma_return(struct cpu *cpu)
{
	int ds;

	/*  The jump is made as from outside a delay slot,
	    so that a TLB miss on ra gets EPC = ra (not ra - 4 with BD).
	    If the arm was a branch's delay slot, that branch must then not
	    go on to its own target or next instruction (as after an
	    exception there), also when the jump took an exception.  */
	ds = cpu->delay_slot;
	cpu->delay_slot = NOT_DELAYED;
	cpu->pc = cpu->cd.mips.gpr[MIPS_GPR_RA];
	if (cpu->is_32bit)
		mips32_pc_to_pointers(cpu);
	else
		mips_pc_to_pointers(cpu);
	if (ds)
		cpu->delay_slot = EXCEPTION_IN_DELAY_SLOT;
}

/*
 *  The same for later libraries (IRIX 5.3's libgl.so and its libgl_s), which
 *  arm the GT with a store to 0x6000.  libgl.so can be at any address, so
 *  its routines are not known by where they are.  They needn't be: the
 *  first halfword after the arm says what it is, as the GT sees it, and its
 *  address where: (operation << 8) | words - 1, 2 bytes after the start of
 *  the data.  (Halfwords with 0x80 set end the transfer.)  The operations
 *  are the same in both libraries, taken from the routines' names.
 *
 *  The rest of the routine, up to its "jr ra", is run here: the few kinds
 *  of instructions that these have, with the halfword stores not done.
 */
#define	GM_DMA_ARM53		0xac006000	/*  sw zero,0x6000(zero)  */
#define	GM_DMA_MAXSTORES	4		/*  words, not halfwords  */
#define	DMA_FIRST		4	/*  the first vertex of a polygon  */
#define	DMA_CPACK		5
static const struct gm_dmaop {
	uint8_t		op, kind, type, n;
} gm_dmaops[] = {
	{ 0xd7, DMA_COLOR, T_F, 3 }, { 0xd8, DMA_COLOR, T_I, 3 },
	{ 0xdb, DMA_COLOR, T_F, 4 }, { 0xdc, DMA_COLOR, T_I, 4 },
	{ 0xd9, DMA_COLOR, T_S, 3 }, { 0xdd, DMA_COLOR, T_S, 4 },
	{ 0x20, DMA_CPACK, T_I, 1 }, { 0x3a, DMA_NORMAL, T_F, 3 },
	{ 0xdf, DMA_VERT, T_F, 2 }, { 0xe0, DMA_VERT, T_I, 2 },
	{ 0xe2, DMA_VERT, T_D, 2 }, { 0xe3, DMA_VERT, T_F, 3 },
	{ 0xe4, DMA_VERT, T_I, 3 }, { 0xe6, DMA_VERT, T_D, 3 },
	{ 0xe7, DMA_VERT, T_F, 4 }, { 0xe8, DMA_VERT, T_I, 4 },
	{ 0xea, DMA_VERT, T_D, 4 },
	{ 0xf7, DMA_FIRST, T_F, 2 }, { 0xf8, DMA_FIRST, T_I, 2 },
	{ 0xfa, DMA_FIRST, T_D, 2 }, { 0x60, DMA_FIRST, T_F, 3 },
	{ 0x61, DMA_FIRST, T_I, 3 }, { 0x63, DMA_FIRST, T_D, 3 },
	{ 0xfb, DMA_FIRST, T_F, 4 }, { 0xfc, DMA_FIRST, T_I, 4 },
	{ 0xfe, DMA_FIRST, T_D, 4 },
	{ 0x1a, DMA_OP, 0, 0 }, { 0x1b, DMA_OP, 0, 0 },
	{ 0x1c, DMA_OP, 0, 0 }, { 0x1d, DMA_OP, 0, 0 },
	{ 0x1e, DMA_OP, 0, 0 }, { 0x3e, DMA_OP, 0, 0 },
	{ 0x3f, DMA_OP, 0, 0 }, { 0x40, DMA_OP, 0, 0 },
	{ 0x43, DMA_OP, 0, 0 }, { 0x48, DMA_OP, 0, 0 }
};

/*  n values at a0 as floats.  0 if they are not in the TLB: then the guest
    takes the miss (see dev_sgi_gm_gtdma()).  */
static int gm_dma_values(struct cpu *cpu, uint64_t a0, int type, int n,
	float *v)
{
	int i, k, sz = type == T_D? 8 : type == T_S? 2 : 4;
	unsigned char b[8];

	for (i = 0; i < n; i++) {
		uint64_t u = 0;
		if (!gm_vread(cpu, a0 + i * sz, b, sz)) {
			uint64_t paddr;
			cpu->translate_v2p(cpu, a0 + i * sz, &paddr, 0);
			return 0;
		}
		for (k = 0; k < sz; k++)
			u = (u << 8) | b[k];
		switch (type) {
		case T_F: { uint32_t x = u; float y;
			memcpy(&y, &x, 4); v[i] = y; break; }
		case T_D: { double y; memcpy(&y, &u, 8); v[i] = y; break; }
		case T_I: v[i] = (int32_t) u; break;
		case T_S: v[i] = (int16_t) u; break;
		}
	}
	return 1;
}

/*  The routine goes on in a page that is not in the TLB: the guest takes the
    miss now, and the store runs again.  (bgnclosedline() of 5.3's libgl.so
    has its arm at the end of a page.)  */
static int gm_dma_codemiss(struct cpu *cpu, uint64_t a)
{
	uint64_t paddr;

	cpu->translate_v2p(cpu, a, &paddr, 0);
	return 1;
}

/*  Returns 0 if the code is not of that sort.  */
static int gm_dma53(struct cpu *cpu, struct sgi_gm_data *d)
{
	uint64_t pc = cpu->pc, r[32], st[GM_DMA_MAXSTORES], data = 0, a, t;
	const struct gm_dmaop *f = NULL;
	uint32_t iw, op, rs, rt;
	int i, k, nst = 0, last = 0, step;
	int64_t imm;
	uint8_t b[4];
	float v[4];

	memcpy(r, cpu->cd.mips.gpr, sizeof(r));
	if (!gm_dma_insn(cpu, pc, &iw) || iw != GM_DMA_ARM53)
		return 0;
	/*  In a branch's delay slot?  */
	a = pc + 4;
	if (gm_dma_insn(cpu, pc - 4, &iw) && (t = gm_dma_branch(pc - 4, iw))
	    != 0 && (r[(iw >> 21) & 31] == r[(iw >> 16) & 31]) ==
	    ((iw >> 26) == 0x04))
		a = t;

	/*  t: a branch's target, taken after its delay slot  */
	for (step = 0, t = 0; !last; step++) {
		uint64_t jump = t;
		t = 0;
		if (step >= GM_DMAFN_MAXI)
			return 0;
		if (!gm_dma_insn(cpu, a, &iw))
			return gm_dma_codemiss(cpu, a);
		op = iw >> 26; rs = (iw >> 21) & 31; rt = (iw >> 16) & 31;
		imm = (int16_t) (iw & 0xffff);
		if (iw == 0 || iw == GM_DMA_ARM53)
			;
		else if (iw == 0x03e00008) {		/*  jr ra  */
			if (jump != 0)
				return 0;
			a += 4;
			if (!gm_dma_insn(cpu, a, &iw))
				return gm_dma_codemiss(cpu, a);
			last = 1;
			if (iw == 0)
				break;
			op = iw >> 26; rs = (iw >> 21) & 31;
			rt = (iw >> 16) & 31;
			imm = (int16_t) (iw & 0xffff);
			if (op != 0x29)
				return 0;
		} else if (op == 0x0d && rt != 0)	/*  ori  */
			r[rt] = r[rs] | (iw & 0xffff);
		else if (op == 0x09 && rt != 0)		/*  addiu  */
			r[rt] = (int64_t) (int32_t) (r[rs] + imm);
		else if (op == 0x0f && rt != 0)		/*  lui  */
			r[rt] = (int64_t) (int32_t) (iw << 16);
		else if (op == 0x2b && rt == 0) {	/*  sw zero  */
			if (nst >= GM_DMA_MAXSTORES)
				return 0;
			st[nst++] = r[rs] + imm;
		} else if (op != 0x29) {
			if ((t = gm_dma_branch(a, iw)) == 0 || jump != 0)
				return 0;
			if ((r[rs] == r[rt]) != (op == 0x04))
				t = 0;
		}
		if (op == 0x29 && iw != 0 && !(r[rt] & 0x80) && f == NULL) {
			for (i = 0; i < (int) (sizeof(gm_dmaops) /
			    sizeof(gm_dmaops[0])); i++)
				if (gm_dmaops[i].op == ((r[rt] >> 8) & 0xff))
					f = &gm_dmaops[i];
			if (f == NULL)
				return 0;
			data = r[rs] + imm - 2;
		}
		a = jump != 0? jump : a + 4;
	}
	if (f == NULL)
		return 0;

	/*  What can miss in the TLB first: then all of it comes again.  */
	if (f->kind != DMA_OP && !gm_dma_values(cpu, data, f->type, f->n, v))
		return 1;
	memset(b, 0, sizeof(b));
	for (k = 0; k < nst; k++)
		if (!cpu->memory_rw(cpu, cpu->mem, st[k], b, 4, MEM_WRITE,
		    CACHE_DATA | NO_EXCEPTIONS)) {
			uint64_t paddr;
			cpu->translate_v2p(cpu, st[k], &paddr, FLAG_WRITEFLAG);
			return 1;
		}

	debugmsg_cpu(cpu, d->subsys, "dma", VERBOSITY_DEBUG, "%02x from 0x%08x"
	    ", pc 0x%08x", f->op, (uint32_t) data, (uint32_t) pc);

	switch (f->kind) {
	case DMA_OP:
		dev_sgi_gt_dma(d->gt, f->op, NULL, 0);
		break;
	case DMA_CPACK:
		if (gm_vread(cpu, data, b, 4)) {
			uint32_t w = (uint32_t) b[0] << 24 | b[1] << 16 |
			    b[2] << 8 | b[3];
			dev_sgi_gt_token(d->gt, 0x20, 0xf, &w, 1, 0);
		}
		break;
	case DMA_COLOR:
		for (i = 0; i < f->n && f->type == T_F; i++)
			v[i] *= 255.0;
		dev_sgi_gt_dma(d->gt, GT_DMA_COLOR, v, f->n);
		break;
	default:
		dev_sgi_gt_dma(d->gt, f->kind == DMA_NORMAL? GT_DMA_NORMAL :
		    f->kind == DMA_FIRST? GT_DMA_POLYVERTEX : GT_DMA_VERTEX,
		    v, f->n);
	}
	cpu->cd.mips.gpr[MIPS_GPR_V0] = r[MIPS_GPR_V0];
	gm_dma_return(cpu);
	return 1;
}

void dev_sgi_gm_gtdma(struct cpu *cpu, struct sgi_gm_data *d)
{
	const struct gm_dmafn *f = NULL;
	uint64_t pc = cpu->pc, a0 = cpu->cd.mips.gpr[MIPS_GPR_A0];
	unsigned char b[32];
	float v[4];
	size_t i;
	int what;

	if (d->gt == NULL)
		return;
	for (i = 0; i + 1 < sizeof(gm_dmafns) / sizeof(gm_dmafns[0]); i++)
		if (pc >= gm_dmafns[i].start && pc < gm_dmafns[i + 1].start)
			f = &gm_dmafns[i];
	if (f == NULL || f->kind == 0xff || !gm_vread(cpu, pc, b, 4) ||
	    (uint32_t) ((b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3])
	    != GM_DMA_ARM) {
		/*  (Another libgl_s than IRIX 3.3.2's and 5.3's: at most 20
		    of these, it would come with every vertex.)  */
		static int warned = 0;
		if (gm_dma53(cpu, d))
			return;
		if (warned < 20) {
			warned ++;
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
			    "vertex DMA from an unknown place, pc 0x%08x%s",
			    (uint32_t) pc, warned == 20? " (no more of "
			    "these)" : "");
		}
		return;
	}

	if (f->kind == DMA_OP) {
		dev_sgi_gt_dma(d->gt, f->n, NULL, 0);
		gm_dma_skip(cpu, d, f);
		return;
	}

	for (i = 0; i < f->n; i++) {
		int sz = f->type == T_D? 8 : f->type == T_S? 2 : 4;
		uint64_t u = 0;
		int k;
		if (!gm_vread(cpu, a0 + i * sz, b, sz)) {
			/*  Not in the TLB (yet): the guest takes the miss
			    as if the arm store had touched the data, and the
			    store runs again once the kernel has refilled the
			    TLB.  Nothing has been sent to the GT so far.
			    (Returning here instead would let the routine run
			    on: its halfword stores would reach the data, and
			    the GT would miss this vertex or colour.)  */
			uint64_t paddr;
			cpu->translate_v2p(cpu, a0 + i * sz, &paddr, 0);
			return;
		}
		for (k = 0; k < sz; k++)
			u = (u << 8) | b[k];
		switch (f->type) {
		case T_F: { uint32_t x = u; float y;
			memcpy(&y, &x, 4); v[i] = y; break; }
		case T_D: { double y; memcpy(&y, &u, 8); v[i] = y; break; }
		case T_I: v[i] = (int32_t) u; break;
		case T_S: v[i] = (int16_t) u; break;
		}
	}

	switch (f->kind) {
	case DMA_COLOR:
		if (f->type == T_F)
			for (i = 0; i < f->n; i++)
				v[i] *= 255.0;
		what = GT_DMA_COLOR;
		break;
	case DMA_NORMAL:
		what = GT_DMA_NORMAL;
		break;
	default:
		/*  bgnpolygon()'s flag, in libgl's data, may not be in this
		    CPU's TLB (more so with 4 CPUs, where a process moves
		    between them): then the guest takes the miss as above,
		    or the polygon would lose its first vertex.  */
		if (!gm_vread(cpu, GM_DMA_FIRSTFLAG, b, 4)) {
			uint64_t paddr;
			cpu->translate_v2p(cpu, GM_DMA_FIRSTFLAG, &paddr, 0);
			return;
		}
		what = GT_DMA_VERTEX;
		if ((b[0] | b[1] | b[2] | b[3]) != 0)
			what = GT_DMA_POLYVERTEX;
	}
	dev_sgi_gt_dma(d->gt, what, v, f->n);
	gm_dma_skip(cpu, d, f);
}

/*
 *  dev_sgi_gm_dram():
 *
 *  Byte access to the GM's DRAM window; offset is from 0x17000000.
 *  Returns 0 if the offset is not in the window.
 */
int dev_sgi_gm_dram(struct sgi_gm_data *d, uint32_t offset, uint8_t *data,
	size_t len, int writeflag)
{
	uint32_t ofs = offset - GM_DRAM_OFFSET;

	if (offset < GM_DRAM_OFFSET || ofs + len > GM_DRAM_SIZE)
		return 0;

	if (writeflag == MEM_WRITE) {
		memcpy(d->dram + ofs, data, len);
		if (len != 4)
			debugmsg(d->subsys, "dram", VERBOSITY_DEBUG,
			    "write +0x%05x: %i bytes", ofs, (int) len);
		if (len == 4)
			gm_pipe(d, ofs, dram_rd32(d, ofs));
	} else
		memcpy(data, d->dram + ofs, len);
	return 1;
}


/*****************************************************************************/
/*  Diagnostic requests (command 51)  */


static struct gm_diag_byte *gm_diag_find(struct sgi_gm_data *d, uint32_t addr,
	int create)
{
	uint32_t h = (addr * 2654435761U) % GM_DIAGMEM, n;

	for (n = 0; n < GM_DIAGMEM; n++, h = (h + 1) % GM_DIAGMEM) {
		struct gm_diag_byte *b = &d->diagmem[h];
		if (b->used && b->addr == addr)
			return b;
		if (!b->used) {
			if (!create)
				return NULL;
			b->used = 1;
			b->addr = addr;
			b->value = 0;
			return b;
		}
	}
	return NULL;
}

static void gm_diag(struct sgi_gm_data *d, uint32_t arg, uint32_t len)
{
	uint8_t reply[GM_REPLY_MAX];
	uint32_t type = gm_rd32(d, arg), addr = gm_rd32(d, arg + 8);
	uint32_t nbytes, i, rlen = 12;	/*  more than asked for is EIO  */

	memset(reply, 0, sizeof(reply));
	reply[0] = type >> 24; reply[1] = type >> 16;
	reply[2] = type >> 8; reply[3] = type;

	switch (type) {
	case GMDIAG_WRDATA:
	case GMDIAG_RDDATA:
		nbytes = gm_rd32(d, arg + 16) * gm_rd32(d, arg + 20);
		if (nbytes > GM_REPLY_MAX - 12)
			nbytes = GM_REPLY_MAX - 12;
		for (i = 0; i < nbytes; i++) {
			struct gm_diag_byte *b = gm_diag_find(d, addr + i,
			    type == GMDIAG_WRDATA);
			if (type == GMDIAG_WRDATA) {
				uint8_t v;
				gm_mem(d, arg + 24 + i, &v, 1, 0);
				if (b != NULL)
					b->value = v;
			} else
				reply[12 + i] = b != NULL? b->value : 0;
		}
		if (type == GMDIAG_RDDATA && 12 + nbytes > rlen)
			rlen = 12 + nbytes;
		break;
	case GMDIAG_WAITDATA:
		rlen = 16;	/*  word 3 = 0: the wait succeeded  */
		break;
	default:
		debugmsg(d->subsys, "", VERBOSITY_INFO,
		    "diagnostic request %i (%i bytes: %08x %08x)", (int) type,
		    (int) len, gm_rd32(d, arg + 8), gm_rd32(d, arg + 12));
	}

	gm_msg(d, GMMSG_CMDDATA, reply, rlen);
}


/*****************************************************************************/
/*  Commands  */


static void gm_command(struct sgi_gm_data *d)
{
	uint32_t comm = GMCOMM_ADDR;
	uint32_t cmd, len, i;
	char buf[2048];

	if (gm_rd32(d, comm + GMCOMM_BUSY) == 0)
		return;

	cmd = gm_rd32(d, comm + GMCOMM_CMD);

	switch (cmd) {

	case GMCMD_START:
		debugmsg(d->subsys, "", VERBOSITY_INFO, "start");
		d->start_ticks = GM_START_TICKS;
		break;

	case GMCMD_TXINIT:
		debugmsg(d->subsys, "", VERBOSITY_INFO,
		    "textport on (monitor 0x%08x)",
		    gm_rd32(d, comm + GMCOMM_ARG));
		d->gfx_on = 0;
		tx_init(d);
		gm_wr32(d, comm + GMCOMM_TXOK, 1);
		break;

	case GMCMD_PRINT:
	case GMCMD_TXPRINT:
		len = gm_rd32(d, comm + GMCOMM_LEN);
		if (len > sizeof(buf))
			len = sizeof(buf);
		gm_mem(d, comm + GMCOMM_ARG, buf, len, 0);
		if (!d->tx_on) {
			tx_init(d);
			gm_wr32(d, comm + GMCOMM_TXOK, 1);
		}
		for (i = 0; i < len && buf[i] != '\0'; i++)
			tx_putc(d, buf[i]);
		tx_refresh(d);
		break;

	case 49:
		/*  Start the microcode loaded with command 48.  */
		debugmsg(d->subsys, "", VERBOSITY_INFO,
		    "microcode started at 0x%08x",
		    gm_rd32(d, comm + GMCOMM_ARG + 4));
		gm_msg(d, GMMSG_CMDDONE, NULL, 0);
		d->ucode_ticks = GM_START_TICKS;
		break;

	case 48:
		/*  Microcode for the GM: type, address, data.  */
		gm_msg(d, GMMSG_CMDDONE, NULL, 0);
		break;

	case 51:
	case 55:
		/*  51: grcond's requests; 55: initvideo's (video ucode)  */
		gm_diag(d, comm + GMCOMM_ARG, gm_rd32(d, comm + GMCOMM_LEN));
		break;

	default:
		len = gm_rd32(d, comm + GMCOMM_LEN);
		debugmsg(d->subsys, "", VERBOSITY_WARNING,
		    "command %i (%i bytes: %08x %08x) not done", (int) cmd,
		    (int) len, gm_rd32(d, comm + GMCOMM_ARG),
		    gm_rd32(d, comm + GMCOMM_ARG + 4));
	}

	gm_wr32(d, comm + GMCOMM_BUSY, 0);
}


/*****************************************************************************/


/*
 *  dev_sgi_gm_doorbell():
 *
 *  A sync bus interrupt to the GM (ID 0xC) from a CPU, with a status byte.
 */
void dev_sgi_gm_doorbell(struct sgi_gm_data *d, int status)
{
	debugmsg(d->subsys, "", VERBOSITY_DEBUG, "interrupt, status 0x%02x",
	    status);
	if (!d->running)
		return;
	gm_command(d);
}

/*
 *  dev_sgi_gm_retrace_due():
 *
 *  Is there a vertical retrace at this tick (of the GT or the VGX)?  They
 *  follow the host's time, as the guest's clock does.  At most one comes at a
 *  tick: when the emulator stops for longer than one or runs too slowly, the
 *  others are left out.  *last_frame is the 1/60 second of the last one.
 */
int dev_sgi_gm_retrace_due(int64_t *last_frame)
{
	struct timeval tv;
	int64_t frame;

	gettimeofday(&tv, NULL);
	frame = (int64_t) tv.tv_sec * GM_RETRACE_HZ +
	    (int64_t) tv.tv_usec * GM_RETRACE_HZ / 1000000;
	if (frame == *last_frame)
		return 0;
	*last_frame = frame;
	return 1;
}

/*
 *  dev_sgi_gm_tick():
 *
 *  Called by the machine's tick function.
 */
void dev_sgi_gm_tick(struct sgi_gm_data *d)
{
	int retrace = 0;

	if (d->running && d->start_ticks > 0 && --d->start_ticks == 0) {
		gm_wr32(d, GMCOMM_ADDR + GMCOMM_ALIVE, GM_ALIVE_MAGIC);
		debugmsg(d->subsys, "", VERBOSITY_INFO, "running (0x%x)",
		    gm_rd32(d, GMCOMM_ADDR + GMCOMM_ALIVE));
	}
	if (d->running && d->ucode_ticks > 0 && --d->ucode_ticks == 0) {
		gm_wr32(d, GMCOMM_ADDR + GMCOMM_ALIVE, GM_UCODE_MAGIC);
		gm_wr32(d, GMCOMM_ADDR + GMCOMM_ALIVE + GMSTAT_RVSTATE, 1);
		gm_msg(d, GMMSG_UCODEUP, NULL, 0);
		d->wake_hold = 0;
		debugmsg(d->subsys, "", VERBOSITY_INFO, "microcode running");
	}
	if (d->retrace_ticks < GM_RETRACE_TICKS)
		d->retrace_ticks ++;
	if (d->running && d->retrace_ticks >= GM_RETRACE_TICKS &&
	    dev_sgi_gm_retrace_due(&d->last_frame)) {
		retrace = 1;
		d->retrace_ticks = 0;
		if (d->rel53 && d->gt != NULL)
			gm_retrace53(d);
		/*  A swapper sleeps holding the gfx locks, so its wake
		    must not be lost: with the queue full, the bits stay
		    for the next retrace.  */
		if (d->swap_wait != 0 && !d->wake_hold &&
		    d->msgq_n < GM_MSGQ) {
			uint8_t mask[4];
			mask[0] = d->swap_wait >> 24;
			mask[1] = d->swap_wait >> 16;
			mask[2] = d->swap_wait >> 8;
			mask[3] = d->swap_wait;
			d->swap_wait = 0;
			gm_msg(d, GMMSG_CXWAKE, mask, 4);
		}
	}
	if (d->running)
		gm_msg_deliver(d);
	tx_refresh(d);
	/*  (Only then, so that the window's own tick shows no frame between two
	    retraces, which would make a program's movement uneven.)  */
	if (d->gt != NULL && (retrace || !d->running || !d->gfx_on))
		dev_sgi_gt_flush(d->gt, d->gfx_on,
		    (int32_t) gm_rd32(d, GMCOMM_ADDR + GMCOMM_ALIVE + GMSTAT_CURX),
		    GM_YSIZE - 1 + d->rel53 - (int32_t) gm_rd32(d, GMCOMM_ADDR +
		    GMCOMM_ALIVE + GMSTAT_CURY));

	/*  The window's own tick counts instructions, and few are done while
	    a program draws a lot: show the changes at the retrace, too.  At
	    each one, as a program that swapped goes on then: a frame that is
	    not shown now would never be.  */
	if (retrace && d->fb != NULL && d->fb->update_x2 != -1)
		dev_fb_tick(d->machine->cpus[0], d->fb);
}

/*
 *  dev_sgi_gm_access():
 *
 *  The GM's registers, at 0x17000000 (offset is from there).
 */
uint32_t dev_sgi_gm_access(struct cpu *cpu, struct sgi_gm_data *d,
	uint32_t offset, uint32_t value, int writeflag)
{
	if (writeflag == MEM_WRITE) {
		switch (offset) {
		case GM_REG_RESET:
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_INFO,
			    "reset register: %i", (int) (value & 1));
			if ((value & 1) && !d->running) {
				d->running = 1;
				d->start_ticks = 0;
			} else if (!(value & 1)) {
				int i;
				/*  Contexts may sleep waiting for a wake that
				    was queued or due: keep them, and send them
				    once the microcode is up again.  */
				for (i = 0; i < d->msgq_n; i++) {
					struct gm_msg *m = &d->msgq[
					    (d->msgq_head + i) % GM_MSGQ];
					if (m->code == GMMSG_CXWAKE &&
					    m->len == 4)
						d->swap_wait |=
						    (uint32_t) m->data[0] << 24
						    | m->data[1] << 16 |
						    m->data[2] << 8 | m->data[3];
				}
				d->running = 0;
				d->msgq_n = 0;
				if (d->rel53 || d->p == &d->pipe[GM_NCX]) {
					/*  Leave the pipe of 5.3's kernel.  */
					memset(&d->pipe[GM_NCX], 0,
					    sizeof(d->pipe[GM_NCX]));
					d->pipecx = 0;
					d->p = &d->pipe[0];
				}
				d->rel53 = d->rq_n = 0;
				gm_reset53(d);
				for (i = 0; i < GM_NSAVED; i++)
					if (d->saved[i] != NULL)
						d->saved[i]->gen = 0;
				if (d->gt != NULL)
					dev_sgi_gt_rel53(d->gt, 0);
				if (d->swap_wait != 0)
					d->wake_hold = 1;
			}
			break;
		case GM_REG_CXSWITCH:
			/*
			 *  IRIX's gt_switch_cx() puts the new context at
			 *  comm+0x3120, writes 8 here, and polls for message
			 *  54 with interrupts allowed between polls.
			 */
			if (value == 8) {
				debugmsg_cpu(cpu, d->subsys, "",
				    VERBOSITY_DEBUG, "context switch to %i",
				    (int) dram_rd32(d, GMDRAM_CX));
				gm_msg(d, GMMSG_CXDONE, NULL, 0);
				gm_msg_deliver(d);
			} else
				debugmsg_cpu(cpu, d->subsys, "",
				    VERBOSITY_DEBUG, "context register: 0x%x",
				    value);
			break;
		default:
			if (offset >= GM_REG_CXSWITCH &&
			    offset < GM_REG_CXSWITCH + 0x100) {
				/*  per-context window id bits after a switch  */
				break;
			}
			if (offset < sizeof(d->unknown_regs) &&
			    (offset & 3) == 0)
				d->unknown_regs[offset / 4] = value;
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
			    "write to 0x%06x: 0x%08x", offset, value);
		}
		return 0;
	}

	switch (offset) {
	case GM_REG_RESET:
		/*  Write-only (<sys/gmregs.h>): a read gives the type, too.
		    IRIX 5.3's lboot looks for it here, IRIX 3.3.2's at +8.  */
	case GM_REG_TYPE:
		return GM_TYPE_GT;
	}

	debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
	    "read from 0x%06x", offset);
	if (offset < sizeof(d->unknown_regs) && (offset & 3) == 0)
		return d->unknown_regs[offset / 4];
	return 0;
}

/*
 *  dev_sgi_gm_init():
 *
 *  intr(intr_extra, status) sends an interrupt from the GM to the host.
 */
struct sgi_gm_data *dev_sgi_gm_init(struct machine *machine,
	struct memory *mem, void (*intr)(void *, int), void *intr_extra)
{
	struct sgi_gm_data *d;

	CHECK_ALLOCATION(d = (struct sgi_gm_data *) malloc(sizeof(*d)));
	memset(d, 0, sizeof(*d));
	d->p = &d->pipe[0];
	d->machine = machine;
	d->subsys = debugmsg_register_subsystem("sgi_gm");
	d->intr = intr;
	d->intr_extra = intr_extra;
	d->dirty_y0 = TX_ROWS;
	d->dirty_y1 = -1;
	d->cursor_drawn_y = -1;

	CHECK_ALLOCATION(d->dram = (uint8_t *) malloc(GM_DRAM_SIZE));
	memset(d->dram, 0, GM_DRAM_SIZE);

	d->fb = dev_fb_init(machine, mem, GM_FAKE_FB_ADDRESS, VFB_GENERIC,
	    GM_XSIZE, GM_YSIZE, GM_XSIZE, GM_YSIZE, 24, "SGI GT");
	d->gt = dev_sgi_gt_init(d->fb, d->subsys);

	return d;
}
