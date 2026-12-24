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
 *  COMMENT: SGI VGX graphics: the Graphics Manager's text console only
 *
 *  The VGX ("Stapuft" in IRIX's package names, "bn" in its kernel) is the
 *  POWER Series' other graphics board set.  Its Graphics Manager, the GM3,
 *  sits where the GT's GM2 does (dev_sgi_gm.c: sync bus ID 0xC, registers at
 *  0x17000000, the communication area at physical 0x1000), and IRIX uses the
 *  same kernel code (gm.o, gm_cons.o) for the text console of both.  So does
 *  this: the protocol, and the look of the textport, are dev_sgi_gm.c's.
 *
 *  What differs, from IRIX 3.3.2's kernel (gmintr(), gm_common_init(),
 *  bn_dev.o) and <sys/gmregs.h>:
 *
 *	o)  The type register's revision bits (0xe0 at 0x17000008) are 0:
 *	    lboot includes bn_dev for that, and gt_dev for 0xa0.  Bits 3
 *	    and 4 are about the GM3's two FIFOs; the bits are true when low.
 *
 *	o)  The GM3 interrupts the host with status 5 (bn_intr()), where the
 *	    GM2 has 2 (gt_intr()).
 *
 *	o)  grcond doesn't load the GM's microcode (gm3.u) with commands 48
 *	    and 49, but with requests in command 55: type 0 with 2036 bytes,
 *	    then type 6, as seen here.
 *
 *  This is only what the PROM, sash and the kernel need for the console.
 *  Not done: anything that draws.  The requests of commands 51 and 55 are
 *  answered with an error (message 60, status -1): grcond then says "can't
 *  load GM operational ucode", and puts the textport back.  They, other
 *  commands, and accesses to the other registers, which read as 0, are
 *  logged ("sgi_vgx", warnings).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cpu.h"
#include "device.h"
#include "devices.h"
#include "machine.h"
#include "memory.h"
#include "misc.h"


#define	VGX_XSIZE		1280
#define	VGX_YSIZE		1024

/*  The framebuffer device needs an address; nothing of the machine
    is there:  */
#define	VGX_FAKE_FB_ADDRESS	0x100000000ULL

/*  The board's part of the sync bus addresses (as the GT's); the rest of
    the graphics area reads all ones, as without graphics:  */
#define	VGX_REG_LENGTH		0x400000
#define	VGX_REG_RESET		0x000
#define	VGX_REG_TYPE		0x008

/*  The type register: FIFO not half full, running, not halted, and the
    GM3's controls and data FIFOs not half full; revision 0.  */
#define	VGX_TYPE_FIFO		0x01
#define	VGX_TYPE_NRESET		0x02
#define	VGX_TYPE_NHALT		0x04
#define	VGX_TYPE_CFIFO		0x08
#define	VGX_TYPE_DFIFO		0x10

#define	VGX_INTR_STATUS		5	/*  GM3 to host  */

#define	GMCOMM_ADDR		0x1000
#define	GMCOMM_BUSY		0x000
#define	GMCOMM_CMD		0x004
#define	GMCOMM_LEN		0x008
#define	GMCOMM_ARG		0x00c
#define	GMCOMM_MSG		0x800	/*  the GM's messages to the host  */
#define	GMCOMM_ALIVE		0x1400
#define	GMCOMM_TXOK		0x140c

#define	GM_ALIVE_MAGIC		0xbaad	/*  the GM's PROM runs  */

#define	GMCMD_PRINT		47
#define	GMCMD_DIAG		51
#define	GMCMD_TXINIT		52
#define	GMCMD_TXPRINT		53
#define	GMCMD_START		54
#define	GMCMD_GENERIC		55

#define	GMMSG_CMDDATA		60	/*  data for the host, which waits  */

/*  Ticks (of the IP15's tick function) from a reset to 0xbaad:  */
#define	VGX_START_TICKS		2

/*  The textport:  */
#define	TX_COLS			80
#define	TX_ROWS			40
#define	TX_FONTW		8
#define	TX_FONTH		16
#define	TX_BORDER		6
#define	TX_ARG_MAX		9999	/*  in an escape sequence  */
#define	TX_X0			((VGX_XSIZE - TX_COLS * TX_FONTW) / 2)
#define	TX_Y0			((VGX_YSIZE - TX_ROWS * TX_FONTH) / 2)

extern unsigned char font8x16[];

struct sgi_vgx {
	struct machine	*machine;
	int		subsys;
	struct vfb_data	*fb;

	int		running;	/*  the reset register's 1  */
	int		start_ticks;	/*  to 0xbaad  */

	void		(*intr)(void *, int);
	void		*intr_extra;

	/*  A message that waits for the host to take the one before (the
	    host sends one command at a time, so there is never more):  */
	int		msg_pending;
	uint32_t	msg_code, msg_len;
	uint8_t		msg_data[12];

	/*  The textport:  */
	int		tx_on;
	uint8_t		text[TX_ROWS][TX_COLS];
	uint8_t		attr[TX_ROWS][TX_COLS];	/*  1 = reverse  */
	int		cx, cy;
	int		cur_attr;
	int		esc;		/*  0, 1 (ESC), 2 (ESC [)  */
	int		esc_arg[8];
	int		esc_nargs;
	int		dirty_y0, dirty_y1;	/*  rows  */
	int		cursor_drawn_x, cursor_drawn_y;
};


/*****************************************************************************/
/*  Main memory, as the GM sees it  */


/*  Page by page: memory_rw() stops the emulator if a write crosses the end
    of one of its blocks of memory, and only looks for translated code to
    throw away in the first page.  */
static void vgx_mem(struct sgi_vgx *d, uint32_t paddr, void *buf,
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

static uint32_t vgx_rd32(struct sgi_vgx *d, uint32_t paddr)
{
	unsigned char b[4];

	vgx_mem(d, paddr, b, 4, 0);
	return ((uint32_t) b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
}

static void vgx_wr32(struct sgi_vgx *d, uint32_t paddr, uint32_t v)
{
	unsigned char b[4];

	b[0] = v >> 24; b[1] = v >> 16; b[2] = v >> 8; b[3] = v;
	vgx_mem(d, paddr, b, 4, 1);
}


/*****************************************************************************/
/*
 *  The textport.
 *
 *  This is a copy of the textport in dev_sgi_gm.c, whose functions are static
 *  and use its own struct, so a fix here may be needed there too, and the
 *  other way round.  TODO: Share the code.
 */


static const uint8_t tx_bg[3] = { 0x00, 0x00, 0x00 };
static const uint8_t tx_fg[3] = { 0xd0, 0xd0, 0xd0 };
static const uint8_t tx_frame[3] = { 0x60, 0x60, 0x90 };

static void fb_rect(struct sgi_vgx *d, int x0, int y0, int x1, int y1,
	const uint8_t *rgb)
{
	int x, y;

	for (y = y0; y < y1; y++) {
		unsigned char *p = d->fb->framebuffer + (y * VGX_XSIZE + x0) * 3;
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

static void tx_dirty(struct sgi_vgx *d, int row)
{
	if (row < d->dirty_y0)
		d->dirty_y0 = row;
	if (row > d->dirty_y1)
		d->dirty_y1 = row;
}

static void tx_draw_char(struct sgi_vgx *d, int col, int row, int cursor)
{
	int ch = d->text[row][col], x, y;
	int rev = d->attr[row][col] ^ (cursor? 1 : 0);
	const uint8_t *fg = rev? tx_bg : tx_fg, *bg = rev? tx_fg : tx_bg;
	int px = TX_X0 + col * TX_FONTW, py = TX_Y0 + row * TX_FONTH;

	for (y = 0; y < TX_FONTH; y++) {
		uint8_t bits = font8x16[ch * TX_FONTH + y];
		unsigned char *p = d->fb->framebuffer +
		    ((py + y) * VGX_XSIZE + px) * 3;
		for (x = 0; x < TX_FONTW; x++, p += 3) {
			const uint8_t *c = (bits & (0x80 >> x))? fg : bg;
			p[0] = c[0]; p[1] = c[1]; p[2] = c[2];
		}
	}
}

/*  Draws the rows that changed, and the cursor.  */
static void tx_refresh(struct sgi_vgx *d)
{
	int row, col, y0, y1;

	if (!d->tx_on || d->fb == NULL)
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

static void tx_clear_rows(struct sgi_vgx *d, int r0, int r1)
{
	int r;

	for (r = r0; r < r1; r++) {
		memset(d->text[r], ' ', TX_COLS);
		memset(d->attr[r], 0, TX_COLS);
		tx_dirty(d, r);
	}
}

static void tx_init(struct sgi_vgx *d)
{
	d->tx_on = 1;
	d->cx = d->cy = 0;
	d->cur_attr = 0;
	d->esc = 0;
	d->cursor_drawn_y = -1;
	tx_clear_rows(d, 0, TX_ROWS);

	if (d->fb == NULL)
		return;
	fb_rect(d, 0, 0, VGX_XSIZE, VGX_YSIZE, tx_bg);
	fb_rect(d, TX_X0 - TX_BORDER, TX_Y0 - TX_BORDER,
	    TX_X0 + TX_COLS * TX_FONTW + TX_BORDER,
	    TX_Y0 + TX_ROWS * TX_FONTH + TX_BORDER, tx_frame);
	fb_rect(d, TX_X0, TX_Y0, TX_X0 + TX_COLS * TX_FONTW,
	    TX_Y0 + TX_ROWS * TX_FONTH, tx_bg);
}

static void tx_scroll(struct sgi_vgx *d)
{
	memmove(d->text[0], d->text[1], (TX_ROWS - 1) * TX_COLS);
	memmove(d->attr[0], d->attr[1], (TX_ROWS - 1) * TX_COLS);
	tx_clear_rows(d, TX_ROWS - 1, TX_ROWS);
	d->dirty_y0 = 0;
	d->dirty_y1 = TX_ROWS - 1;
}

static void tx_newline(struct sgi_vgx *d)
{
	if (++d->cy >= TX_ROWS) {
		d->cy = TX_ROWS - 1;
		tx_scroll(d);
	}
}

static int tx_arg(struct sgi_vgx *d, int i, int def)
{
	if (i >= d->esc_nargs || d->esc_arg[i] == 0)
		return def;
	return d->esc_arg[i];
}

static void tx_csi(struct sgi_vgx *d, int ch)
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

static void tx_putc(struct sgi_vgx *d, int ch)
{
	ch &= 0xff;

	if (d->esc == 1) {
		if (ch == '[') {
			d->esc = 2;
			d->esc_nargs = 0;
			memset(d->esc_arg, 0, sizeof(d->esc_arg));
			return;
		}
		d->esc = 0;
		return;
	}
	if (d->esc == 2) {
		if (ch >= '0' && ch <= '9') {
			int *arg;
			if (d->esc_nargs == 0)
				d->esc_nargs = 1;
			arg = &d->esc_arg[d->esc_nargs - 1];
			*arg = *arg * 10 + ch - '0';
			if (*arg > TX_ARG_MAX)
				*arg = TX_ARG_MAX;
			return;
		}
		if (ch == ';') {
			if (d->esc_nargs == 0)
				d->esc_nargs = 1;
			if (d->esc_nargs < 8)
				d->esc_nargs++;
			return;
		}
		if (ch == '?')
			return;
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


static void vgx_msg(struct sgi_vgx *d, uint32_t code, const void *data,
	uint32_t len)
{
	if (d->msg_pending)
		debugmsg(d->subsys, "", VERBOSITY_ERROR,
		    "message %i lost", (int) d->msg_code);
	d->msg_pending = 1;
	d->msg_code = code;
	d->msg_len = len;
	if (len > 0)
		memcpy(d->msg_data, data, len);
}

/*  Gives the host the message, when it has taken the one before.  */
static void vgx_msg_deliver(struct sgi_vgx *d)
{
	uint32_t a = GMCOMM_ADDR + GMCOMM_MSG;

	if (!d->msg_pending || vgx_rd32(d, a) != 0)
		return;

	d->msg_pending = 0;
	vgx_wr32(d, a + 4, d->msg_code);
	vgx_wr32(d, a + 8, d->msg_len);
	if (d->msg_len > 0)
		vgx_mem(d, a + 12, d->msg_data, d->msg_len, 1);
	vgx_wr32(d, a, 1);
	debugmsg(d->subsys, "", VERBOSITY_DEBUG, "message %i to the host",
	    (int) d->msg_code);
	d->intr(d->intr_extra, VGX_INTR_STATUS);
}


/*****************************************************************************/
/*  Commands  */


/*
 *  dev_sgi_vgx_doorbell():
 *
 *  A sync bus interrupt to the GM (ID 0xC) from a CPU: there is a command.
 */
void dev_sgi_vgx_doorbell(struct sgi_vgx *d)
{
	uint32_t comm = GMCOMM_ADDR, cmd, len, i;
	uint8_t reply[12];
	char buf[2048];

	if (!d->running || vgx_rd32(d, comm + GMCOMM_BUSY) == 0)
		return;

	cmd = vgx_rd32(d, comm + GMCOMM_CMD);
	len = vgx_rd32(d, comm + GMCOMM_LEN);

	switch (cmd) {

	case GMCMD_START:
		debugmsg(d->subsys, "", VERBOSITY_INFO, "start");
		d->start_ticks = VGX_START_TICKS;
		break;

	case GMCMD_TXINIT:
		debugmsg(d->subsys, "", VERBOSITY_INFO,
		    "textport on (monitor 0x%08x)",
		    vgx_rd32(d, comm + GMCOMM_ARG));
		tx_init(d);
		vgx_wr32(d, comm + GMCOMM_TXOK, 1);
		break;

	case GMCMD_PRINT:
	case GMCMD_TXPRINT:
		if (len > sizeof(buf))
			len = sizeof(buf);
		vgx_mem(d, comm + GMCOMM_ARG, buf, len, 0);
		if (!d->tx_on) {
			tx_init(d);
			vgx_wr32(d, comm + GMCOMM_TXOK, 1);
		}
		for (i = 0; i < len && buf[i] != '\0'; i++)
			tx_putc(d, buf[i]);
		tx_refresh(d);
		break;

	case GMCMD_DIAG:
	case GMCMD_GENERIC:
		/*  The reply: the request's type, and -1, an error.  */
		debugmsg(d->subsys, "", VERBOSITY_WARNING,
		    "command %i (request %i, %i bytes) not done", (int) cmd,
		    (int) vgx_rd32(d, comm + GMCOMM_ARG), (int) len);
		memset(reply, 0, sizeof(reply));
		vgx_mem(d, comm + GMCOMM_ARG, reply, 4, 0);
		memset(reply + 4, 0xff, 4);
		vgx_msg(d, GMMSG_CMDDATA, reply, sizeof(reply));
		break;

	default:
		debugmsg(d->subsys, "", VERBOSITY_WARNING,
		    "command %i (%i bytes: %08x %08x) not done", (int) cmd,
		    (int) len, vgx_rd32(d, comm + GMCOMM_ARG),
		    vgx_rd32(d, comm + GMCOMM_ARG + 4));
	}

	vgx_wr32(d, comm + GMCOMM_BUSY, 0);
}


/*****************************************************************************/


/*
 *  dev_sgi_vgx_tick():
 *
 *  Called by the machine's tick function.
 */
void dev_sgi_vgx_tick(struct sgi_vgx *d)
{
	if (d->running && d->start_ticks > 0 && --d->start_ticks == 0) {
		vgx_wr32(d, GMCOMM_ADDR + GMCOMM_ALIVE, GM_ALIVE_MAGIC);
		debugmsg(d->subsys, "", VERBOSITY_INFO, "running");
	}
	if (d->running)
		vgx_msg_deliver(d);
	tx_refresh(d);
}

DEVICE_ACCESS(sgi_vgx)
{
	struct sgi_vgx *d = (struct sgi_vgx *) extra;
	uint32_t offset = relative_addr & ~3, v = 0;
	size_t i;

	if (relative_addr >= VGX_REG_LENGTH) {
		if (writeflag == MEM_READ)
			memset(data, 0xff, len);
		return 1;
	}

	if (writeflag == MEM_WRITE) {
		for (i = 0; i < len; i++)
			v = (v << 8) | data[i];
		v <<= 8 * (4 - len - (relative_addr & 3));

		if (offset != VGX_REG_RESET) {
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
			    "write to 0x%06x: 0x%08x", offset, v);
			return 1;
		}
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_INFO,
		    "reset register: %i", (int) (v & 1));
		if (!(v & 1))
			d->msg_pending = 0;
		if (!(v & 1) || !d->running)
			d->start_ticks = 0;
		d->running = v & 1;
		return 1;
	}

	switch (offset) {
	case VGX_REG_RESET:
		v = d->running;
		break;
	case VGX_REG_TYPE:
		v = VGX_TYPE_FIFO | VGX_TYPE_NHALT | VGX_TYPE_CFIFO |
		    VGX_TYPE_DFIFO | (d->running? VGX_TYPE_NRESET : 0);
		break;
	default:
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
		    "read from 0x%06x", offset);
	}
	for (i = 0; i < len; i++)
		data[i] = v >> (8 * (3 - ((relative_addr + i) & 3)));
	return 1;
}

/*
 *  dev_sgi_vgx_init():
 *
 *  The registers are at baseaddr.  intr(intr_extra, status) sends an
 *  interrupt from the GM to the host.
 */
struct sgi_vgx *dev_sgi_vgx_init(struct machine *machine, struct memory *mem,
	uint64_t baseaddr, uint64_t length, void (*intr)(void *, int),
	void *intr_extra)
{
	struct sgi_vgx *d;

	CHECK_ALLOCATION(d = (struct sgi_vgx *) malloc(sizeof(*d)));
	memset(d, 0, sizeof(*d));
	d->machine = machine;
	d->subsys = debugmsg_register_subsystem("sgi_vgx");
	d->intr = intr;
	d->intr_extra = intr_extra;
	d->dirty_y0 = TX_ROWS;
	d->dirty_y1 = -1;
	d->cursor_drawn_y = -1;

	d->fb = dev_fb_init(machine, mem, VGX_FAKE_FB_ADDRESS, VFB_GENERIC,
	    VGX_XSIZE, VGX_YSIZE, VGX_XSIZE, VGX_YSIZE, 24, "SGI VGX");
	memory_device_register(mem, "sgi_vgx", baseaddr, length,
	    dev_sgi_vgx_access, d, DM_DEFAULT, NULL);

	return d;
}
