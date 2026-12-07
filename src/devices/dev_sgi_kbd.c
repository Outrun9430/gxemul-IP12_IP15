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
 *  COMMENT: SGI keyboard and mouse (4D series, Indigo)
 *
 *  They are on the two channels of a DUART (dev_scn2681.c): the keyboard on
 *  channel A, the mouse on channel B.  From IRIX's keyboard(7) and mouse(7):
 *
 *	o)  The keyboard sends one byte for each key going down, and the
 *	    same byte with bit 7 set when it goes up (600 baud).  The host
 *	    does shift, control, caps lock and repeat.  The host sends
 *	    control bytes: beeps, lights, and a request for the keyboard's
 *	    configuration (a DIP switch with the layout).
 *
 *	o)  The mouse sends five bytes when it has moved or a button has
 *	    changed (4800 baud): 10000LMR (a button's bit is 0 while it is
 *	    down), and two pairs of signed moves, right and up.
 *
 *  The keys come from the display as characters and xterm's escape
 *  sequences (see display_key() and display_char()), with their modifiers.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>

#include "console.h"
#include "cpu.h"
#include "device.h"
#include "devices.h"
#include "display.h"
#include "machine.h"
#include "misc.h"


#define	KBD_TICK_SHIFT		14

/*  Key codes:  */
#define	K_LEFTCTRL		2
#define	K_LEFTSHIFT		5
#define	K_ESC			6
#define	K_TAB			8
#define	K_RETURN		50
#define	K_BACKSPACE		60
#define	K_DELETE		61
#define	K_LEFT			72
#define	K_DOWN			73
#define	K_RIGHT			79
#define	K_UP			80
#define	K_SPACE			82
#define	K_LEFTALT		83
#define	K_F1			86
#define	K_INSERT		101
#define	K_HOME			102
#define	K_PAGEUP		103
#define	K_END			104
#define	K_PAGEDOWN		105
#define	K_UPSTROKE		0x80

/*  The answer to a configuration request, before the DIP switch:  */
#define	K_CONFIG		110
#define	K_DIP_US		0

/*  Control bytes with bit 0 clear:  */
#define	KC_CONFIG		0x10

#define	KBD_QUEUE		256
#define	KBD_MAX_HELD		8

/*  A lone ESC is the Esc key if nothing follows it for this long:  */
#define	KBD_ESCAPE_USEC		50000

#define	MOUSE_MAX		127

struct sgi_kbd_data {
	/*  The serial line, channel 0 the keyboard's and 1 the mouse's:  */
	int		(*receive)(void *line, int channel, uint8_t ch);
	void		*line;
	int		console_handle;
	int		subsys;

	uint8_t		queue[KBD_QUEUE];
	int		queue_head, queue_len;

	unsigned char	esc[24];	/*  an escape sequence so far  */
	int		esc_len;
	struct timeval	esc_time;

	int		hold_next;	/*  the next key stays down  */
	uint8_t		held[KBD_MAX_HELD];
	int		n_held;

	int		mouse_buttons;
	uint8_t		mouse_queue[5];
	int		mouse_queue_len;
};


/*  The keys of the printing characters: the unshifted ones, and the
    shifted ones of the same keys (US layout).  */
static const char kbd_plain[] =
	"abcdefghijklmnopqrstuvwxyz0123456789;.,'`-/\\=[]";
static const char kbd_shifted[] =
	"ABCDEFGHIJKLMNOPQRSTUVWXYZ)!@#$%^&*(:><\"~_?|+{}";
static const uint8_t kbd_code[] = {
	10, 35, 27, 17, 16, 18, 25, 26, 39, 33, 34, 41, 43,	/*  a-m  */
	36, 40, 47, 9, 23, 11, 24, 32, 28, 15, 20, 31, 19,	/*  n-z  */
	45, 7, 13, 14, 21, 22, 29, 30, 37, 38,			/*  0-9  */
	42, 51, 44, 49, 54, 46, 52, 56, 53, 48, 55
};


static void kbd_queue(struct sgi_kbd_data *d, uint8_t code)
{
	if (d->queue_len >= KBD_QUEUE)
		return;
	d->queue[(d->queue_head + d->queue_len) % KBD_QUEUE] = code;
	d->queue_len ++;
}


/*
 *  Types a key with modifiers (DISPLAY_MOD_*): the modifier keys go down
 *  around it.  A key that is to be held stays down, with its modifiers,
 *  until the display says that it is up.
 */
static void kbd_key(struct sgi_kbd_data *d, int code, int mods)
{
	static const struct { int mod, code; } m[3] = {
		{ DISPLAY_MOD_CTRL, K_LEFTCTRL },
		{ DISPLAY_MOD_ALT, K_LEFTALT },
		{ DISPLAY_MOD_SHIFT, K_LEFTSHIFT }
	};
	int i;

	for (i = 0; i < 3; i++)
		if (mods & m[i].mod)
			kbd_queue(d, m[i].code);
	kbd_queue(d, code);

	if (d->hold_next) {
		d->hold_next = 0;
		for (i = 2; i >= 0; i--)
			if ((mods & m[i].mod) && d->n_held < KBD_MAX_HELD)
				d->held[d->n_held++] = m[i].code;
		if (d->n_held < KBD_MAX_HELD)
			d->held[d->n_held++] = code;
		return;
	}

	kbd_queue(d, code | K_UPSTROKE);
	for (i = 2; i >= 0; i--)
		if (mods & m[i].mod)
			kbd_queue(d, m[i].code | K_UPSTROKE);
}


/*  Types a character: its key, with Shift or Control as it needs.  */
static void kbd_char(struct sgi_kbd_data *d, int ch, int mods)
{
	const char *p;

	switch (ch) {
	case '\r':
	case '\n':
		kbd_key(d, K_RETURN, mods);
		return;
	case '\t':
		kbd_key(d, K_TAB, mods);
		return;
	case '\b':
		kbd_key(d, K_BACKSPACE, mods);
		return;
	case 27:
		kbd_key(d, K_ESC, mods);
		return;
	case ' ':
		kbd_key(d, K_SPACE, mods);
		return;
	case 127:
		kbd_key(d, K_DELETE, mods);
		return;
	}

	/*  A control character is Control and its letter (or sign):  */
	if (ch > 0 && ch < 32) {
		ch = ch <= 26? 'a' + ch - 1 : ch + '@';
		mods |= DISPLAY_MOD_CTRL;
	}

	if (ch != 0 && (p = strchr(kbd_plain, ch)) != NULL)
		kbd_key(d, kbd_code[p - kbd_plain], mods);
	else if (ch != 0 && (p = strchr(kbd_shifted, ch)) != NULL)
		kbd_key(d, kbd_code[p - kbd_shifted],
		    mods | DISPLAY_MOD_SHIFT);
}


/*
 *  An escape sequence is complete (without its ESC): ESC O P..S and
 *  ESC [ ... with a final byte.  Returns 0 if it is not a key's.
 */
static int kbd_escape_key(struct sgi_kbd_data *d)
{
	static const int tilde_key[] = {
		0, 0, K_INSERT, K_DELETE, 0, K_PAGEUP, K_PAGEDOWN, 0, 0, 0, 0,
		K_F1, K_F1 + 1, K_F1 + 2, K_F1 + 3, K_F1 + 4, 0, K_F1 + 5,
		K_F1 + 6, K_F1 + 7, K_F1 + 8, K_F1 + 9, 0, K_F1 + 10,
		K_F1 + 11
	};
	int final = d->esc[d->esc_len - 1];
	int param[3] = { 0, 0, 0 }, n = 0, i, mods, code = 0;

	if (d->esc[0] == 'O') {
		if (final < 'P' || final > 'S')
			return 0;
		kbd_key(d, K_F1 + final - 'P', 0);
		return 1;
	}

	for (i = 1; i < d->esc_len - 1; i++) {
		if (d->esc[i] == ';') {
			if (++n > 2)
				return 0;
		} else if (d->esc[i] >= '0' && d->esc[i] <= '9')
			param[n] = param[n] * 10 + d->esc[i] - '0';
		else
			return 0;
	}

	mods = param[1] > 0? param[1] - 1 : 0;

	switch (final) {
	case 'A':	code = K_UP; break;
	case 'B':	code = K_DOWN; break;
	case 'C':	code = K_RIGHT; break;
	case 'D':	code = K_LEFT; break;
	case 'H':	code = K_HOME; break;
	case 'F':	code = K_END; break;
	case 'P':
	case 'Q':
	case 'R':
	case 'S':	code = K_F1 + final - 'P'; break;
	case '~':
		/*  ESC [ 27 ; mods ; character ~  */
		if (param[0] == 27) {
			kbd_char(d, param[2], mods);
			return 1;
		}
		if (param[0] < (int) (sizeof(tilde_key) / sizeof(int)))
			code = tilde_key[param[0]];
		break;
	}

	if (code == 0)
		return 0;

	kbd_key(d, code, mods);
	return 1;
}


/*  What was taken for an escape sequence is typed as its characters.  */
static void kbd_escape_flush(struct sgi_kbd_data *d)
{
	int i, n = d->esc_len;

	d->esc_len = 0;
	kbd_key(d, K_ESC, 0);
	for (i = 0; i < n; i++)
		kbd_char(d, d->esc[i], 0);
}


static void kbd_input(struct sgi_kbd_data *d, int key)
{
	if (key == CONSOLE_KEY_HOLD) {
		d->hold_next = 1;
		return;
	}

	if (key == CONSOLE_KEY_UP) {
		while (d->n_held > 0)
			kbd_queue(d, d->held[--d->n_held] | K_UPSTROKE);
		return;
	}

	if (key < 0 || key > 255)
		return;

	if (d->esc_len < 0) {
		/*  After an ESC:  */
		if (key == '[' || key == 'O') {
			d->esc[0] = key;
			d->esc_len = 1;
			return;
		}
		d->esc_len = 0;
		kbd_key(d, K_ESC, 0);
	} else if (d->esc_len > 0) {
		if (key < 32 || key >= 127 ||
		    d->esc_len >= (int) sizeof(d->esc)) {
			kbd_escape_flush(d);
		} else {
			d->esc[d->esc_len++] = key;
			if (d->esc[0] == '[' && (key < 0x40 || key > 0x7e))
				return;
			if (kbd_escape_key(d))
				d->esc_len = 0;
			else
				kbd_escape_flush(d);
			return;
		}
	}

	if (key == 27) {
		d->esc_len = -1;
		gettimeofday(&d->esc_time, NULL);
		return;
	}

	kbd_char(d, key, 0);
}


/*  What the host sends to the keyboard:  */
static void kbd_tx(void *extra, uint8_t ch)
{
	struct sgi_kbd_data *d = (struct sgi_kbd_data *) extra;

	debugmsg(d->subsys, "", VERBOSITY_DEBUG, "control byte 0x%02x", ch);

	if (!(ch & 1) && (ch & KC_CONFIG)) {
		kbd_queue(d, K_CONFIG);
		kbd_queue(d, K_DIP_US);
	}
}


static void mouse_tx(void *extra, uint8_t ch)
{
}


DEVICE_TICK(sgi_kbd)
{
	struct sgi_kbd_data *d = (struct sgi_kbd_data *) extra;
	int dx, dy, buttons, fb_nr, r;

	/*  Keys from the display:  */
	while (d->queue_len < KBD_QUEUE / 2 &&
	    console_keyavail(d->console_handle))
		kbd_input(d, console_readkey(d->console_handle));

	if (d->esc_len != 0 && !console_keyavail(d->console_handle)) {
		struct timeval tv;
		long usec;

		gettimeofday(&tv, NULL);
		usec = (tv.tv_sec - d->esc_time.tv_sec) * 1000000 +
		    (tv.tv_usec - d->esc_time.tv_usec);
		if (usec >= KBD_ESCAPE_USEC || usec < 0) {
			if (d->esc_len < 0) {
				d->esc_len = 0;
				kbd_key(d, K_ESC, 0);
			} else
				kbd_escape_flush(d);
		}
	}

	/*  One byte to the host:  */
	if (d->queue_len > 0) {
		r = d->receive(d->line, 0, d->queue[d->queue_head]);
		if (r != 0) {
			d->queue_head = (d->queue_head + 1) % KBD_QUEUE;
			d->queue_len --;
		}
	}

	/*  The mouse:  */
	if (d->mouse_queue_len == 0) {
		int cx, cy;

		console_getmouse(&dx, &dy, &buttons, &fb_nr);
		buttons &= 7;

		/*  A report moves at most this far; the rest comes next:  */
		cx = dx < -MOUSE_MAX? -MOUSE_MAX : dx > MOUSE_MAX?
		    MOUSE_MAX : dx;
		cy = dy < -MOUSE_MAX? -MOUSE_MAX : dy > MOUSE_MAX?
		    MOUSE_MAX : dy;
		if (cx != dx || cy != dy)
			console_mouse_coordinate_update(dx - cx, dy - cy,
			    fb_nr);

		if (cx == 0 && cy == 0 && buttons == d->mouse_buttons)
			return;

		d->mouse_buttons = buttons;

		/*  (The buttons are left, middle, right, as the display's
		    are; up is positive.)  */
		d->mouse_queue[4] = 0x80 | (~buttons & 7);
		d->mouse_queue[3] = cx;
		d->mouse_queue[2] = -cy;
		d->mouse_queue[1] = 0;
		d->mouse_queue[0] = 0;
		d->mouse_queue_len = 5;
	}

	r = d->receive(d->line, 1,
	    d->mouse_queue[d->mouse_queue_len - 1]);
	if (r > 0)
		d->mouse_queue_len --;
	else if (r < 0)
		d->mouse_queue_len = 0;
}


int dev_sgi_kbd_console_handle(struct sgi_kbd_data *d)
{
	return d->console_handle;
}


/*
 *  dev_sgi_kbd_tx():
 *
 *  A byte that the host sends on the keyboard's (0) or the mouse's (1)
 *  channel.
 */
void dev_sgi_kbd_tx(struct sgi_kbd_data *d, int channel, uint8_t ch)
{
	if (channel == 0)
		kbd_tx(d, ch);
	else
		mouse_tx(d, ch);
}


/*
 *  dev_sgi_kbd_init_line():
 *
 *  The keyboard and mouse on any serial line: receive(line, channel, ch)
 *  gives the host a byte, returning 1 if it was taken, 0 if there is no
 *  room yet, and -1 if the receiver is off; the line's owner passes what
 *  the host sends to dev_sgi_kbd_tx().  The keyboard is the display's:
 *  its console handle is to be the machine's main console.
 */
struct sgi_kbd_data *dev_sgi_kbd_init_line(struct machine *machine,
	int (*receive)(void *line, int channel, uint8_t ch), void *line)
{
	struct sgi_kbd_data *d;

	CHECK_ALLOCATION(d = (struct sgi_kbd_data *) malloc(sizeof(*d)));
	memset(d, 0, sizeof(*d));
	d->receive = receive;
	d->line = line;
	d->subsys = debugmsg_register_subsystem("sgi_kbd");

	d->console_handle = console_start_slave_inputonly(machine,
	    "SGI keyboard", 1);
	console_set_keys_with_modifiers(d->console_handle);

	machine_add_tickfunction(machine, dev_sgi_kbd_tick, d,
	    KBD_TICK_SHIFT);

	return d;
}


static int scn2681_line_receive(void *line, int channel, uint8_t ch)
{
	return dev_scn2681_receive((struct scn2681_data *) line, channel, ch);
}


/*
 *  dev_sgi_kbd_init():
 *
 *  The keyboard and mouse on the two channels of an SCN2681 DUART.
 */
struct sgi_kbd_data *dev_sgi_kbd_init(struct machine *machine,
	struct scn2681_data *duart)
{
	struct sgi_kbd_data *d = dev_sgi_kbd_init_line(machine,
	    scn2681_line_receive, duart);

	dev_scn2681_connect(duart, 0, kbd_tx, d);
	dev_scn2681_connect(duart, 1, mouse_tx, d);

	return d;
}
