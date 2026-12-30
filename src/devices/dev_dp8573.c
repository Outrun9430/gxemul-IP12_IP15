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
 *  COMMENT: National Semiconductor DP8572A and DP8573A real time clocks
 *
 *  32 registers: a main status register, two sets of control registers
 *  (chosen by the status register's RS bit), BCD time counters from
 *  hundredths of a second to years, compare and time save RAM, and plain
 *  RAM.  The DP8572A has a second page of 32 bytes of RAM (the status
 *  register's PS bit).
 *
 *  The counters count as the chip's do (2-digit years, with a 2-bit count
 *  of the years since a leap year in the Real-Time Mode register), driven
 *  by host time: at each access, they are moved forward by the time that
 *  has gone by.  The chip does not know which century or year base its
 *  guest uses, so the counters are what the guest wrote, moved forward.
 *
 *  With an NVRAM file, the registers are kept in it together with the
 *  host's time, and the counters are moved forward from that when the
 *  emulator starts.  Without one, or the first time, the clock starts at
 *  the host's time (UTC), with the year as the machine's guests count it.
 *
 *  The alarm and its interrupt are not emulated.  The register layout
 *  follows MAME's machine/dp8573a.cpp (by Ryan Holtz).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "cpu.h"
#include "devices.h"
#include "interrupt.h"
#include "machine.h"
#include "memory.h"
#include "misc.h"


#define	REG_MSR			0x00
#define	REG_RTMR		0x01
#define	REG_OMR			0x02
#define	REG_PFR_ICR0		0x03
#define	REG_TSCR_ICR1		0x04
#define	REG_HUNDREDTH		0x05
#define	REG_SECOND		0x06
#define	REG_MINUTE		0x07
#define	REG_HOUR		0x08
#define	REG_DAY			0x09
#define	REG_MONTH		0x0a
#define	REG_YEAR		0x0b
#define	REG_RAM_D1D0		0x0d
#define	REG_DAYOFWEEK		0x0e
#define	REG_SAVE_SECOND		0x19
#define	REG_SAVE_MINUTE		0x1a
#define	REG_SAVE_HOUR		0x1b
#define	REG_SAVE_DAY		0x1c
#define	REG_SAVE_MONTH		0x1d

#define	MSR_INT			0x01
#define	MSR_PER			0x04
#define	MSR_AL			0x08
#define	MSR_RS			0x40
#define	MSR_PS			0x80

#define	PFR_1MIN		0x01
#define	PFR_10S			0x02
#define	PFR_1S			0x04
#define	PFR_100MS		0x08
#define	PFR_10MS		0x10
#define	PFR_1MS			0x20
#define	PFR_OSF			0x40
#define	PFR_TM			0x80

#define	TSCR_TS			0x80

#define	RTMR_LY			0x03
#define	RTMR_12H		0x04
#define	RTMR_CSS		0x08

#define	DP_RAM_SIZE		64
#define	DP_SAVE_SIZE		(DP_RAM_SIZE + 2 + 8)
#define	DP_TICK_SHIFT		18

struct dp8573_data {
	int		has_page1;	/*  DP8572A  */

	uint8_t		ram[DP_RAM_SIZE];
	uint8_t		tscr;
	uint8_t		pfr;

	struct timeval	last;		/*  host time of the counters  */

	const char	*nvram_file;
	long		nvram_offset;
	int		dirty;
	time_t		saved;
};


static int from_bcd(uint8_t x)
{
	return (x >> 4) * 10 + (x & 15);
}

static uint8_t to_bcd(int x)
{
	return ((x / 10) << 4) | (x % 10);
}

/*  Adds 1 to a BCD counter that goes from min to max; true on a carry.  */
static int inc_bcd(uint8_t *p, int min, int max)
{
	int v = from_bcd(*p) + 1;
	int carry = v > max;

	*p = to_bcd(carry? min : v);
	return carry;
}

static void dp_save_time(struct dp8573_data *d)
{
	d->ram[REG_SAVE_SECOND] = d->ram[REG_SECOND];
	d->ram[REG_SAVE_MINUTE] = d->ram[REG_MINUTE];
	d->ram[REG_SAVE_HOUR] = d->ram[REG_HOUR];
	d->ram[REG_SAVE_DAY] = d->ram[REG_DAY];
	d->ram[REG_SAVE_MONTH] = d->ram[REG_MONTH];
}

/*  One second goes by:  */
static void dp_second(struct dp8573_data *d)
{
	static const int days[12] =
	    { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
	int month, maxdays, hour;

	d->pfr |= PFR_1S;
	if ((from_bcd(d->ram[REG_SECOND]) + 1) % 10 == 0)
		d->pfr |= PFR_10S;
	if (!inc_bcd(&d->ram[REG_SECOND], 0, 59))
		return;

	d->pfr |= PFR_1MIN;
	if (!inc_bcd(&d->ram[REG_MINUTE], 0, 59))
		return;

	if (d->ram[REG_RTMR] & RTMR_12H) {
		/*  1 to 12, with bit 5 for PM:  */
		hour = from_bcd(d->ram[REG_HOUR] & 0x1f);
		if (hour == 11) {
			d->ram[REG_HOUR] = (d->ram[REG_HOUR] ^ 0x20) & 0x20;
			d->ram[REG_HOUR] |= 0x12;
			if (d->ram[REG_HOUR] & 0x20)
				return;		/*  noon  */
		} else {
			d->ram[REG_HOUR] = (d->ram[REG_HOUR] & 0x20) |
			    to_bcd(hour == 12? 1 : hour + 1);
			return;
		}
	} else if (!inc_bcd(&d->ram[REG_HOUR], 0, 23))
		return;

	inc_bcd(&d->ram[REG_DAYOFWEEK], 1, 7);

	month = from_bcd(d->ram[REG_MONTH]);
	maxdays = month >= 1 && month <= 12? days[month - 1] : 31;
	if (month == 2 && (d->ram[REG_RTMR] & RTMR_LY) == 0)
		maxdays = 29;
	if (!inc_bcd(&d->ram[REG_DAY], 1, maxdays))
		return;

	if (!inc_bcd(&d->ram[REG_MONTH], 1, 12))
		return;

	inc_bcd(&d->ram[REG_YEAR], 0, 99);
	d->ram[REG_RTMR] = (d->ram[REG_RTMR] & ~RTMR_LY) |
	    ((d->ram[REG_RTMR] + 1) & RTMR_LY);
}

/*  A stopped clock, or one whose oscillator failed, stands still:  */
static int dp_running(struct dp8573_data *d)
{
	return d->ram[REG_RTMR] & RTMR_CSS && !(d->pfr & PFR_OSF);
}

/*  Moves the counters forward by the host time that has gone by:  */
static void dp_update(struct dp8573_data *d)
{
	struct timeval now;
	int64_t hundredths, seconds;
	int h;

	gettimeofday(&now, NULL);
	hundredths = (int64_t)(now.tv_sec - d->last.tv_sec) * 100 +
	    (now.tv_usec - d->last.tv_usec) / 10000;
	if (hundredths <= 0)
		return;

	d->last.tv_sec += hundredths / 100;
	d->last.tv_usec += (hundredths % 100) * 10000;
	if (d->last.tv_usec >= 1000000) {
		d->last.tv_usec -= 1000000;
		d->last.tv_sec ++;
	}

	if (!dp_running(d))
		return;

	d->pfr |= PFR_1MS | PFR_10MS;

	h = from_bcd(d->ram[REG_HUNDREDTH]) + hundredths % 100;
	seconds = hundredths / 100 + h / 100;
	if (h / 10 != from_bcd(d->ram[REG_HUNDREDTH]) / 10 ||
	    hundredths >= 10)
		d->pfr |= PFR_100MS;
	d->ram[REG_HUNDREDTH] = to_bcd(h % 100);

	if (seconds > 0)
		d->dirty = 1;
	while (seconds-- > 0)
		dp_second(d);

	if (d->tscr & TSCR_TS)
		dp_save_time(d);

	if (d->ram[REG_PFR_ICR0] & d->pfr & 0x3f)
		d->ram[REG_MSR] |= MSR_PER | MSR_INT;
}


/*
 *  The file has the host's time in whole seconds.  So the counters are saved
 *  as they were at the last whole second: the clock would else gain the rest
 *  at the next start of the emulator.  (In the first second of a minute that
 *  may not be possible.  Then d stays dirty, and the next tick tries again;
 *  but not while the clock stands still, as the host's was set back.)
 */
static void dp_save(struct dp8573_data *d)
{
	unsigned char buf[DP_SAVE_SIZE];
	uint64_t t = d->last.tv_sec;
	int second = from_bcd(d->ram[REG_SECOND]);
	int hundredth = from_bcd(d->ram[REG_HUNDREDTH]);
	FILE *f;
	int i;

	if (dp_running(d)) {
		hundredth -= (d->last.tv_usec + 5000) / 10000;
		if (hundredth < 0 && second > 0) {
			hundredth += 100;
			second --;
		} else if (hundredth < 0) {
			if (time(NULL) >= d->last.tv_sec)
				return;
			hundredth = 0;
		}
	}

	d->dirty = 0;
	d->saved = time(NULL);
	if (d->nvram_file == NULL)
		return;

	memcpy(buf, d->ram, DP_RAM_SIZE);
	buf[REG_SECOND] = to_bcd(second);
	buf[REG_HUNDREDTH] = to_bcd(hundredth);
	buf[DP_RAM_SIZE] = d->tscr;
	buf[DP_RAM_SIZE + 1] = 0xd5;		/*  valid  */
	for (i = 0; i < 8; i++)
		buf[DP_RAM_SIZE + 2 + i] = t >> (56 - i * 8);

	f = fopen(d->nvram_file, "r+b");
	if (f == NULL)
		f = fopen(d->nvram_file, "w+b");
	if (f == NULL)
		return;
	fseek(f, d->nvram_offset, SEEK_SET);
	fwrite(buf, 1, sizeof(buf), f);
	fclose(f);
}

static int dp_load(struct dp8573_data *d)
{
	unsigned char buf[DP_SAVE_SIZE];
	uint64_t t = 0;
	FILE *f;
	int i, ok;

	if (d->nvram_file == NULL || (f = fopen(d->nvram_file, "rb")) == NULL)
		return 0;
	fseek(f, d->nvram_offset, SEEK_SET);
	ok = fread(buf, 1, sizeof(buf), f) == sizeof(buf) &&
	    buf[DP_RAM_SIZE + 1] == 0xd5;
	fclose(f);
	if (!ok)
		return 0;

	memcpy(d->ram, buf, DP_RAM_SIZE);
	d->tscr = buf[DP_RAM_SIZE];
	for (i = 0; i < 8; i++)
		t = (t << 8) | buf[DP_RAM_SIZE + 2 + i];
	d->last.tv_sec = t;
	d->last.tv_usec = 0;
	return 1;
}


DEVICE_TICK(dp8573)
{
	struct dp8573_data *d = (struct dp8573_data *) extra;

	dp_update(d);
	if (d->dirty && time(NULL) != d->saved)
		dp_save(d);
}


uint8_t dev_dp8573_read(struct dp8573_data *d, int reg)
{
	uint8_t odata;

	reg &= 31;
	if (reg != 0 && d->has_page1 && d->ram[REG_MSR] & MSR_PS)
		return d->ram[32 + reg];

	dp_update(d);
	odata = d->ram[reg];

	if (reg >= REG_RTMR && reg <= REG_TSCR_ICR1 &&
	    !(d->ram[REG_MSR] & MSR_RS))
		switch (reg) {
		case REG_PFR_ICR0:
			/*  Reading the periodic flags clears them:  */
			odata = d->pfr;
			d->pfr &= ~0x3f;
			break;
		case REG_TSCR_ICR1:
			odata = d->tscr;
			break;
		default:
			odata = 0;
		}

	return odata;
}


void dev_dp8573_write(struct dp8573_data *d, int reg, uint8_t idata)
{
	reg &= 31;
	d->dirty = 1;

	if (reg != 0 && d->has_page1 && d->ram[REG_MSR] & MSR_PS) {
		d->ram[32 + reg] = idata;
		return;
	}

	dp_update(d);

	switch (reg) {

	case REG_MSR:
		d->ram[reg] = (d->ram[reg] & 0x0f) | (idata & 0xf0);
		/*  Writing a one to an interrupt flag clears it:  */
		d->ram[reg] &= ~(idata & (MSR_PER | MSR_AL));
		if (!(d->ram[reg] & 0x0e))
			d->ram[reg] &= ~MSR_INT;
		break;

	case REG_RTMR:
	case REG_OMR:
		if (d->ram[REG_MSR] & MSR_RS)
			d->ram[reg] = idata;
		break;

	case REG_PFR_ICR0:
		if (d->ram[REG_MSR] & MSR_RS)
			d->ram[reg] = idata;
		else
			d->pfr = (d->pfr & ~PFR_TM) | (idata & PFR_TM);
		break;

	case REG_TSCR_ICR1:
		if (d->ram[REG_MSR] & MSR_RS)
			d->ram[reg] = idata;
		else {
			d->tscr = idata & ~0x40;
			if (idata & TSCR_TS)
				dp_save_time(d);
		}
		break;

	case REG_RAM_D1D0:
		d->ram[reg] = idata & 3;
		break;

	case 0x0f:
	case 0x10:
	case 0x11:
	case 0x12:
		break;

	default:
		d->ram[reg] = idata;
	}
}


/*
 *  dev_dp8573_init():
 *
 *  has_page1 is true for a DP8572A.  The registers are kept in nvram_file
 *  (if not NULL) at nvram_offset.  When there are none yet, the clock is
 *  set to the host's time (UTC), with the years since year_base in its
 *  year counter (0 for the year's last two digits; IRIX counts from
 *  1970).
 */
struct dp8573_data *dev_dp8573_init(struct machine *machine, int has_page1,
	int year_base, const char *nvram_file, long nvram_offset)
{
	struct dp8573_data *d;
	struct tm *tm;
	time_t now;

	CHECK_ALLOCATION(d = (struct dp8573_data *) malloc(sizeof(*d)));
	memset(d, 0, sizeof(*d));
	d->has_page1 = has_page1;
	d->nvram_file = nvram_file;
	d->nvram_offset = nvram_offset;

	if (dp_load(d)) {
		/*  The clock went on while the emulator was not running:  */
		dp_update(d);
	} else {
		gettimeofday(&d->last, NULL);
		now = d->last.tv_sec;
		tm = gmtime(&now);
		d->ram[REG_HUNDREDTH] = to_bcd(d->last.tv_usec / 10000);
		d->ram[REG_SECOND] = to_bcd(tm->tm_sec);
		d->ram[REG_MINUTE] = to_bcd(tm->tm_min);
		d->ram[REG_HOUR] = to_bcd(tm->tm_hour);
		d->ram[REG_DAY] = to_bcd(tm->tm_mday);
		d->ram[REG_MONTH] = to_bcd(tm->tm_mon + 1);
		d->ram[REG_YEAR] = to_bcd((tm->tm_year + 1900 - year_base)
		    % 100);
		d->ram[REG_DAYOFWEEK] = to_bcd(tm->tm_wday + 1);
		d->ram[REG_RTMR] = RTMR_CSS | ((tm->tm_year + 1900) & 3);
	}

	machine_add_tickfunction(machine, dev_dp8573_tick, d, DP_TICK_SHIFT);

	return d;
}
