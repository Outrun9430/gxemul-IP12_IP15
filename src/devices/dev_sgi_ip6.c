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
 *  COMMENT: SGI IP6 CPU board (Personal IRIS 4D/20 and 4D/25)
 *
 *  The board's local I/O at 0x1f800000 to 0x1fbfffff:
 *
 *	1f800000  memory configuration (byte 0), system ID (byte 1)
 *	1f840000  VME interrupt status; 1f840008: mask
 *	1f880000  CPU configuration (16 bits at offset 2)
 *	1f8e0000  CPU auxiliary control: LEDs, the EEPROM's select and clock
 *	1f900000  DMA address low, 1f910000 map index, 1f920000 the map
 *	1f950000  LANCE Ethernet; 1f960000: its reset
 *	1f980000  local interrupt status (active low); 1f980008: mask
 *	1fa00000  timer 1 acknowledge; 1fa20000: timer 0 acknowledge
 *	1fa40000  bus error address, memory refresh address, graphics DMA
 *	1fa80000  SCSI ready and reset
 *	1faa0000  clear parity error; 1faa0004: parity error status
 *	1fb00000  WD33C93 SCSI: address (byte 1); 1fb00100: register
 *	1fb40000  8254 timer
 *	1fb80000  two SCN2681 DUARTs
 *	1fbc0000  DP8572A clock
 *
 *  Each register is one or two bytes of a 32-bit word, so the registers
 *  are emulated as words with the bytes that an access selects.
 *
 *  Interrupts: the local interrupts (DUARTs, SCSI, Ethernet, ...) share
 *  CPU interrupt 1; timer 0 (the scheduling clock) has interrupt 2, the
 *  FPU 3, timer 1 (the profiling clock) 4, and a bus error on a write 5.
 *  A read of a missing device (the VME bus, the graphics board) is a bus
 *  error exception.
 *
 *  The 8254's counter 2 divides 3.6864 MHz, and its output clocks counters
 *  0 and 1, which each latch an interrupt that a read of the acknowledge
 *  register clears.  The counters run in host time, and in the time of the
 *  CPU's instructions between two ticks (see pit_advance()).
 *
 *  The configuration (the PROM's environment variables and the Ethernet
 *  address) is in a 93C56 serial EEPROM, 128 words of 16 bits: its data
 *  input is a bit of the CPU configuration register, select and clock are
 *  bits of the auxiliary control register, and its data output is a bit
 *  of the system ID register.  It is kept in the machine's NVRAM file.
 *
 *  This is written from MAME's description of the board (sgi/ip6.cpp and
 *  sgi/ctl1.cpp, by Patrick Mackinlay).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>

#include "cpu.h"
#include "device.h"
#include "devices.h"
#include "interrupt.h"
#include "machine.h"
#include "memory.h"
#include "misc.h"


#define	IP6_IO_BASE		0x1f800000ULL
#define	IP6_IO_LENGTH		0x00400000

#define	IP6_VME_BASE		0x10000000ULL
#define	IP6_VME_LENGTH		0x0f000000
#define	IP6_GFX_BASE		0x1f000000ULL
#define	IP6_GFX_LENGTH		0x00800000

#define	IP6_TICK_SHIFT		14

/*  System ID register:  */
#define	SYSID_SERDATA		0x01	/*  EEPROM data out  */
#define	SYSID_FPPRES		0x02	/*  FPU present (active low)  */
#define	SYSID_VMEFBT		0x04	/*  VME fast bus timeout  */
#define	SYSID_GDMAERR		0x08	/*  graphics DMA: error,  */
#define	SYSID_GDMAEN		0x10	/*  busy,  */
#define	SYSID_GDMARDY		0x20	/*  at its end,  */
#define	SYSID_GDMARST		0x40	/*  in reset  */
#define	SYSID_VMERMW		0x80	/*  VME read-modify-write  */

/*  CPU configuration register:  */
#define	CPUCFG_SERDATA		0x0100	/*  EEPROM data in  */
#define	CPUCFG_SIN		0x0200	/*  system init (reset)  */
#define	CPUCFG_RPAR		0x0400	/*  enable parity checking  */
#define	CPUCFG_BAD		0x2000	/*  write bad parity  */

#define	PARERR_CPU		0x04	/*  parity error: a CPU access,  */
#define	PARERR_B0		0x80	/*  in byte 0 (to 0x10: byte 3)  */

/*  CPU auxiliary control register:  */
#define	AUXCTL_CS		0x20	/*  EEPROM chip select  */
#define	AUXCTL_CLK		0x40	/*  EEPROM clock  */
#define	AUXCTL_GFXRESET		0x80	/*  graphics reset (active low)  */

/*  Local interrupts (bits of the status register, active low):  */
#define	LIO_D0			0	/*  DUART 0 (keyboard and mouse)  */
#define	LIO_D1			1	/*  DUART 1 (serial ports)  */
#define	LIO_VR			2	/*  vertical retrace  */
#define	LIO_CENTR		3	/*  parallel port  */
#define	LIO_SCSI		4
#define	LIO_ENET		5
#define	LIO_GE			6	/*  graphics  */
#define	LIO_FIFO		7	/*  graphics FIFO full  */
#define	LIO_AC			8	/*  VME AC fail  */
#define	LIO_VRSTAT		9	/*  vertical retrace status  */
#define	N_LIO			10

#define	EEPROM_WORDS		128
#define	PIT_CLOCK		3686400.0

struct eeprom {
	uint16_t	word[EEPROM_WORDS];
	int		cs, clk, di, dout;
	int		started;
	int		nbits;		/*  command bits received  */
	uint32_t	shift;
	int		op, addr;
	int		data_bits;	/*  data bits to go (read or write)  */
	int		write_enabled;
	int		dirty;
};

struct pit_counter {
	int		mode;
	int		rw;		/*  1 = LSB, 2 = MSB, 3 = both  */
	int		write_msb, read_msb;
	uint16_t	reload;
	uint16_t	latch;
	int		latched;
	double		start;		/*  when it was loaded  */
	int		frozen;		/*  a new mode, and no count yet  */
	uint16_t	frozen_count;
	uint64_t	periods_seen;	/*  of counters 0 and 1  */
	int		pending;	/*  interrupts to deliver  */
	int		expired;	/*  one-shot modes  */
};

struct ip6_data {
	struct machine	*machine;
	int		subsys;

	struct interrupt irq_lio;
	struct interrupt irq_timer[2];
	struct interrupt irq_berr;
	int		timer_asserted[2];
	int		berr_asserted;

	uint8_t		memcfg;
	uint8_t		sysid;
	uint16_t	cpucfg;
	uint8_t		cpuauxctl;
	uint8_t		vme_isr, vme_imr;
	uint8_t		parerr;
	uint32_t	erradr;
	uint32_t	refadr;
	struct timeval	refadr_time;	/*  when refadr was written  */

	uint16_t	lio_isr;	/*  active low  */
	uint8_t		lio_imr;
	int		lio_asserted;

	uint16_t	dmalo;
	uint8_t		mapindex;
	uint16_t	dmahi[1024];

	uint32_t	gdma_dabr, gdma_bufadr;
	uint16_t	gdma_burst, gdma_buflen;
	int		gdma_active;
	int		gdma_words;	/*  left of the buffer  */
	uint32_t	iom[4];		/*  printer and audio DMA registers  */

	struct eeprom	eeprom;
	const char	*nvram_file;

	struct pit_counter pit[3];
	struct timeval	pit_epoch;
	double		pit_now;	/*  the timer's time, in seconds  */
	uint64_t	pit_instrs;	/*  instructions at pit_now  */

	struct scn2681_data *duart[2];
	struct dp8573_data *rtc;
	struct wd33c93_data *scsi;
	struct le_data	*enet;
	struct sgi_gr1_data *gr1;	/*  NULL: no graphics board  */
	struct sgi_kbd_data *kbd;

	int		reset_pending;

	/*  Memory parity (see ip6_parity_update):  */
	uint8_t		*parity_bad;	/*  one bit per byte of RAM  */
	uint32_t	parity_ram;	/*  bytes of RAM  */
	int		parity_n_bad;
	int		parity_active;
};


/*****************************************************************************/
/*  Interrupts  */


static void ip6_lio_update(struct ip6_data *d)
{
	int assert = (~d->lio_isr & d->lio_imr) != 0;

	if (assert && !d->lio_asserted) {
		debugmsg(d->subsys, "", VERBOSITY_DEBUG, "local interrupt: "
		    "status 0x%03x (active low), mask 0x%02x", d->lio_isr,
		    d->lio_imr);
		INTERRUPT_ASSERT(d->irq_lio);
	}
	else if (!assert && d->lio_asserted)
		INTERRUPT_DEASSERT(d->irq_lio);
	d->lio_asserted = assert;
}

static void ip6_lio_assert(struct interrupt *interrupt)
{
	struct ip6_data *d = (struct ip6_data *) interrupt->extra;
	d->lio_isr &= ~interrupt->line;
	ip6_lio_update(d);
}

static void ip6_lio_deassert(struct interrupt *interrupt)
{
	struct ip6_data *d = (struct ip6_data *) interrupt->extra;

	/*  (The graphics FIFO's interrupt is a level too: IRIX's handler
	    waits, with the interrupt enabled, until the status bit says
	    that the FIFO is less than half full.)  */
	d->lio_isr |= interrupt->line;
	ip6_lio_update(d);
}


/*  A bus error on a write is an interrupt, as the write was buffered:  */
static void ip6_write_bus_error(struct ip6_data *d, uint32_t paddr)
{
	d->erradr = paddr;
	if (!d->berr_asserted)
		INTERRUPT_ASSERT(d->irq_berr);
	d->berr_asserted = 1;
}


/*****************************************************************************/
/*  Memory parity  */


/*
 *  Memory has a parity bit for each byte.  The PROM and IRIX test the
 *  parity logic:
 *
 *	o)  While CPUCFG_BAD is set, a write stores wrong parity.
 *	o)  While CPUCFG_RPAR is set, a read of a byte with wrong parity is
 *	    a bus error.  The parity error register then tells which bytes
 *	    of the word were wrong, and the error address register where.
 *	o)  A write without CPUCFG_BAD stores good parity again.
 *
 *  This is rare.  So RAM is a device (which is slow) only while wrong
 *  parity is being written, or is stored somewhere.
 */

DEVICE_ACCESS(sgi_ip6_parity)
{
	struct ip6_data *d = (struct ip6_data *) extra;
	unsigned char *p = memory_paddr_to_hostaddr(mem, relative_addr,
	    writeflag);
	int err = 0;
	size_t i;

	if (writeflag == MEM_WRITE) {
		memcpy(p, data, len);
		for (i = 0; i < len; i++) {
			uint32_t a = relative_addr + i;
			int bit = 1 << (a & 7);
			int bad = d->parity_bad[a >> 3] & bit;

			if (d->cpucfg & CPUCFG_BAD) {
				if (!bad) {
					d->parity_bad[a >> 3] |= bit;
					d->parity_n_bad ++;
				}
			} else if (bad) {
				d->parity_bad[a >> 3] &= ~bit;
				d->parity_n_bad --;
			}
		}
		if (cpu->invalidate_code_translation != NULL)
			cpu->invalidate_code_translation(cpu, relative_addr,
			    INVALIDATE_PADDR);
		return 1;
	}

	if (p != NULL)
		memcpy(data, p, len);
	else
		memset(data, 0, len);

	if (!(d->cpucfg & CPUCFG_RPAR))
		return 1;

	for (i = 0; i < len; i++) {
		uint32_t a = relative_addr + i;

		if (d->parity_bad[a >> 3] & (1 << (a & 7))) {
			d->parerr |= (PARERR_B0 >> (a & 3)) | PARERR_CPU;
			err = 1;
		}
	}

	if (err) {
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "parity error at 0x%08x, parerr 0x%02x",
		    (int) relative_addr, d->parerr);
		d->erradr = relative_addr;
		return 0;
	}

	return 1;
}


/*  Puts the parity device over RAM, or removes it:  */
static void ip6_parity_update(struct cpu *cpu, struct ip6_data *d)
{
	struct memory *mem = cpu->mem;
	int active = (d->cpucfg & CPUCFG_BAD) || d->parity_n_bad > 0;
	int i;

	if (active == d->parity_active)
		return;

	d->parity_active = active;

	if (active) {
		if (d->parity_bad == NULL) {
			d->parity_ram = d->machine->physical_ram_in_mb << 20;
			CHECK_ALLOCATION(d->parity_bad = (uint8_t *)
			    malloc(d->parity_ram / 8));
			memset(d->parity_bad, 0, d->parity_ram / 8);
		}

		memory_device_register(mem, "sgi_ip6_parity", 0,
		    d->parity_ram, dev_sgi_ip6_parity_access, d,
		    DM_DEFAULT, NULL);

		/*  No load or store may go straight to RAM now:  */
		cpu->invalidate_translation_caches(cpu, 0, INVALIDATE_ALL);
		return;
	}

	for (i = 0; i < mem->n_mmapped_devices; i++)
		if (mem->devices[i].f == dev_sgi_ip6_parity_access) {
			memory_device_remove(mem, i);
			break;
		}
}


/*
 *  DMA to and from memory.  It does not go through the parity device
 *  (devices get no accesses without exceptions): a write stores good
 *  parity.
 */
static void ip6_dma_rw(struct ip6_data *d, struct cpu *cpu, uint32_t paddr,
	unsigned char *buf, size_t len, int writeflag)
{
	if (d->parity_active && paddr < d->parity_ram &&
	    paddr + len <= d->parity_ram) {
		unsigned char *p = memory_paddr_to_hostaddr(cpu->mem, paddr,
		    writeflag? MEM_WRITE : MEM_READ);
		size_t i;

		if (!writeflag) {
			if (p != NULL)
				memcpy(buf, p, len);
			else
				memset(buf, 0, len);
			return;
		}

		memcpy(p, buf, len);
		for (i = 0; i < len && d->parity_n_bad > 0; i++) {
			uint32_t a = paddr + i;
			if (d->parity_bad[a >> 3] & (1 << (a & 7))) {
				d->parity_bad[a >> 3] &= ~(1 << (a & 7));
				d->parity_n_bad --;
			}
		}
		if (cpu->invalidate_code_translation != NULL)
			cpu->invalidate_code_translation(cpu, paddr,
			    INVALIDATE_PADDR);
		return;
	}

	cpu->memory_rw(cpu, cpu->mem, paddr, buf, len,
	    writeflag? MEM_WRITE : MEM_READ, PHYSICAL | NO_EXCEPTIONS);
}


/*****************************************************************************/
/*  93C56 serial EEPROM  */


static void eeprom_save(struct ip6_data *d)
{
	unsigned char buf[EEPROM_WORDS * 2];
	FILE *f;
	int i;

	d->eeprom.dirty = 0;
	if (d->nvram_file == NULL)
		return;

	for (i = 0; i < EEPROM_WORDS; i++) {
		buf[i * 2] = d->eeprom.word[i] >> 8;
		buf[i * 2 + 1] = d->eeprom.word[i] & 0xff;
	}

	f = fopen(d->nvram_file, "r+b");
	if (f == NULL)
		f = fopen(d->nvram_file, "w+b");
	if (f == NULL) {
		debugmsg(d->subsys, "eeprom", VERBOSITY_ERROR,
		    "can't write %s", d->nvram_file);
		return;
	}
	fwrite(buf, 1, sizeof(buf), f);
	fclose(f);
}

static void eeprom_load(struct ip6_data *d)
{
	unsigned char buf[EEPROM_WORDS * 2];
	FILE *f;
	int i;

	memset(buf, 0xff, sizeof(buf));
	if (d->nvram_file != NULL && (f = fopen(d->nvram_file, "rb")) != NULL) {
		if (fread(buf, 1, sizeof(buf), f) != sizeof(buf))
			memset(buf, 0xff, sizeof(buf));
		fclose(f);
	}

	for (i = 0; i < EEPROM_WORDS; i++)
		d->eeprom.word[i] = (buf[i * 2] << 8) | buf[i * 2 + 1];
}

/*  The command (2 bits) and address (8 bits) are in; start on it:  */
static void eeprom_command(struct ip6_data *d)
{
	struct eeprom *e = &d->eeprom;
	int i;

	e->op = (e->shift >> 8) & 3;
	e->addr = e->shift & (EEPROM_WORDS - 1);
	e->data_bits = 0;

	switch (e->op) {
	case 2:	/*  READ: a zero, then the bits of the word  */
		e->dout = 0;
		e->shift = e->word[e->addr];
		e->data_bits = 16;
		break;
	case 1:	/*  WRITE: 16 data bits follow  */
		e->shift = 0;
		e->data_bits = 16;
		break;
	case 3:	/*  ERASE  */
		if (e->write_enabled) {
			e->word[e->addr] = 0xffff;
			e->dirty = 1;
		}
		break;
	case 0:	switch ((e->shift >> 6) & 3) {
		case 3:	e->write_enabled = 1;		/*  EWEN  */
			break;
		case 0:	e->write_enabled = 0;		/*  EWDS  */
			break;
		case 2:	if (e->write_enabled) {		/*  ERAL  */
				for (i = 0; i < EEPROM_WORDS; i++)
					e->word[i] = 0xffff;
				e->dirty = 1;
			}
			break;
		case 1:	e->shift = 0;			/*  WRAL  */
			e->data_bits = 16;
			break;
		}
		break;
	}
}

static void eeprom_clock(struct ip6_data *d)
{
	struct eeprom *e = &d->eeprom;
	int i;

	if (!e->started) {
		/*  Wait for the start bit:  */
		if (e->di) {
			e->started = 1;
			e->nbits = 0;
			e->shift = 0;
		}
		return;
	}

	if (e->nbits < 10) {
		e->shift = (e->shift << 1) | e->di;
		if (++e->nbits == 10)
			eeprom_command(d);
		return;
	}

	if (e->data_bits == 0)
		return;

	if (e->op == 2) {
		e->dout = (e->shift >> 15) & 1;
		e->shift <<= 1;
		if (--e->data_bits == 0) {
			/*  The next word follows:  */
			e->addr = (e->addr + 1) & (EEPROM_WORDS - 1);
			e->shift = e->word[e->addr];
			e->data_bits = 16;
		}
		return;
	}

	e->shift = (e->shift << 1) | e->di;
	if (--e->data_bits == 0 && e->write_enabled) {
		if (e->op == 1)
			e->word[e->addr] = e->shift;
		else
			for (i = 0; i < EEPROM_WORDS; i++)
				e->word[i] = e->shift;
		e->dirty = 1;
	}
}

static void eeprom_lines(struct ip6_data *d, int cs, int clk)
{
	struct eeprom *e = &d->eeprom;

	if (!cs) {
		/*  Deselected: the command ends, and it is ready again.  */
		if (e->cs && e->dirty)
			eeprom_save(d);
		e->started = 0;
		e->data_bits = 0;
		e->dout = 1;
	} else if (clk && !e->clk)
		eeprom_clock(d);

	e->cs = cs;
	e->clk = clk;
}


/*****************************************************************************/
/*  8254 timer  */


/*
 *  The counters run in the timer's own time, which is the host's time at
 *  the last tick, plus the time that the instructions since then take on
 *  the real CPU (see pit_advance()).
 *
 *  The PROM, sash and the IRIX kernels time a short piece of code with
 *  counter 2 (128 nops in the PROM; 512 turns of a loop, which are about
 *  300 counts of 271 ns on a 4D/20) to set up their delay loops and to
 *  find the CPU's frequency, and they divide by what they get.  A host
 *  runs that code in less than one count of the timer, or in a few, which
 *  they can't use: they end with a division by zero, and the kernel of
 *  IRIX 3.3 takes 100 to 1000 counts only.  With the time of the
 *  instructions, they get what they get on the real machine.  (Their delay
 *  loops are then shorter in host time, as all code is.)
 *
 *  The instruction count is exact to about 120 instructions only (see
 *  n_translated_instrs), and an access to the timer takes
 *  PIT_ACCESS_TIME at least, so that none of the results is zero: with N
 *  counts, the PROM's delay factor is 2 * floor(0.208 * N), and the
 *  factor of IRIX 4.0.5's sash is floor(0.0527 * N).  6 microseconds are
 *  22 counts.
 */
#define	PIT_ACCESS_TIME		0.000006

/*  The time of an instruction of the 4D/20's 12.5 MHz R2000A:  */
#define	PIT_INSTR_TIME		(1.0 / 12500000.0)

/*
 *  The longest time between two ticks that the guest sees (seconds).  As in
 *  dev_sgi_ip15.c: the emulator itself can stop for about half a second (on
 *  Windows, at least with the screen locked, in SDL_RenderPresent()), and
 *  the guest's clock must not lose that time.
 */
#define	PIT_MAX_CATCH_UP	2.0

/*  Interrupts of a timer that wait for delivery, at most: more than those of
    PIT_MAX_CATCH_UP at IRIX's 100 Hz.  */
#define	PIT_MAX_PENDING		400

static double pit_host_time(struct ip6_data *d)
{
	struct timeval now;

	gettimeofday(&now, NULL);
	return (now.tv_sec - d->pit_epoch.tv_sec) +
	    (now.tv_usec - d->pit_epoch.tv_usec) / 1000000.0;
}

static uint64_t pit_instrs(struct cpu *cpu)
{
	return cpu->ninstrs + cpu->n_translated_instrs;
}

/*  An access to the timer: the time of the instructions since the last
    access or tick goes by.  */
static void pit_advance(struct cpu *cpu, struct ip6_data *d)
{
	uint64_t now = pit_instrs(cpu);
	int64_t n = (int64_t) (now - d->pit_instrs);
	double t = n > 0? n * PIT_INSTR_TIME : 0.0;

	d->pit_instrs = now;
	d->pit_now += t < PIT_ACCESS_TIME? PIT_ACCESS_TIME : t;
}

static double pit_elapsed(struct ip6_data *d, struct pit_counter *c)
{
	return d->pit_now - c->start;
}

static double pit_reload(struct pit_counter *c)
{
	return c->reload == 0? 65536.0 : c->reload;
}

/*  The clock of a counter: counter 2's output clocks counters 0 and 1.  */
static double pit_clock(struct ip6_data *d, int nr)
{
	if (nr == 2)
		return PIT_CLOCK;
	return PIT_CLOCK / pit_reload(&d->pit[2]);
}

static int pit_periodic(struct pit_counter *c)
{
	return (c->mode & 3) == 2 || (c->mode & 3) == 3;
}

static uint16_t pit_count(struct ip6_data *d, int nr)
{
	struct pit_counter *c = &d->pit[nr];
	double reload = pit_reload(c);
	double ticks = pit_elapsed(d, c) * pit_clock(d, nr);

	if (c->frozen)
		return c->frozen_count;

	if (pit_periodic(c))
		ticks -= reload * (uint64_t)(ticks / reload);
	else if (ticks > reload)
		return 0;

	return (uint16_t)(reload - ticks);
}

static void pit_restart(struct ip6_data *d, int nr)
{
	struct pit_counter *c = &d->pit[nr];

	c->start = d->pit_now;
	c->periods_seen = 0;
	c->expired = 0;
	c->frozen = 0;

	/*  A new rate of counter 2 restarts the counters that it clocks:  */
	if (nr == 2) {
		pit_restart(d, 0);
		pit_restart(d, 1);
	}
}

static void pit_write(struct cpu *cpu, struct ip6_data *d, int reg,
	uint8_t idata)
{
	struct pit_counter *c;
	int nr;

	pit_advance(cpu, d);

	if (reg == 3) {
		nr = idata >> 6;
		if (nr == 3) {
			/*  Read-back command: latch the selected counts.  */
			if (!(idata & 0x20))
				for (nr = 0; nr < 3; nr++)
					if (idata & (2 << nr) &&
					    !d->pit[nr].latched) {
						d->pit[nr].latch =
						    pit_count(d, nr);
						d->pit[nr].latched = 1;
						d->pit[nr].read_msb = 0;
					}
			return;
		}

		c = &d->pit[nr];
		if (((idata >> 4) & 3) == 0) {
			/*  Counter latch command  */
			if (!c->latched) {
				c->latch = pit_count(d, nr);
				c->latched = 1;
				c->read_msb = 0;
			}
			return;
		}

		/*  A new mode: the counter stops where it is, until it is
		    loaded.  */
		c->frozen_count = pit_count(d, nr);
		c->frozen = 1;
		c->rw = (idata >> 4) & 3;
		c->mode = (idata >> 1) & 7;
		c->write_msb = c->read_msb = 0;
		c->latched = 0;
		c->pending = 0;
		c->expired = 1;
		return;
	}

	c = &d->pit[reg];
	switch (c->rw) {
	case 1:	c->reload = (c->reload & 0xff00) | idata;
		break;
	case 2:	c->reload = (c->reload & 0x00ff) | (idata << 8);
		break;
	default:if (!c->write_msb) {
			c->reload = (c->reload & 0xff00) | idata;
			c->write_msb = 1;
			return;
		}
		c->reload = (c->reload & 0x00ff) | (idata << 8);
		c->write_msb = 0;
	}

	pit_restart(d, reg);
}

static uint8_t pit_read(struct cpu *cpu, struct ip6_data *d, int reg)
{
	struct pit_counter *c;
	uint16_t count;
	uint8_t odata;

	if (reg == 3)
		return 0;

	pit_advance(cpu, d);

	c = &d->pit[reg];
	count = c->latched? c->latch : pit_count(d, reg);

	switch (c->rw) {
	case 1:	odata = count & 0xff;
		c->latched = 0;
		break;
	case 2:	odata = count >> 8;
		c->latched = 0;
		break;
	default:if (!c->read_msb) {
			odata = count & 0xff;
			c->read_msb = 1;
		} else {
			odata = count >> 8;
			c->read_msb = 0;
			c->latched = 0;
		}
	}

	return odata;
}

/*  Counts the interrupts of counters 0 and 1 that are due:  */
static void pit_catch_up(struct ip6_data *d)
{
	int nr;

	for (nr = 0; nr < 2; nr++) {
		struct pit_counter *c = &d->pit[nr];
		double periods;
		uint64_t n;

		if (c->rw == 0 || c->expired)
			continue;

		periods = pit_elapsed(d, c) * pit_clock(d, nr) / pit_reload(c);
		if (!pit_periodic(c)) {
			if (periods >= 1.0) {
				c->expired = 1;
				c->pending = 1;
			}
			continue;
		}

		n = (uint64_t) periods;
		if (n > c->periods_seen) {
			c->pending += n - c->periods_seen;
			c->periods_seen = n;
			/*  Don't fall behind by more than a few seconds:  */
			if (c->pending > PIT_MAX_PENDING)
				c->pending = PIT_MAX_PENDING;
		}
	}
}

static void pit_ack(struct ip6_data *d, int nr)
{
	if (d->timer_asserted[nr])
		INTERRUPT_DEASSERT(d->irq_timer[nr]);
	d->timer_asserted[nr] = 0;
}


/*
 *  The board's reset (the CPU configuration register's SIN bit).  The
 *  EEPROM and the clock keep what they have.
 */
static void ip6_reset(struct ip6_data *d)
{
	int nr;

	d->reset_pending = 0;

	d->memcfg = 0;
	d->cpucfg = 0;
	d->cpuauxctl = 0;
	d->vme_isr = d->vme_imr = 0;
	d->parerr = 0;
	d->erradr = d->refadr = 0;
	d->sysid &= ~(SYSID_VMEFBT | SYSID_VMERMW | SYSID_GDMAERR |
	    SYSID_GDMAEN | SYSID_GDMARDY | SYSID_GDMARST);
	d->gdma_active = d->gdma_words = 0;

	d->lio_imr = 0;
	ip6_lio_update(d);

	if (d->berr_asserted)
		INTERRUPT_DEASSERT(d->irq_berr);
	d->berr_asserted = 0;

	for (nr = 0; nr < 3; nr++) {
		memset(&d->pit[nr], 0, sizeof(d->pit[nr]));
		if (nr < 2)
			pit_ack(d, nr);
	}

	eeprom_lines(d, 0, 0);
}


static void ip6_gdma_run(struct cpu *cpu, struct ip6_data *d);

DEVICE_TICK(sgi_ip6)
{
	struct ip6_data *d = (struct ip6_data *) extra;
	double host_time;
	int nr;

	if (d->reset_pending) {
		ip6_reset(d);
		if (d->parity_bad != NULL)
			memset(d->parity_bad, 0, d->parity_ram / 8);
		d->parity_n_bad = 0;
		ip6_parity_update(cpu, d);
		mips_cpu_reset(cpu);
		return;
	}

	/*  (The parity device can not remove itself during an access.)  */
	if (d->parity_active)
		ip6_parity_update(cpu, d);

	/*  The graphics board's vertical retrace: an interrupt, and a
	    status bit which is low for a tick:  */
	if (d->gr1 != NULL) {
		if (dev_sgi_gr1_tick(cpu, d->gr1)) {
			d->lio_isr &= ~((1 << LIO_VR) | (1 << LIO_VRSTAT));
			ip6_lio_update(d);
		} else
			d->lio_isr |= 1 << LIO_VRSTAT;
	}

	/*
	 *  The timer's time catches up with the host's.  A long time since
	 *  the last tick is one in which the emulator did not run (it was
	 *  stopped in the debugger, or the host slept): the guest does not
	 *  see it, except its last 2 s, as its drivers' timeouts would end.
	 */
	host_time = pit_host_time(d);
	if (host_time > d->pit_now + PIT_MAX_CATCH_UP) {
		double skip = host_time - d->pit_now - PIT_MAX_CATCH_UP;
		int64_t usec = (int64_t) (skip * 1000000.0);

		d->pit_epoch.tv_sec += usec / 1000000;
		d->pit_epoch.tv_usec += usec % 1000000;
		if (d->pit_epoch.tv_usec >= 1000000) {
			d->pit_epoch.tv_sec ++;
			d->pit_epoch.tv_usec -= 1000000;
		}
		host_time -= skip;
	}
	if (host_time > d->pit_now)
		d->pit_now = host_time;
	d->pit_instrs = pit_instrs(cpu);

	if (d->gdma_active)
		ip6_gdma_run(cpu, d);

	pit_catch_up(d);

	for (nr = 0; nr < 2; nr++)
		if (d->pit[nr].pending > 0 && !d->timer_asserted[nr]) {
			d->pit[nr].pending --;
			d->timer_asserted[nr] = 1;
			INTERRUPT_ASSERT(d->irq_timer[nr]);
		}
}


/*****************************************************************************/
/*  Graphics DMA  */


/*
 *  The graphics DMA channel moves words between memory and the graphics
 *  board (pixels, and the contexts of graphics processes).  It goes
 *  through an array of descriptors in memory, at the descriptor array
 *  base register: each is the address of a buffer, and a control word
 *  with the buffer's length (bytes, less 4), the direction, and a mark
 *  for the last one.  After that one the channel stops, with "ready" in
 *  the system ID register; a start then goes on with the next descriptor.
 */
#define	GDMA_HTOG		0x2000	/*  host to graphics  */
#define	GDMA_LAST		0x8000

static void ip6_gdma_run(struct cpu *cpu, struct ip6_data *d)
{
	unsigned char buf[8];
	uint32_t word;

	while (d->gdma_active && d->gr1 != NULL) {
		if (d->gdma_words == 0) {
			ip6_dma_rw(d, cpu, d->gdma_dabr, buf, 8, 0);
			d->gdma_dabr += 8;
			d->gdma_bufadr = (buf[0] << 24) | (buf[1] << 16) |
			    (buf[2] << 8) | buf[3];
			d->gdma_buflen = (buf[6] << 8) | buf[7];
			d->gdma_words = ((d->gdma_buflen & 0x1fff) >> 2) + 1;

			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
			    "graphics DMA: %i words %s 0x%08x%s",
			    d->gdma_words, d->gdma_buflen & GDMA_HTOG?
			    "from" : "to", d->gdma_bufadr,
			    d->gdma_buflen & GDMA_LAST? " (last)" : "");
		}

		while (d->gdma_words > 0) {
			if (d->gdma_buflen & GDMA_HTOG) {
				ip6_dma_rw(d, cpu, d->gdma_bufadr, buf, 4, 0);
				word = (buf[0] << 24) | (buf[1] << 16) |
				    (buf[2] << 8) | buf[3];
				if (!dev_sgi_gr1_dma_write(d->gr1, word))
					return;
			} else {
				if (!dev_sgi_gr1_dma_read(d->gr1, &word))
					return;
				buf[0] = word >> 24;
				buf[1] = word >> 16;
				buf[2] = word >> 8;
				buf[3] = word;
				ip6_dma_rw(d, cpu, d->gdma_bufadr, buf, 4, 1);
			}

			d->gdma_bufadr += 4;
			d->gdma_words --;
		}

		if (d->gdma_buflen & GDMA_LAST) {
			d->gdma_active = 0;
			d->sysid &= ~SYSID_GDMAEN;
			d->sysid |= SYSID_GDMARDY;
		}
	}
}


/*****************************************************************************/
/*  Registers  */


/*
 *  The memory refresh address: a refresh cycle every 64 microseconds goes
 *  through 4 addresses of 4096 bytes, while the refresh timer is enabled
 *  (a bit of the memory configuration register).  The PROM times the CPU
 *  with it.
 */
#define	MEMCFG_TIMER		0x20
static uint32_t ip6_refadr(struct ip6_data *d)
{
	struct timeval now;
	double seconds;

	if (!(d->memcfg & MEMCFG_TIMER))
		return d->refadr;

	gettimeofday(&now, NULL);
	seconds = (now.tv_sec - d->refadr_time.tv_sec) +
	    (now.tv_usec - d->refadr_time.tv_usec) / 1000000.0;

	return d->refadr + (uint32_t)(int64_t)(seconds * 15625.0) * 16384;
}


/*
 *  ip6_read():
 *
 *  Reads the bytes of the word at addr that mask selects.
 */
static uint32_t ip6_read(struct cpu *cpu, struct ip6_data *d, uint32_t addr,
	uint32_t mask)
{
	uint32_t odata = 0;

	/*  The DMA map:  */
	if (addr >= 0x1f920000 && addr < 0x1f921000)
		return d->dmahi[(addr - 0x1f920000) >> 2];

	/*  Devices with a register per word, in the first byte:  */
	if (addr >= 0x1fb40000 && addr < 0x1fb40010) {
		if (mask & 0xff000000)
			odata = pit_read(cpu, d, (addr >> 2) & 3) << 24;
		return odata;
	}
	if (addr >= 0x1fb80000 && addr < 0x1fb80100) {
		if (mask & 0xff000000)
			odata = dev_scn2681_read(d->duart[(addr >> 2) & 1],
			    (addr >> 4) & 15) << 24;
		return odata;
	}
	if (addr >= 0x1fbc0000 && addr < 0x1fbc0080) {
		if (mask & 0xff000000)
			odata = dev_dp8573_read(d->rtc, (addr >> 2) & 31)
			    << 24;
		return odata;
	}

	/*  The LANCE's data port, and at 0x100 its address port:  */
	if (addr >= 0x1f950000 && addr < 0x1f950200) {
		if (mask & 0xffff0000)
			odata = (uint32_t) dev_le_reg_access(cpu, d->enet,
			    (addr >> 8) & 1, MEM_READ, 0) << 16;
		return odata;
	}

	switch (addr) {

	case 0x1f800000:
		odata = d->memcfg << 24;
		if (mask & 0x00ff0000) {
			uint8_t sysid = d->sysid & ~SYSID_SERDATA;
			if (d->eeprom.dout)
				sysid |= SYSID_SERDATA;
			odata |= sysid << 16;
		}
		break;

	case 0x1f840000:
		odata = d->vme_isr;
		break;
	case 0x1f840008:
		odata = d->vme_imr;
		break;

	case 0x1f880000:
		odata = d->cpucfg;
		break;

	case 0x1f8e0000:
		odata = d->cpuauxctl << 24;
		break;

	case 0x1f900000:
		odata = d->dmalo;
		break;
	case 0x1f910000:
		odata = d->mapindex;
		break;

	case 0x1f960000:	/*  Ethernet ready  */
		break;
	case 0x1f960004:	/*  Ethernet reset: the LANCE stops  */
		if (mask & 0xff000000) {
			dev_le_reg_access(cpu, d->enet, 1, MEM_WRITE, 0);
			dev_le_reg_access(cpu, d->enet, 0, MEM_WRITE, 0x0004);
		}
		break;

	case 0x1f980000:
		odata = d->lio_isr;
		break;
	case 0x1f980008:
		odata = d->lio_imr;
		break;

	case 0x1f9c0000:
		odata = d->iom[0];
		break;
	case 0x1f9d0004:
		odata = d->iom[1];
		break;
	case 0x1f9e0000:
		odata = d->iom[2];
		break;
	case 0x1f9f000c:
		odata = d->iom[3];
		break;

	case 0x1fa00000:	/*  timer 1 acknowledge  */
		if (mask & 0xff000000)
			pit_ack(d, 1);
		break;
	case 0x1fa20000:	/*  timer 0 acknowledge  */
		if (mask & 0xff000000)
			pit_ack(d, 0);
		break;

	case 0x1fa40000:	/*  the address of the bus error; clears it  */
		odata = d->erradr;
		if (d->berr_asserted)
			INTERRUPT_DEASSERT(d->irq_berr);
		d->berr_asserted = 0;
		break;
	case 0x1fa40004:
		odata = ip6_refadr(d);
		break;
	case 0x1fa40008:
		odata = d->gdma_dabr;
		break;
	case 0x1fa4000c:
		odata = d->gdma_bufadr;
		break;
	case 0x1fa40010:
		odata = (d->gdma_burst << 16) | d->gdma_buflen;
		break;

	case 0x1fa60000:
		if (mask & 0xff000000)
			d->sysid |= SYSID_VMERMW;
		break;
	case 0x1fa60020:	/*  reload the graphics DMA's burst and delay  */
		break;

	case 0x1fa60018:
		if (mask & 0xff000000)
			d->sysid |= SYSID_VMEFBT;
		break;
	case 0x1fa6001c:
		if (mask & 0xff000000)
			d->sysid &= ~SYSID_VMEFBT;
		break;

	case 0x1fa80000:	/*  SCSI ready  */
		if (mask & 0xff000000)
			dev_wd33c93_reset_line(d->scsi, 0);
		break;
	case 0x1fa80004:	/*  SCSI reset  */
		if (mask & 0xff000000)
			dev_wd33c93_reset_line(d->scsi, 1);
		break;

	case 0x1fb00000:	/*  WD33C93 auxiliary status  */
		if (mask & 0x00ff0000)
			odata = dev_wd33c93_aux_r(d->scsi) << 16;
		break;
	case 0x1fb00100:	/*  WD33C93 register  */
		if (mask & 0x00ff0000)
			odata = dev_wd33c93_reg_r(cpu, d->scsi) << 16;
		break;

	case 0x1faa0000:	/*  clear a parity error  */
		d->parerr &= 0x0f;
		if (mask & 0xff000000)
			d->parerr &= ~0x01;
		if (mask & 0x00ff0000)
			d->parerr &= ~0x02;
		if (mask & 0x0000ff00)
			d->parerr &= ~0x04;
		if (mask & 0x000000ff)
			d->parerr &= ~0x08;
		break;
	case 0x1faa0004:
		odata = d->parerr << 16;
		break;

	case 0x1fac0000:	/*  clear the vertical retrace interrupt  */
		if (mask & 0xff000000) {
			d->lio_isr |= 1 << LIO_VR;
			ip6_lio_update(d);
		}
		break;

	default:
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "unimplemented read from 0x%08x (mask 0x%08x)",
		    addr, mask);
	}

	return odata;
}


/*
 *  ip6_write():
 *
 *  Writes the bytes of the word at addr that mask selects.
 */
static void ip6_write(struct cpu *cpu, struct ip6_data *d, uint32_t addr,
	uint32_t idata, uint32_t mask)
{
	if (addr >= 0x1f920000 && addr < 0x1f921000) {
		uint16_t *p = &d->dmahi[(addr - 0x1f920000) >> 2];
		*p = (*p & ~mask) | (idata & mask);
		return;
	}

	if (addr >= 0x1fb40000 && addr < 0x1fb40010) {
		if (mask & 0xff000000)
			pit_write(cpu, d, (addr >> 2) & 3, idata >> 24);
		return;
	}
	if (addr >= 0x1fb80000 && addr < 0x1fb80100) {
		if (mask & 0xff000000)
			dev_scn2681_write(d->duart[(addr >> 2) & 1],
			    (addr >> 4) & 15, idata >> 24);
		return;
	}
	if (addr >= 0x1fbc0000 && addr < 0x1fbc0080) {
		if (mask & 0xff000000)
			dev_dp8573_write(d->rtc, (addr >> 2) & 31,
			    idata >> 24);
		return;
	}

	if (addr >= 0x1f950000 && addr < 0x1f950200) {
		if (mask & 0xffff0000)
			dev_le_reg_access(cpu, d->enet, (addr >> 8) & 1,
			    MEM_WRITE, idata >> 16);
		return;
	}

	switch (addr) {

	case 0x1f800000:
		if (mask & 0xff000000) {
			d->memcfg = idata >> 24;
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
			    "memcfg = 0x%02x", d->memcfg);
		}
		break;

	case 0x1f840000:
		if (mask & 0xff)
			d->vme_isr = idata;
		break;
	case 0x1f840008:
		if (mask & 0xff)
			d->vme_imr = idata;
		break;

	case 0x1f880000:
		if (!(mask & 0xffff))
			break;
		d->cpucfg = (d->cpucfg & ~mask) | (idata & mask);
		d->eeprom.di = (d->cpucfg & CPUCFG_SERDATA)? 1 : 0;
		/*  The reset is done at the next tick, between
		    instructions:  */
		if (d->cpucfg & CPUCFG_SIN) {
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_INFO,
			    "system reset");
			d->reset_pending = 1;
		}
		ip6_parity_update(cpu, d);
		break;

	case 0x1f8e0000:
		if (mask & 0xff000000) {
			d->cpuauxctl = idata >> 24;
			eeprom_lines(d, (d->cpuauxctl & AUXCTL_CS)? 1 : 0,
			    (d->cpuauxctl & AUXCTL_CLK)? 1 : 0);
			if (d->gr1 != NULL) {
				dev_sgi_gr1_reset_line(d->gr1,
				    (d->cpuauxctl & AUXCTL_GFXRESET)? 1 : 0);
				/*  A board in reset has no retrace (a
				    kernel without the board's driver never
				    clears that interrupt):  */
				if (!(d->cpuauxctl & AUXCTL_GFXRESET)) {
					d->lio_isr |= 1 << LIO_VR;
					ip6_lio_update(d);
				}
			}
		}
		break;

	case 0x1f900000:
		if (mask & 0xffff) {
			d->dmalo = (d->dmalo & ~mask) | (idata & mask);
			d->mapindex = 0;
		}
		break;
	case 0x1f910000:
		if (mask & 0xff)
			d->mapindex = idata;
		break;

	case 0x1f940000:	/*  DMA flush  */
		break;

	case 0x1fb00000:	/*  WD33C93 address  */
		if (mask & 0x00ff0000)
			dev_wd33c93_addr_w(d->scsi, idata >> 16);
		break;
	case 0x1fb00100:	/*  WD33C93 register  */
		if (mask & 0x00ff0000)
			dev_wd33c93_reg_w(cpu, d->scsi, idata >> 16);
		break;

	case 0x1f980008:
		if (mask & 0xff) {
			d->lio_imr = idata;
			ip6_lio_update(d);
		}
		break;

	case 0x1f9c0000:
		d->iom[0] = ((d->iom[0] & ~mask) | (idata & mask)) & 0xffff;
		break;
	case 0x1f9d0004:
		d->iom[1] = ((d->iom[1] & ~mask) | (idata & mask)) & 0xffff;
		break;
	case 0x1f9e0000:
		d->iom[2] = ((d->iom[2] & ~mask) | (idata & mask)) & 0xff;
		break;
	case 0x1f9f000c:
		d->iom[3] = (d->iom[3] & ~mask) | (idata & mask);
		break;

	case 0x1fa40004:
		d->refadr = (d->refadr & ~mask) | (idata & mask);
		gettimeofday(&d->refadr_time, NULL);
		break;
	case 0x1fa40008:
		d->gdma_dabr = (d->gdma_dabr & ~mask) | (idata & mask);
		break;
	case 0x1fa4000c:
		d->gdma_bufadr = (d->gdma_bufadr & ~mask) | (idata & mask);
		break;
	case 0x1fa40010:
		if (mask & 0xffff0000)
			d->gdma_burst = idata >> 16;
		if (mask & 0x0000ffff)
			d->gdma_buflen = idata;
		break;

	case 0x1fa60000:
		if (mask & 0xff000000)
			d->sysid |= SYSID_VMERMW;
		break;
	case 0x1fa60008:	/*  start graphics DMA  */
		d->gdma_active = 1;
		d->sysid |= SYSID_GDMAEN;
		d->sysid &= ~SYSID_GDMARDY;
		ip6_gdma_run(cpu, d);
		break;
	case 0x1fa6000c:	/*  stop it  */
		d->gdma_active = 0;
		d->sysid &= ~SYSID_GDMAEN;
		break;
	case 0x1fa60010:	/*  reset it  */
		d->gdma_active = 0;
		d->gdma_words = 0;
		d->sysid &= ~(SYSID_GDMAEN | SYSID_GDMARDY | SYSID_GDMAERR);
		d->sysid |= SYSID_GDMARST;
		break;
	case 0x1fa60014:	/*  ... and end of the reset  */
		d->sysid &= ~SYSID_GDMARST;
		break;
	case 0x1fa60020:	/*  reload its burst and delay  */
		break;

	case 0x1fa60018:
		if (mask & 0xff000000)
			d->sysid |= SYSID_VMEFBT;
		break;
	case 0x1fa6001c:
		if (mask & 0xff000000)
			d->sysid &= ~SYSID_VMEFBT;
		break;

	case 0x1faa0000:
		d->parerr &= 0x0f;
		if (mask & 0xff000000)
			d->parerr &= ~0x01;
		if (mask & 0x00ff0000)
			d->parerr &= ~0x02;
		if (mask & 0x0000ff00)
			d->parerr &= ~0x04;
		if (mask & 0x000000ff)
			d->parerr &= ~0x08;
		break;

	case 0x1fac0000:
		if (mask & 0xff000000) {
			d->lio_isr |= 1 << LIO_VR;
			ip6_lio_update(d);
		}
		break;

	default:
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "unimplemented write to 0x%08x: 0x%08x (mask 0x%08x)",
		    addr, idata, mask);
	}
}


/*
 *  SCSI DMA: the address is a page from the map (at the map index) and
 *  12 bits of the DMA address low register, which count up.
 */
static void ip6_scsi_dma(void *extra, struct cpu *cpu, unsigned char *buf,
	size_t len, int to_memory)
{
	struct ip6_data *d = (struct ip6_data *) extra;

	debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
	    "SCSI DMA: %i bytes %s memory, dmalo 0x%04x, map[%i] = 0x%04x",
	    (int) len, to_memory? "to" : "from", d->dmalo, d->mapindex,
	    d->dmahi[d->mapindex]);

	while (len > 0) {
		uint32_t offset = d->dmalo & 0xfff;
		uint32_t addr = ((uint32_t) d->dmahi[d->mapindex] << 12) |
		    offset;
		size_t n = 0x1000 - offset;

		if (n > len)
			n = len;
		ip6_dma_rw(d, cpu, addr, buf, n, to_memory);
		buf += n;
		len -= n;

		d->dmalo = (d->dmalo & 0x8000) | ((offset + n) & 0xfff);
		if (!(d->dmalo & 0xfff))
			d->mapindex ++;
	}
}


/*
 *  The LANCE's memory: its address is 8 bits for a page of the DMA map
 *  (entries 0x200 to 0x2ff) and 12 bits in the page.
 */
static void ip6_enet_mem(void *extra, uint32_t addr, unsigned char *buf,
	size_t len, int writeflag)
{
	struct ip6_data *d = (struct ip6_data *) extra;
	struct cpu *cpu = d->machine->cpus[d->machine->bootstrap_cpu];

	while (len > 0) {
		uint32_t offset = addr & 0xfff;
		uint32_t paddr = ((uint32_t)
		    d->dmahi[0x200 + ((addr >> 12) & 0xff)] << 12) | offset;
		size_t n = 0x1000 - offset;

		if (n > len)
			n = len;
		ip6_dma_rw(d, cpu, paddr, buf, n, writeflag);
		addr += n;
		buf += n;
		len -= n;
	}
}


DEVICE_ACCESS(sgi_ip6)
{
	struct ip6_data *d = (struct ip6_data *) extra;
	uint32_t addr = IP6_IO_BASE + relative_addr;
	int first = addr & 3;
	uint32_t mask = 0, word = 0;
	size_t i;

	if (first + len > 4) {
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_ERROR,
		    "unaligned access to 0x%08x, len %i", addr, (int) len);
		return 0;
	}

	for (i = 0; i < len; i++)
		mask |= 0xff000000U >> ((first + i) * 8);

	/*  The IOC1 has no configuration register here (the IOC2 has):  */
	if ((addr & ~3) == 0x1fa80008) {
		if (writeflag == MEM_READ)
			return 0;
		ip6_write_bus_error(d, addr);
		return 1;
	}

	if (writeflag == MEM_WRITE) {
		for (i = 0; i < len; i++)
			word |= data[i] << ((3 - first - i) * 8);
		ip6_write(cpu, d, addr & ~3, word, mask);
	} else {
		word = ip6_read(cpu, d, addr & ~3, mask);
		for (i = 0; i < len; i++)
			data[i] = word >> ((3 - first - i) * 8);
	}

	return 1;
}


/*
 *  The VME bus has no boards: a read is a bus error exception, and a
 *  write is a bus error interrupt.
 */
DEVICE_ACCESS(sgi_ip6_vme)
{
	struct ip6_data *d = (struct ip6_data *) extra;

	d->erradr = IP6_VME_BASE + relative_addr;
	if (writeflag == MEM_READ)
		return 0;

	ip6_write_bus_error(d, IP6_VME_BASE + relative_addr);
	return 1;
}


/*
 *  Without a graphics board, its registers read as zero.  The PROM then
 *  finds no graphics, and uses the first serial port as the console.
 */
DEVICE_ACCESS(sgi_ip6_nogfx)
{
	if (writeflag == MEM_READ)
		memset(data, 0, len);
	return 1;
}


/*
 *  The graphics board (dev_sgi_gr1.c): 32 KB of registers, twice.
 */
DEVICE_ACCESS(sgi_ip6_gfx)
{
	struct ip6_data *d = (struct ip6_data *) extra;
	uint32_t offset = relative_addr & 0x7ffc;
	int first = relative_addr & 3;
	uint32_t mask = 0, word = 0;
	size_t i;

	if (relative_addr >= 0x10000 || first + len > 4) {
		if (writeflag == MEM_READ)
			memset(data, 0, len);
		return 1;
	}

	for (i = 0; i < len; i++)
		mask |= 0xff000000U >> ((first + i) * 8);

	if (writeflag == MEM_WRITE) {
		for (i = 0; i < len; i++)
			word |= data[i] << ((3 - first - i) * 8);
		dev_sgi_gr1_write(cpu, d->gr1, offset, word, mask);
	} else {
		word = dev_sgi_gr1_read(cpu, d->gr1, offset, mask);
		for (i = 0; i < len; i++)
			data[i] = word >> ((3 - first - i) * 8);
	}

	return 1;
}


/*
 *  dev_sgi_ip6_init():
 *
 *  cpu_path is the path of the CPU's interrupts ("machine[0].cpu[0]").
 *  Returns the console handle of the first serial port.
 */
int dev_sgi_ip6_init(struct machine *machine, struct memory *mem,
	const char *cpu_path, int console_in_use)
{
	struct ip6_data *d;
	char tmpstr[300];
	int i;

	CHECK_ALLOCATION(d = (struct ip6_data *) malloc(sizeof(*d)));
	memset(d, 0, sizeof(*d));
	d->machine = machine;
	d->subsys = debugmsg_register_subsystem("sgi_ip6");
	d->nvram_file = machine->nvram_filename;

	/*  The CPU's interrupts 1 (local I/O), 2 and 4 (timers), 5 (bus
	    error); the CPU numbers its interrupts from 2:  */
	snprintf(tmpstr, sizeof(tmpstr), "%s.3", cpu_path);
	INTERRUPT_CONNECT(tmpstr, d->irq_lio);
	snprintf(tmpstr, sizeof(tmpstr), "%s.4", cpu_path);
	INTERRUPT_CONNECT(tmpstr, d->irq_timer[0]);
	snprintf(tmpstr, sizeof(tmpstr), "%s.6", cpu_path);
	INTERRUPT_CONNECT(tmpstr, d->irq_timer[1]);
	snprintf(tmpstr, sizeof(tmpstr), "%s.7", cpu_path);
	INTERRUPT_CONNECT(tmpstr, d->irq_berr);

	/*  The local interrupts:  */
	d->lio_isr = (1 << N_LIO) - 1;
	for (i = 0; i < N_LIO; i++) {
		struct interrupt templ;
		snprintf(tmpstr, sizeof(tmpstr), "%s.3.ip6.%i", cpu_path, i);
		memset(&templ, 0, sizeof(templ));
		templ.line = 1 << i;
		templ.name = tmpstr;
		templ.extra = d;
		templ.interrupt_assert = ip6_lio_assert;
		templ.interrupt_deassert = ip6_lio_deassert;
		interrupt_handler_register(&templ);
	}

	eeprom_load(d);
	d->eeprom.dout = 1;
	gettimeofday(&d->pit_epoch, NULL);

	/*  DUART 0 has the keyboard and the mouse, DUART 1 the two serial
	    ports:  */
	snprintf(tmpstr, sizeof(tmpstr), "%s.3.ip6.%i", cpu_path, LIO_D0);
	d->duart[0] = dev_scn2681_init(machine, tmpstr, NULL, 0, NULL, 0);
	snprintf(tmpstr, sizeof(tmpstr), "%s.3.ip6.%i", cpu_path, LIO_D1);
	d->duart[1] = dev_scn2681_init(machine, tmpstr,
	    "serial port 1", console_in_use && !machine->display_md.in_use,
	    "serial port 2", 0);

	snprintf(tmpstr, sizeof(tmpstr), "%s.3.ip6.%i", cpu_path, LIO_SCSI);
	d->scsi = dev_wd33c93_init(machine, tmpstr, 0, ip6_scsi_dma, d);

	snprintf(tmpstr, sizeof(tmpstr), "%s.3.ip6.%i", cpu_path, LIO_ENET);
	d->enet = dev_le_mem_init(machine, tmpstr, ip6_enet_mem, d);

	/*  The clock's registers follow the EEPROM in the NVRAM file:  */
	d->rtc = dev_dp8573_init(machine, 1, 1970, d->nvram_file,
	    EEPROM_WORDS * 2);

	memory_device_register(mem, "sgi_ip6", IP6_IO_BASE, IP6_IO_LENGTH,
	    dev_sgi_ip6_access, d, DM_DEFAULT, NULL);
	memory_device_register(mem, "sgi_ip6_vme", IP6_VME_BASE,
	    IP6_VME_LENGTH, dev_sgi_ip6_vme_access, d, DM_DEFAULT, NULL);
	/*  With a display, the machine has the GR1 graphics board, and a
	    keyboard and a mouse:  */
	if (machine->display_md.in_use) {
		char tmpstr2[300];

		snprintf(tmpstr, sizeof(tmpstr), "%s.3.ip6.%i", cpu_path,
		    LIO_GE);
		snprintf(tmpstr2, sizeof(tmpstr2), "%s.3.ip6.%i", cpu_path,
		    LIO_FIFO);
		d->gr1 = dev_sgi_gr1_init(machine, mem, tmpstr, tmpstr2);
		d->kbd = dev_sgi_kbd_init(machine, d->duart[0]);

		memory_device_register(mem, "sgi_ip6_gfx", IP6_GFX_BASE,
		    IP6_GFX_LENGTH, dev_sgi_ip6_gfx_access, d, DM_DEFAULT,
		    NULL);
	} else
		memory_device_register(mem, "sgi_ip6_gfx", IP6_GFX_BASE,
		    IP6_GFX_LENGTH, dev_sgi_ip6_nogfx_access, d, DM_DEFAULT,
		    NULL);

	machine_add_tickfunction(machine, dev_sgi_ip6_tick, d,
	    IP6_TICK_SHIFT);

	/*  The main console is the display's keyboard, or the first
	    serial port:  */
	if (d->kbd != NULL)
		return dev_sgi_kbd_console_handle(d->kbd);

	return dev_scn2681_console_handle(d->duart[1], 0);
}
