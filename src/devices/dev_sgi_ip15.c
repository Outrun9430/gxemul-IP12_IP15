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
 *  COMMENT: SGI IP15 CPU board and IO3 or IO2 board (POWER Series 4D/4x0)
 *
 *  The CPU board (as in SGI's sys/IP5.h for the IP5, IP7 and IP9):
 *
 *	1c000000  second level cache data (the PROM reads it for a delay)
 *	1c800000  second level cache tags (IP7)
 *	1e000000  hardware lock array
 *	1e400000  SBCC: sync bus controller (interrupt levels, IDs)
 *	1f000000  MP status register: board type, bus ID, FPU, timers
 *	1f080000  bus error interrupt clear
 *	1f100000  timer 0 acknowledge; 1f180000: timer 1 acknowledge
 *	1f200001  LED register
 *	1f400000  second level cache tags (DUART 2 on the IP9)
 *	1f600000  8254 timer
 *	1f800000  DUART 0 (keyboard, mouse); 1fa00000: DUART 1
 *	1fe00000  3-way transfer status
 *
 *  The IO3 board, at 17c00000 to 17ffffff, has two WD33C93 SCSI
 *  controllers, a LANCE Ethernet, the DMA mapper, the NVRAM and the
 *  interrupt vectors.  Memory is at physical 0, and the CPU board also
 *  sees its first 32 MB at 10000000.  The IO3's boot monitor PROMs are an
 *  image given as the machine's slot 0 (made from sash by
 *  sgi_ip15_mkioprom.py).
 *
 *  The older IO2 board can take its place (the configuration's "io_board"):
 *  see "IO2 board" below.
 *
 *  More than one CPU (the machine's "cpus": a 4D/420 has 2, a 4D/440 4,
 *  up to 8).  Each CPU is on its own board, in sync bus slots 0 to 7, and
 *  the registers above (all but the lock array) are its own board's: an
 *  access is answered by the board of the CPU that makes it.
 *
 *    o  The MP status register's low 3 bits are the board's sync bus ID,
 *	 which is the CPU's number (IRIX's getcpuid() reads it, and the
 *	 PROM indexes its per-CPU data with it).  CPU 0 is the master.
 *
 *    o  All CPUs start the PROM at reset.  Each finds its MP
 *	 configuration block (IP5.h's struct mpconf_blk: 128 bytes a CPU,
 *	 at physical 500) by its ID, and the exception vectors through it.
 *	 The slaves write their phys_id there and wait ("CPU 1 waiting for
 *	 Master to test memory"), polling the block's checksum; the master
 *	 looks at the blocks of IDs 1 to 7 for 2 seconds ("Looking for
 *	 additional CPUs", "CPU 1 recognized", "Total of 2 CPUs running"),
 *	 tests the slaves' caches with them, and leaves them waiting.
 *
 *    o  IRIX (allowboot()) takes the CPUs whose block has a phys_id, puts
 *	 the address of its slave start-up code in the block's launch field
 *	 and sets the checksum again; a slave then jumps there.
 *
 *    o  Inter-processor interrupts go through the SBCCs: the sender
 *	 writes its SBCC's transmit register (1e4000fc: on the IP7, bit 23
 *	 to send, bit 20 for a group, the destination ID in bits 16-19 and a
 *	 status byte in bits 0-7) and waits for bit 23 to clear.  The
 *	 receiving SBCC keeps the status in its status register of the
 *	 sender's ID (1e400040 + 4 * ID), sets the ID's bit in its pending
 *	 mask, and interrupts its CPU at the level in its level register of
 *	 that ID (IRIX: level 5, the CPU's interrupt 4, which timer 0 shares:
 *	 see board_lines()).  IRIX's cpuintr()
 *	 reads the status (which clears the bit) and runs the action queue
 *	 for status 0xab (DOACTION, from sendintr()).
 *
 *    o  The IO board's interrupts go over the sync bus too, to the CPU in
 *	 bits 8-11 of the level's vector (IOINTVECTOR + 8 * level; IRIX's
 *	 iointr_at_cpu() writes them).  IRIX keeps them on CPU 0.
 *
 *    o  The lock array is one for all CPUs: a read takes a lock.
 *
 *    o  Each board has its own 8254 (60 Hz and 100 Hz clocks for its own
 *	 CPU), whose time counts its own CPU's instructions, and its own
 *	 DUARTs: those of the other CPUs have nothing connected.
 *
 *  The CPUs run in turn (see machine_run()); code written by one CPU or
 *  a device invalidates every CPU's translations of it (see
 *  cpu_invalidate_code_all_cpus()).
 *
 *  This is written from SGI's sys/IP5.h and the boot PROM.  Registers that
 *  are not emulated keep what is written to them, so that the PROM's
 *  write-and-read-back tests pass, and each is logged once.
 */

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "console.h"
#include "cpu.h"
#include "cop0.h"
#include "device.h"
#include "devices.h"
#include "emul.h"
#include "interrupt.h"
#include "machine.h"
#include "memory.h"
#include "misc.h"
#include "thirdparty/mips_cpuregs.h"


#define	IP15_CPU_BASE		0x1c000000ULL
#define	IP15_CPU_LENGTH		0x03c00000
#define	IP15_IO_BASE		0x17c00000ULL
#define	IP15_IO_LENGTH		0x00400000
#define	IP15_VME24_BASE		0x12000000ULL
#define	IP15_VME24_LENGTH	0x02000000
#define	IP15_DIRECT_MEM		0x10000000ULL
#define	IP15_HIGH_MEM		0xf0000000ULL

/*
 *  Where there is nothing on the VME bus, reads are bus errors (as the
 *  IRIX kernel's badaddr() takes them, for "no board"): the VME A16 space
 *  (through the IO board), and the A24 and A32 spaces.  Where a graphics
 *  board or an IO board in slot E would be, reads get all ones (the PROM
 *  and sash look there with the CPU's interrupts and exceptions not set
 *  up for a bus error): neither the graphics drivers' probes nor sash's
 *  test of the IO board's ID find a board.
 */
#define	IP15_VME16_BASE		0x17c00000
#define	IP15_VME16_LENGTH	0x00020000
#define	IP15_GFX_BASE		0x17000000ULL
#define	IP15_GFX_LENGTH		0x00c00000
#define	IP15_GM_LENGTH		0x00400000	/*  the GT's part  */
#define	IP15_GTDMA_BASE		0x18000000ULL	/*  arms the GT's vertex DMA  */
#define	IP15_GTDMA_LENGTH	0x00001000
#define	IP15_VME32_BASE		0x20000000ULL
#define	IP15_VME32_LENGTH	0x20000000

/*  The IO board's error logging RAM: a byte in each 8.  */
#define	LOGRAM_ADDR		0x17d00000
#define	LOGRAM_SIZE		0x20000

#define	IP15_TICK_SHIFT		14

/*  Instructions that the CPU that uses a SCSI controller runs before its
    interrupt gets to another CPU (see scsi_hold()):  */
#define	SCSI_IRQ_LATENCY	500

/*  MP status register  */
#define	MPSR_ADDR		0x1f000000
#define	MPSR_IP7BRD		0x0008
#define	MPSR_FP			0x0010	/*  0 = FPU present  */
#define	MPSR_T0			0x0020
#define	MPSR_T1			0x0040
#define	IP7MPSR_BEI		0x80000	/*  0 = bus error pending  */

#define	LED_ADDR		0x1f200000
#define	DUART0_ADDR		0x1f800000
#define	DUART1_ADDR		0x1fa00000
#define	DUART2_ADDR		0x1f400000

#define	N_STORE			8192

/*  Second level cache: data (read for a delay) and tags (IP7)  */
#define	IP7SDATA_ADDR		0x1c000000
#define	IP7STAG_ADDR		0x1c800000
#define	IP7STAG_WORDS		0x40000

/*  The lock array: reading a lock takes it (and returns what it was),
    writing 0 frees it.  1024 pages of 64 locks, and the diagnostics' view
    of it.  */
#define	LOCK_ADDR		0x1e000000
#define	LOCK_LENGTH		0x00400000
#define	LOCK_DIAGADDR		0x1ec00000
#define	LOCK_TAKEN		1

/*  Sync bus controller  */
#define	SBCC_ADDR		0x1e400000
#define	SBCC_STATUS		0x40	/*  14 words, one per bus ID  */
#define	SBCC_ELEVEL		0x80
#define	SBCC_FLEVEL		0xa0
#define	SBCC_EINTPENDING	0xc8
#define	SBCC_FINTPENDING	0xd0
#define	SBCC_IDINTPENDING	0xd8
#define	SBCC_INTXMIT		0xfc	/*  an interrupt to send  */
#define	XMIT_BUSY		0x00800000	/*  IP7's format  */
#define	XMIT_GROUP		0x00100000
#define	XMIT_DESTID_SHIFT	16
#define	XMIT_STATUS		0x000000ff
#define	SBCC_ID_F		15	/*  the IO board  */
#define	SBCC_ID_E		14
#define	SBCC_ID_GM		12	/*  the graphics' GM  */

/*  CPUs are the sync bus IDs 0 to 7: the MP status register's ID.  */
#define	IP15_MAX_CPUS		8
#define	MPSR_IDMASK		0x0007

/*  Who gets a free lock next (see lock_next()):  */
#define	LOCK_GAP		500
#define	LOCK_GIVEUP		20000

/*  IO3 board  */
#define	IO_ID_ADDR		0x17fffff0
#define	IO2_REV1_ID		1
#define	IO2_REV2_ID		2
#define	IO3_REV1_ID		3
#define	A24MAPW_ADDR		0x17fa0000
#define	A24MAPR_ADDR		0x17fb0000
#define	A24MAPDATA_ADDR		0x17f28000
#define	N_MAP			8192

/*
 *  SCSI: two WD33C93As.  A channel's DMA goes through its 64 entries of
 *  the mapper (pages of 4 KB); its counter register has the offset in
 *  the first page, and DMA_READFLAG for a transfer from memory.
 */
#define	SCSI0A_ADDR		0x17f08004	/*  the last byte  */
#define	SCSI0D_ADDR		0x17f08104
#define	SCSI1A_ADDR		0x17f0c004
#define	SCSI1D_ADDR		0x17f0c104
#define	SCSI0CNTR_ADDR		0x17f54000
#define	SCSI1CNTR_ADDR		0x17f58000
#define	SCSI0_MAPREG		8128
#define	SCSI1_MAPREG		8064
#define	DMA_READFLAG		0x00008000
#define	DMA_BUSERR		0x80000000	/*  active low  */
#define	SWITCH_ADDR		0x17f30000	/*  byte 1  */
#define	IOINTVECTOR		0x17f60000	/*  8 bytes a level  */
#define	DESTID_MASK		0x0f00	/*  in a vector: the CPU  */
#define	DESTID_SHIFT		8
#define	SCSI0REQ_MASK		0x01	/*  in level 0's status (IO3: high)  */
#define	SCSI1REQ_MASK		0x02
#define	INTSTAT_OK		0x1000	/*  low: a bus error  */
#define	INTMASK_ADDR		0x17fe0000	/*  write 1s: disable  */
#define	SETMASK_ADDR		0x17fe8000	/*  write 1s: enable  */
#define	IOLED_ADDR		0x17f20000
#define	IOLED_INT		0x20	/*  the IO board has sent an interrupt  */
#define	IO_LEVEL0_MASK		0x01000000
#define	INTMASK_SCSI0		0x00000100	/*  IO3's own enables  */
#define	INTMASK_SCSI1		0x00000200
/*
 *  Ethernet: a LANCE with 4 KB of memory on the board at its addresses
 *  800000 and up (where IRIX has the initialization block and the
 *  descriptor rings), a 16-bit word in the high half of each 8 bytes at
 *  17ff4000.  Below 800000, its addresses are main memory through its
 *  256 entries of the mapper (8 bits of entry and 12 of offset), for the
 *  packets' buffers.  Its request is bit 2 of level 0's status, and the
 *  IO3's own enable is its level 10.  The status and address PROM: the
 *  status byte is the last of the first word; the address is in byte 2
 *  of each 8 bytes, last byte first.  Bit 0 of mode byte 3 low holds the
 *  LANCE reset.
 */
#define	LANCE_RDP_ADDR		0x17fc0000	/*  the last 16 bits  */
#define	LANCE_RAP_ADDR		0x17fc0008
#define	ENET_MAPREG		0x1e00
#define	ENET_LOCAL		0x800000
#define	ENET_MEM_ADDR		0x17ff4000
#define	ENET_MEM_SIZE		4096
#define	ENETREQ_MASK		0x04
#define	INTMASK_ENET		0x00000400
#define	ENETPROM_ADDR		0x17ff0000
#define	ENETPROM_LENGTH		0x30
#define	EI_ENETPROM		0x40	/*  the LANCE's interrupt  */
#define	SC1I_ENETPROM		0x20
#define	SC0I_ENETPROM		0x10
#define	EBE_ENETPROM		0x04	/*  low: an Ethernet DMA bus error  */
/*
 *  The mode bytes 0 to 3, which read back as one word.  Byte 3 has the
 *  resets.  (IP5.h has the bytes at 17f40000, 17f44001, 17f48002 and
 *  17f4c003, but the CPU board's PROM, sash and IRIX 3.3.2 write all four at
 *  17f40000, and read other registers at the other addresses.)
 */
#define	MODE_ADDR		0x17f40000
#define	ET_NRESET		0x01	/*  byte 3: 0 = the LANCE is reset  */
#define	SCSI0_RESET		0x40	/*  1 = held in reset  */
#define	SCSI1_RESET		0x80	/*  IO3 only  */
#define	IO3_PROM_ADDR		0x17e00000	/*  the boot monitor's PROMs  */
#define	IO3_PROM_LENGTH		0x00080000
#define	IO3_BANK_SIZE		0x10000

/*
 *  IO2 board: what differs from the IO3.  The addresses, bits and map
 *  entries are from SGI's sys/IP5.h; how they are used is from the CPU
 *  board's PROM (its loader at bfc04f80) and IRIX 3.3.2's kernel (mlreset(),
 *  lvl0_intr(), dma_mapinit() and the "et" driver):
 *
 *    o  The board ID is 1 or 2, for revision 1 or 2.  Their only known
 *	 difference is where the SCSI channel's entries of the mapper are.
 *    o  There is one SCSI controller, and no level 8 to 10 interrupts: all
 *	 of the board's own requests are level 0, whose status bits are active
 *	 low.  An interrupt with all of them high is the PROM DMA's.
 *    o  The Ethernet's LANCE has 1 MB of DRAM on the board, where the IO3
 *	 has its PROMs, and doesn't reach main memory.
 *    o  The boot monitor's PROMs can't be read: they share the SCSI channel's
 *	 DMA.  Mode byte 3's PROM bit chooses them and holds the SCSI
 *	 controller in reset; a write to the SCSI counter with the read flag
 *	 then copies all 256 KB to the channel's 64 pages, and level 0
 *	 interrupts.  When the bit is cleared, the controller comes out of
 *	 reset, with its own interrupt.  (That the counter's write starts it,
 *	 and that the PROMs come one after another, is inferred: the CPU's
 *	 PROM does nothing else in between, and wants the same 256 KB in
 *	 memory as from an IO3.)
 */
#define	M3_PROM			SCSI0_RESET	/*  0: SCSI, 1: PROM  */
#define	IO2_REV1_SCSI_MAPREG	3868
#define	IO2_ENET_MEM_ADDR	0x17e00000
#define	IO2_ENET_MEM_SIZE	0x00100000
#define	IO2_LEVELS_MASK		0xff000000	/*  levels 0 to 7 only  */
#define	ENETERR_MASK		0x02	/*  level 0's status: parity error  */

/*
 *  The NVRAM: 2 KB, a byte in the first byte of each 8.  Its last byte is
 *  where a DS1216 SmartWatch under it listens: after 64 writes of a
 *  pattern in bit 0, the next 64 reads or writes are the clock's bits.
 */
#define	NVRAM_ADDR		0x17f10000
#define	NVRAM_SIZE		2048
#define	RTC_BYTE		(NVRAM_SIZE - 1)

/*
 *  The board's switches: 0 by default, so that the PROM runs all of its
 *  power-on diagnostics (local, caches, full memory, MP caches), which
 *  pass.  0x84 (NODIAG) has it run none after the first cache test.
 */
#define	DEFAULT_SWITCHES	0x00
#define	PIT_CLOCK		3686400.0
#define	PIT_ADDR		0x1f600000
#define	TIM0_ACK_ADDR		0x1f100000
#define	TIM1_ACK_ADDR		0x1f180000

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


struct ip15_reg {
	uint32_t	addr;
	uint32_t	value;
	int		used;
};

struct ip15_data;

/*
 *  A CPU board: what each CPU has of its own, at the same addresses (the
 *  board of the CPU that makes an access answers it).
 */
struct ip15_board {
	struct ip15_data *d;
	int		nr;		/*  the CPU, and its sync bus ID  */
	struct cpu	*cpu;

	uint32_t	mpsr;
	uint8_t		led;

	struct scn2681_data *duart[2];
	int		duart_asserted;		/*  a bit for each  */

	/*  The 8254, which counts its CPU's instructions (see below):  */
	struct pit_counter pit[3];
	struct timeval	pit_epoch;
	double		pit_now;	/*  the timer's time, in seconds  */
	uint64_t	pit_instrs;	/*  instructions at pit_now  */
	double		pit_io_time;	/*  of register accesses since  */
	int		pit_timed;	/*  instructions timed at the last tick  */
	int		timer_asserted[2];

	/*  The sync bus controller:  */
	int		sbcc_asserted;	/*  its levels 3, 4, 5, 7, 8: bits 0-4  */

	/*  The CPU's interrupts 2 to 7, which the timer, the SBCC and the
	    DUARTs share:  */
	struct interrupt irq_line[8];
	int		lines_asserted;
	uint32_t	sbcc[0x100 / 4];

	uint32_t	*stag;
};

struct ip15_data {
	struct machine	*machine;
	int		subsys;

	int		nboards;
	struct ip15_board board[IP15_MAX_CPUS];

	struct scn2681_data *duart[2];	/*  the first CPU's  */

	int		io_id;		/*  IO2_REV1_ID, .., IO3_REV1_ID  */
	uint32_t	io_mask;	/*  IO3: levels 0-7 in bits 24-31  */
	int		prom_irq;	/*  IO2: the PROM DMA is done  */
	uint8_t		*io2_enet_mem;	/*  IO2: big-endian  */

	uint8_t		switches;
	uint8_t		*locks;		/*  a bit for each word  */
	struct cpu	**lock_cpu;	/*  who has it (with several CPUs)  */
	struct lock_freer {		/*  see lock_next()  */
		int		nr;	/*  1 + CPU that freed it...  */
		uint64_t	until;	/*  ...until it ran to here  */
	}		*lock_freer;
	struct {
		uint32_t	i;	/*  1 + the lock it waits for...  */
		uint64_t	since;	/*  ...since then...  */
		uint64_t	until;	/*  ...until it ran to here  */
	}		lock_wait[IP15_MAX_CPUS];
	uint64_t	lock_waits;

	struct ip15_scsi {
		struct ip15_data *d;
		int		nr;
		struct wd33c93_data *wd;
		uint32_t	cntr;
		uint32_t	offset;		/*  in the channel's pages  */
		int		buserr;
		int		irq;
		struct cpu	*irq_seen;	/*  see scsi_irq_seen()  */
		int64_t		seen_turn;	/*  its ninstrs then  */
		int		seen_n;		/*  ... and in that turn  */
		struct cpu	*user;		/*  see scsi_hold()  */
		int		held;
		uint64_t	held_from;	/*  user's instructions  */
	} scsi[2];
	int		logged_extended;	/*  once each  */
	int		logged_held;

	struct le_data	*enet;
	int		enet_irq;

	struct sgi_gm_data *gm;		/*  NULL: no graphics  */
	struct sgi_vgx	*vgx;		/*  the VGX, instead of gm  */
	struct sgi_kbd_data *kbd;
	uint8_t		enet_mem[ENET_MEM_SIZE];	/*  big-endian  */

	uint8_t		nvram[NVRAM_SIZE];
	const char	*nvram_file;
	int		nvram_dirty;
	int64_t		rtc_offset;	/*  seconds from the host's time  */
	int		rtc_year;	/*  its year then, since 1900  */
	int64_t		rtc_year_adj;	/*  the year register's, from the
					    host's year (from 1970)  */
	uint64_t	rtc_shift;	/*  the bits of the pattern, or clock  */
	int		rtc_bits;
	int		rtc_open;	/*  the pattern was recognized  */
	uint8_t		rtc_regs[8];

	uint8_t		*ioprom;	/*  the monitor, as it is copied  */
	uint8_t		logram[LOGRAM_SIZE];

	uint16_t	map[N_MAP];
	int		map_index;

	/*  Registers that are not emulated:  */
	struct ip15_reg	store[N_STORE];
};


static struct ip15_reg *ip15_store(struct ip15_data *d, uint32_t addr,
	int create)
{
	uint32_t h = (addr >> 2) * 2654435761U;
	int i;

	for (i = 0; i < N_STORE; i++) {
		struct ip15_reg *r = &d->store[(h + i) % N_STORE];
		if (r->used && r->addr == addr)
			return r;
		if (!r->used) {
			if (!create)
				return NULL;
			r->used = 1;
			r->addr = addr;
			r->value = 0;
			return r;
		}
	}
	return NULL;
}


static int is_io2(struct ip15_data *d)
{
	return d->io_id != IO3_REV1_ID;
}


/*  The board of the CPU that makes an access:  */
static struct ip15_board *ip15_board(struct ip15_data *d, struct cpu *cpu)
{
	int nr = cpu == NULL? 0 : cpu->cpu_id;

	return &d->board[nr >= 0 && nr < d->nboards? nr : 0];
}


/*
 *  The CPU's interrupt lines: timer 0 is its interrupt 4 (IRIX's level 5),
 *  timer 1 its interrupt 6 (level 7), and the SBCC's levels 3, 4, 5, 7 and
 *  8 are its interrupts 2, 3, 4, 6 and 7.  IRIX has the other CPUs' sync
 *  bus interrupts at level 5 too, with timer 0, and the graphics' at level
 *  4, with the two DUARTs: a line is asserted while any of its sources is.
 *  (IRIX looks at the DUARTs before the SBCC.  If the end of a graphics
 *  interrupt turned off a DUART's that came in between, the DUART would not
 *  ask again, and the keyboard and the mouse would be dead.)
 */
static void board_lines(struct ip15_board *d)
{
	static const int sbcc_line[5] = { 2, 3, 4, 6, 7 };
	int want = 0, i;

	if (d->timer_asserted[0])
		want |= 1 << 4;
	if (d->timer_asserted[1])
		want |= 1 << 6;
	if (d->duart_asserted)
		want |= 1 << 3;
	for (i = 0; i < 5; i++)
		if (d->sbcc_asserted & (1 << i))
			want |= 1 << sbcc_line[i];

	for (i = 2; i < 8; i++) {
		int bit = 1 << i;
		if ((want & bit) && !(d->lines_asserted & bit))
			INTERRUPT_ASSERT(d->irq_line[i]);
		if (!(want & bit) && (d->lines_asserted & bit))
			INTERRUPT_DEASSERT(d->irq_line[i]);
	}
	d->lines_asserted = want;
}

static void ip15_duart_assert(struct interrupt *interrupt)
{
	struct ip15_board *b = (struct ip15_board *) interrupt->extra;
	b->duart_asserted |= interrupt->line;
	board_lines(b);
}

static void ip15_duart_deassert(struct interrupt *interrupt)
{
	struct ip15_board *b = (struct ip15_board *) interrupt->extra;
	b->duart_asserted &= ~interrupt->line;
	board_lines(b);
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
 *  An access to the timer takes PIT_ACCESS_TIME at least, so that none of
 *  the results is zero: with N counts, the PROM's delay factor is
 *  2 * floor(0.208 * N), and the factor of IRIX 4.0.5's sash is
 *  floor(0.0527 * N).  6 microseconds are 22 counts.
 *
 *  The instruction count of a CPU is exact to about 120 instructions only
 *  (see n_translated_instrs), which is 11 counts in the 1024 instructions
 *  that IRIX 3.3's _ticksper1024inst() times.  Its findcpufreq() takes 100
 *  to 1000 counts only, and says 33 MHz for 106 counts or more, so that
 *  such a CPU was sometimes "33 MHZ IP7" in hinv (mostly after a reboot,
 *  when a CPU's turn ended in the middle).  So when counter 2 gets a new
 *  mode or count, its CPU ends its run, and runs one instruction at a
 *  time, with exact counts, for the next PIT_EXACT_INSTRS instructions
 *  (see cpu->exact_count_until).
 *
 *  Each access to the CPU board's own registers (the MP status register,
 *  the timer, the DUARTs, ...) takes PIT_REG_ACCESS_TIME, as an uncached
 *  access there takes about a microsecond on the real board: what
 *  _ticksper1024inst() times includes one such read and the access to the
 *  timer that ends it, which makes the 94 counts of its loop at 40 MHz the
 *  100 or more that findcpufreq() expects (103 counts: 40 MHz).
 */
#define	PIT_ACCESS_TIME		0.000006
#define	PIT_REG_ACCESS_TIME	0.000001
#define	PIT_EXACT_INSTRS	100000

/*  The time of an instruction of the IP15's 40 MHz R3000A:  */
#define	PIT_INSTR_TIME		(1.0 / 40000000.0)

/*
 *  The PROM runs uncached from the EPROM, at about a fetch in 250 ns.
 *  Its timer test polls the CPU's cause register 65536 times for a tick
 *  of 60 Hz, which a host does in less than one tick.
 */
#define	PIT_PROM_INSTR_TIME	(1.0 / 4000000.0)

static double pit_instr_time(struct cpu *cpu)
{
	return (cpu->pc & 0xfff00000) == 0xbfc00000?
	    PIT_PROM_INSTR_TIME : PIT_INSTR_TIME;
}

/*
 *  The longest time between two ticks that the guest sees (seconds).  The
 *  emulator itself can stop for a while: on Windows, at least with the screen
 *  locked, SDL_RenderPresent() often waits about half a second when the window
 *  is redrawn rarely.  The guest's clock must not lose that time (with 0.2
 *  seconds here it ran up to 10% slow), so only a longer time counts as one
 *  in which the emulator did not run (the debugger, or a host that slept).
 */
#define	PIT_MAX_CATCH_UP	2.0

/*  Interrupts of a timer that wait for delivery, at most: more than those of
    PIT_MAX_CATCH_UP at IRIX's 100 Hz.  */
#define	PIT_MAX_PENDING		400

static double pit_host_time(struct ip15_board *d)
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

/*
 *  Whether an access or a tick counts the time of the instructions since
 *  the last one: only in the PROM (for its timer test) and while the CPU
 *  times its own code (see pit_exact()).  Otherwise the timer's time is
 *  the host's, as on a host that runs more than 40 million instructions a
 *  second the guest's clock would run fast.
 */
static int pit_timed(struct cpu *cpu)
{
	return (cpu->pc & 0xfff00000) == 0xbfc00000 ||
	    cpu->ninstrs < cpu->exact_count_until;
}

/*
 *  An access to the timer: the time of the instructions since the last
 *  access or tick goes by, if they are timed (see pit_timed()).  Otherwise
 *  only that of the register accesses does, as a guest that polls the
 *  timer would run its clock fast.
 */
static void pit_advance(struct cpu *cpu, struct ip15_board *d)
{
	uint64_t now = pit_instrs(cpu);
	int64_t n = (int64_t) (now - d->pit_instrs);
	double t = d->pit_io_time;

	d->pit_instrs = now;
	d->pit_io_time = 0.0;
	if (!pit_timed(cpu)) {
		d->pit_now += t;
		return;
	}
	if (n > 0)
		t += n * pit_instr_time(cpu);
	d->pit_now += t < PIT_ACCESS_TIME? PIT_ACCESS_TIME : t;
}

/*  Moves the host's time from host_time to new_time:  */
static void pit_set_epoch(struct ip15_board *d, double host_time,
	double new_time)
{
	/*  (64 bits: a long has 32 on Windows, and a gap of the host's can
	    be longer than 2147 seconds.)  */
	int64_t usec = (int64_t) llround((host_time - new_time) * 1000000.0);

	d->pit_epoch.tv_sec += usec / 1000000;
	d->pit_epoch.tv_usec += usec % 1000000;
	if (d->pit_epoch.tv_usec >= 1000000) {
		d->pit_epoch.tv_sec ++;
		d->pit_epoch.tv_usec -= 1000000;
	} else if (d->pit_epoch.tv_usec < 0) {
		d->pit_epoch.tv_sec --;
		d->pit_epoch.tv_usec += 1000000;
	}
}

/*  A tick: the time of the instructions since the last access goes by.  */
static void pit_run(struct cpu *cpu, struct ip15_board *d)
{
	uint64_t now = pit_instrs(cpu);
	int64_t n = (int64_t) (now - d->pit_instrs);

	d->pit_instrs = now;
	if (n > 0)
		d->pit_now += n * pit_instr_time(cpu);
	d->pit_now += d->pit_io_time;
	d->pit_io_time = 0.0;
}

static double pit_elapsed(struct ip15_board *d, struct pit_counter *c)
{
	return d->pit_now - c->start;
}

static double pit_reload(struct pit_counter *c)
{
	return c->reload == 0? 65536.0 : c->reload;
}

/*  The clock of a counter: counter 2's output clocks counters 0 and 1.  */
static double pit_clock(struct ip15_board *d, int nr)
{
	if (nr == 2)
		return PIT_CLOCK;
	return PIT_CLOCK / pit_reload(&d->pit[2]);
}

static int pit_periodic(struct pit_counter *c)
{
	return (c->mode & 3) == 2 || (c->mode & 3) == 3;
}

static uint16_t pit_count(struct ip15_board *d, int nr)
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

static void pit_restart(struct ip15_board *d, int nr)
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

/*  Counter 2 gets a new mode or count: the CPU is about to time its own
    code with it, so its instructions are counted exactly for a while.  */
static void pit_exact(struct cpu *cpu)
{
	if (cpu->ninstrs >= cpu->exact_count_until &&
	    !mips_cpu_stop_after_instr(cpu))
		return;
	cpu->exact_count_until = pit_instrs(cpu) + PIT_EXACT_INSTRS;
}

static void pit_write(struct cpu *cpu, struct ip15_board *d, int reg,
	uint8_t idata)
{
	struct pit_counter *c;
	int nr;

	pit_advance(cpu, d);
	if (reg == 2 || (reg == 3 && (idata >> 6) == 2))
		pit_exact(cpu);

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

static uint8_t pit_read(struct cpu *cpu, struct ip15_board *d, int reg)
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
static void pit_catch_up(struct ip15_board *d)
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

/*
 *  The next interrupt that waits comes at once, not at the next tick: while a
 *  program draws a lot, there can be fewer ticks a second than IRIX's 100
 *  interrupts, and its clock lost time.
 */
static void pit_ack(struct ip15_board *d, int nr)
{
	d->timer_asserted[nr] = 0;
	board_lines(d);
	if (d->pit[nr].pending > 0) {
		d->pit[nr].pending --;
		d->timer_asserted[nr] = 1;
		board_lines(d);
	}
}



/*****************************************************************************/
/*  NVRAM and the DS1216 SmartWatch  */


static void nvram_save(struct ip15_data *d)
{
	FILE *f;

	d->nvram_dirty = 0;
	if (d->nvram_file == NULL || (f = fopen(d->nvram_file, "wb")) == NULL)
		return;
	fwrite(d->nvram, 1, NVRAM_SIZE, f);
	fwrite(&d->rtc_offset, 1, sizeof(d->rtc_offset), f);
	fwrite(&d->rtc_year_adj, 1, sizeof(d->rtc_year_adj), f);
	fclose(f);
}

/*
 *  A clock that was never set starts at the host's time, with 72 in its year
 *  register, as IRIX 3.3.2 writes it.  With the years since 1970 there, the
 *  PROM took the clock as not set, and set it to January 1.
 */
static void rtc_fresh(struct ip15_data *d)
{
	time_t t = time(NULL);

	d->rtc_offset = 0;
	d->rtc_year = gmtime(&t)->tm_year;
	d->rtc_year_adj = 72 - (d->rtc_year - 70);
}

/*
 *  The clock's year is now this one (since 1900).  A register with IRIX
 *  3.3.2's 72 stays there in a new year: the kernel takes 73 as a year with
 *  366 days before it, so its date would be a day ahead, and later years as a
 *  clock that is not set.  (IRIX 5.3 has 73 to 79 only if its date was set to
 *  1973 to 1979, and takes the year from the file system then.)
 */
static void rtc_new_year(struct ip15_data *d, int year)
{
	int64_t reg = year - 70 + d->rtc_year_adj;

	if (reg > 72 && reg < 80)
		d->rtc_year_adj = 72 - (year - 70);
	d->rtc_year = year;
}

static void nvram_load(struct ip15_data *d)
{
	FILE *f;

	rtc_fresh(d);
	if (d->nvram_file == NULL || (f = fopen(d->nvram_file, "rb")) == NULL)
		return;
	if (fread(d->nvram, 1, NVRAM_SIZE, f) != NVRAM_SIZE ||
	    fread(&d->rtc_offset, 1, sizeof(d->rtc_offset), f) !=
	    sizeof(d->rtc_offset) ||
	    fread(&d->rtc_year_adj, 1, sizeof(d->rtc_year_adj), f) !=
	    sizeof(d->rtc_year_adj))
		rtc_fresh(d);
	else {
		time_t t = time(NULL) + d->rtc_offset;
		struct tm *tm = gmtime(&t);

		if (tm != NULL)
			rtc_new_year(d, tm->tm_year);
	}
	fclose(f);
}

static int bcd(int x)
{
	return ((x / 10) << 4) | (x % 10);
}

static int unbcd(int x)
{
	return (x >> 4) * 10 + (x & 15);
}

/*
 *  What the year register shows.  IRIX 5.3 writes the years since 1900 there,
 *  also 100 and more, which the PROM takes as a clock that is not set (it
 *  then sets January 1).  So such a year is shown as 72 or 73, from which
 *  5.3 takes the day and the time, and the year from the root file system:
 *  72 in leap years, 73 in others.  But on December 31 5.3 would take 73 for
 *  1973 itself.  So that day is shown as December 30 of 72, which has as many
 *  days before it.  (IRIX 3.3.2 always writes 72, but if it reads a clock that
 *  5.3 set, it takes 73 as a day more: the two need an NVRAM file each.)
 */
static void rtc_show_year(struct ip15_data *d, struct tm *tm)
{
	int64_t year = tm->tm_year - 70 + d->rtc_year_adj;

	if (year < 100)
		year = (year % 100 + 100) % 100;
	else if (year % 4 == 0)
		year = 72;
	else if (tm->tm_mon == 11 && tm->tm_mday == 31) {
		year = 72;
		d->rtc_regs[5] = bcd(30);
	} else
		year = 73;
	d->rtc_regs[7] = bcd((int) year);
}

/*
 *  The clock's registers: hundredths, seconds, minutes, hours, day of the
 *  week, date, month, year.  IRIX 3.3.2 always writes 72 as the year
 *  (and accepts 73, too) and gets the year from the root file
 *  system: the clock runs from the host's time and an offset of less than
 *  a year, and its year register keeps what the guest wrote, from the
 *  host's year.
 */
static void rtc_latch(struct ip15_data *d)
{
	struct timeval tv;
	time_t t;
	struct tm *tm;

	gettimeofday(&tv, NULL);
	t = tv.tv_sec + d->rtc_offset;
	tm = gmtime(&t);
	if (tm->tm_year > d->rtc_year)
		rtc_new_year(d, tm->tm_year);
	d->rtc_regs[0] = bcd(tv.tv_usec / 10000);
	d->rtc_regs[1] = bcd(tm->tm_sec);
	d->rtc_regs[2] = bcd(tm->tm_min);
	d->rtc_regs[3] = bcd(tm->tm_hour);
	d->rtc_regs[4] = (tm->tm_wday + 1) | 0x10;	/*  RESET ignored  */
	d->rtc_regs[5] = bcd(tm->tm_mday);
	d->rtc_regs[6] = bcd(tm->tm_mon + 1);
	rtc_show_year(d, tm);
}

/*  timegm(), which not all hosts have:  */
static time_t rtc_timegm(struct tm *tm)
{
	int y = tm->tm_year + 1900, m = tm->tm_mon + 1;
	int64_t days;

	/*  Days from 1970-01-01 to the date (H. Hinnant's algorithm):  */
	y -= m <= 2;
	{
		int64_t era = (y >= 0? y : y - 399) / 400;
		int64_t yoe = y - era * 400;
		int64_t doy = (153 * (m + (m > 2? -3 : 9)) + 2) / 5 +
		    tm->tm_mday - 1;
		int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
		days = era * 146097 + doe - 719468;
	}
	return (time_t)(days * 86400 + tm->tm_hour * 3600 + tm->tm_min * 60 +
	    tm->tm_sec);
}

/*  64 bits were written to the clock: it runs from that time.  */
static void rtc_set(struct ip15_data *d, uint64_t bits)
{
	struct tm tm;
	struct timeval tv;
	time_t t;
	int i;

	for (i = 0; i < 8; i++)
		d->rtc_regs[i] = bits >> (i * 8);

	gettimeofday(&tv, NULL);
	t = tv.tv_sec;
	tm = *gmtime(&t);
	d->rtc_year = tm.tm_year;
	d->rtc_year_adj = unbcd(d->rtc_regs[7]) - (d->rtc_year - 70);

	tm.tm_sec = unbcd(d->rtc_regs[1] & 0x7f);
	tm.tm_min = unbcd(d->rtc_regs[2] & 0x7f);
	tm.tm_hour = unbcd(d->rtc_regs[3] & 0x3f);
	tm.tm_mday = unbcd(d->rtc_regs[5] & 0x3f);
	tm.tm_mon = unbcd(d->rtc_regs[6] & 0x1f) - 1;
	t = rtc_timegm(&tm);

	d->rtc_offset = (int64_t) t - tv.tv_sec;
	d->nvram_dirty = 1;
}

static const uint8_t rtc_pattern[8] = {
	0xc5, 0x3a, 0xa3, 0x5c, 0xc5, 0x3a, 0xa3, 0x5c };

static uint8_t nvram_read(struct ip15_data *d, int i)
{
	if (i == RTC_BYTE) {
		if (d->rtc_open) {
			int bit = (d->rtc_regs[d->rtc_bits / 8] >>
			    (d->rtc_bits % 8)) & 1;
			if (++ d->rtc_bits == 64)
				d->rtc_open = d->rtc_bits = 0;
			return (d->nvram[i] & ~1) | bit;
		}
		/*  A read starts the pattern again:  */
		d->rtc_bits = 0;
	}
	return d->nvram[i];
}

static void nvram_write(struct ip15_data *d, int i, uint8_t v)
{
	if (i == RTC_BYTE) {
		if (d->rtc_open) {
			d->rtc_shift |= (uint64_t)(v & 1) << d->rtc_bits;
			if (++ d->rtc_bits == 64) {
				rtc_set(d, d->rtc_shift);
				d->rtc_open = d->rtc_bits = 0;
			}
			return;
		}
		if ((v & 1) == ((rtc_pattern[d->rtc_bits / 8] >>
		    (d->rtc_bits % 8)) & 1)) {
			if (++ d->rtc_bits == 64) {
				d->rtc_open = 1;
				d->rtc_bits = 0;
				d->rtc_shift = 0;
				rtc_latch(d);
			}
			return;
		}
		d->rtc_bits = 0;
	}
	if (d->nvram[i] != v) {
		d->nvram[i] = v;
		d->nvram_dirty = 1;
	}
}


/*****************************************************************************/
/*  SCSI DMA  */


static void ip15_scsi_dma(void *extra, struct cpu *cpu, unsigned char *buf,
	size_t len, int to_memory)
{
	struct ip15_scsi *sc = (struct ip15_scsi *) extra;
	struct ip15_data *d = sc->d;
	int base = sc->nr != 0? SCSI1_MAPREG :
	    d->io_id == IO2_REV1_ID? IO2_REV1_SCSI_MAPREG : SCSI0_MAPREG;

	debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
	    "SCSI%i DMA: %i bytes %s memory, counter 0x%08x, offset 0x%x",
	    sc->nr, (int) len, to_memory? "to" : "from", sc->cntr, sc->offset);

	while (len > 0) {
		uint32_t page = sc->offset >> 12, paddr;
		size_t n = 4096 - (sc->offset & 0xfff);

		if (n > len)
			n = len;
		if (page >= 64) {
			sc->buserr = 1;
			if (to_memory == 0)
				memset(buf, 0, len);
			return;
		}
		paddr = ((uint32_t) d->map[base + page] << 12) |
		    (sc->offset & 0xfff);
		cpu->memory_rw(cpu, cpu->mem, paddr, buf, n,
		    to_memory? MEM_WRITE : MEM_READ, PHYSICAL | NO_EXCEPTIONS);
		if (to_memory)
			cpu_invalidate_code_all_cpus(cpu, paddr);
		buf += n;
		len -= n;
		sc->offset += n;
	}
}

/*  The bit of a sync bus ID in the IP7's pending mask: 0-7 and 16-23.  */
static uint32_t sbcc_idbit(int id)
{
	return 1U << (id < 8? id : id + 8);
}

/*
 *  The CPU's interrupts from the sync bus: the SBCC's level registers say
 *  which of the CPU's levels 3, 4, 5, 7 and 8 an ID interrupts at.  The
 *  IRIX kernel has the IO board (ID F) at level 3, the CPU's interrupt 2,
 *  and the CPUs (IDs 0 to 7) at level 5, its interrupt 4.
 */
static void sbcc_update(struct ip15_board *d)
{
	uint32_t pend = d->sbcc[SBCC_IDINTPENDING / 4];
	int want = 0, id;

	if (pend & sbcc_idbit(SBCC_ID_F)) {
		want |= d->sbcc[SBCC_FLEVEL / 4] & 0x1f;
		if (want == 0)
			want = 1;
	}
	if (pend & sbcc_idbit(SBCC_ID_E))
		want |= d->sbcc[SBCC_ELEVEL / 4] & 0x1f;
	for (id = 0; id < 14; id++)
		if (pend & sbcc_idbit(id))
			want |= d->sbcc[id] & 0x1f;

	d->sbcc_asserted = want;
	board_lines(d);
}

/*
 *  An interrupt over the sync bus, from a CPU (the SBCC's transmit
 *  register): the receiving SBCC keeps the status byte in its status
 *  register of the sender's ID, and the sender's ID is pending.  IRIX sends
 *  0xab (DOACTION) to have another CPU run its action queue.
 */
static void sbcc_send(struct cpu *cpu, struct ip15_board *from,
	struct ip15_board *to, int status)
{
	to->sbcc[SBCC_STATUS / 4 + from->nr] = status;
	to->sbcc[SBCC_IDINTPENDING / 4] |= sbcc_idbit(from->nr);
	sbcc_update(to);

	/*
	 *  On the real machine the other CPU takes the interrupt within
	 *  microseconds, and IRIX counts on that: a CPU without the console
	 *  hands each write to the console's CPU with cpuaction(ducons_write,
	 *  buf, n) and goes on, and soon puts the next characters in the same
	 *  buffer.  Here the CPUs run in turn, thousands of instructions
	 *  each, so the sender ends its turn (within one block of
	 *  translated instructions), and the other CPU runs before it goes
	 *  on.  (Otherwise, with more than 2 CPUs, the console shows some
	 *  characters twice and loses others.)
	 */
	cpu->dyntrans_chunk = cpu->n_translated_instrs + 1;
}

static void sbcc_xmit(struct cpu *cpu, struct ip15_board *b, uint32_t word)
{
	struct ip15_data *d = b->d;
	int dest = (word >> XMIT_DESTID_SHIFT) & 15, i;

	b->sbcc[SBCC_INTXMIT / 4] = word & ~XMIT_BUSY;
	if (!(word & XMIT_BUSY))
		return;

	debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
	    "CPU %i: interrupt to %s %i, status 0x%02x", b->nr,
	    word & XMIT_GROUP? "group" : "CPU", dest, word & XMIT_STATUS);

	if (word & XMIT_GROUP) {
		/*  Groups of IDs: all the other CPUs.  */
		for (i = 0; i < d->nboards; i++)
			if (i != b->nr)
				sbcc_send(cpu, b, &d->board[i],
				    word & XMIT_STATUS);
		return;
	}

	if (dest < d->nboards)
		sbcc_send(cpu, b, &d->board[dest], word & XMIT_STATUS);
	else if (dest == SBCC_ID_GM && d->gm != NULL)
		dev_sgi_gm_doorbell(d->gm, word & XMIT_STATUS);
	else if (dest == SBCC_ID_GM && d->vgx != NULL)
		dev_sgi_vgx_doorbell(d->vgx);
	else
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
		    "CPU %i: interrupt to ID %i, which is not a CPU", b->nr,
		    dest);
}

/*
 *  The CPU that an IO interrupt level goes to: the destination ID in its
 *  vector (which IRIX's iointr_at_cpu() sets).
 */
static struct ip15_board *io_dest(struct ip15_data *d, int level)
{
	struct ip15_reg *r = ip15_store(d, IOINTVECTOR + level * 8, 0);
	int id = r == NULL? 0 : (r->value & DESTID_MASK) >> DESTID_SHIFT;

	return &d->board[id < d->nboards? id : 0];
}

/*  The CPU that a request of the IO board goes to:  */
static struct ip15_board *io_request_dest(struct ip15_data *d, int i)
{
	/*  SCSI 0, SCSI 1, Ethernet:  */
	static const uint32_t own_mask[3] = {
	    INTMASK_SCSI0, INTMASK_SCSI1, INTMASK_ENET };

	if (d->io_mask & own_mask[i])
		return io_dest(d, 8 + i);
	if (d->io_mask & IO_LEVEL0_MASK)
		return io_dest(d, 0);
	return NULL;		/*  not enabled  */
}

/*
 *  The IO board's interrupts: the SCSI controllers (and the Ethernet) are
 *  its level 0, whose status has a bit for each.  The IO3 also has an
 *  enable for each (its levels 8 to 10, which IRIX uses), besides level
 *  0's.  When a request comes that is enabled, or is enabled when it is
 *  there, the board sends the interrupt over the sync bus to the CPU in
 *  that level's vector: it is pending at level 0 of ID F there.  (The IO2
 *  has only level 0, also for its PROM DMA.)
 */
static void io_update(struct ip15_data *d)
{
	int req[3], i, sent = 0;

	req[0] = (d->scsi[0].irq && !d->scsi[0].held) || d->prom_irq;
	req[1] = d->scsi[1].irq && !d->scsi[1].held;
	req[2] = d->enet_irq;

	for (i = 0; i < 3; i++) {
		struct ip15_board *b;
		if (!req[i])
			continue;
		b = io_request_dest(d, i);
		if (b == NULL || sent & (1 << b->nr))
			continue;
		sent |= 1 << b->nr;

		debugmsg(d->subsys, "", VERBOSITY_DEBUG,
		    "IO interrupt at level 0 to CPU %i (SCSI %i %i, "
		    "Ethernet %i)", b->nr, d->scsi[0].irq, d->scsi[1].irq,
		    d->enet_irq);
		b->sbcc[SBCC_FINTPENDING / 4] |= 1;
		b->sbcc[SBCC_IDINTPENDING / 4] |= sbcc_idbit(SBCC_ID_F);
		sbcc_update(b);
	}
}

/*
 *  A CPU has seen a SCSI controller's interrupt, in its auxiliary status or
 *  in the IO board's status, or the interrupt is gone (cpu is NULL): the CPU
 *  has read the controller's status, or a Transfer Info command dropped a
 *  request for the next phase, or the controller was reset, by a command or
 *  by the mode bytes.  All of these come through ip15_scsi_deassert().  The
 *  next tick releases the CPU too, see scsi_tick().
 *
 *  IRIX's driver polls for the end of some commands (wait_scintr(), used by
 *  the probe at boot), without a lock and with the interrupt enabled, which
 *  goes to another CPU.  On the real machine the CPU that polls reads the
 *  controller's status, which ends the interrupt, a few instructions after it
 *  has seen it, and the other CPU's handler comes too late to find it.  Here,
 *  if the turn of the CPU that polls ended in between, the other CPU had a
 *  whole turn to take the interrupt.  It then found no command that it could
 *  belong to ("stray interrupt error"), and handle_intr() followed a null
 *  pointer, with the driver's lock held: IRIX hung.  So the turn doesn't end
 *  there, as with a lock (see lock_owner(), also for the limits).  Where a
 *  limit ends it, scsi_hold() helps.
 */
static void scsi_irq_seen(struct ip15_scsi *sc, struct cpu *cpu)
{
	struct ip15_data *d = sc->d;
	struct cpu *old = sc->irq_seen;

	if (d->nboards < 2 || old == cpu)
		return;
	if (old != NULL) {
		old->locks_held --;

		/*  Did its turn go on past its normal end in between?  */
		if (!d->logged_extended && old->ninstrs == sc->seen_turn &&
		    sc->seen_n < N_SAFE_DYNTRANS_LIMIT &&
		    old->n_translated_instrs >= N_SAFE_DYNTRANS_LIMIT) {
			d->logged_extended = 1;
			debugmsg(d->subsys, "", VERBOSITY_INFO,
			    "SCSI %i: CPU %i's turn was extended, to take an "
			    "interrupt that it had seen (logged once)",
			    sc->nr, old->cpu_id);
		}
	}
	if (cpu != NULL) {
		cpu->locks_held ++;
		sc->seen_turn = cpu->ninstrs;
		sc->seen_n = cpu->n_translated_instrs;
	}
	sc->irq_seen = cpu;
}

/*
 *  A SCSI controller interrupts.  On the real machine it takes the CPU that
 *  gets the interrupt hundreds of instructions to come to the driver's
 *  handler (about 330 in IRIX 3.3.2, until it reads the auxiliary status),
 *  and a CPU that polls the controller has long taken the interrupt then.
 *  Here the other CPU could run first: when the polling CPU's turn ended
 *  before it polled, or, with a lock held for long, at the limit of its extra
 *  instructions just after it had seen the interrupt.  The handler then saw
 *  the interrupt too, waited for the driver's lock, and got it when the
 *  command was over: "illegal disconnection interrupt" (seen with turns of
 *  1023 instructions), or a stray one.
 *
 *  So the interrupt is held back from the other CPU, which doesn't see it in
 *  the controller or the IO board either, until the controller's user has run
 *  SCSI_IRQ_LATENCY instructions more, or is idle (it doesn't poll then).
 *  The user is the CPU that wrote the last command, or that has seen the
 *  interrupt since.  This is looked at at each tick, so it takes until the
 *  next one, or the one after that.
 */
static void scsi_hold(struct ip15_scsi *sc)
{
	struct ip15_data *d = sc->d;
	struct ip15_board *b = io_request_dest(d, sc->nr);

	sc->held = 0;
	if (d->nboards < 2 || sc->user == NULL || !sc->user->running ||
	    sc->user->wants_to_idle || (b != NULL && b->cpu == sc->user))
		return;
	sc->held = 1;
	sc->held_from = pit_instrs(sc->user);
}

/*
 *  At each tick: are there interrupts to send now?  And a CPU that has seen
 *  an interrupt and doesn't take it gets no more extra instructions: the PROM
 *  looks at the IO board's status with an interrupt pending, and its MP cache
 *  test fails if the first CPU then runs more than the others for long.
 */
static void scsi_tick(struct ip15_data *d)
{
	int i, send = 0;

	for (i = 0; i < 2; i++) {
		struct ip15_scsi *sc = &d->scsi[i];

		/*  The turn in which it was seen is over:  */
		scsi_irq_seen(sc, NULL);

		if (sc->held && (!sc->user->running ||
		    sc->user->wants_to_idle || pit_instrs(sc->user) -
		    sc->held_from >= SCSI_IRQ_LATENCY)) {
			sc->held = 0;
			send = 1;
		}
	}
	if (send)
		io_update(d);
}

/*
 *  Does this CPU, which looks at a SCSI controller or the IO board's status,
 *  see the controller's interrupt?
 */
static int scsi_irq_visible(struct ip15_scsi *sc, struct cpu *cpu)
{
	if (!sc->irq)
		return 0;
	if (sc->held && sc->user != cpu) {
		struct ip15_board *b = io_request_dest(sc->d, sc->nr);
		if (b != NULL && b->cpu == cpu)
			return 0;
		/*  The program that polls has moved to another CPU:  */
		sc->user = cpu;
		scsi_hold(sc);
	}
	scsi_irq_seen(sc, cpu);
	return 1;
}

static void ip15_scsi_assert(struct interrupt *interrupt)
{
	struct ip15_scsi *sc = (struct ip15_scsi *) interrupt->extra;
	if (!sc->irq) {
		sc->irq = 1;
		scsi_hold(sc);
		io_update(sc->d);
	}
}

static void ip15_scsi_deassert(struct interrupt *interrupt)
{
	struct ip15_scsi *sc = (struct ip15_scsi *) interrupt->extra;
	struct ip15_data *d = sc->d;

	if (sc->held && !d->logged_held && sc->irq_seen == sc->user) {
		d->logged_held = 1;
		debugmsg(d->subsys, "", VERBOSITY_INFO, "SCSI %i: CPU %i took "
		    "an interrupt before it was sent to another CPU (logged "
		    "once)", sc->nr, sc->user->cpu_id);
	}
	sc->irq = 0;
	sc->held = 0;
	scsi_irq_seen(sc, NULL);
}

static void ip15_enet_assert(struct interrupt *interrupt)
{
	struct ip15_data *d = (struct ip15_data *) interrupt->extra;
	if (!d->enet_irq) {
		d->enet_irq = 1;
		io_update(d);
	}
}

static void ip15_enet_deassert(struct interrupt *interrupt)
{
	struct ip15_data *d = (struct ip15_data *) interrupt->extra;
	d->enet_irq = 0;
}

/*
 *  The LANCE's memory: the board's memory, or an entry of its part of the
 *  mapper (8 bits) and the offset in the page (12 bits).
 */
static void ip15_enet_mem(void *extra, uint32_t addr, unsigned char *buf,
	size_t len, int writeflag)
{
	struct ip15_data *d = (struct ip15_data *) extra;
	struct cpu *cpu = d->machine->cpus[d->machine->bootstrap_cpu];

	while (len > 0) {
		if (is_io2(d)) {
			uint8_t *p = d->io2_enet_mem +
			    (addr & (IO2_ENET_MEM_SIZE - 1));
			if (writeflag)
				*p = *buf;
			else
				*buf = *p;
			addr ++;
			buf ++;
			len --;
			continue;
		}

		uint32_t offset = addr & 0xfff;
		uint32_t paddr = ((uint32_t)
		    d->map[ENET_MAPREG + ((addr >> 12) & 0xff)] << 12) | offset;
		size_t n = 0x1000 - offset;

		if (n > len)
			n = len;
		if (addr & ENET_LOCAL) {
			uint8_t *p = d->enet_mem + (addr & (ENET_MEM_SIZE - 1));
			if (writeflag)
				memcpy(p, buf, n);
			else
				memcpy(buf, p, n);
			addr += n;
			buf += n;
			len -= n;
			continue;
		}
		if ((uint64_t) paddr + n >
		    ((uint64_t) d->machine->physical_ram_in_mb << 20)) {
			debugmsg(d->subsys, "", VERBOSITY_WARNING,
			    "Ethernet DMA outside memory: LANCE address "
			    "0x%06x, 0x%08x", addr, paddr);
			if (!writeflag)
				memset(buf, 0, n);
			addr += n;
			buf += n;
			len -= n;
			continue;
		}
		cpu->memory_rw(cpu, cpu->mem, paddr, buf, n,
		    writeflag? MEM_WRITE : MEM_READ, PHYSICAL | NO_EXCEPTIONS);
		if (writeflag)
			cpu_invalidate_code_all_cpus(cpu, paddr);
		addr += n;
		buf += n;
		len -= n;
	}
}


/*
 *  A lock of the lock array is taken by a CPU, or freed (cpu is NULL).
 *
 *  On the real machine the CPUs run at the same time, and what one does
 *  with a lock held is soon done.  Here they run in turn, thousands of
 *  instructions each, and the others could run for long in the middle of
 *  it.  IRIX 3.3's kernel doesn't expect that: wmq_put_event() wakes the
 *  window server (selwakeup()) just before it stores the index that tells
 *  it of the new event.  If its CPU's turn ended in between, the server ran
 *  on another CPU, found nothing (gsc_qcheck() compares the queue's indexes
 *  without taking the lock) and slept again: the event was lost, and the
 *  program that waited for the graphics hung until the next input.
 *  wmq_put_event() has a lock all the while, so a CPU's turn doesn't end
 *  while it has any (see locks_held).  Locks that a user program takes don't
 *  count: it can be switched out with one at any time, also on the real
 *  machine, and one that polls with a lock would use up the extra
 *  instructions.
 *
 *  At most N_LOCKED_EXTRA (2400) more are run.  With 4 CPUs under load,
 *  wmq_put_event() had its lock for up to 915 instructions (17311 events),
 *  and 99.9% of the turns that ended later for a lock needed less than 2400;
 *  a few other locks are held for up to 52000.  At the limit the turn ends
 *  as it would without this, so an event can still be lost then, rarely.
 *  So it can in a turn that ends early for an interrupt to another CPU or a
 *  device event, or that counts instructions exactly or gathers statistics:
 *  those don't look at the locks.
 *
 *  (Turns of 4000 or 2500 instructions still lost events.  Turns of 960
 *  didn't, but the CPU that has the SCSI interrupt then takes the interrupts
 *  of commands that another CPU polls for, as a disk here answers at once,
 *  and IRIX didn't boot with 4 CPUs.  That was before scsi_hold().)
 */
static void lock_owner(struct ip15_data *d, uint32_t i, struct cpu *cpu)
{
	if (d->nboards < 2)
		return;
	if (d->lock_cpu[i] != NULL)
		d->lock_cpu[i]->locks_held --;
	if (cpu != NULL &&
	    cpu->cd.mips.coproc[0]->reg[COP0_STATUS] & MIPS1_SR_KU_CUR)
		cpu = NULL;
	if (cpu != NULL)
		cpu->locks_held ++;
	d->lock_cpu[i] = cpu;
}


/*
 *  Which CPU gets lock i next, if it is free, with several CPUs.
 *
 *  On the real machine the CPUs run at the same time.  A CPU that waits for a
 *  lock reads it again every few instructions, and gets it within
 *  microseconds after it is freed.  The CPU that frees it goes on, and can
 *  take it again a few instructions later, before a CPU that doesn't wait for
 *  it yet.  Here the CPUs run in turn, thousands of instructions each: a CPU
 *  waits for a lock while it doesn't run, and another CPU can take and free
 *  it many times in its turn, or take it in the few instructions after the
 *  CPU that freed it ended its turn.  So:
 *
 *  -  A CPU that finds the lock taken gets it next.  It gets it when it reads
 *     it again after it is freed; no other CPU does before that, unless the
 *     CPU stopped trying (it didn't read it in LOCK_GIVEUP of its
 *     instructions).  A CPU that reads a lock only once, and goes on, holds
 *     the other CPUs off it for that long: a stall, which the real machine
 *     doesn't have, but no more.
 *
 *  -  When the kernel on a CPU frees a lock that no CPU waits for, that CPU
 *     gets it next, for its next LOCK_GAP instructions.
 *
 *  IRIX 3.3.2 counts on both.  When a process sleeps in sginap() and its
 *  timeout comes, the clock interrupt takes the timeout off the list and
 *  calls setrun(), which waits for the process's lock.  When the process got
 *  a signal meanwhile, another CPU woke it, and it ran, taking and freeing its
 *  lock several times, and went to sleep on mem_lock (pagealloc()).  The
 *  CPU in setrun() then got the lock, saw the process asleep, and took it off
 *  mem_lock's queue (unsema()), and it went on as if it had mem_lock, beside
 *  the process that had it.  Two CPUs then changed the free page lists at
 *  once, and pagedequeue() or pagealloc() panicked ("KERNEL FAULT" at
 *  pagedequeue+0xbc, or "pagedequeue: pf_use").  The same happens when
 *  psignal() sees the process asleep and frees its lock, and the CPU ends its
 *  turn before setrun() takes it again.  On the real machine setrun() gets
 *  the lock while the process wakes, and finds it running.
 */
static uint64_t lock_now(struct ip15_data *d, int nr)
{
	return pit_instrs(d->board[nr].cpu);
}

/*  Does CPU nr wait for lock i, since when?  */
static int lock_waits(struct ip15_data *d, int nr, uint32_t i,
	uint64_t *since)
{
	if (d->lock_wait[nr].i != i + 1)
		return 0;
	if (!d->board[nr].cpu->running ||
	    lock_now(d, nr) >= d->lock_wait[nr].until) {
		d->lock_wait[nr].i = 0;
		return 0;
	}
	*since = d->lock_wait[nr].since;
	return 1;
}

/*  Does another CPU than nr wait for lock i, since before this CPU?  */
static int lock_waited(struct ip15_data *d, int nr, uint32_t i)
{
	uint64_t mine = (uint64_t) -1, since;
	int other;

	lock_waits(d, nr, i, &mine);
	for (other = 0; other < d->nboards; other++)
		if (other != nr && lock_waits(d, other, i, &since) &&
		    since < mine)
			return 1;
	return 0;
}

/*  Can this CPU take lock i, if it is free?  (Taken: is it taken?)  */
static int lock_next(struct ip15_data *d, struct cpu *cpu, uint32_t i,
	int taken)
{
	struct lock_freer *f;
	int nr = cpu->cpu_id, ok;
	uint64_t since;

	if (d->nboards < 2 || nr < 0 || nr >= d->nboards ||
	    d->board[nr].cpu != cpu)
		return 1;

	f = &d->lock_freer[i];
	if (f->nr != 0 && (!d->board[f->nr - 1].cpu->running ||
	    lock_now(d, f->nr - 1) >= f->until))
		f->nr = 0;
	if (f->nr != 0)
		ok = f->nr == nr + 1;
	else
		ok = !lock_waited(d, nr, i);

	if (ok && !taken) {
		f->nr = 0;
		d->lock_wait[nr].i = 0;
		return 1;
	}

	/*  This CPU waits for the lock.  */
	if (!lock_waits(d, nr, i, &since)) {
		d->lock_wait[nr].i = i + 1;
		d->lock_wait[nr].since = d->lock_waits ++;
	}
	d->lock_wait[nr].until = lock_now(d, nr) + LOCK_GIVEUP;

	/*
	 *  The CPU that has the lock, or gets it next, doesn't run while this
	 *  one does: rather than spin for the rest of its turn, this one ends
	 *  it (within one block of translated instructions), unless it has a
	 *  lock itself.  (Not the first CPU: the ticks count its turns, and
	 *  the timer would fall behind the host's time.)
	 */
	if (cpu->locks_held == 0 && cpu != cpu->machine->cpus[0] &&
	    (!taken || (d->lock_cpu[i] != NULL && d->lock_cpu[i] != cpu)))
		cpu->dyntrans_chunk = cpu->n_translated_instrs + 1;
	return 0;
}

/*
 *  The kernel on this CPU has freed lock i.  Its turn doesn't end in the
 *  next 121 to 240 instructions either (N_LOCK_GAP; see cpu_dyntrans.c), as
 *  when it has a lock: the clock interrupt frees the timeout list's lock and takes the
 *  process's lock in setrun() 12 instructions later.  (When its turn ends
 *  in between, another CPU can wake the process, run it and put it to sleep
 *  on mem_lock before setrun() waits for its lock.)
 */
static void lock_freed(struct ip15_data *d, struct cpu *cpu, uint32_t i)
{
	int nr = cpu->cpu_id;

	if (d->nboards < 2 || nr < 0 || nr >= d->nboards ||
	    d->board[nr].cpu != cpu ||
	    cpu->cd.mips.coproc[0]->reg[COP0_STATUS] & MIPS1_SR_KU_CUR)
		return;
	cpu->lock_freed_at = cpu->n_translated_instrs;
	if (lock_waited(d, nr, i))
		return;
	d->lock_freer[i].nr = nr + 1;
	d->lock_freer[i].until = lock_now(d, nr) + LOCK_GAP;
}


static uint32_t ip15_unknown_read(struct cpu *cpu, struct ip15_data *d,
	uint32_t addr)
{
	struct ip15_reg *r = ip15_store(d, addr, 0);

	if (r == NULL) {
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
		    "read of unknown register 0x%08x", addr);
		r = ip15_store(d, addr, 1);
	}
	return r == NULL? 0 : r->value;
}


static void ip15_unknown_write(struct cpu *cpu, struct ip15_data *d,
	uint32_t addr, uint32_t word, uint32_t mask)
{
	struct ip15_reg *r = ip15_store(d, addr, 0);

	if (r == NULL) {
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
		    "write of 0x%08x (mask 0x%08x) to unknown register 0x%08x",
		    word, mask, addr);
		r = ip15_store(d, addr, 1);
	}
	if (r != NULL)
		r->value = (r->value & ~mask) | (word & mask);
}


/*  The IO2's PROM DMA: all of the PROMs, to the SCSI channel's pages.  */
static void io2_prom_dma(struct cpu *cpu, struct ip15_data *d)
{
	unsigned char *buf;

	debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_INFO,
	    "IO2: PROM DMA, counter 0x%08x", d->scsi[0].cntr);

	/*  (Without an image, zeroes.)  */
	CHECK_ALLOCATION(buf = (unsigned char *) calloc(4, IO3_BANK_SIZE));
	if (d->ioprom != NULL)
		memcpy(buf, d->ioprom, 4 * IO3_BANK_SIZE);
	ip15_scsi_dma(&d->scsi[0], cpu, buf, 4 * IO3_BANK_SIZE, 1);
	free(buf);

	d->prom_irq = 1;
	io_update(d);
}

/*
 *  A SCSI controller's reset, from a mode byte.  It interrupts when it comes
 *  out of reset, at once: the PROM looks for that sooner than a tick, when
 *  the other controller's reset interrupt (from its test of the mode bytes)
 *  is still pending.
 */
static void scsi_reset(struct ip15_scsi *sc, int asserted)
{
	dev_wd33c93_reset_line(sc->wd, asserted);
	if (!asserted)
		dev_wd33c93_irq_now(sc->wd);
}

/*  A write to the mode bytes: the resets.  */
static void mode_write(struct cpu *cpu, struct ip15_data *d,
	uint32_t word, uint32_t mask)
{
	struct ip15_reg *r = ip15_store(d, MODE_ADDR, 1);
	uint32_t old, changed;

	if (r == NULL)
		return;
	old = r->value;
	r->value = (old & ~mask) | (word & mask);
	changed = old ^ r->value;

	if (changed & ET_NRESET && !(r->value & ET_NRESET)) {
		/*  The LANCE is reset: it stops.  */
		dev_le_reg_access(cpu, d->enet, 1, MEM_WRITE, 0);
		dev_le_reg_access(cpu, d->enet, 0, MEM_WRITE, 0x0004);
	}
	if (changed & SCSI0_RESET) {
		d->scsi[0].user = cpu;
		d->prom_irq = 0;
		scsi_reset(&d->scsi[0], (r->value & SCSI0_RESET) != 0);
	}
	if (changed & SCSI1_RESET && !is_io2(d)) {
		d->scsi[1].user = cpu;
		scsi_reset(&d->scsi[1], (r->value & SCSI1_RESET) != 0);
	}
}

/*
 *  The IO2's registers that the IO3 has not, or that differ: these return
 *  0 for the others, which are the same on both boards.
 */
static int io2_read(struct cpu *cpu, struct ip15_data *d, uint32_t addr,
	uint32_t *valuep)
{
	struct ip15_reg *r;

	if (addr >= IO2_ENET_MEM_ADDR &&
	    addr < IO2_ENET_MEM_ADDR + IO2_ENET_MEM_SIZE) {
		uint8_t *p = d->io2_enet_mem + (addr - IO2_ENET_MEM_ADDR);
		*valuep = ((uint32_t) p[0] << 24) | (p[1] << 16) |
		    (p[2] << 8) | p[3];
		return 1;
	}

	/*  The IO3's Ethernet memory:  */
	if (addr >= ENET_MEM_ADDR && addr < ENET_MEM_ADDR + ENET_MEM_SIZE * 4) {
		*valuep = ip15_unknown_read(cpu, d, addr);
		return 1;
	}

	switch (addr) {
	case SCSI1A_ADDR:
	case SCSI1D_ADDR:
	case SCSI1CNTR_ADDR:
		*valuep = ip15_unknown_read(cpu, d, addr);
		return 1;
	case IOINTVECTOR:
		r = ip15_store(d, addr, 1);
		*valuep = ((r == NULL? 0 : r->value) & ~(SCSI0REQ_MASK |
		    ENETREQ_MASK)) | INTSTAT_OK | ENETERR_MASK |
		    (scsi_irq_visible(&d->scsi[0], cpu)? 0 : SCSI0REQ_MASK) |
		    (d->enet_irq? 0 : ENETREQ_MASK);
		return 1;
	}
	return 0;
}

static int io2_write(struct cpu *cpu, struct ip15_data *d, uint32_t addr,
	uint32_t word, uint32_t mask)
{
	struct ip15_reg *r;
	int i;

	if (addr >= IO2_ENET_MEM_ADDR &&
	    addr < IO2_ENET_MEM_ADDR + IO2_ENET_MEM_SIZE) {
		uint8_t *p = d->io2_enet_mem + (addr - IO2_ENET_MEM_ADDR);
		for (i = 0; i < 4; i++)
			if ((mask >> (24 - 8 * i)) & 0xff)
				p[i] = word >> (24 - 8 * i);
		return 1;
	}

	if (addr >= ENET_MEM_ADDR && addr < ENET_MEM_ADDR + ENET_MEM_SIZE * 4) {
		ip15_unknown_write(cpu, d, addr, word, mask);
		return 1;
	}

	switch (addr) {
	case SCSI1A_ADDR:
	case SCSI1D_ADDR:
	case SCSI1CNTR_ADDR:
		ip15_unknown_write(cpu, d, addr, word, mask);
		return 1;
	case SCSI0CNTR_ADDR:
		r = ip15_store(d, MODE_ADDR, 1);
		if (r == NULL || !(r->value & M3_PROM) ||
		    !(word & mask & DMA_READFLAG))
			return 0;
		d->scsi[0].cntr = (d->scsi[0].cntr & ~mask) | (word & mask);
		d->scsi[0].offset = d->scsi[0].cntr & 0xfff;
		d->scsi[0].buserr = 0;
		io2_prom_dma(cpu, d);
		return 1;
	}
	return 0;
}


static uint32_t ip15_read(struct cpu *cpu, struct ip15_data *d,
	uint32_t addr, uint32_t mask)
{
	uint32_t io2_value;
	struct ip15_board *b = ip15_board(d, cpu);
	uint32_t base = addr & 0xffe00000;

	if (base == DUART0_ADDR || base == DUART1_ADDR) {
		int n = base == DUART0_ADDR? 0 : 1;
		return dev_scn2681_read(b->duart[n], (addr >> 4) & 15) << 24;
	}

	/*
	 *  The sync bus controller: reading the status of a bus ID clears
	 *  its pending interrupt (IDs 8 to 15 are bits 16 to 23 on the
	 *  IP7), and reading the level of the VME IDs E and F clears theirs.
	 */
	if ((addr & 0xffffff00) == SBCC_ADDR) {
		int reg = addr & 0xff;
		uint32_t v = b->sbcc[reg / 4];

		if (reg >= SBCC_STATUS && reg < SBCC_STATUS + 14 * 4) {
			int id = (reg - SBCC_STATUS) / 4;
			b->sbcc[SBCC_IDINTPENDING / 4] &= ~sbcc_idbit(id);
			sbcc_update(b);
		} else if (reg == SBCC_ELEVEL)
			b->sbcc[SBCC_EINTPENDING / 4] &= ~0xff;
		else if (reg == SBCC_FLEVEL) {
			b->sbcc[SBCC_FINTPENDING / 4] &= ~0xff;
			b->sbcc[SBCC_IDINTPENDING / 4] &=
			    ~sbcc_idbit(SBCC_ID_F);
			sbcc_update(b);
		}
		return v;
	}

	if (is_io2(d) && io2_read(cpu, d, addr, &io2_value))
		return io2_value;

	if (addr >= LOGRAM_ADDR && addr < LOGRAM_ADDR + LOGRAM_SIZE * 8)
		return (addr & 4)? 0 :
		    d->logram[(addr - LOGRAM_ADDR) / 8] << 24;

	if (addr >= NVRAM_ADDR && addr < NVRAM_ADDR + NVRAM_SIZE * 8) {
		if ((addr & 4) || !(mask & 0xff000000))
			return 0;
		return nvram_read(d, (addr - NVRAM_ADDR) / 8) << 24;
	}

	if ((addr >= LOCK_ADDR && addr < LOCK_ADDR + LOCK_LENGTH) ||
	    (addr >= LOCK_DIAGADDR && addr < LOCK_DIAGADDR + LOCK_LENGTH)) {
		uint32_t i = (addr & (LOCK_LENGTH - 1)) / 4;
		int taken = (d->locks[i / 8] >> (i % 8)) & 1;
		if (!lock_next(d, cpu, i, taken))
			return LOCK_TAKEN;
		d->locks[i / 8] |= 1 << (i % 8);
		if (!taken)
			lock_owner(d, i, cpu);
		return taken? LOCK_TAKEN : 0;
	}

	if (addr >= IP7STAG_ADDR && addr < IP7STAG_ADDR + IP7STAG_WORDS * 4)
		return b->stag[(addr - IP7STAG_ADDR) / 4];
	if (addr >= IP7SDATA_ADDR && addr < IP7STAG_ADDR)
		return 0;

	/*
	 *  The boot monitor's PROMs: four of 64 KB, which the CPU's PROM
	 *  copies to four parts of memory, a byte of each from the second
	 *  word of each 8 bytes.  (Without an image, it finds zeroes.)
	 */
	if (addr >= IO3_PROM_ADDR && addr < IO3_PROM_ADDR + IO3_PROM_LENGTH) {
		uint32_t o = addr - IO3_PROM_ADDR, v = 0;
		uint32_t i = (o / 32) * 4 + ((o & 31) / 8);
		int b;
		if (d->ioprom == NULL || !(o & 4))
			return 0;
		for (b = 0; b < 4; b++)
			v |= d->ioprom[b * IO3_BANK_SIZE + i] << (24 - 8 * b);
		return v;
	}

	if (addr >= ENET_MEM_ADDR && addr < ENET_MEM_ADDR + ENET_MEM_SIZE * 4) {
		uint8_t *p = d->enet_mem + (addr - ENET_MEM_ADDR) / 4;
		return (addr & 4)? 0 : (p[0] << 24) | (p[1] << 16);
	}

	if (addr >= ENETPROM_ADDR && addr < ENETPROM_ADDR + ENETPROM_LENGTH) {
		const uint8_t *ea = dev_le_station_address(d->enet);
		int k = (addr - ENETPROM_ADDR) / 8;
		uint32_t v;
		if (addr & 4)
			return 0;
		v = ea[5 - k] << 8;
		if (k == 0)
			v |= EBE_ENETPROM | (d->enet_irq? EI_ENETPROM : 0) |
			    (scsi_irq_visible(&d->scsi[0], cpu)?
			    SC0I_ENETPROM : 0) |
			    (scsi_irq_visible(&d->scsi[1], cpu)?
			    SC1I_ENETPROM : 0);
		return v;
	}

	switch (addr) {
	case LANCE_RDP_ADDR:
	case LANCE_RAP_ADDR:
		return dev_le_reg_access(cpu, d->enet, addr == LANCE_RAP_ADDR,
		    MEM_READ, 0);
	case SCSI0A_ADDR:
	case SCSI1A_ADDR:
	    {
		struct ip15_scsi *sc = &d->scsi[addr == SCSI1A_ADDR];
		uint32_t v = dev_wd33c93_aux_r(sc->wd);
		return scsi_irq_visible(sc, cpu)? v : v & ~WD_AUX_INT;
	    }
	case SCSI0D_ADDR:
	case SCSI1D_ADDR:
	    {
		struct ip15_scsi *sc = &d->scsi[addr == SCSI1D_ADDR];
		int reg = dev_wd33c93_reg_selected(sc->wd);
		uint32_t v = dev_wd33c93_reg_r(cpu, sc->wd);
		/*  Another cause may follow the one that this took:  */
		if (reg == WD_REG_STATUS && sc->held && sc->user == cpu)
			scsi_hold(sc);
		return v;
	    }
	case SCSI0CNTR_ADDR:
	case SCSI1CNTR_ADDR:
	    {
		/*  DMA_BUSERR is low after a bus error:  */
		struct ip15_scsi *sc = &d->scsi[addr == SCSI1CNTR_ADDR];
		return (sc->cntr & ~DMA_BUSERR) | (sc->buserr? 0 : DMA_BUSERR);
	    }
	case IO_ID_ADDR:
		return d->io_id << 24;
	case INTMASK_ADDR:
		return d->io_mask;
	case IOLED_ADDR: {
		struct ip15_reg *r = ip15_store(d, addr, 1);
		return (r == NULL? 0 : r->value) | (IOLED_INT << 24);
	    }
	case SWITCH_ADDR:
		return d->switches << 16;
	case A24MAPDATA_ADDR:
		return d->map[d->map_index] << 12;
	case IOINTVECTOR: {
		/*  The status of level 0 has the SCSI controllers' and the
		    Ethernet's requests:  */
		struct ip15_reg *r = ip15_store(d, addr, 1);
		uint32_t v = r == NULL? 0 : r->value;
		v &= ~(SCSI0REQ_MASK | SCSI1REQ_MASK | ENETREQ_MASK);
		v |= INTSTAT_OK;
		return v |
		    (scsi_irq_visible(&d->scsi[0], cpu)? SCSI0REQ_MASK : 0) |
		    (scsi_irq_visible(&d->scsi[1], cpu)? SCSI1REQ_MASK : 0) |
		    (d->enet_irq? ENETREQ_MASK : 0);
	    }
	}

	switch (addr & 0xfff80000) {
	case MPSR_ADDR:
		return b->mpsr | (b->timer_asserted[0]? MPSR_T0 : 0) |
		    (b->timer_asserted[1]? MPSR_T1 : 0);
	case LED_ADDR:
		return b->led << 16;
	case TIM0_ACK_ADDR:
		pit_ack(b, 0);
		return 0;
	case TIM1_ACK_ADDR:
		pit_ack(b, 1);
		return 0;
	case PIT_ADDR:
		return pit_read(cpu, b, (addr >> 2) & 3) << 24;
	}

	return ip15_unknown_read(cpu, d, addr);
}


static void ip15_write(struct cpu *cpu, struct ip15_data *d, uint32_t addr,
	uint32_t word, uint32_t mask)
{
	struct ip15_board *b = ip15_board(d, cpu);
	uint32_t base = addr & 0xffe00000;

	if (base == DUART0_ADDR || base == DUART1_ADDR) {
		int n = base == DUART0_ADDR? 0 : 1;
		if (mask & 0xff000000)
			dev_scn2681_write(b->duart[n], (addr >> 4) & 15,
			    word >> 24);
		return;
	}

	if ((addr & 0xffffff00) == SBCC_ADDR) {
		uint32_t *r = &b->sbcc[(addr & 0xff) / 4];
		if ((addr & 0xff) == SBCC_INTXMIT) {
			sbcc_xmit(cpu, b, (*r & ~mask) | (word & mask));
			return;
		}
		*r = (*r & ~mask) | (word & mask);
		sbcc_update(b);
		return;
	}

	if (is_io2(d)) {
		if (addr == INTMASK_ADDR || addr == SETMASK_ADDR)
			mask &= IO2_LEVELS_MASK;
		if (io2_write(cpu, d, addr, word, mask))
			return;
	}

	if (addr >= LOGRAM_ADDR && addr < LOGRAM_ADDR + LOGRAM_SIZE * 8) {
		if (!(addr & 4) && (mask & 0xff000000))
			d->logram[(addr - LOGRAM_ADDR) / 8] = word >> 24;
		return;
	}

	if (addr >= NVRAM_ADDR && addr < NVRAM_ADDR + NVRAM_SIZE * 8) {
		if (!(addr & 4) && (mask & 0xff000000))
			nvram_write(d, (addr - NVRAM_ADDR) / 8, word >> 24);
		return;
	}

	if ((addr >= LOCK_ADDR && addr < LOCK_ADDR + LOCK_LENGTH) ||
	    (addr >= LOCK_DIAGADDR && addr < LOCK_DIAGADDR + LOCK_LENGTH)) {
		uint32_t i = (addr & (LOCK_LENGTH - 1)) / 4;
		if (word & mask & LOCK_TAKEN)
			d->locks[i / 8] |= 1 << (i % 8);
		else if (mask & LOCK_TAKEN) {
			d->locks[i / 8] &= ~(1 << (i % 8));
			lock_owner(d, i, NULL);
			lock_freed(d, cpu, i);
		}
		return;
	}

	if (addr >= IP7STAG_ADDR && addr < IP7STAG_ADDR + IP7STAG_WORDS * 4) {
		uint32_t *r = &b->stag[(addr - IP7STAG_ADDR) / 4];
		*r = (*r & ~mask) | (word & mask);
		return;
	}
	if (addr >= IP7SDATA_ADDR && addr < IP7STAG_ADDR)
		return;

	if (addr >= ENET_MEM_ADDR && addr < ENET_MEM_ADDR + ENET_MEM_SIZE * 4) {
		uint8_t *p = d->enet_mem + (addr - ENET_MEM_ADDR) / 4;
		if (addr & 4)
			return;
		if (mask & 0xff000000)
			p[0] = word >> 24;
		if (mask & 0x00ff0000)
			p[1] = word >> 16;
		return;
	}

	/*  Writes to the status clear a bus error; there are none.  */
	if (addr >= ENETPROM_ADDR && addr < ENETPROM_ADDR + ENETPROM_LENGTH)
		return;

	switch (addr) {
	case LANCE_RDP_ADDR:
	case LANCE_RAP_ADDR:
		if (mask & 0xffff)
			dev_le_reg_access(cpu, d->enet,
			    addr == LANCE_RAP_ADDR, MEM_WRITE, word & 0xffff);
		return;
	case MODE_ADDR:
		mode_write(cpu, d, word, mask);
		return;
	case SCSI0A_ADDR:
	case SCSI1A_ADDR:
		if (mask & 0xff)
			dev_wd33c93_addr_w(d->scsi[addr == SCSI1A_ADDR].wd,
			    word);
		return;
	case SCSI0D_ADDR:
	case SCSI1D_ADDR:
		if (mask & 0xff) {
			struct ip15_scsi *sc = &d->scsi[addr == SCSI1D_ADDR];
			if (dev_wd33c93_reg_selected(sc->wd) == WD_REG_COMMAND)
				sc->user = cpu;
			dev_wd33c93_reg_w(cpu, sc->wd, word);
		}
		return;
	case SCSI0CNTR_ADDR:
	case SCSI1CNTR_ADDR: {
		struct ip15_scsi *sc = &d->scsi[addr == SCSI1CNTR_ADDR];
		sc->cntr = (sc->cntr & ~mask) | (word & mask);
		sc->offset = sc->cntr & 0xfff;
		sc->buserr = 0;
		return;
	}
	case A24MAPW_ADDR:
		d->map[(word >> 16) % N_MAP] = word;
		return;
	case INTMASK_ADDR:
		d->io_mask &= ~(word & mask);
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "IO mask 0x%08x (cleared 0x%08x)", d->io_mask, word & mask);
		return;
	case SETMASK_ADDR:
		d->io_mask |= word & mask;
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "IO mask 0x%08x (set 0x%08x)", d->io_mask, word & mask);
		io_update(d);
		return;
	case A24MAPR_ADDR:
		d->map_index = (word >> 16) % N_MAP;
		return;
	}

	switch (addr & 0xfff80000) {
	case LED_ADDR:
		if (mask & 0x00ff0000) {
			uint8_t led = word >> 16;
			if (led != b->led)
				debugmsg_cpu(cpu, d->subsys, "",
				    VERBOSITY_INFO, "CPU %i: LED 0x%02x",
				    b->nr, (~led) & 0xff);
			b->led = led;
		}
		return;
	case TIM0_ACK_ADDR:
		pit_ack(b, 0);
		return;
	case TIM1_ACK_ADDR:
		pit_ack(b, 1);
		return;
	case PIT_ADDR:
		if (mask & 0xff000000)
			pit_write(cpu, b, (addr >> 2) & 3, word >> 24);
		return;
	}

	ip15_unknown_write(cpu, d, addr, word, mask);
}


DEVICE_ACCESS(sgi_ip15)
{
	struct ip15_data *d = (struct ip15_data *) extra;
	uint32_t addr = relative_addr;
	int first = addr & 3;
	uint32_t mask = 0, word = 0;
	size_t i;

	if (first + len > 4) {
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_ERROR,
		    "unaligned access to 0x%08x, len %i", addr, (int) len);
		return 0;
	}

	if (addr >= IP15_VME16_BASE && addr < IP15_VME16_BASE +
	    IP15_VME16_LENGTH) {
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "%s nothing at VME A16 0x%04x", writeflag == MEM_WRITE?
		    "write to" : "read of", (int) (addr & 0xffff));
		return writeflag == MEM_WRITE;
	}

	for (i = 0; i < len; i++)
		mask |= 0xff000000U >> ((first + i) * 8);

	if (writeflag == MEM_WRITE) {
		for (i = 0; i < len; i++)
			word |= data[i] << ((3 - first - i) * 8);
		ip15_write(cpu, d, addr & ~3, word, mask);
	} else {
		word = ip15_read(cpu, d, addr & ~3, mask);
		for (i = 0; i < len; i++)
			data[i] = word >> ((3 - first - i) * 8);
	}

	return 1;
}


DEVICE_ACCESS(sgi_ip15_cpu)
{
	/*  The board's own registers take about a microsecond:  */
	if (relative_addr + IP15_CPU_BASE >= MPSR_ADDR)
		ip15_board((struct ip15_data *) extra, cpu)->pit_io_time +=
		    PIT_REG_ACCESS_TIME;

	return dev_sgi_ip15_access(cpu, mem, relative_addr + IP15_CPU_BASE,
	    data, len, writeflag, extra);
}


DEVICE_ACCESS(sgi_ip15_io)
{
	return dev_sgi_ip15_access(cpu, mem, relative_addr + IP15_IO_BASE,
	    data, len, writeflag, extra);
}


/*  The VME bus has no boards: bus errors.  */
DEVICE_ACCESS(sgi_ip15_buserr)
{
	struct ip15_data *d = (struct ip15_data *) extra;

	debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
	    "%s nothing on the VME bus", writeflag == MEM_WRITE?
	    "write to" : "read of");
	return writeflag == MEM_WRITE;
}


/*  No graphics board, and no IO board in slot E:  */
DEVICE_ACCESS(sgi_ip15_empty)
{
	if (writeflag == MEM_READ)
		memset(data, 0xff, len);
	return 1;
}

/*
 *  A store here arms the GT's vertex DMA (dev_sgi_gm.c, dev_sgi_gm_gtdma).
 */
DEVICE_ACCESS(sgi_ip15_gtdma)
{
	struct ip15_data *d = (struct ip15_data *) extra;

	if (writeflag == MEM_WRITE && d->vgx != NULL)
		dev_sgi_vgx_dma(cpu, d->vgx);
	else if (writeflag == MEM_WRITE)
		dev_sgi_gm_gtdma(cpu, d->gm);
	else
		memset(data, 0, len);
	return 1;
}

/*
 *  The graphics (dev_sgi_gm.c): the GM's registers at 0x17000000.  The
 *  rest of the area reads all ones, as without graphics.
 */
DEVICE_ACCESS(sgi_ip15_gfx)
{
	struct ip15_data *d = (struct ip15_data *) extra;
	uint32_t v = 0;
	size_t i;

	if (relative_addr >= IP15_GM_LENGTH)
		return dev_sgi_ip15_empty_access(cpu, mem, relative_addr,
		    data, len, writeflag, extra);

	if (dev_sgi_gm_dram(d->gm, relative_addr, data, len, writeflag))
		return 1;

	if (writeflag == MEM_WRITE) {
		for (i = 0; i < len; i++)
			v = (v << 8) | data[i];
		v <<= 8 * (4 - len - (relative_addr & 3));
		dev_sgi_gm_access(cpu, d->gm, relative_addr & ~3, v,
		    MEM_WRITE);
		return 1;
	}

	v = dev_sgi_gm_access(cpu, d->gm, relative_addr & ~3, 0, MEM_READ);
	for (i = 0; i < len; i++)
		data[i] = v >> (8 * (3 - ((relative_addr + i) & 3)));
	return 1;
}

/*  An interrupt from the GM, over the sync bus, to the first CPU.  */
static void ip15_gm_intr(void *extra, int status)
{
	struct ip15_data *d = (struct ip15_data *) extra;
	struct ip15_board *b = &d->board[0];

	b->sbcc[SBCC_STATUS / 4 + SBCC_ID_GM] = status;
	b->sbcc[SBCC_IDINTPENDING / 4] |= sbcc_idbit(SBCC_ID_GM);
	sbcc_update(b);
}


/*  A CPU board's timer, at a tick:  */
static void ip15_board_tick(struct ip15_board *d)
{
	struct cpu *cpu = d->cpu;
	double host_time;
	int nr;

	/*
	 *  The timer's time catches up with the host's.  A long time since
	 *  the last tick is one in which the emulator did not run: the guest
	 *  does not see it.  In the PROM, and while the CPU times its own
	 *  code, the instructions since the last tick take their time on the
	 *  real CPU, if that is longer, and the host's time then goes on
	 *  from the timer's.  Otherwise they take no time at a tick (as in
	 *  dev_sgi_ip6.c), so that the guest's clock keeps the host's time,
	 *  and a timer that accesses got ahead waits for the host.
	 */
	host_time = pit_host_time(d);
	if (pit_timed(cpu)) {
		pit_run(cpu, d);
		d->pit_timed = 1;
	} else {
		if (d->pit_timed && d->pit_now > host_time) {
			pit_set_epoch(d, host_time, d->pit_now);
			host_time = d->pit_now;
		}
		d->pit_timed = 0;
		d->pit_instrs = pit_instrs(cpu);
		d->pit_now += d->pit_io_time;
		d->pit_io_time = 0.0;
	}
	if (host_time > d->pit_now + PIT_MAX_CATCH_UP) {
		double skip = host_time - d->pit_now - PIT_MAX_CATCH_UP;

		pit_set_epoch(d, host_time, host_time - skip);
		host_time -= skip;
	}
	if (host_time > d->pit_now)
		d->pit_now = host_time;

	pit_catch_up(d);

	for (nr = 0; nr < 2; nr++)
		if (d->pit[nr].pending > 0 && !d->timer_asserted[nr]) {
			d->pit[nr].pending --;
			d->timer_asserted[nr] = 1;
			board_lines(d);
		}
}


DEVICE_TICK(sgi_ip15)
{
	struct ip15_data *d = (struct ip15_data *) extra;
	int i;

	for (i = 0; i < d->nboards; i++)
		ip15_board_tick(&d->board[i]);
	scsi_tick(d);

	if (d->gm != NULL)
		dev_sgi_gm_tick(d->gm);
	if (d->vgx != NULL)
		dev_sgi_vgx_tick(d->vgx);

	if (d->nvram_dirty)
		nvram_save(d);
}


/*
 *  dev_sgi_ip15_init():
 *
 *  cpu_path is the path of the first CPU's interrupts ("machine[0].cpu[0]"),
 *  which has the IO board's devices.  Each of the machine's CPUs (up to 8)
 *  has a board.  Returns the console handle of the first serial port.
 */
int dev_sgi_ip15_init(struct machine *machine, struct memory *mem,
	const char *cpu_path)
{
	struct ip15_data *d;
	char tmpstr[300];
	uint64_t direct;
	int i;

	CHECK_ALLOCATION(d = (struct ip15_data *) malloc(sizeof(*d)));
	memset(d, 0, sizeof(*d));
	d->machine = machine;
	d->subsys = debugmsg_register_subsystem("sgi_ip15");

	d->nboards = machine->ncpus;
	if (d->nboards > IP15_MAX_CPUS)
		d->nboards = IP15_MAX_CPUS;

	/*  The CPU boards: IP7s, with FPUs, in slots (sync bus IDs) 0 to
	    n-1.  The first one is the CPU that boots.  */
	for (i = 0; i < d->nboards; i++) {
		struct ip15_board *b = &d->board[i];
		char path[200];
		int k;

		b->d = d;
		b->nr = i;
		b->cpu = machine->cpus[i];
		b->mpsr = MPSR_IP7BRD | IP7MPSR_BEI | i;
		if (getenv("GXEMUL_IP15_MPSR") != NULL)
			b->mpsr = strtoul(getenv("GXEMUL_IP15_MPSR"), NULL,
			    0) | i;

		snprintf(path, sizeof(path), "%s.cpu[%i]", machine->path, i);

		for (k = 2; k < 8; k++) {
			snprintf(tmpstr, sizeof(tmpstr), "%s.%i", path, k);
			INTERRUPT_CONNECT(tmpstr, b->irq_line[k]);
		}
		gettimeofday(&b->pit_epoch, NULL);

		CHECK_ALLOCATION(b->stag = (uint32_t *) calloc(IP7STAG_WORDS,
		    4));

		/*  DUART 0 has the keyboard and the mouse, DUART 1 the
		    console (serial port 1) and serial port 2.  The other
		    CPUs' DUARTs have nothing connected:  */
		for (k = 1; k >= 0; k--) {
			struct interrupt templ;
			int serial = i == 0 && k == 1;

			snprintf(tmpstr, sizeof(tmpstr), "%s.ip15.duart%i",
			    path, k);
			memset(&templ, 0, sizeof(templ));
			templ.line = 1 << k;
			templ.name = tmpstr;
			templ.extra = b;
			templ.interrupt_assert = ip15_duart_assert;
			templ.interrupt_deassert = ip15_duart_deassert;
			interrupt_handler_register(&templ);
			b->duart[k] = dev_scn2681_init(machine, tmpstr,
			    serial? "serial port 1" : NULL, serial,
			    serial? "serial port 2" : NULL, 0);
		}
	}

	CHECK_ALLOCATION(d->locks = (uint8_t *) calloc(LOCK_LENGTH / 32, 1));
	CHECK_ALLOCATION(d->lock_cpu = (struct cpu **) calloc(LOCK_LENGTH / 4,
	    sizeof(struct cpu *)));
	CHECK_ALLOCATION(d->lock_freer = (struct lock_freer *) calloc(
	    LOCK_LENGTH / 4, sizeof(struct lock_freer)));

	d->io_id = machine->sgi_io_board != 0? machine->sgi_io_board :
	    IO3_REV1_ID;
	if (is_io2(d))
		CHECK_ALLOCATION(d->io2_enet_mem = (uint8_t *) calloc(1,
		    IO2_ENET_MEM_SIZE));

	/*  The IO board's monitor (see mkioprom.py in the IP15 notes):  */
	if (machine->tc_rom_filename[0] != NULL) {
		FILE *f = fopen(machine->tc_rom_filename[0], "rb");
		size_t n = 0;
		if (f == NULL) {
			fprintf(stderr, "IO board PROM image %s: %s\n",
			    machine->tc_rom_filename[0], strerror(errno));
			exit(1);
		}
		CHECK_ALLOCATION(d->ioprom = (uint8_t *) calloc(1,
		    4 * IO3_BANK_SIZE));
		n = fread(d->ioprom, 1, 4 * IO3_BANK_SIZE, f);
		fclose(f);
		debugmsg(d->subsys, "", VERBOSITY_INFO,
		    "IO board PROMs: %s (%i bytes)", machine->tc_rom_filename[0],
		    (int) n);
	}

	d->nvram_file = machine->nvram_filename;
	nvram_load(d);

	d->switches = DEFAULT_SWITCHES;
	if (getenv("GXEMUL_IP15_SWITCHES") != NULL)
		d->switches = strtoul(getenv("GXEMUL_IP15_SWITCHES"), NULL, 0);

	d->duart[0] = d->board[0].duart[0];
	d->duart[1] = d->board[0].duart[1];
	dev_scn2681_set_paced(d->duart[1], 1);

	/*  The CPU board sees the first 32 MB of memory at 0x10000000:  */
	direct = (uint64_t) machine->physical_ram_in_mb << 20;
	if (direct > 32 << 20)
		direct = 32 << 20;
	dev_ram_init(machine, IP15_DIRECT_MEM, direct, DEV_RAM_MIRROR, 0, NULL);

	/*  All of memory is also at 0xf0000000, where the PROM sizes it
	    (8 MB at a time, through TLB entries at 0xc0000000):  */
	dev_ram_init(machine, IP15_HIGH_MEM,
	    (uint64_t) machine->physical_ram_in_mb << 20, DEV_RAM_MIRROR, 0,
	    NULL);

	memory_device_register(mem, "sgi_ip15_cpu", IP15_CPU_BASE,
	    IP15_CPU_LENGTH, dev_sgi_ip15_cpu_access, d, DM_DEFAULT, NULL);
	memory_device_register(mem, "sgi_ip15_io", IP15_IO_BASE,
	    IP15_IO_LENGTH, dev_sgi_ip15_io_access, d, DM_DEFAULT, NULL);
	memory_device_register(mem, "sgi_ip15_vme", IP15_VME24_BASE,
	    IP15_VME24_LENGTH, dev_sgi_ip15_buserr_access, d, DM_DEFAULT,
	    NULL);
	/*  With a display, the machine has GT graphics (or a VGX, if the
	    configuration's "graphics" asks for it), and a keyboard and a
	    mouse on DUART 0:  */
	if (machine->display_md.in_use && machine->sgi_vgx) {
		d->vgx = dev_sgi_vgx_init(machine, mem, IP15_GFX_BASE,
		    IP15_GFX_LENGTH, ip15_gm_intr, d);
		d->kbd = dev_sgi_kbd_init(machine, d->duart[0]);
	} else if (machine->display_md.in_use) {
		d->gm = dev_sgi_gm_init(machine, mem, ip15_gm_intr, d);
		d->kbd = dev_sgi_kbd_init(machine, d->duart[0]);
		memory_device_register(mem, "sgi_ip15_gfx", IP15_GFX_BASE,
		    IP15_GFX_LENGTH, dev_sgi_ip15_gfx_access, d, DM_DEFAULT,
		    NULL);
	} else
		memory_device_register(mem, "sgi_ip15_gfx", IP15_GFX_BASE,
		    IP15_GFX_LENGTH, dev_sgi_ip15_empty_access, d, DM_DEFAULT,
		    NULL);
	if (d->gm != NULL || d->vgx != NULL)
		memory_device_register(mem, "sgi_ip15_gtdma", IP15_GTDMA_BASE,
		    IP15_GTDMA_LENGTH, dev_sgi_ip15_gtdma_access, d,
		    DM_DEFAULT, NULL);
	memory_device_register(mem, "sgi_ip15_vme32", IP15_VME32_BASE,
	    IP15_VME32_LENGTH, dev_sgi_ip15_buserr_access, d, DM_DEFAULT,
	    NULL);

	/*  The SCSI controllers; the second one's disks are IDs 8 to 15 (the
	    IO2 has no second one: nothing reaches it):  */
	for (i = 0; i < 2; i++) {
		struct interrupt templ;
		struct ip15_scsi *sc = &d->scsi[i];

		sc->d = d;
		sc->nr = i;
		snprintf(tmpstr, sizeof(tmpstr), "%s.ip15.scsi%i", cpu_path, i);
		memset(&templ, 0, sizeof(templ));
		templ.line = i;
		templ.name = tmpstr;
		templ.extra = sc;
		templ.interrupt_assert = ip15_scsi_assert;
		templ.interrupt_deassert = ip15_scsi_deassert;
		interrupt_handler_register(&templ);
		sc->wd = dev_wd33c93_init(machine, tmpstr, 1, ip15_scsi_dma, sc);
		dev_wd33c93_set_id_base(sc->wd, i * 8);
	}

	/*  The Ethernet:  */
	{
		struct interrupt templ;
		snprintf(tmpstr, sizeof(tmpstr), "%s.ip15.enet", cpu_path);
		memset(&templ, 0, sizeof(templ));
		templ.line = 0;
		templ.name = tmpstr;
		templ.extra = d;
		templ.interrupt_assert = ip15_enet_assert;
		templ.interrupt_deassert = ip15_enet_deassert;
		interrupt_handler_register(&templ);
		d->enet = dev_le_mem_init(machine, tmpstr, ip15_enet_mem, d);
	}

	machine_add_tickfunction(machine, dev_sgi_ip15_tick, d,
	    IP15_TICK_SHIFT);

	/*  The main console is the display's keyboard, or the first serial
	    port:  */
	if (d->kbd != NULL)
		return dev_sgi_kbd_console_handle(d->kbd);

	return dev_scn2681_console_handle(d->duart[1], 0);
}
