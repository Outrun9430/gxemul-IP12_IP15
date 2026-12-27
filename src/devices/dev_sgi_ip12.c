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
 *  COMMENT: SGI IP12 CPU board (Personal IRIS 4D/30 and 4D/35, Indigo R3000)
 *
 *  The board's local I/O:
 *
 *	1fa00000  PIC1: CPU configuration, system mode, system ID
 *	1fa10000  PIC1: memory configuration, refresh timer, parity errors
 *	1fa20000  PIC1: GIO bus slots, arbiter
 *	1fa90000  PIC1: VME read-modify-write
 *	1faa0000  PIC1: graphics DMA
 *	1fb80000  HPC1: SCSI DMA, Ethernet, parallel port
 *	1fb80120  WD33C93 SCSI (address 0x122, data 0x126)
 *	1fb801bf  CPU auxiliary control: the EEPROM's lines, the LED
 *	1fb801c0  INT2: local interrupts, VME interrupts, timer
 *	1fb80d00  four Z8530 DUARTs (one byte in each word)
 *	1fb80e00  DP8573 clock (the last byte of each word)
 *	1fbd0000  board revision
 *
 *  Interrupts: the FPU is CPU interrupt 0, local I/O 0 interrupt 1, local
 *  I/O 1 interrupt 2, timer 0 (the scheduling clock) interrupt 3, timer 1
 *  (the profiling clock) interrupt 4.  The local interrupt status bits are
 *  active high.
 *
 *  The 8254's counter 2 divides 1 MHz, and its output clocks counters 0
 *  and 1.  The configuration is in a serial EEPROM, used as a 93C56 (8
 *  address bits, 128 words of 16 bits), on the bits of the CPU auxiliary
 *  control register; the Ethernet address is at byte 122.
 *
 *  This is written from SGI's sys/IP12.h, and dev_sgi_ip6.c.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>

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
#include "net.h"
#include "dsp56k.h"
#include "audio_out.h"
#include "audio_in.h"


#define	IP12_IO_BASE		0x1fa00000ULL
#define	IP12_IO_LENGTH		0x00200000

#define	IP12_VME_BASE		0x10000000ULL
#define	IP12_VME_LENGTH		0x0f000000
#define	IP12_GFX_BASE		0x1f000000ULL
#define	IP12_GFX_LENGTH		0x00800000
#define	IP12_GIO_BASE		0x1f800000ULL	/*  more HPCs: none  */
#define	IP12_GIO_LENGTH		0x00200000

#define	IP12_TICK_SHIFT		14

/*  CPU configuration register:  */
#define	CONFIG_GRRESET		0x8000	/*  0 holds the graphics in reset  */
#define	CONFIG_GDE		0x0010
#define	CONFIG_BADPAR		0x2000
#define	CONFIG_ENPAR		0x0400
#define	CONFIG_INIT		0x0200

/*  System ID register:  */
#define	SID_FPPRES		0x01
#define	SID_GDMAERR		0x04
#define	SID_GDMARDY		0x08
#define	SID_VMERMW		0x20
#define	SID_REV_SHIFT		6

#define	PAR_CPU			0x04
#define	PAR_B0			0x80

/*  CPU auxiliary control:  */
#define	AUX_SER_TO_CPU		0x10
#define	AUX_CPU_TO_SER		0x08
#define	AUX_SERCLK		0x04
#define	AUX_CONSOLE_CS		0x02
#define	AUX_NVRAM_PRE		0x01

/*  Local interrupts: bits 0-7 local I/O 0, bits 8-15 local I/O 1.  */
#define	LIO_FIFO		0
#define	LIO_CENTR		1
#define	LIO_SCSI		2
#define	LIO_ENET		3
#define	LIO_GDMA		4
#define	LIO_DUART		5
#define	LIO_GE			6
#define	LIO_VME0		7
#define	LIO_GR1MODE		(8 + 1)
#define	LIO_VME1		(8 + 3)
#define	LIO_DSP			(8 + 4)
#define	LIO_AC			(8 + 5)
#define	LIO_VIDEO		(8 + 6)
#define	LIO_VR			(8 + 7)
#define	N_LIO			16

/*  VME interrupt status: bit 0 is the vertical retrace's status.  */
#define	VME_ISR_VRSTAT		0x01

/*  HPC1 SCSI control:  */
#define	SCSI_RESET		0x01
#define	SCSI_FLUSH		0x02
#define	SCSI_TO_MEM		0x10
#define	SCSI_STARTDMA		0x80

/*  HPC1 Ethernet registers (offsets from the HPC), and the SEEQ 8003:  */
#define	ENETX_NDBP		0x10
#define	ENETX_BC		0x14
#define	ENETX_CBP		0x20
#define	ENETX_CFXBP		0x24
#define	ENETX_PFXBP		0x28
#define	ENETX_CTL		0x34
#define	ENETX_CTL_ACTIVE	0x00400000	/*  status: bits 16-23  */
#define	ENETR_CTL		0x38
#define	ENETR_CTL_ACTIVE	0x00004000
#define	ENET_RESET		0x3c
#define	ENET_RESET_CH		0x01
#define	ENET_RESET_INT		0x02	/*  read: pending; write 1: clear  */
#define	ENET_RESET_LOOPBK	0x04
#define	ENET_RESET_RBO		0x08	/*  receive buffer overflow  */
#define	ENETR_BC		0x48
#define	ENETR_NDBP		0x50
#define	ENETR_CBP		0x54
#define	ENET_SEEQ		0x100	/*  8 registers, one per word  */

#define	HDD_EOX			0x80000000	/*  word 1: end of chain  */
#define	HDD_EOP			0x80000000	/*  word 0: end of packet  */
#define	HDD_OWN			0x40000000
#define	HDD_INTR		0x00008000
#define	HDD_BC			0x00001fff

#define	SEEQ_RXCMD		6
#define	SEEQ_TXCMD		7
#define	RXCMD_IE_GOOD		0x20
#define	RXCMD_IE_END		0x10
#define	RXCMD_REC_MASK		0xc0
#define	RXCMD_REC_ALL		0x40
#define	RXCMD_REC_MULTI		0xc0
#define	RXSTAT_OFLOW		0x01
#define	RXSTAT_END		0x10
#define	RXSTAT_GOOD		0x20
#define	RXSTAT_OLDNEW		0x80
#define	TXCMD_IE_GOOD		0x08
#define	TXSTAT_GOOD		0x08
#define	TXSTAT_OLDNEW		0x80

#define	ENET_MAX_FRAME		1536

#define	EEPROM_WORDS		128
#define	EEPROM_ABITS		8
#define	PIT_CLOCK		1000000.0

#define	N_DUARTS		4

struct eeprom {
	uint16_t	word[EEPROM_WORDS];
	int		cs, clk, di, dout, pre;
	int		started;
	int		nbits;
	uint32_t	shift;
	int		op, addr;
	int		data_bits;
	int		write_enabled;
	int		dirty;
};

struct pit_counter {
	int		mode;
	int		rw;
	int		write_msb, read_msb;
	uint16_t	reload;
	uint16_t	latch;
	int		latched;
	double		start;
	int		frozen;
	uint16_t	frozen_count;
	uint64_t	periods_seen;
	int		pending;
	int		expired;
};

struct zs_channel {
	uint8_t		wr[16];
	uint8_t		wr7p;		/*  the Z85C30's WR7'  */
	int		ptr;
	int		console_handle;
	int		tx_pending;	/*  transmit buffer empty interrupt  */
	int		tx_busy;	/*  a byte is being sent  */
	int		ext_pending;

	/*  Bytes from a device on the line (the keyboard or mouse):  */
	uint8_t		rx_fifo[3];
	int		rx_len;
};

struct zs_chip {
	struct zs_channel ch[2];	/*  0 = channel B, 1 = channel A  */
};

struct ip12_data {
	struct machine	*machine;
	int		subsys;

	struct interrupt irq_lio[2];
	struct interrupt irq_timer[2];
	int		timer_asserted[2];
	int		lio_asserted[2];

	uint16_t	cpu_config;
	uint8_t		sys_mode;
	uint16_t	sysid;
	uint32_t	memcfg[2];
	uint8_t		parerr;
	uint32_t	cpu_par_addr, dma_par_addr;
	uint32_t	gio_reg[4];
	uint32_t	tw_reg[4];
	uint32_t	gdma_reg[6];	/*  DABR, and the current descriptor  */
	int		gdma_active;
	uint32_t	gdma_left;	/*  bytes left of the current line  */
	int		gdma_lines;	/*  lines left of the descriptor  */
	uint32_t	gdma_line;	/*  where the current line started  */

	uint16_t	lio_isr;	/*  active high  */
	uint16_t	lio_imr;
	uint8_t		vme_isr, vme_imr[2];
	uint8_t		port_config;
	uint8_t		aux;

	/*  HPC1 SCSI DMA:  */
	uint32_t	scsi_bc, scsi_cbp, scsi_nbdp, scsi_ctrl;
	int		scsi_eox;
	int		scsi_reset;	/*  the chip's reset line  */

	/*  HPC1 Ethernet, with its SEEQ 8003:  */
	struct nic_data	nic;
	uint32_t	ex_ndbp, ex_cbp, ex_cfxbp, ex_pfxbp, ex_ctl;
	uint32_t	er_ndbp, er_cbp, er_ctl;
	uint32_t	enet_reset;
	uint8_t		seeq_rxcmd, seeq_txcmd, seeq_rxstat, seeq_txstat;
	unsigned char	*rx_packet;
	int		rx_packet_len;

	/*  HPC1 other registers (parallel port, DSP), kept:  */
	uint32_t	hpc_reg[0x200 / 4];
	uint32_t	dsp_ram[0x8000];	/*  24 bits each  */

	/*
	 *  The audio DSP (a 56001 at 20 MHz, 10 MIPS) and its side of the
	 *  HPC1.  The DSP and the CPU share the 32K SRAM (dsp_ram) and the
	 *  HPC1's DMA engine; HANDTX/HANDRX and the two interrupt status
	 *  registers are how they signal each other.
	 */
	uint8_t		dsp_cintstat, dsp_cintmask, dsp_miscsr;
	uint16_t	dsp_handtx, dsp_handrx;
	struct dsp56k	dsp;
	struct cpu	*dsp_cpu;	/*  for DMA, set by the tick  */
	int		dsp_running;
	double		dsp_t0;		/*  pit_now at cycle 0  */
	uint32_t	dsp_intstat, dsp_intmask;	/*  the DSP's view  */
	int64_t		dsp_dma_done;	/*  cycle, or -1  */
	int		dsp_dma_from_host;
	uint32_t	dsp_mdac[2];	/*  output gains: [0] right, [1] left  */
	int		dsp_debug;
	uint32_t	dsp_hw_n, dsp_hw_lo, dsp_hw_hi;
	uint32_t	dsp_dma_last[8];

	/*  The audio interface chip on port B, and the SSI clock:  */
	uint8_t		achip[32];
	uint32_t	achip_last_pbd;
	int		audio_rate;
	int64_t		ssi_next;	/*  cycle of the next SSI word  */
	double		ssi_frac;
	int		ssi_slot;	/*  0 = left, 1 = right  */
	int16_t		ssi_left;
	int16_t		audio_buf[2048 * 2];
	int		audio_n;
	struct audio_out *audio;

	/*  Input: the SSI receives on its own clock (asynchronous mode).  */
	int		audio_in_rate;
	int		aes_rate;	/*  the emulated AES source's rate  */
	int64_t		rx_next;	/*  cycle of the next received word  */
	double		rx_frac;
	int		rx_slot;	/*  0 = left, 1 = right  */
	int16_t		in_buf[256 * 2];
	int		in_n, in_i;
	int32_t		in_gain[64];	/*  attenuation steps, 1.0 = 65536  */
	struct audio_in	*audio_in;

	struct eeprom	eeprom;
	const char	*nvram_file;

	struct pit_counter pit[3];
	struct timeval	pit_epoch;
	double		pit_now;
	uint64_t	pit_instrs;
	int		pit_hold;	/*  ticks without catching up  */

	struct zs_chip	zs[N_DUARTS];
	int		zs_asserted;

	struct dp8573_data *rtc;
	struct wd33c93_data *scsi;
	struct sgi_gr1_data *gr1;
	struct sgi_kbd_data *kbd;	/*  on DUART 0, with the display  */

	int		reset_pending;

	uint8_t		*parity_bad;
	uint32_t	parity_ram;
	int		parity_n_bad;
	int		parity_active;
};


/*****************************************************************************/
/*  Interrupts  */


static void ip12_lio_update(struct ip12_data *d)
{
	int i;

	for (i = 0; i < 2; i++) {
		int pending = ((d->lio_isr & d->lio_imr) >> (i * 8)) & 0xff;
		int assert = pending != 0;

		if (assert && !d->lio_asserted[i]) {
			debugmsg(d->subsys, "", VERBOSITY_DEBUG, "local "
			    "interrupt %i: status 0x%04x, mask 0x%04x", i,
			    d->lio_isr, d->lio_imr);
			INTERRUPT_ASSERT(d->irq_lio[i]);
		}
		else if (!assert && d->lio_asserted[i])
			INTERRUPT_DEASSERT(d->irq_lio[i]);
		d->lio_asserted[i] = assert;
	}
}

static void ip12_lio_assert(struct interrupt *interrupt)
{
	struct ip12_data *d = (struct ip12_data *) interrupt->extra;
	d->lio_isr |= interrupt->line;
	ip12_lio_update(d);
}

static void ip12_lio_deassert(struct interrupt *interrupt)
{
	struct ip12_data *d = (struct ip12_data *) interrupt->extra;
	d->lio_isr &= ~interrupt->line;
	ip12_lio_update(d);
}

static void ip12_lio_set(struct ip12_data *d, int nr, int level)
{
	if (level)
		d->lio_isr |= 1 << nr;
	else
		d->lio_isr &= ~(1 << nr);
	ip12_lio_update(d);
}


static void ip12_dsp_update(struct ip12_data *d)
{
	ip12_lio_set(d, LIO_DSP, (d->dsp_cintstat & d->dsp_cintmask & 7) != 0);
	dsp56k_set_irqa(&d->dsp, (d->dsp_intstat & d->dsp_intmask) != 0 ||
	    (d->dsp_miscsr & 0x02));
}


/*****************************************************************************/
/*  Memory parity (as in dev_sgi_ip6.c)  */


DEVICE_ACCESS(sgi_ip12_parity)
{
	struct ip12_data *d = (struct ip12_data *) extra;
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

			if (d->cpu_config & CONFIG_BADPAR) {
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

	if (!(d->cpu_config & CONFIG_ENPAR))
		return 1;

	for (i = 0; i < len; i++) {
		uint32_t a = relative_addr + i;

		if (d->parity_bad[a >> 3] & (1 << (a & 7))) {
			d->parerr |= (PAR_B0 >> (a & 3)) | PAR_CPU;
			err = 1;
		}
	}

	if (err) {
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "parity error at 0x%08x, parerr 0x%02x",
		    (int) relative_addr, d->parerr);
		d->cpu_par_addr = relative_addr;
		return 0;
	}

	return 1;
}

static void ip12_parity_update(struct cpu *cpu, struct ip12_data *d)
{
	struct memory *mem = cpu->mem;
	int active = (d->cpu_config & CONFIG_BADPAR) || d->parity_n_bad > 0;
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

		memory_device_register(mem, "sgi_ip12_parity", 0,
		    d->parity_ram, dev_sgi_ip12_parity_access, d,
		    DM_DEFAULT, NULL);
		cpu->invalidate_translation_caches(cpu, 0, INVALIDATE_ALL);
		return;
	}

	for (i = 0; i < mem->n_mmapped_devices; i++)
		if (mem->devices[i].f == dev_sgi_ip12_parity_access) {
			memory_device_remove(mem, i);
			break;
		}
}

static void ip12_dma_rw(struct ip12_data *d, struct cpu *cpu, uint32_t paddr,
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

static uint32_t ip12_dma_word(struct ip12_data *d, struct cpu *cpu,
	uint32_t paddr)
{
	unsigned char buf[4];
	ip12_dma_rw(d, cpu, paddr, buf, 4, 0);
	return (buf[0] << 24) | (buf[1] << 16) | (buf[2] << 8) | buf[3];
}

static void ip12_dma_set_word(struct ip12_data *d, struct cpu *cpu,
	uint32_t paddr, uint32_t w)
{
	unsigned char buf[4];
	buf[0] = w >> 24; buf[1] = w >> 16; buf[2] = w >> 8; buf[3] = w;
	ip12_dma_rw(d, cpu, paddr, buf, 4, 1);
}


/*****************************************************************************/
/*  HPC1 audio DSP  */


/*
 *  How the DSP's address spaces land in the 32K SRAM: Y addresses
 *  directly, P and X addresses with A14 inverted (so P:$E000, where the
 *  DSP starts, is SRAM $2000, and X:a is a different word than Y:a).
 *  The CPU sees SRAM word i at 0x1fbe0000 + 4 * i.
 */
static int dsp_sram_index(int space, uint16_t addr)
{
	if (space != DSP_SPACE_Y)
		addr ^= 0x4000;
	return addr & 0x7fff;
}

#define	DSP_HZ			10000000.0	/*  instruction cycles  */
#define	DSP_COUNTER_DIV		10		/*  COUNTER runs at 1 MHz  */

#define	HPC1_DSP_REG(n)		d->hpc_reg[(0x180 >> 2) + (n)]
#define	DSPR_BYTECNT		0
#define	DSPR_GIOADDL		1
#define	DSPR_GIOADDM		2
#define	DSPR_PBUSADD		3
#define	DSPR_DMACTRL		4
#define	DSPR_INTCONF		10
#define	DSPR_INTPOL		11
#define	DSPR_BURSTCTL		13

static uint32_t dsp_counter(struct ip12_data *d)
{
	return (uint32_t)(d->dsp.cycles / DSP_COUNTER_DIV) & 0xffffff;
}

/*
 *  The HPC1's DMA between the SRAM and GIO memory.  The count is in SRAM
 *  words, one 32-bit GIO word each; the PBus address is a Y address.
 *  From the DSP to GIO, the MISCSR sign extension mode applies.
 */
static void dsp_dma(struct ip12_data *d)
{
	struct cpu *cpu = d->dsp_cpu;
	uint32_t count = HPC1_DSP_REG(DSPR_BYTECNT) & 0xffff;
	uint32_t gio = ((HPC1_DSP_REG(DSPR_GIOADDM) & 0xffff) << 16) |
	    (HPC1_DSP_REG(DSPR_GIOADDL) & 0xffff);
	uint32_t pbus = HPC1_DSP_REG(DSPR_PBUSADD) & 0xffff;
	uint32_t ctrl = HPC1_DSP_REG(DSPR_DMACTRL);
	uint32_t i;

	if (cpu == NULL)
		return;

	if (d->dsp_debug >= 2) {
		/*  Each transfer once per new content (polling repeats).  */
		uint32_t h = gio * 31 + pbus * 7 + ctrl + count, w[6];
		int n = count < 6? count : 6;
		for (i = 0; i < (uint32_t)n; i++) {
			if (ctrl & 2)
				w[i] = d->dsp_ram[dsp_sram_index(DSP_SPACE_Y,
				    pbus + i)];
			else
				w[i] = ip12_dma_word(d, cpu, (gio + i * 4) &
				    0x1ffffffc);
			h = h * 1000003 + w[i];
		}
		if (h != d->dsp_dma_last[gio & 7] || d->dsp_debug >= 3) {
			d->dsp_dma_last[gio & 7] = h;
			fprintf(stderr, "[ dsp dma: %s %u words, gio 0x%08x, "
			    "pbus y:%04x, ctrl %x, miscsr %02x, pc %04x:",
			    (ctrl & 2)? "dsp->gio" : "gio->dsp", count, gio,
			    pbus, ctrl, d->dsp_miscsr, d->dsp.pc);
			for (i = 0; i < (uint32_t)n; i++)
				fprintf(stderr, " %08x", w[i]);
			fprintf(stderr, " ]\n");
		}
	}

	for (i = 0; i < count; i++) {
		uint32_t *p = &d->dsp_ram[dsp_sram_index(DSP_SPACE_Y,
		    pbus + i)];
		uint32_t a = (gio + i * 4) & 0x1ffffffc;
		if (ctrl & 2) {
			uint32_t v = *p;
			switch (d->dsp_miscsr & 0x70) {
			case 0x70: v = (uint32_t)(int32_t)(int8_t)v; break;
			case 0x60: v = (uint32_t)(int32_t)(int16_t)v; break;
			case 0x40: v = (uint32_t)((int32_t)(v << 8) >> 8); break;
			}
			ip12_dma_set_word(d, cpu, a, v);
		} else
			*p = ip12_dma_word(d, cpu, a) & 0xffffff;
	}
}

static void dsp_dma_start(struct ip12_data *d, int from_host)
{
	uint32_t count = HPC1_DSP_REG(DSPR_BYTECNT) & 0xffff;
	d->dsp_dma_from_host = from_host;
	d->dsp_dma_done = d->dsp.cycles + 20 + count * 4;
	d->dsp.run_break = 1;		/*  let dsp_run_to() see it  */
}

static void dsp_dma_finish(struct ip12_data *d)
{
	dsp_dma(d);
	d->dsp_dma_done = -1;
	HPC1_DSP_REG(DSPR_DMACTRL) &= ~1;
	if (d->dsp_dma_from_host)
		d->dsp_cintstat |= 0x01;	/*  HPC1CINT_DMA  */
	else
		d->dsp_intstat |= 0x01;
	ip12_dsp_update(d);
}

static uint32_t dsp_ext_read(void *owner, int space, uint16_t addr)
{
	struct ip12_data *d = (struct ip12_data *) owner;

	if (space != DSP_SPACE_Y || addr < 0xffc0)
		return d->dsp_ram[dsp_sram_index(space, addr)];

	switch (addr) {
	case 0xffe0: case 0xffe1: case 0xffe2: case 0xffe3: case 0xffe4:
	case 0xffea: case 0xffeb: case 0xffed:
		return HPC1_DSP_REG(addr - 0xffe0);
	case 0xffe5:	return dsp_counter(d);
	case 0xffe6:	return d->dsp_handtx;
	case 0xffe7:	return d->dsp_handrx;
	case 0xffe8:	return d->dsp_intstat;
	case 0xffe9:	return d->dsp_intmask;
	case 0xffec:	return d->dsp_miscsr;
	case 0xfffc:	return d->dsp_mdac[0];
	case 0xfffd:	return d->dsp_mdac[1];
	}
	return 0;
}

static void dsp_ext_write(void *owner, int space, uint16_t addr,
	uint32_t v)
{
	struct ip12_data *d = (struct ip12_data *) owner;

	if (space != DSP_SPACE_Y || addr < 0xffc0) {
		d->dsp_ram[dsp_sram_index(space, addr)] = v;
		return;
	}

	switch (addr) {
	case 0xffe0: case 0xffe1: case 0xffe2: case 0xffe3:
	case 0xffea: case 0xffeb: case 0xffed:
		HPC1_DSP_REG(addr - 0xffe0) = v & 0xffff;
		break;
	case 0xffe4:
		HPC1_DSP_REG(DSPR_DMACTRL) = v & 7;
		if (v & 1)
			dsp_dma_start(d, 0);
		break;
	case 0xffe6:
		d->dsp_handtx = v;
		d->dsp_cintstat |= 0x02;	/*  HPC1CINT_TX  */
		if (d->dsp_debug > 1)
			fprintf(stderr, "[ dsp: HANDTX %04x, pc %04x ]\n",
			    v & 0xffff, d->dsp.pc);
		ip12_dsp_update(d);
		break;
	case 0xffe8:
		/*  Writing 0 clears a bit.  When the DSP clears bit 7 (the
		    CPU wrote HANDRX), the CPU sees that HANDRX was read.  */
		if ((d->dsp_intstat & 0x80) && !(v & 0x80))
			d->dsp_cintstat |= 0x04;	/*  HPC1CINT_RX  */
		d->dsp_intstat &= v;
		ip12_dsp_update(d);
		break;
	case 0xffe9:
		d->dsp_intmask = v & 0xffff;
		ip12_dsp_update(d);
		break;
	case 0xffec:
		/*  The DSP sets the SRAM size and the sign extension mode;
		    reset and /IRQA are the CPU's.  */
		d->dsp_miscsr = (d->dsp_miscsr & 0x07) | (v & 0xf8);
		break;
	case 0xfffc:
	case 0xfffd:
		if (d->dsp_debug && d->dsp_mdac[addr & 1] != (v & 0xff))
			fprintf(stderr, "[ dsp: MDAC %c = %02x ]\n",
			    (addr & 1)? 'L' : 'R', v & 0xff);
		d->dsp_mdac[addr & 1] = v & 0xff;
		break;
	}
}

/*
 *  The audio interface chip's registers are written over port B: data
 *  in bits 0-7, the register in bits 8-12, bit 13 high for a write, and
 *  a low pulse on bit 14 as the strobe.
 */
static void dsp_audio_rate_update(struct ip12_data *d);

/*
 *  The chip's serial clocks: register $02 bit 0 runs both, and bit 0 of
 *  the rate registers ($0a output, $09 input) runs each one.  With the
 *  digital input ($02 bit 4) the input clock comes from the AES
 *  receiver instead, at the rate of the AES source (see dsp_ssi_rx_word).
 */
#define	ACHIP_TX_ON(d)	(((d)->achip[0x02] & (d)->achip[0x0a]) & 1)
#define	ACHIP_RX_ON(d)	(((d)->achip[0x02] & 1) && \
			    (((d)->achip[0x09] & 1) || ((d)->achip[0x02] & 0x10)))

static void dsp_flush_audio(struct ip12_data *d);

static void dsp_portb_write(void *owner, uint32_t pbd, uint32_t ddr)
{
	struct ip12_data *d = (struct ip12_data *) owner;
	uint32_t last = d->achip_last_pbd;

	d->achip_last_pbd = pbd;
	if (!(last & 0x4000) && (pbd & 0x4000) && (pbd & 0x2000) &&
	    (ddr & 0xff) == 0xff) {
		int reg = (pbd >> 8) & 0x1f;
		int tx_was = ACHIP_TX_ON(d), rx_was = ACHIP_RX_ON(d);

		if (d->dsp_debug && d->achip[reg] != (pbd & 0xff))
			fprintf(stderr, "[ dsp: audio chip reg %02x = %02x ]\n",
			    reg, pbd & 0xff);
		d->achip[reg] = pbd & 0xff;
		dsp_audio_rate_update(d);

		/*
		 *  A serial clock (re)starts: its first word is the left
		 *  channel.  The microcode relies on this for the input: after
		 *  leaving the digital input it stops the input clock, rounds
		 *  its receive ring's write pointer up to an even (left) slot,
		 *  and starts the clock again.
		 */
		if (!tx_was && ACHIP_TX_ON(d)) {
			d->ssi_slot = 0;
			d->ssi_frac = 0;
			d->ssi_next = d->dsp.cycles + 1;
		}
		if (!rx_was && ACHIP_RX_ON(d)) {
			d->rx_slot = 0;
			d->rx_frac = 0;
			d->rx_next = d->dsp.cycles + 1;
		}
		/*  dsp_run_to() must stop for the new clock's first word.  */
		if (tx_was != ACHIP_TX_ON(d) || rx_was != ACHIP_RX_ON(d))
			d->dsp.run_break = 1;
	}
}

static uint32_t dsp_portb_read(void *owner, uint32_t pbd, uint32_t ddr)
{
	struct ip12_data *d = (struct ip12_data *) owner;
	return d->achip[(pbd >> 8) & 0x1f];
}

static int achip_rate(uint8_t r)
{
	int base = (r & 4)? 44100 : (r & 2)? 32000 : 48000;
	return base / (((r >> 4) & 15) + 1);
}

static void dsp_audio_rate_update(struct ip12_data *d)
{
	/*
	 *  Register $0a (output) and $09 (input): bit 0 runs the clock, bits
	 *  2-1 pick it (0 = 48 kHz, 1 = 32 kHz, 2 = 44.1 kHz) and the high
	 *  nibble plus one divides it.  Found by setting libaudio's
	 *  AL_OUTPUT_RATE (AL_INPUT_RATE gives the same values in $09):
	 *  48000 01, 44100 05, 32000 03, 22050 15, 16000 21, 11025 35, 8000 51.
	 */
	int rate = achip_rate(d->achip[0x0a]);
	/*  AL_INPUT_RATE, or with the digital input the AES source's rate  */
	int in_rate = (d->achip[0x02] & 0x10)? d->aes_rate :
	    achip_rate(d->achip[0x09]);

	if (rate != d->audio_rate) {
		dsp_flush_audio(d);
		if (d->dsp_debug && d->audio_rate != 0)
			fprintf(stderr, "[ dsp: audio rate %d ]\n", rate);
		d->audio_rate = rate;
	}
	if (in_rate != d->audio_in_rate) {
		if (d->dsp_debug && d->audio_in_rate != 0)
			fprintf(stderr, "[ dsp: input rate %d ]\n", in_rate);
		d->audio_in_rate = in_rate;
		d->in_n = d->in_i = 0;
	}
}

static void dsp_flush_audio(struct ip12_data *d)
{
	if (d->audio_n > 0 && d->audio != NULL)
		audio_out_write(d->audio, d->audio_buf, d->audio_n,
		    d->audio_rate);
	d->audio_n = 0;
}

/*  One word through the SSI (half a stereo frame).  */
static void dsp_ssi_word(struct ip12_data *d)
{
	uint32_t tx = 0;
	int16_t s;

	dsp56k_ssi_tx(&d->dsp, &tx);
	s = (int16_t)(tx >> 8);
	if (d->ssi_slot == 0) {
		d->ssi_left = s;
		d->ssi_slot = 1;
		return;
	}
	d->ssi_slot = 0;
	/*  The MDACs: 0-255, the value of AL_LEFT/RIGHT_SPEAKER_GAIN.  */
	d->audio_buf[d->audio_n * 2] = d->ssi_left * (int)d->dsp_mdac[1] / 255;
	d->audio_buf[d->audio_n * 2 + 1] = s * (int)d->dsp_mdac[0] / 255;
	if (++d->audio_n >= 2048)
		dsp_flush_audio(d);
}

/*
 *  One word into the SSI's receiver (half a stereo frame).  Registers
 *  $00/$01 hold the left/right input attenuation in bits 7-2 (libaudio's
 *  AL_LEFT/RIGHT_INPUT_ATTEN / 4), and $00 bits 1-0 the source (1 line,
 *  2 microphone); $02 bit 4 selects the digital input.  Line and
 *  microphone both come from the host's input (with the microphone, the
 *  microcode itself uses the left channel for both and adds 24 dB).
 *
 *  The digital input: the AES receiver needs no setting up and has no
 *  status the microcode reads (switching to it only stops the codec's
 *  input clock and sets $02 bit 4; the receiver then clocks the SSI).
 *  It is emulated as a locked receiver whose source is the same host
 *  input (GXEMUL_AUDIO_IN), at GXEMUL_AES_RATE (default 48000), passed
 *  through bit for bit: no attenuation and no resampling beyond the
 *  host input's own conversion to that rate.
 */
static void dsp_ssi_rx_word(struct ip12_data *d)
{
	int c = d->rx_slot, v;

	if (d->rx_slot == 0 && ++d->in_i >= d->in_n) {
		d->in_n = sizeof(d->in_buf) / 4;
		d->in_i = 0;
		audio_in_read(d->audio_in, d->in_buf, d->in_n,
		    d->audio_in_rate);
	}
	d->rx_slot ^= 1;

	if (d->achip[0x02] & 0x10)
		v = d->in_buf[d->in_i * 2 + c];
	else
		v = (int)(((int64_t) d->in_buf[d->in_i * 2 + c] *
		    d->in_gain[d->achip[c] >> 2]) >> 16);	/*  $00 L, $01 R  */
	dsp56k_ssi_rx(&d->dsp, ((uint32_t) v << 8) & 0xffffff);
}

static void dsp_reset(struct ip12_data *d, int hold)
{
	if (hold) {
		d->dsp_running = 0;
		d->dsp.halted = 1;
		d->dsp_intstat = d->dsp_intmask = 0;
		d->dsp_dma_done = -1;
		return;
	}
	dsp56k_reset(&d->dsp, 2);
	d->dsp.cycles = 0;
	d->dsp_t0 = d->pit_now;
	d->dsp_running = 1;
	d->dsp_intstat = d->dsp_intmask = 0;
	d->dsp_dma_done = -1;
	d->ssi_next = 0;
	d->ssi_frac = 0;
	d->ssi_slot = 0;
	d->rx_next = 0;
	d->rx_frac = 0;
	d->rx_slot = 0;
	d->dsp.ssi_rx_overruns = d->dsp.ssi_tx_underruns = 0;
	dsp_audio_rate_update(d);
	if (d->dsp_debug) {
		int i, n = 0;
		fprintf(stderr, "[ dsp: out of reset, P:$e000 = %06x ]\n",
		    d->dsp_ram[0x2000]);
		for (i = 0; i < 0x8000 && n < 8; i++)
			if (d->dsp_ram[i] == 0x08f4be) {
				fprintf(stderr, "[ dsp: 08f4be at SRAM %04x ]\n",
				    i);
				n ++;
			}
	}
}

/*  Runs the DSP up to emulated time 'now'.  */
static void dsp_run_to(struct ip12_data *d, struct cpu *cpu, double now)
{
	int64_t target, max_behind;

	if (!d->dsp_running)
		return;

	d->dsp_cpu = cpu;
	target = (int64_t)((now - d->dsp_t0) * DSP_HZ);
	max_behind = (int64_t)(DSP_HZ / 5);
	if (target - d->dsp.cycles > max_behind) {
		/*  Far behind (the host was busy): skip ahead.  */
		int64_t skip = target - d->dsp.cycles - max_behind / 4;
		d->dsp.cycles += skip;
		d->ssi_next += skip;
		d->rx_next += skip;
		if (d->dsp_dma_done >= 0)
			d->dsp_dma_done += skip;
	}

	while (d->dsp.cycles < target) {
		int64_t stop = target;
		if (ACHIP_TX_ON(d) && d->ssi_next < stop)
			stop = d->ssi_next;
		if (ACHIP_RX_ON(d) && d->rx_next < stop)
			stop = d->rx_next;
		if (d->dsp_dma_done >= 0 && d->dsp_dma_done < stop)
			stop = d->dsp_dma_done;
		if (stop > d->dsp.cycles)
			dsp56k_run(&d->dsp, stop - d->dsp.cycles);
		if (d->dsp_dma_done >= 0 && d->dsp.cycles >= d->dsp_dma_done)
			dsp_dma_finish(d);
		if (ACHIP_TX_ON(d) && d->dsp.cycles >= d->ssi_next) {
			double period = DSP_HZ / (d->audio_rate * 2.0);
			dsp_ssi_word(d);
			d->ssi_frac += period;
			d->ssi_next += (int64_t)d->ssi_frac;
			d->ssi_frac -= (int64_t)d->ssi_frac;
		}
		if (ACHIP_RX_ON(d) && d->dsp.cycles >= d->rx_next) {
			double period = DSP_HZ / (d->audio_in_rate * 2.0);
			dsp_ssi_rx_word(d);
			d->rx_frac += period;
			d->rx_next += (int64_t)d->rx_frac;
			d->rx_frac -= (int64_t)d->rx_frac;
		}
		if (d->dsp.halted)
			break;
	}

	if (d->dsp_debug) {
		static uint32_t last_roe, last_tue;
		if (d->dsp.ssi_rx_overruns != last_roe ||
		    d->dsp.ssi_tx_underruns != last_tue) {
			fprintf(stderr, "[ dsp: SSI rx overruns %u, tx underruns"
			    " %u, pc %04x ]\n", d->dsp.ssi_rx_overruns,
			    d->dsp.ssi_tx_underruns, d->dsp.pc);
			last_roe = d->dsp.ssi_rx_overruns;
			last_tue = d->dsp.ssi_tx_underruns;
		}
	}

	dsp_flush_audio(d);
}

static void dsp_init(struct ip12_data *d)
{
	const char *s = getenv("GXEMUL_DSP_DEBUG");

	d->dsp_debug = s != NULL? atoi(s) : 0;
	d->dsp.owner = d;
	d->dsp.ext_read = dsp_ext_read;
	d->dsp.ext_write = dsp_ext_write;
	d->dsp.portb_write = dsp_portb_write;
	d->dsp.portb_read = dsp_portb_read;
	dsp56k_init(&d->dsp);
	d->dsp_dma_done = -1;
	d->audio = audio_out_new();
	d->audio_in = audio_in_new();
	s = getenv("GXEMUL_AES_RATE");
	d->aes_rate = s != NULL? atoi(s) : 48000;
	if (d->aes_rate < 8000 || d->aes_rate > 48000)
		d->aes_rate = 48000;

	/*  Input attenuation: 1.5 dB per step (the codec is not identified;
	    this is the usual step of 6-bit codec gain registers).  */
	{
		double g = 65536.0;
		int i;
		for (i = 0; i < 64; i++) {
			d->in_gain[i] = (int32_t) (g + 0.5);
			g *= 0.84139514164519509;	/*  10^(-1.5/20)  */
		}
	}
}


/*
 *  Ethernet: the HPC1's two DMA channels and a SEEQ 8003.
 *
 *  A descriptor is three words: the byte count (and flags), the buffer
 *  address (bit 31 ends the chain), and the next descriptor.  IRIX keeps
 *  K1 addresses in them; the HPC uses only the low bits.
 *
 *  Receive: each frame goes into the buffer of the descriptor at NDBP as
 *  two bytes of padding, the frame, and the SEEQ's status byte.  The count
 *  word is written back with what is left of the buffer, which also clears
 *  its top bits (IRIX takes bit 31, NetBSD bit 30, as "not filled yet").
 *  CBP then has that descriptor, NDBP the next one.
 *
 *  Transmit: from NDBP, the buffers are sent as frames, each one ending
 *  at a count word with bit 31.  The HPC1 doesn't mark the descriptors it
 *  has sent: CBP has the last one, NDBP the one after it.  The SEEQ's
 *  transmit status is in bits 16-23 of the control register.
 *
 *  Both channels interrupt through bit 1 of the reset register.
 */
static void ip12_enet_update(struct ip12_data *d)
{
	ip12_lio_set(d, LIO_ENET, (d->enet_reset & ENET_RESET_INT) != 0);
}

static void ip12_enet_interrupt(struct ip12_data *d)
{
	d->enet_reset |= ENET_RESET_INT;
	ip12_enet_update(d);
}

static void ip12_enet_tx(struct ip12_data *d, struct cpu *cpu)
{
	struct net *net = cpu->machine->emul->net;
	unsigned char frame[ENET_MAX_FRAME];
	uint32_t a = d->ex_ndbp & 0x0fffffff;
	int len = 0, n = 0, interrupt = 0;

	while (n++ < 4096) {
		uint32_t w0 = ip12_dma_word(d, cpu, a);
		uint32_t w1 = ip12_dma_word(d, cpu, a + 4);
		uint32_t w2 = ip12_dma_word(d, cpu, a + 8);
		int bc = w0 & HDD_BC;

		if (len + bc > ENET_MAX_FRAME)
			bc = ENET_MAX_FRAME - len;
		ip12_dma_rw(d, cpu, w1 & 0x0fffffff, frame + len, bc, 0);
		len += bc;

		if (w0 & HDD_INTR)
			interrupt = 1;
		if (w0 & HDD_EOP) {
			if (net != NULL && len > 0) {
				if (len < 60) {
					memset(frame + len, 0, 60 - len);
					len = 60;
				}
				net_ethernet_tx(net, &d->nic, frame, len);
			}
			len = 0;
		}

		d->ex_cbp = a;
		d->ex_ndbp = w2 & 0x1fffffff;
		if (w1 & HDD_EOX)
			break;
		a = w2 & 0x0fffffff;
	}

	d->seeq_txstat = TXSTAT_GOOD | TXSTAT_OLDNEW;
	d->ex_ctl = (uint32_t) TXSTAT_GOOD << 16;

	debugmsg_cpu(cpu, d->subsys, "enet", VERBOSITY_DEBUG,
	    "transmitted %i descriptor(s); next 0x%08x", n, d->ex_ndbp);

	if (interrupt || (d->seeq_txcmd & TXCMD_IE_GOOD))
		ip12_enet_interrupt(d);
}

/*  Is a frame for this address, in the receiver's mode?  */
static int ip12_enet_match(struct ip12_data *d, unsigned char *frame)
{
	int mode = d->seeq_rxcmd & RXCMD_REC_MASK;

	if (mode == 0)
		return 0;
	if (mode == RXCMD_REC_ALL || net_ether_broadcast(frame))
		return 1;
	if (mode == RXCMD_REC_MULTI && net_ether_multicast(frame))
		return 1;
	return memcmp(frame, d->nic.mac_address, 6) == 0;
}

/*  Receives the pending frame; returns 0 if there is no buffer for it.  */
static int ip12_enet_rx_frame(struct ip12_data *d, struct cpu *cpu)
{
	uint32_t a = d->er_ndbp & 0x0fffffff;
	uint32_t w0, w1, w2, buf;
	int avail, len = d->rx_packet_len, n;
	uint8_t status = RXSTAT_END | RXSTAT_GOOD | RXSTAT_OLDNEW;
	unsigned char pad[60];

	if (!(d->er_ctl & ENETR_CTL_ACTIVE))
		return 0;

	w0 = ip12_dma_word(d, cpu, a);
	w1 = ip12_dma_word(d, cpu, a + 4);
	w2 = ip12_dma_word(d, cpu, a + 8);
	avail = w0 & HDD_BC;
	buf = w1 & 0x0fffffff;

	if (len + 3 > avail) {
		len = avail - 3;
		if (len < 0)
			len = 0;
		status = RXSTAT_END | RXSTAT_OFLOW | RXSTAT_OLDNEW;
	}

	memset(pad, 0, sizeof(pad));
	ip12_dma_rw(d, cpu, buf, pad, 2, 1);
	ip12_dma_rw(d, cpu, buf + 2, d->rx_packet, len, 1);
	n = len;
	if (n < 60 && status & RXSTAT_GOOD && avail >= 60 + 3) {
		/*  A short frame comes with the padding of the wire:  */
		ip12_dma_rw(d, cpu, buf + 2 + n, pad, 60 - n, 1);
		n = 60;
	}
	ip12_dma_rw(d, cpu, buf + 2 + n, &status, 1, 1);
	ip12_dma_set_word(d, cpu, a, avail - (n + 3));

	d->seeq_rxstat = status;
	d->er_cbp = a;
	d->er_ndbp = w2 & 0x1fffffff;
	if (w1 & HDD_EOX)
		d->er_ctl &= ~ENETR_CTL_ACTIVE;

	debugmsg_cpu(cpu, d->subsys, "enet", VERBOSITY_DEBUG,
	    "received %i bytes into 0x%08x", d->rx_packet_len, buf);

	if (d->seeq_rxcmd & (RXCMD_IE_GOOD | RXCMD_IE_END))
		ip12_enet_interrupt(d);
	return 1;
}

static void ip12_enet_tick(struct ip12_data *d, struct cpu *cpu)
{
	struct net *net = cpu->machine->emul->net;
	int n = 0;

	if (net == NULL || (d->enet_reset & ENET_RESET_CH))
		return;

	while (n++ < 8) {
		if (d->rx_packet == NULL) {
			if (!net_ethernet_rx_avail(net, &d->nic))
				break;
			net_ethernet_rx(net, &d->nic, &d->rx_packet,
			    &d->rx_packet_len);
			if (d->rx_packet == NULL)
				break;
			if (d->rx_packet_len < 14 ||
			    !ip12_enet_match(d, d->rx_packet)) {
				free(d->rx_packet);
				d->rx_packet = NULL;
				continue;
			}
		}
		if (!ip12_enet_rx_frame(d, cpu))
			break;
		free(d->rx_packet);
		d->rx_packet = NULL;
	}
}

static void ip12_enet_reset(struct ip12_data *d)
{
	d->ex_ctl = d->er_ctl = 0;
	d->seeq_rxcmd = d->seeq_txcmd = 0;
	if (d->rx_packet != NULL) {
		free(d->rx_packet);
		d->rx_packet = NULL;
	}
}

static uint32_t ip12_enet_read(struct ip12_data *d, uint32_t off)
{
	switch (off) {
	case ENETX_NDBP:	return d->ex_ndbp;
	case ENETX_CBP:		return d->ex_cbp;
	case ENETX_CFXBP:	return d->ex_cfxbp;
	case ENETX_PFXBP:	return d->ex_pfxbp;
	case ENETX_CTL:		return d->ex_ctl;
	case ENETR_CTL:		return d->er_ctl;
	case ENET_RESET:	return d->enet_reset;
	case ENETR_NDBP:	return d->er_ndbp;
	case ENETR_CBP:		return d->er_cbp;
	case ENET_SEEQ + 4 * SEEQ_RXCMD:
		return d->seeq_rxstat;
	case ENET_SEEQ + 4 * SEEQ_TXCMD:
		return d->seeq_txstat;
	}

	/*
	 *  The 8003's station address can't be read.  The 80C03 has a
	 *  collision counter there, and IRIX 5.3 takes a zero for one: then
	 *  it uses the 80C03's other registers, which an 8003 doesn't have.
	 */
	if (off >= ENET_SEEQ && off < ENET_SEEQ + 4 * SEEQ_RXCMD)
		return 0xff;

	return d->hpc_reg[off >> 2];
}

static void ip12_enet_write(struct ip12_data *d, struct cpu *cpu,
	uint32_t off, uint32_t idata)
{
	switch (off) {
	case ENETX_NDBP:
		d->ex_ndbp = idata & 0x1fffffff;
		break;
	case ENETX_CBP:
		d->ex_cbp = idata & 0x1fffffff;
		break;
	case ENETX_CFXBP:
		d->ex_cfxbp = idata & 0x1fffffff;
		break;
	case ENETX_PFXBP:
		d->ex_pfxbp = idata & 0x1fffffff;
		break;
	case ENETX_CTL:
		d->ex_ctl = 0;
		if (idata & ENETX_CTL_ACTIVE && !(d->enet_reset & ENET_RESET_CH))
			ip12_enet_tx(d, cpu);
		break;
	case ENETR_CTL:
		d->er_ctl = idata & ENETR_CTL_ACTIVE;
		break;
	case ENET_RESET:
		if (idata & ENET_RESET_CH)
			ip12_enet_reset(d);
		if (idata & ENET_RESET_INT)
			d->enet_reset &= ~ENET_RESET_INT;
		if (idata & ENET_RESET_RBO)
			d->enet_reset &= ~ENET_RESET_RBO;
		d->enet_reset = (d->enet_reset & (ENET_RESET_INT |
		    ENET_RESET_RBO)) | (idata & (ENET_RESET_CH |
		    ENET_RESET_LOOPBK));
		ip12_enet_update(d);
		break;
	case ENETR_NDBP:
		d->er_ndbp = idata & 0x1fffffff;
		break;
	case ENETR_CBP:
		d->er_cbp = idata & 0x1fffffff;
		break;
	default:
		if (off >= ENET_SEEQ && off < ENET_SEEQ + 0x20) {
			int r = (off - ENET_SEEQ) >> 2;
			if (r < 6)
				d->nic.mac_address[r] = idata;
			else if (r == SEEQ_RXCMD) {
				d->seeq_rxcmd = idata;
				d->nic.promiscuous_mode = (idata &
				    RXCMD_REC_MASK) == RXCMD_REC_ALL;
			} else
				d->seeq_txcmd = idata;
		}
		d->hpc_reg[off >> 2] = idata;
	}
}

static int ip12_is_enet(uint32_t addr)
{
	uint32_t off = addr - 0x1fb80000;
	return addr >= 0x1fb80000 && ((off >= 0x10 && off < 0x58) ||
	    (off >= ENET_SEEQ && off < ENET_SEEQ + 0x20));
}


/*
 *  Graphics DMA: a chain of descriptors (struct gdmada in IP12.h: the
 *  buffer's physical address, the control word with the byte count, the
 *  graphics address, the stride and line count, and the next descriptor).
 *  The control word has the direction (0x2000 = from the graphics), a
 *  full page (0x40000000) instead of a count, and the last descriptor's
 *  flag (0x8000).  Words to the graphics go into the GR1's FIFO as data,
 *  words from it are what the microcode gives with its DMA cycles; when
 *  the board has no room or no word, the DMA goes on at the next tick.
 *  The descriptor address register follows the chain.
 */
#define	GDMA_REG_DABR		0
#define	GDMA_REG_BUFADR		1
#define	GDMA_REG_CTL		2
#define	GDMA_REG_DEST		3
#define	GDMA_REG_STRIDE		4
#define	GDMA_REG_NEXT		5
#define	GDMA_GTOH		0x2000
#define	GDMA_LAST		0x8000
#define	GDMA_FULLPG		0x40000000

static void ip12_gdma_load(struct ip12_data *d, struct cpu *cpu, uint32_t da)
{
	int i;

	for (i = 0; i < 5; i++)
		d->gdma_reg[GDMA_REG_BUFADR + i] = ip12_dma_word(d, cpu,
		    da + i * 4);

	d->gdma_left = d->gdma_reg[GDMA_REG_CTL] & GDMA_FULLPG? 4096 :
	    d->gdma_reg[GDMA_REG_CTL] & 0xfff;
	d->gdma_lines = d->gdma_reg[GDMA_REG_STRIDE] & 0xffff;
	if (d->gdma_lines == 0)
		d->gdma_lines = 1;
	d->gdma_line = d->gdma_reg[GDMA_REG_BUFADR];

	debugmsg_cpu(cpu, d->subsys, "gdma", VERBOSITY_DEBUG,
	    "descriptor at 0x%08x: buffer 0x%08x, control 0x%08x, "
	    "graphics 0x%08x, stride/lines 0x%08x, next 0x%08x", da,
	    d->gdma_reg[GDMA_REG_BUFADR], d->gdma_reg[GDMA_REG_CTL],
	    d->gdma_reg[GDMA_REG_DEST], d->gdma_reg[GDMA_REG_STRIDE],
	    d->gdma_reg[GDMA_REG_NEXT]);
}

static void ip12_gdma_run(struct ip12_data *d, struct cpu *cpu)
{
	unsigned char buf[4];
	uint32_t word, ctl;

	while (d->gdma_active) {
		ctl = d->gdma_reg[GDMA_REG_CTL];

		while (d->gdma_left > 0) {
			uint32_t a = d->gdma_reg[GDMA_REG_BUFADR];

			if (d->gr1 == NULL)
				;
			else if (ctl & GDMA_GTOH) {
				if (!dev_sgi_gr1_dma_read(d->gr1, &word))
					return;
				buf[0] = word >> 24; buf[1] = word >> 16;
				buf[2] = word >> 8;  buf[3] = word;
				ip12_dma_rw(d, cpu, a, buf, 4, 1);
			} else {
				if (!dev_sgi_gr1_dma_write(d->gr1,
				    ip12_dma_word(d, cpu, a)))
					return;
			}

			d->gdma_reg[GDMA_REG_BUFADR] = a + 4;
			d->gdma_left = d->gdma_left > 4? d->gdma_left - 4 : 0;
		}

		if (--d->gdma_lines > 0) {
			/*  The next line, a stride on:  */
			d->gdma_line += d->gdma_reg[GDMA_REG_STRIDE] >> 16;
			d->gdma_reg[GDMA_REG_BUFADR] = d->gdma_line;
			d->gdma_left = ctl & GDMA_FULLPG? 4096 : ctl & 0xfff;
			continue;
		}

		/*  The descriptor address register follows the chain: after
		    the last descriptor it has that one's next, and a start
		    goes on from there (IRIX chains one descriptor for each
		    line of a rectangle, each the last, and starts the DMA
		    again for each line).  */
		d->gdma_reg[GDMA_REG_DABR] = d->gdma_reg[GDMA_REG_NEXT];

		if (ctl & GDMA_LAST) {
			d->gdma_active = 0;
			d->sysid |= SID_GDMARDY;
			if (d->cpu_config & CONFIG_GDE)
				ip12_lio_set(d, LIO_GDMA, 1);
			debugmsg_cpu(cpu, d->subsys, "gdma", VERBOSITY_DEBUG,
			    "done");
			return;
		}

		ip12_gdma_load(d, cpu, d->gdma_reg[GDMA_REG_NEXT] & 0x1fffffff);
	}
}


/*****************************************************************************/
/*  93CS46 serial EEPROM  */


static void eeprom_save(struct ip12_data *d)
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

static void eeprom_load(struct ip12_data *d, unsigned char *macaddr)
{
	unsigned char buf[EEPROM_WORDS * 2];
	FILE *f;
	int i, loaded = 0;

	memset(buf, 0xff, sizeof(buf));
	if (d->nvram_file != NULL && (f = fopen(d->nvram_file, "rb")) != NULL) {
		if (fread(buf, 1, sizeof(buf), f) == sizeof(buf))
			loaded = 1;
		else
			memset(buf, 0xff, sizeof(buf));
		fclose(f);
	}

	/*  A new EEPROM has the Ethernet address, at its end:  */
	if (!loaded)
		for (i = 0; i < 6; i++)
			buf[122 + i] = macaddr[i];

	for (i = 0; i < EEPROM_WORDS; i++)
		d->eeprom.word[i] = (buf[i * 2] << 8) | buf[i * 2 + 1];
}

static void eeprom_command(struct ip12_data *d)
{
	struct eeprom *e = &d->eeprom;
	int i;

	e->op = (e->shift >> EEPROM_ABITS) & 3;
	e->addr = e->shift & (EEPROM_WORDS - 1);
	e->data_bits = 0;

	debugmsg(d->subsys, "eeprom", VERBOSITY_DEBUG,
	    "command 0x%03x: op %i addr %i%s", e->shift, e->op, e->addr,
	    e->pre? " (PRE)" : "");

	/*  With PRE high, the commands are for the protect register:  */
	if (e->pre) {
		if (e->op == 2) {
			e->dout = 0;
			e->shift = 0xffff;
			e->data_bits = 16;
		}
		return;
	}

	switch (e->op) {
	case 2:	e->dout = 0;
		e->shift = e->word[e->addr];
		e->data_bits = 16;
		break;
	case 1:	e->shift = 0;
		e->data_bits = 16;
		break;
	case 3:	if (e->write_enabled) {
			e->word[e->addr] = 0xffff;
			e->dirty = 1;
		}
		break;
	case 0:	switch ((e->shift >> (EEPROM_ABITS - 2)) & 3) {
		case 3:	e->write_enabled = 1;
			break;
		case 0:	e->write_enabled = 0;
			break;
		case 2:	if (e->write_enabled) {
				for (i = 0; i < EEPROM_WORDS; i++)
					e->word[i] = 0xffff;
				e->dirty = 1;
			}
			break;
		case 1:	e->shift = 0;
			e->data_bits = 16;
			break;
		}
		break;
	}
}

static void eeprom_clock(struct ip12_data *d)
{
	struct eeprom *e = &d->eeprom;
	int i;

	if (!e->started) {
		if (e->di) {
			e->started = 1;
			e->nbits = 0;
			e->shift = 0;
		}
		return;
	}

	if (e->nbits < 2 + EEPROM_ABITS) {
		e->shift = (e->shift << 1) | e->di;
		if (++e->nbits == 2 + EEPROM_ABITS)
			eeprom_command(d);
		return;
	}

	if (e->data_bits == 0)
		return;

	if (e->op == 2) {
		e->dout = (e->shift >> 15) & 1;
		e->shift <<= 1;
		if (--e->data_bits == 0 && !e->pre) {
			e->addr = (e->addr + 1) & (EEPROM_WORDS - 1);
			e->shift = e->word[e->addr];
			e->data_bits = 16;
		}
		return;
	}

	e->shift = (e->shift << 1) | e->di;
	if (--e->data_bits == 0 && e->write_enabled && !e->pre) {
		debugmsg(d->subsys, "eeprom", VERBOSITY_DEBUG,
		    "write word %i: 0x%04x", e->addr, e->shift & 0xffff);
		if (e->op == 1)
			e->word[e->addr] = e->shift;
		else
			for (i = 0; i < EEPROM_WORDS; i++)
				e->word[i] = e->shift;
		e->dirty = 1;
	}
}

static void eeprom_lines(struct ip12_data *d, int cs, int clk)
{
	struct eeprom *e = &d->eeprom;

	if (!cs) {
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
/*  8254 timer (as in dev_sgi_ip6.c)  */


#define	PIT_ACCESS_TIME		0.000006

/*  The time of an instruction of the 4D/35's 36 MHz R3000A:  */
#define	PIT_INSTR_TIME		(1.0 / 36000000.0)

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

static double pit_host_time(struct ip12_data *d)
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

/*  Brings the DSP up to the CPU's current time (host access to the DSP).  */
static void dsp_sync(struct ip12_data *d, struct cpu *cpu)
{
	int64_t n;

	if (!d->dsp_running)
		return;
	n = (int64_t) (pit_instrs(cpu) - d->pit_instrs);
	dsp_run_to(d, cpu, d->pit_now + (n > 0? n * PIT_INSTR_TIME : 0.0));
}

static void pit_advance(struct cpu *cpu, struct ip12_data *d)
{
	uint64_t now = pit_instrs(cpu);
	int64_t n = (int64_t) (now - d->pit_instrs);
	double t = n > 0? n * PIT_INSTR_TIME : 0.0;

	d->pit_instrs = now;
	d->pit_now += t < PIT_ACCESS_TIME? PIT_ACCESS_TIME : t;
}

static double pit_elapsed(struct ip12_data *d, struct pit_counter *c)
{
	return d->pit_now - c->start;
}

static double pit_reload(struct pit_counter *c)
{
	return c->reload == 0? 65536.0 : c->reload;
}

static double pit_clock(struct ip12_data *d, int nr)
{
	if (nr == 2)
		return PIT_CLOCK;
	return PIT_CLOCK / pit_reload(&d->pit[2]);
}

static int pit_periodic(struct pit_counter *c)
{
	return (c->mode & 3) == 2 || (c->mode & 3) == 3;
}

static uint16_t pit_count(struct ip12_data *d, int nr)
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

static void pit_restart(struct ip12_data *d, int nr)
{
	struct pit_counter *c = &d->pit[nr];

	c->start = d->pit_now;
	c->periods_seen = 0;
	c->expired = 0;
	c->frozen = 0;

	if (nr == 2) {
		pit_restart(d, 0);
		pit_restart(d, 1);
	}
}

static void pit_write(struct cpu *cpu, struct ip12_data *d, int reg,
	uint8_t idata)
{
	struct pit_counter *c;
	int nr;

	pit_advance(cpu, d);

	if (reg == 3) {
		nr = idata >> 6;
		if (nr == 3) {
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
			if (!c->latched) {
				c->latch = pit_count(d, nr);
				c->latched = 1;
				c->read_msb = 0;
			}
			return;
		}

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

	/*
	 *  Software measures time with counter 2 (IRIX's kernel finds its
	 *  delay loop factor in about 30 counts, and divides by that): it
	 *  is not to see the timer jump to the host's time meanwhile, which
	 *  could make the counter wrap.
	 */
	if (reg == 2)
		d->pit_hold = 3;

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

static uint8_t pit_read(struct cpu *cpu, struct ip12_data *d, int reg)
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

static void pit_catch_up(struct ip12_data *d)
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
			if (c->pending > PIT_MAX_PENDING)
				c->pending = PIT_MAX_PENDING;
		}
	}
}

static void pit_ack(struct ip12_data *d, int nr)
{
	if (d->timer_asserted[nr])
		INTERRUPT_DEASSERT(d->irq_timer[nr]);
	d->timer_asserted[nr] = 0;
}


/*****************************************************************************/
/*  Z8530 serial controllers  */


/*
 *  Each DUART is a Z8530 with two channels: the PROM and IRIX use the
 *  control register (register pointer, then the register) and the data
 *  register of each, and its interrupts.  Transmission is immediate.
 */

static int zs_rx_avail(struct zs_channel *c)
{
	return c->rx_len > 0 ||
	    (c->console_handle >= 0 && console_charavail(c->console_handle));
}

/*  The interrupts that a channel has pending (RR3's bits, for channel A
    shifted by 3):  */
static int zs_ip(struct zs_channel *c)
{
	int ip = 0;

	if (c->ext_pending && (c->wr[1] & 0x01))
		ip |= 0x01;
	if (c->tx_pending && (c->wr[1] & 0x02))
		ip |= 0x02;
	if ((c->wr[1] & 0x18) && zs_rx_avail(c))
		ip |= 0x04;
	return ip;
}

static int zs_rr3(struct zs_chip *z)
{
	return zs_ip(&z->ch[0]) | (zs_ip(&z->ch[1]) << 3);
}

static void zs_update(struct ip12_data *d)
{
	int i, asserted = 0;

	for (i = 0; i < N_DUARTS; i++)
		if ((d->zs[i].ch[1].wr[9] & 0x08) && zs_rr3(&d->zs[i]))
			asserted = 1;

	if (asserted != d->zs_asserted) {
		debugmsg(d->subsys, "zs", VERBOSITY_DEBUG, "interrupt %s",
		    asserted? "on" : "off");
		ip12_lio_set(d, LIO_DUART, asserted);
	}
	d->zs_asserted = asserted;
}

/*  The interrupt vector, with the status in bits 1-3 (WR9's VIS):  */
static uint8_t zs_rr2(struct zs_chip *z, int chan)
{
	uint8_t v = z->ch[1].wr[2];
	int rr3 = zs_rr3(z), st;

	if (chan == 1)
		return v;

	if (rr3 & 0x20)		st = 6;		/*  A receive  */
	else if (rr3 & 0x10)	st = 4;		/*  A transmit  */
	else if (rr3 & 0x08)	st = 5;		/*  A external  */
	else if (rr3 & 0x04)	st = 2;		/*  B receive  */
	else if (rr3 & 0x02)	st = 0;		/*  B transmit  */
	else if (rr3 & 0x01)	st = 1;		/*  B external  */
	else			st = 3;

	return (v & ~0x0e) | (st << 1);
}

static uint8_t zs_read(struct ip12_data *d, int duart, int chan, int data)
{
	struct zs_chip *z = &d->zs[duart];
	struct zs_channel *c = &z->ch[chan];
	uint8_t odata = 0;
	int reg;

	if (data) {
		int x = -1;
		if (c->rx_len > 0) {
			x = c->rx_fifo[0];
			memmove(c->rx_fifo, c->rx_fifo + 1, --c->rx_len);
		} else if (c->console_handle >= 0)
			x = console_readchar(c->console_handle);
		odata = x < 0? 0 : x;
		zs_update(d);
		return odata;
	}

	reg = c->ptr;
	c->ptr = 0;

	if (reg != 0)
		debugmsg(d->subsys, "zs", VERBOSITY_DEBUG, "duart %i ch %c: "
		    "rr%i read, rr3 0x%02x", duart, chan? 'A' : 'B', reg,
		    zs_rr3(z));

	/*  The Z85C30's extended read (WR7' D6) reads back some
	    write registers:  */
	if (c->wr7p & 0x40)
		switch (reg) {
		case 4:  return c->wr[4];
		case 5:  return c->wr[5];
		case 9:  return c->wr[3];
		case 11: return c->wr[10];
		case 14: return c->wr7p;
		}

	switch (reg) {
	case 0:	/*  The modem lines come to the IP12's DUARTs inverted:
		    DCD and CTS read as 0 while they are asserted, as
		    they always are here.  */
		odata = 0;
		if (!c->tx_busy)
			odata |= 0x04;		/*  Tx empty  */
		if (zs_rx_avail(c))
			odata |= 0x01;
		break;
	case 1:	odata = 0x06 | (c->tx_busy? 0 : 0x01);	/*  all sent  */
		break;
	case 2:	odata = zs_rr2(z, chan);
		break;
	case 3:	odata = chan == 1? zs_rr3(z) : 0;
		break;
	case 8:	return zs_read(d, duart, chan, 1);
	case 10: odata = 0;
		break;
	case 12: odata = c->wr[12];
		break;
	case 13: odata = c->wr[13];
		break;
	case 15: odata = c->wr[15];
		break;
	default: odata = 0;
	}

	return odata;
}

static void zs_write(struct ip12_data *d, int duart, int chan, int data,
	uint8_t idata)
{
	struct zs_chip *z = &d->zs[duart];
	struct zs_channel *c = &z->ch[chan];
	int reg;

	if (data) {
		debugmsg(d->subsys, "zs", VERBOSITY_DEBUG, "duart %i ch "
		    "%c: tx 0x%02x, wr1 0x%02x", duart, chan? 'A' : 'B',
		    idata, c->wr[1]);
		if (c->wr[14] & 0x10) {
			/*  Local loopback: to the channel's own receiver  */
			if ((c->wr[3] & 0x01) &&
			    c->rx_len < (int) sizeof(c->rx_fifo))
				c->rx_fifo[c->rx_len++] = idata;
		} else {
			if (c->console_handle >= 0)
				console_putchar(c->console_handle, idata);
			if (duart == 0 && d->kbd != NULL)
				dev_sgi_kbd_tx(d->kbd, chan == 1? 0 : 1,
				    idata);
		}
		/*  The buffer is empty again at the next tick:  */
		c->tx_busy = 1;
		c->tx_pending = 0;
		zs_update(d);
		return;
	}

	reg = c->ptr;
	c->ptr = 0;

	debugmsg(d->subsys, "zs", VERBOSITY_DEBUG, "duart %i ch %c: "
	    "wr%i = 0x%02x", duart, chan? 'A' : 'B', reg, idata);

	if (reg == 0) {
		c->ptr = idata & 7;
		switch ((idata >> 3) & 7) {
		case 1:	c->ptr |= 8;		/*  point high  */
			break;
		case 2:	c->ext_pending = 0;	/*  reset ext/status ints  */
			break;
		case 5:	c->tx_pending = 0;	/*  reset Tx int pending  */
			break;
		}
		zs_update(d);
		return;
	}

	if (reg == 9 || reg == 2) {
		/*  Shared by both channels:  */
		z->ch[0].wr[reg] = z->ch[1].wr[reg] = idata;
		if (reg == 9 && (idata & 0xc0)) {
			int i;
			for (i = 0; i < 2; i++)
				if ((idata & 0xc0) == 0xc0 ||
				    (idata & 0xc0) == (i? 0x80 : 0x40)) {
					z->ch[i].tx_pending = 0;
					z->ch[i].ext_pending = 0;
					z->ch[i].wr[1] = 0;
					z->ch[i].wr7p = 0x20;
					/*  Both resets end local loopback and
					    auto echo (WR14 D4, D3) and clear
					    D2; a hardware reset also stops the
					    baud rate generator (D1, D0):  */
					z->ch[i].wr[14] &= (idata & 0xc0) ==
					    0xc0? 0xe0 : 0xe3;
				}
		}
	} else if (reg == 8) {
		zs_write(d, duart, chan, 1, idata);
		return;
	} else if (reg == 7 && (c->wr[15] & 0x01)) {
		c->wr7p = idata;
	} else {
		/*  Enabling the transmit interrupt with an empty buffer
		    interrupts: IRIX's driver starts its output with that,
		    and its interrupt handler sends the first byte.  */
		if (reg == 1 && (idata & 0x02) && !(c->wr[1] & 0x02) &&
		    !c->tx_busy)
			c->tx_pending = 1;
		c->wr[reg] = idata;
	}

	zs_update(d);
}


/*
 *  The keyboard (its channel 0) is on DUART 0's channel A, the mouse
 *  (its channel 1) on channel B.
 */
static int ip12_kbd_receive(void *line, int channel, uint8_t ch)
{
	struct ip12_data *d = (struct ip12_data *) line;
	struct zs_channel *c = &d->zs[0].ch[channel == 0? 1 : 0];

	if (!(c->wr[3] & 0x01))		/*  Rx enable  */
		return -1;
	/*  Local loopback (the PROM's DUART test) cuts off the line: hold
	    the device's bytes until it ends, or they corrupt the test.  */
	if (c->wr[14] & 0x10)
		return 0;
	if (c->rx_len >= (int) sizeof(c->rx_fifo))
		return 0;

	c->rx_fifo[c->rx_len++] = ch;
	zs_update(d);
	return 1;
}


/*****************************************************************************/
/*  Reset and tick  */


static void ip12_reset(struct ip12_data *d)
{
	int nr;

	d->reset_pending = 0;

	d->cpu_config = 0;
	if (d->gr1 != NULL)
		dev_sgi_gr1_reset_line(d->gr1, 0);
	d->memcfg[0] = d->memcfg[1] = 0;
	d->parerr = 0;
	d->lio_imr = 0;
	d->vme_imr[0] = d->vme_imr[1] = 0;
	d->scsi_ctrl = 0;
	d->dsp_miscsr = 0x01;		/*  the DSP starts in reset  */
	d->dsp_cintstat = d->dsp_cintmask = 0;
	dsp_reset(d, 1);
	ip12_enet_reset(d);
	d->enet_reset = 0;
	ip12_lio_set(d, LIO_ENET, 0);
	ip12_lio_update(d);

	for (nr = 0; nr < 3; nr++) {
		memset(&d->pit[nr], 0, sizeof(d->pit[nr]));
		if (nr < 2)
			pit_ack(d, nr);
	}

	eeprom_lines(d, 0, 0);
}


DEVICE_TICK(sgi_ip12)
{
	struct ip12_data *d = (struct ip12_data *) extra;
	double host_time;
	int nr;

	if (d->reset_pending) {
		ip12_reset(d);
		if (d->parity_bad != NULL)
			memset(d->parity_bad, 0, d->parity_ram / 8);
		d->parity_n_bad = 0;
		ip12_parity_update(cpu, d);
		mips_cpu_reset(cpu);
		return;
	}

	if (d->parity_active)
		ip12_parity_update(cpu, d);

	if (d->gr1 != NULL) {
		/*  The status bit is 1 during the retrace, for one tick
		    (0.5 ms).  IRIX's interrupt handler waits 125 us for it;
		    if it doesn't come, IRIX 5.3 leaves the color map and
		    the display modes as they are.  */
		if (dev_sgi_gr1_tick(cpu, d->gr1)) {
			d->vme_isr |= VME_ISR_VRSTAT;
			ip12_lio_set(d, LIO_VR, 1);
		} else
			d->vme_isr &= ~VME_ISR_VRSTAT;
	}

	if (d->gdma_active)
		ip12_gdma_run(d, cpu);

	ip12_enet_tick(d, cpu);

	dsp_run_to(d, cpu, d->pit_now);

	for (nr = 0; nr < N_DUARTS * 2; nr++) {
		struct zs_channel *c = &d->zs[nr >> 1].ch[nr & 1];
		if (c->tx_busy) {
			c->tx_busy = 0;
			c->tx_pending = 1;
		}
	}
	zs_update(d);

	host_time = pit_host_time(d);
	if (d->pit_hold > 0) {
		/*  Only the time of the instructions goes by:  */
		uint64_t now = pit_instrs(cpu);
		int64_t n = (int64_t) (now - d->pit_instrs);
		double t = n > 0? n * PIT_INSTR_TIME : 0.0;

		d->pit_hold --;
		d->pit_now += t;
		host_time = d->pit_now;
		if (d->pit_hold == 0) {
			/*  The host's time from now on goes on from here:  */
			struct timeval now_tv;
			int64_t usec;

			gettimeofday(&now_tv, NULL);
			usec = (int64_t) (d->pit_now * 1000000.0);
			d->pit_epoch.tv_sec = now_tv.tv_sec - usec / 1000000;
			d->pit_epoch.tv_usec = now_tv.tv_usec - usec % 1000000;
			if (d->pit_epoch.tv_usec < 0) {
				d->pit_epoch.tv_sec --;
				d->pit_epoch.tv_usec += 1000000;
			}
		}
	} else if (host_time > d->pit_now + PIT_MAX_CATCH_UP) {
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

	pit_catch_up(d);

	for (nr = 0; nr < 2; nr++)
		if (d->pit[nr].pending > 0 && !d->timer_asserted[nr]) {
			d->pit[nr].pending --;
			d->timer_asserted[nr] = 1;
			INTERRUPT_ASSERT(d->irq_timer[nr]);
		}
}


/*****************************************************************************/
/*  HPC1 SCSI DMA  */


/*
 *  The descriptors are three words: the byte count (13 bits), the buffer
 *  address with the end-of-chain bit 31, and the next descriptor.  A start
 *  loads the descriptor at the next descriptor pointer.
 */
static void ip12_scsi_load(struct ip12_data *d, struct cpu *cpu)
{
	uint32_t a = d->scsi_nbdp & 0x0fffffff;
	uint32_t w0 = ip12_dma_word(d, cpu, a);
	uint32_t w1 = ip12_dma_word(d, cpu, a + 4);
	uint32_t w2 = ip12_dma_word(d, cpu, a + 8);

	d->scsi_bc = w0 & 0x1fff;
	d->scsi_eox = (w1 >> 31) & 1;
	d->scsi_cbp = w1 & 0x0fffffff;
	d->scsi_nbdp = w2 & 0x0fffffff;

	debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
	    "SCSI DMA descriptor at 0x%08x: %i bytes at 0x%08x%s, next 0x%08x",
	    a, d->scsi_bc, d->scsi_cbp, d->scsi_eox? " (end)" : "",
	    d->scsi_nbdp);
}

static void ip12_scsi_dma(void *extra, struct cpu *cpu, unsigned char *buf,
	size_t len, int to_memory)
{
	struct ip12_data *d = (struct ip12_data *) extra;

	debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
	    "SCSI DMA: %i bytes %s memory, ctrl 0x%02x",
	    (int) len, to_memory? "to" : "from", d->scsi_ctrl);

	while (len > 0) {
		size_t n;

		if (!(d->scsi_ctrl & SCSI_STARTDMA)) {
			if (!to_memory)
				memset(buf, 0, len);
			return;
		}

		if (d->scsi_bc == 0) {
			if (d->scsi_eox) {
				d->scsi_ctrl &= ~SCSI_STARTDMA;
				continue;
			}
			ip12_scsi_load(d, cpu);
			continue;
		}

		n = d->scsi_bc;
		if (n > len)
			n = len;
		ip12_dma_rw(d, cpu, d->scsi_cbp, buf, n, to_memory);
		buf += n;
		len -= n;
		d->scsi_cbp += n;
		d->scsi_bc -= n;
	}

	if (d->scsi_bc == 0 && d->scsi_eox)
		d->scsi_ctrl &= ~SCSI_STARTDMA;
}


/*****************************************************************************/
/*  Registers  */


static uint32_t ip12_read(struct cpu *cpu, struct ip12_data *d, uint32_t addr,
	uint32_t mask)
{
	uint32_t odata = 0;

	if ((addr >= 0x1fbe0000 && addr < 0x1fc00000) ||
	    (addr >= 0x1fb80180 && addr < 0x1fb801b8))
		dsp_sync(d, cpu);

	if (ip12_is_enet(addr))
		return ip12_enet_read(d, addr - 0x1fb80000);

	/*  Z8530s: four registers each, in the last byte of a word:  */
	if (addr >= 0x1fb80d00 && addr < 0x1fb80d40) {
		int n = (addr - 0x1fb80d00) >> 2;
		if (mask & 0xff)
			odata = zs_read(d, n >> 2, (n >> 1) & 1, n & 1);
		return odata;
	}

	if (addr >= 0x1fb80e00 && addr < 0x1fb80e80) {
		if (mask & 0xff)
			odata = dev_dp8573_read(d->rtc, (addr >> 2) & 31);
		return odata;
	}

	if (addr >= 0x1fb801f0 && addr < 0x1fb80200) {
		if (mask & 0xff)
			odata = pit_read(cpu, d, (addr >> 2) & 3);
		return odata;
	}

	if (addr >= 0x1fbe0000 && addr < 0x1fc00000)
		return d->dsp_ram[(addr - 0x1fbe0000) >> 2];

	if (addr >= 0x1fa10000 && addr < 0x1fa10008) {
		odata = d->memcfg[(addr >> 2) & 1];
		return odata;
	}

	switch (addr) {

	case 0x1fa00000:
		odata = d->cpu_config;
		break;
	case 0x1fa00004:
		odata = d->sys_mode;
		break;
	case 0x1fa00008:
		odata = d->sysid;
		break;

	case 0x1fa10200:
		odata = d->parerr;
		break;
	case 0x1fa10204:
		odata = d->cpu_par_addr;
		break;
	case 0x1fa10208:
		odata = d->dma_par_addr;
		break;

	case 0x1fa20000: case 0x1fa20004: case 0x1fa20008: case 0x1fa2000c:
		odata = d->gio_reg[(addr >> 2) & 3];
		break;

	case 0x1fa80004: case 0x1fa80008: case 0x1fa8000c:
		odata = d->tw_reg[(addr >> 2) & 3];
		break;

	case 0x1faa0000: case 0x1faa0004: case 0x1faa0008:
	case 0x1faa000c: case 0x1faa0010: case 0x1faa0014:
		odata = d->gdma_reg[(addr - 0x1faa0000) >> 2];
		break;

	/*  HPC1:  */
	case 0x1fb80000:	/*  HPC ID  */
		break;
	case 0x1fb80088:
		odata = d->scsi_bc;
		break;
	case 0x1fb8008c:
		odata = d->scsi_cbp | (d->scsi_eox << 31);
		break;
	case 0x1fb80090:
		odata = d->scsi_nbdp;
		break;
	case 0x1fb80094:
		odata = d->scsi_ctrl;
		break;

	case 0x1fb80120:	/*  WD33C93 auxiliary status (0x122)  */
		if (mask & 0x0000ff00)
			odata = dev_wd33c93_aux_r(d->scsi) << 8;
		break;
	case 0x1fb80124:	/*  WD33C93 data (0x126)  */
		if (mask & 0x0000ff00)
			odata = dev_wd33c93_reg_r(cpu, d->scsi) << 8;
		break;

	case 0x1fb801bc:
		if (mask & 0xff)
			odata = (d->aux & ~AUX_SER_TO_CPU) |
			    (d->eeprom.dout? AUX_SER_TO_CPU : 0);
		break;

	/*  INT2:  */
	case 0x1fb801c0:
		odata = d->lio_isr & 0xff;
		break;
	case 0x1fb801c4:
		odata = d->lio_imr & 0xff;
		break;
	case 0x1fb801c8:
		odata = d->lio_isr >> 8;
		break;
	case 0x1fb801cc:
		odata = d->lio_imr >> 8;
		break;
	case 0x1fb801d0:
		odata = d->vme_isr;
		break;
	case 0x1fb801d4:
		odata = d->vme_imr[0];
		break;
	case 0x1fb801d8:
		odata = d->vme_imr[1];
		break;
	case 0x1fb801dc:
		odata = d->port_config;
		break;
	case 0x1fb801e0:	/*  timer acknowledge  */
		break;

	case 0x1fbd0000:	/*  board revision  */
		break;

	case 0x1fb80194:	/*  HPC1COUNTER  */
		odata = dsp_counter(d);
		break;
	case 0x1fb80198:	/*  HPC1HANDTX  */
		odata = d->dsp_handtx;
		/*  The DSP sees that the CPU has read it:  */
		d->dsp_intstat |= 0x20;
		ip12_dsp_update(d);
		break;
	case 0x1fb8019c:	/*  HPC1HANDRX  */
		odata = d->dsp_handrx;
		break;
	case 0x1fb801a0:	/*  HPC1CINTSTAT  */
		odata = d->dsp_cintstat;
		break;
	case 0x1fb801a4:	/*  HPC1CINTMASK  */
		odata = d->dsp_cintmask;
		break;
	case 0x1fb801b0:	/*  HPC1MISCSR  */
		odata = d->dsp_miscsr;
		break;

	default:
		if (addr >= 0x1fb80000 && addr < 0x1fb80200) {
			odata = d->hpc_reg[(addr - 0x1fb80000) >> 2];
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
			    "HPC read from 0x%08x (mask 0x%08x): 0x%08x",
			    addr, mask, odata);
			break;
		}
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "unimplemented read from 0x%08x (mask 0x%08x)",
		    addr, mask);
	}

	return odata;
}


static void ip12_write(struct cpu *cpu, struct ip12_data *d, uint32_t addr,
	uint32_t idata, uint32_t mask)
{
	if ((addr >= 0x1fbe0000 && addr < 0x1fc00000) ||
	    (addr >= 0x1fb80180 && addr < 0x1fb801b8))
		dsp_sync(d, cpu);

	if (ip12_is_enet(addr)) {
		uint32_t off = addr - 0x1fb80000;
		if (mask != 0xffffffff)
			idata = (ip12_enet_read(d, off) & ~mask) |
			    (idata & mask);
		ip12_enet_write(d, cpu, off, idata);
		return;
	}

	if (addr >= 0x1fb80d00 && addr < 0x1fb80d40) {
		int n = (addr - 0x1fb80d00) >> 2;
		if (mask & 0xff)
			zs_write(d, n >> 2, (n >> 1) & 1, n & 1, idata);
		return;
	}

	if (addr >= 0x1fb80e00 && addr < 0x1fb80e80) {
		if (mask & 0xff)
			dev_dp8573_write(d->rtc, (addr >> 2) & 31, idata);
		return;
	}

	if (addr >= 0x1fb801f0 && addr < 0x1fb80200) {
		if (mask & 0xff)
			pit_write(cpu, d, (addr >> 2) & 3, idata);
		return;
	}

	if (addr >= 0x1fbe0000 && addr < 0x1fc00000) {
		uint32_t *p = &d->dsp_ram[(addr - 0x1fbe0000) >> 2];
		*p = ((*p & ~mask) | (idata & mask)) & 0xffffff;
		if (d->dsp_debug) {
			uint32_t i = (addr - 0x1fbe0000) >> 2;
			if (d->dsp_hw_n++ == 0)
				d->dsp_hw_lo = d->dsp_hw_hi = i;
			if (i < d->dsp_hw_lo) d->dsp_hw_lo = i;
			if (i > d->dsp_hw_hi) d->dsp_hw_hi = i;
		}
		return;
	}

	if (addr >= 0x1fa10000 && addr < 0x1fa10008) {
		uint32_t *p = &d->memcfg[(addr >> 2) & 1];
		*p = (*p & ~mask) | (idata & mask);
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "memcfg%i = 0x%08x", (addr >> 2) & 1, *p);
		return;
	}

	switch (addr) {

	case 0x1fa00000:
		if (!(mask & 0xffff))
			break;
		d->cpu_config = (d->cpu_config & ~mask) | (idata & mask);
		if (!(d->cpu_config & CONFIG_GDE))
			ip12_lio_set(d, LIO_GDMA, 0);
		if (d->cpu_config & CONFIG_INIT) {
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_INFO,
			    "system reset");
			d->reset_pending = 1;
		}
		if (d->gr1 != NULL)
			dev_sgi_gr1_reset_line(d->gr1,
			    (d->cpu_config & CONFIG_GRRESET)? 1 : 0);
		ip12_parity_update(cpu, d);
		break;
	case 0x1fa00004:
		d->sys_mode = idata;
		break;

	case 0x1fa10100:	/*  refresh timer  */
		break;

	case 0x1fa10210:	/*  clear parity error  */
		d->parerr = 0;
		break;

	case 0x1fa20000: case 0x1fa20004: case 0x1fa20008: case 0x1fa2000c:
		d->gio_reg[(addr >> 2) & 3] = idata;
		break;

	case 0x1fa70000:
		break;
	case 0x1fa80004: case 0x1fa80008: case 0x1fa8000c:
		d->tw_reg[(addr >> 2) & 3] = idata;
		break;

	case 0x1fa90000:	/*  VME read-modify-write  */
		d->sysid ^= SID_VMERMW;
		break;

	case 0x1faa0000: case 0x1faa0004: case 0x1faa0008:
	case 0x1faa000c: case 0x1faa0010: case 0x1faa0014:
		d->gdma_reg[(addr - 0x1faa0000) >> 2] = idata;
		break;
	case 0x1faa0100:	/*  start graphics DMA  */
		d->sysid &= ~SID_GDMARDY;
		ip12_lio_set(d, LIO_GDMA, 0);
		ip12_gdma_load(d, cpu, d->gdma_reg[GDMA_REG_DABR] & 0x1fffffff);
		d->gdma_active = 1;
		ip12_gdma_run(d, cpu);
		break;

	/*  HPC1:  */
	case 0x1fb80088:
		d->scsi_bc = idata & 0x1fff;
		break;
	case 0x1fb8008c:
		d->scsi_cbp = idata & 0x0fffffff;
		d->scsi_eox = (idata >> 31) & 1;
		break;
	case 0x1fb80090:
		d->scsi_nbdp = idata & 0x0fffffff;
		break;
	case 0x1fb80094:
		if ((idata & SCSI_RESET? 1 : 0) != d->scsi_reset) {
			d->scsi_reset = idata & SCSI_RESET? 1 : 0;
			dev_wd33c93_reset_line(d->scsi, d->scsi_reset);
		}
		if ((idata & SCSI_STARTDMA) && !(d->scsi_ctrl & SCSI_STARTDMA))
			ip12_scsi_load(d, cpu);
		d->scsi_ctrl = idata & (SCSI_TO_MEM | SCSI_STARTDMA);
		break;

	case 0x1fb80120:
		if (mask & 0x0000ff00)
			dev_wd33c93_addr_w(d->scsi, idata >> 8);
		break;
	case 0x1fb80124:
		if (mask & 0x0000ff00)
			dev_wd33c93_reg_w(cpu, d->scsi, idata >> 8);
		break;

	case 0x1fb801bc:
		if (mask & 0xff) {
			d->aux = idata;
			d->eeprom.di = (d->aux & AUX_CPU_TO_SER)? 1 : 0;
			d->eeprom.pre = (d->aux & AUX_NVRAM_PRE)? 1 : 0;
			eeprom_lines(d, (d->aux & AUX_CONSOLE_CS)? 1 : 0,
			    (d->aux & AUX_SERCLK)? 1 : 0);
		}
		break;

	case 0x1fb801c4:
		if (mask & 0xff) {
			d->lio_imr = (d->lio_imr & 0xff00) | (idata & 0xff);
			ip12_lio_update(d);
		}
		break;
	case 0x1fb801cc:
		if (mask & 0xff) {
			d->lio_imr = (d->lio_imr & 0x00ff) |
			    ((idata & 0xff) << 8);
			ip12_lio_update(d);
		}
		break;
	case 0x1fb801d4:
		d->vme_imr[0] = idata;
		break;
	case 0x1fb801d8:
		d->vme_imr[1] = idata;
		break;
	case 0x1fb801dc:
		if (mask & 0xff) {
			/*  Clearing the retrace interrupt:  */
			if ((d->port_config & 0x08) && !(idata & 0x08))
				ip12_lio_set(d, LIO_VR, 0);
			d->port_config = idata;
		}
		break;
	case 0x1fb801e0:
		if (mask & 0xff) {
			if (idata & 1)
				pit_ack(d, 0);
			if (idata & 2)
				pit_ack(d, 1);
		}
		break;

	case 0x1fb80198:	/*  HPC1HANDTX: written by the DSP  */
		break;
	case 0x1fb8019c:	/*  HPC1HANDRX  */
		d->dsp_handrx = idata;
		if (d->dsp_debug > 1)
			fprintf(stderr, "[ dsp: HANDRX %04x ]\n",
			    idata & 0xffff);
		/*  An interrupt to the DSP (its INTSTAT bit 7):  */
		d->dsp_intstat |= 0x80;
		ip12_dsp_update(d);
		break;
	case 0x1fb80190:	/*  HPC1DMACTRL  */
		HPC1_DSP_REG(DSPR_DMACTRL) = idata & 7;
		if (idata & 1) {
			d->dsp_cpu = cpu;
			if (d->dsp_running)
				dsp_dma_start(d, 1);
			else {
				d->dsp_dma_from_host = 1;
				dsp_dma_finish(d);
			}
		}
		break;
	case 0x1fb801a0:	/*  HPC1CINTSTAT: writing 0 clears a bit  */
		d->dsp_cintstat &= idata;
		ip12_dsp_update(d);
		break;
	case 0x1fb801a4:	/*  HPC1CINTMASK  */
		d->dsp_cintmask = idata & 7;
		ip12_dsp_update(d);
		break;
	case 0x1fb801b0:	/*  HPC1MISCSR  */
		if (d->dsp_debug) {
			fprintf(stderr, "[ dsp: MISCSR %02x -> %02x; %u SRAM "
			    "writes %04x-%04x ]\n", d->dsp_miscsr, idata & 0xff,
			    d->dsp_hw_n, d->dsp_hw_lo, d->dsp_hw_hi);
			d->dsp_hw_n = 0;
		}
		if (idata & 0x01) {
			dsp_reset(d, 1);
			d->dsp_cintstat = 0;
		} else if (d->dsp_miscsr & 0x01) {
			d->dsp_miscsr = idata & 0xff;
			dsp_reset(d, 0);		/*  out of reset  */
		}
		d->dsp_miscsr = idata & 0xff;
		ip12_dsp_update(d);
		break;

	default:
		if (addr >= 0x1fb80000 && addr < 0x1fb80200) {
			uint32_t *p = &d->hpc_reg[(addr - 0x1fb80000) >> 2];
			*p = (*p & ~mask) | (idata & mask);
			debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
			    "HPC write to 0x%08x: 0x%08x (mask 0x%08x)",
			    addr, idata, mask);
			break;
		}
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "unimplemented write to 0x%08x: 0x%08x (mask 0x%08x)",
		    addr, idata, mask);
	}
}


/*
 *  An interrupt that a write raises is taken before the next instruction,
 *  as on the real CPU.  (The emulator otherwise looks at interrupts between
 *  runs of many instructions; IRIX's serial driver enables its transmit
 *  interrupt, and turns it off again a few instructions later unless the
 *  interrupt handler has started the output meanwhile.)
 */
static void ip12_interrupt_now(struct cpu *cpu)
{
	uint32_t status = cpu->cd.mips.coproc[0]->reg[COP0_STATUS];
	uint32_t cause = cpu->cd.mips.coproc[0]->reg[COP0_CAUSE];
	int64_t low_pc;

	if (!(status & STATUS_IE) || !(status & cause & STATUS_IM_MASK) ||
	    cpu->delay_slot || !cpu->running)
		return;

	low_pc = ((size_t)cpu->cd.mips.next_ic - (size_t)
	    cpu->cd.mips.cur_ic_page) / sizeof(struct mips_instr_call);
	if (low_pc < 0 || low_pc > MIPS_IC_ENTRIES_PER_PAGE)
		return;

	cpu->pc &= ~((MIPS_IC_ENTRIES_PER_PAGE-1) <<
	    MIPS_INSTR_ALIGNMENT_SHIFT);
	cpu->pc += (low_pc << MIPS_INSTR_ALIGNMENT_SHIFT);
	mips_cpu_exception(cpu, EXCEPTION_INT, 0, 0, 0, 0, 0, 0);
}


DEVICE_ACCESS(sgi_ip12)
{
	struct ip12_data *d = (struct ip12_data *) extra;
	uint32_t addr = IP12_IO_BASE + relative_addr;
	int first = addr & 3;
	uint32_t mask = 0, word = 0;
	size_t i;

	/*  A second HPC is not there:  */
	if (addr >= 0x1fb00000 && addr < 0x1fb80000)
		return 0;

	if (first + len > 4) {
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_ERROR,
		    "unaligned access to 0x%08x, len %i", addr, (int) len);
		return 0;
	}

	for (i = 0; i < len; i++)
		mask |= 0xff000000U >> ((first + i) * 8);

	if (writeflag == MEM_WRITE) {
		for (i = 0; i < len; i++)
			word |= data[i] << ((3 - first - i) * 8);
		ip12_write(cpu, d, addr & ~3, word, mask);
		ip12_interrupt_now(cpu);
	} else {
		word = ip12_read(cpu, d, addr & ~3, mask);
		for (i = 0; i < len; i++)
			data[i] = word >> ((3 - first - i) * 8);
	}

	return 1;
}


/*  The VME bus has no boards, and there are no other HPCs: bus errors.  */
DEVICE_ACCESS(sgi_ip12_buserr)
{
	struct ip12_data *d = (struct ip12_data *) extra;

	if (writeflag == MEM_WRITE) {
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
		    "write to nothing at 0x%08x", (int) relative_addr);
		return 1;
	}
	return 0;
}


DEVICE_ACCESS(sgi_ip12_nogfx)
{
	if (writeflag == MEM_READ)
		memset(data, 0, len);
	return 1;
}


DEVICE_ACCESS(sgi_ip12_gfx)
{
	struct ip12_data *d = (struct ip12_data *) extra;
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
 *  dev_sgi_ip12_init():
 *
 *  cpu_path is the path of the CPU's interrupts ("machine[0].cpu[0]").
 *  Returns the console handle of the first serial port.
 */
int dev_sgi_ip12_init(struct machine *machine, struct memory *mem,
	const char *cpu_path, unsigned char *macaddr)
{
	struct ip12_data *d;
	char tmpstr[300];
	int i, j;
	static const char *zs_names[N_DUARTS][2] = {
		{ "mouse", "keyboard" },
		{ "serial port 1", "serial port 2" },
		{ "serial port 3", "serial port 4" },
		{ NULL, NULL } };

	CHECK_ALLOCATION(d = (struct ip12_data *) malloc(sizeof(*d)));
	memset(d, 0, sizeof(*d));
	d->machine = machine;
	d->subsys = debugmsg_register_subsystem("sgi_ip12");
	d->nvram_file = machine->nvram_filename;

	/*  The CPU numbers its interrupts from 2:  */
	for (i = 0; i < 2; i++) {
		snprintf(tmpstr, sizeof(tmpstr), "%s.%i", cpu_path, 3 + i);
		INTERRUPT_CONNECT(tmpstr, d->irq_lio[i]);
	}
	snprintf(tmpstr, sizeof(tmpstr), "%s.5", cpu_path);
	INTERRUPT_CONNECT(tmpstr, d->irq_timer[0]);
	snprintf(tmpstr, sizeof(tmpstr), "%s.6", cpu_path);
	INTERRUPT_CONNECT(tmpstr, d->irq_timer[1]);

	for (i = 0; i < N_LIO; i++) {
		struct interrupt templ;
		snprintf(tmpstr, sizeof(tmpstr), "%s.3.ip12.%i", cpu_path, i);
		memset(&templ, 0, sizeof(templ));
		templ.line = 1 << i;
		templ.name = tmpstr;
		templ.extra = d;
		templ.interrupt_assert = ip12_lio_assert;
		templ.interrupt_deassert = ip12_lio_deassert;
		interrupt_handler_register(&templ);
	}

	/*  An FPU, and PIC revision 2:  */
	/*  SID_FPPRES is active low: IRIX's fp_find() takes 0 as present.  */
	d->sysid = 2 << SID_REV_SHIFT;

	eeprom_load(d, macaddr);
	d->eeprom.dout = 1;
	gettimeofday(&d->pit_epoch, NULL);

	dsp_init(d);
	d->dsp_miscsr = 0x01;		/*  the DSP starts in reset  */

	for (i = 0; i < N_DUARTS; i++)
		for (j = 0; j < 2; j++) {
			d->zs[i].ch[j].console_handle = -1;
			/*  With a display, DUART 0 has its keyboard and mouse:  */
			if (i == 0 && machine->display_md.in_use)
				continue;
			if (zs_names[i][j] != NULL)
				d->zs[i].ch[j].console_handle =
				    console_start_slave(machine,
				    zs_names[i][j], i == 1 && j == 0);
		}

	snprintf(tmpstr, sizeof(tmpstr), "%s.3.ip12.%i", cpu_path, LIO_SCSI);
	/*  A WD33C93A, as a 4D/35's hinv says.  (With a plain WD33C93, IRIX 5.3
	    breaks its own large writes: it negotiates after it has set the
	    transfer count.)  */
	d->scsi = dev_wd33c93_init(machine, tmpstr, 1, ip12_scsi_dma, d);

	d->rtc = dev_dp8573_init(machine, 1, 1970, d->nvram_file,
	    EEPROM_WORDS * 2);

	/*  The address IRIX gives the SEEQ is the EEPROM's:  */
	for (i = 0; i < 6; i++)
		d->nic.mac_address[i] = d->eeprom.word[(122 + i) / 2] >>
		    ((i & 1)? 0 : 8);
	if (machine->emul->net != NULL)
		net_add_nic(machine->emul->net, &d->nic);

	memory_device_register(mem, "sgi_ip12", IP12_IO_BASE, IP12_IO_LENGTH,
	    dev_sgi_ip12_access, d, DM_DEFAULT, NULL);
	memory_device_register(mem, "sgi_ip12_vme", IP12_VME_BASE,
	    IP12_VME_LENGTH, dev_sgi_ip12_buserr_access, d, DM_DEFAULT, NULL);
	memory_device_register(mem, "sgi_ip12_gio", IP12_GIO_BASE,
	    IP12_GIO_LENGTH, dev_sgi_ip12_buserr_access, d, DM_DEFAULT, NULL);

	if (machine->display_md.in_use) {
		char tmpstr2[300];

		snprintf(tmpstr, sizeof(tmpstr), "%s.3.ip12.%i", cpu_path,
		    LIO_GE);
		snprintf(tmpstr2, sizeof(tmpstr2), "%s.3.ip12.%i", cpu_path,
		    LIO_FIFO);
		d->gr1 = dev_sgi_gr1_init(machine, mem, tmpstr, tmpstr2);
		dev_sgi_gr1_reset_line(d->gr1, 0);
		d->lio_isr |= 1 << LIO_GR1MODE;

		memory_device_register(mem, "sgi_ip12_gfx", IP12_GFX_BASE,
		    IP12_GFX_LENGTH, dev_sgi_ip12_gfx_access, d, DM_DEFAULT,
		    NULL);
	} else
		memory_device_register(mem, "sgi_ip12_gfx", IP12_GFX_BASE,
		    IP12_GFX_LENGTH, dev_sgi_ip12_nogfx_access, d, DM_DEFAULT,
		    NULL);

	machine_add_tickfunction(machine, dev_sgi_ip12_tick, d,
	    IP12_TICK_SHIFT);

	if (machine->display_md.in_use) {
		d->kbd = dev_sgi_kbd_init_line(machine, ip12_kbd_receive, d);
		return dev_sgi_kbd_console_handle(d->kbd);
	}

	return d->zs[1].ch[0].console_handle;
}
