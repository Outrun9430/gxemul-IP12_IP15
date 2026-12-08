#ifndef	DSP56K_H
#define	DSP56K_H

/*
 *  Motorola DSP56001 interpreter.
 *
 *  Written from the DSP56000/DSP56001 Digital Signal Processor User's
 *  Manual (Motorola, 1990).  Only what a DSP56001 running in mode 2
 *  with external memory needs is here: the core, the on-chip RAM, the
 *  interrupt controller, port B/C as GPIO, the SSI and the SCI timer.
 *  The host interface and the SCI serial port are not emulated, and
 *  there are no data ROMs (the programs this was written for do not
 *  use them).
 *
 *  The owner supplies external memory and the external Y peripherals
 *  through callbacks, and the SSI's serial clocks by calling
 *  dsp56k_ssi_tx() and dsp56k_ssi_rx() (asynchronous mode, separate
 *  clocks) or dsp56k_ssi_frame() (synchronous mode).
 */

#include <stdint.h>

#define	DSP_SPACE_P	0
#define	DSP_SPACE_X	1
#define	DSP_SPACE_Y	2

/*  Interrupt sources (index into dsp56k.pending).  */
#define	DSP_INT_RESET		0
#define	DSP_INT_STACK		1
#define	DSP_INT_ILLEGAL		2
#define	DSP_INT_SWI		3
#define	DSP_INT_IRQA		4
#define	DSP_INT_IRQB		5
#define	DSP_INT_SSI_RX		6
#define	DSP_INT_SSI_TX		7
#define	DSP_INT_SCI_TIMER	8
#define	DSP_NINT		9

struct dsp56k {
	/*  Data ALU  */
	uint32_t	x0, x1, y0, y1;		/*  24 bits each  */
	int64_t		a, b;			/*  56 bits, sign extended  */

	/*  Address generation unit  */
	uint16_t	r[8], n[8], m[8];

	/*  Program controller  */
	uint16_t	pc;
	uint16_t	sr;
	uint16_t	la, lc;
	uint8_t		omr;
	uint8_t		sp;			/*  UF SE P3..P0  */
	uint16_t	ssh[16], ssl[16];

	/*  On-chip memory  */
	uint32_t	pram[512];
	uint32_t	xram[256];
	uint32_t	yram[256];

	/*  On-chip peripherals (X:$FFC0-$FFFF)  */
	uint32_t	ipr, bcr;
	uint32_t	pbc, pbddr, pbd_out, pbd_in;
	uint32_t	pcc, pcddr, pcd_out, pcd_in;
	uint32_t	cra, crb, ssisr, ssi_tx, ssi_rx;
	uint32_t	ssi_rx_overruns, ssi_tx_underruns;	/*  counts  */
	int		ssi_tx_full;		/*  TX register written, not yet shifted  */
	uint32_t	scr, ssr, sccr;
	int64_t		sci_timer_cycles;	/*  cycles until next timer tick  */

	/*  Interrupt state  */
	int		pending[DSP_NINT];
	int		irqa_line;		/*  level of /IRQA (1 = asserted)  */
	int		fast_int;		/*  executing a fast interrupt  */
	uint16_t	fast_vector;
	uint16_t	fast_return;
	int		fast_level;
	int		int_inhibit;		/*  instructions before next arbitration  */

	/*  Execution state  */
	int		halted;			/*  in reset, or after STOP/illegal  */
	int		run_break;		/*  set by a callback: dsp56k_run()
						    returns after this instruction  */
	int		waiting;		/*  WAIT  */
	int64_t		cycles;			/*  instruction cycles executed  */
	int		cur_ipl;		/*  level of the last long interrupt  */

	/*  Owner callbacks  */
	void		*owner;
	uint32_t	(*ext_read)(void *owner, int space, uint16_t addr);
	void		(*ext_write)(void *owner, int space, uint16_t addr,
			    uint32_t value);
	/*  Port B/C output pins changed (value includes direction info).  */
	void		(*portb_write)(void *owner, uint32_t pbd, uint32_t pbddr);
	uint32_t	(*portb_read)(void *owner, uint32_t pbd_out,
			    uint32_t pbddr);

	/*  Debugging  */
	int		trace;
	uint32_t	illegal_count;
};

void dsp56k_init(struct dsp56k *d);
void dsp56k_reset(struct dsp56k *d, int mode);
int64_t dsp56k_run(struct dsp56k *d, int64_t cycles);
void dsp56k_set_irqa(struct dsp56k *d, int level);

/*
 *  One SSI frame: if the transmitter is enabled, *tx gets the word that
 *  was shifted out (returns bit 0 set); if the receiver is enabled, rx
 *  is shifted in (bit 1 set).
 */
int dsp56k_ssi_tx(struct dsp56k *d, uint32_t *tx);
int dsp56k_ssi_rx(struct dsp56k *d, uint32_t rx);
int dsp56k_ssi_frame(struct dsp56k *d, uint32_t rx, uint32_t *tx);

/*  Disassembler-free debug helpers.  */
void dsp56k_dump(struct dsp56k *d);

#endif	/*  DSP56K_H  */
