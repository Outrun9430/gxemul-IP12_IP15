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
 *  COMMENT: Western Digital WD33C93 SCSI controller
 *
 *  The host reaches the chip through two ports: the address register
 *  (which reads as the auxiliary status register) and the register that
 *  the address selects; the address then goes up by one, except at the
 *  command, data and auxiliary status registers.
 *
 *  The chip is an initiator only.  The commands that the SGI PROMs and
 *  IRIX use are emulated:
 *
 *	Reset, Abort, Negate ACK, Assert ATN, Disconnect
 *	Select with and without ATN
 *	Select and Transfer with and without ATN, which runs a whole SCSI
 *	    command: Identify message, the CDB in the registers, the data
 *	    phase, status (left in the Target LUN register), and the
 *	    Command Complete message
 *	Transfer Info and Transfer Pad, for a phase at a time
 *
 *  Data moves through the board's DMA (a callback) when the control
 *  register selects a DMA mode, and otherwise a byte at a time through
 *  the data register, when the auxiliary status says DBR.
 *
 *  The target is GXemul's SCSI disk layer, which runs a command in one
 *  call; the phases of the bus are made from its result.  A target never
 *  disconnects in the middle of a command.  Only LUN 0 exists.
 *
 *  An interrupt is raised at the next tick after its cause or when the
 *  host next reads the auxiliary status, not during the host's write to
 *  the command register.
 *
 *  The status codes and the order of events follow the WD33C93 data sheet
 *  and MAME's machine/wd33c9x.cpp (by Tyson Smith).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cpu.h"
#include "devices.h"
#include "diskimage.h"
#include "interrupt.h"
#include "machine.h"
#include "memory.h"
#include "misc.h"


#define	WD_TICK_SHIFT		14

/*  Registers:  */
#define	WD_OWN_ID		0x00
#define	WD_CONTROL		0x01
#define	WD_TIMEOUT		0x02
#define	WD_CDB_1		0x03
#define	WD_TARGET_LUN		0x0f
#define	WD_COMMAND_PHASE	0x10
#define	WD_SYNC_TRANSFER	0x11
#define	WD_COUNT_MSB		0x12
#define	WD_COUNT		0x13
#define	WD_COUNT_LSB		0x14
#define	WD_DEST_ID		0x15
#define	WD_SOURCE_ID		0x16
#define	WD_SCSI_STATUS		0x17
#define	WD_COMMAND		0x18
#define	WD_DATA			0x19
#define	WD_QUEUE_TAG		0x1a
#define	WD_AUX_STATUS		0x1f

#define	OWN_ID_EAF		0x08	/*  enable advanced features  */
#define	CONTROL_EDI		0x08	/*  ending disconnect interrupt  */
#define	CONTROL_DM		0xe0	/*  DMA mode; 0 = polled  */

/*  Auxiliary status:  */
#define	AUX_DBR			0x01	/*  data buffer ready  */
#define	AUX_CIP			0x10	/*  command in progress  */
#define	AUX_BSY			0x20
#define	AUX_LCI			0x40	/*  last command ignored  */
#define	AUX_INT			0x80

/*  Commands:  */
#define	CMD_RESET		0x00
#define	CMD_ABORT		0x01
#define	CMD_ASSERT_ATN		0x02
#define	CMD_NEGATE_ACK		0x03
#define	CMD_DISCONNECT		0x04
#define	CMD_SELECT_ATN		0x06
#define	CMD_SELECT		0x07
#define	CMD_SELECT_ATN_XFER	0x08
#define	CMD_SELECT_XFER		0x09
#define	CMD_TRANSFER_PAD	0x19
#define	CMD_TRANSFER_INFO	0x20
#define	CMD_SBT			0x80	/*  single byte transfer  */

/*  SCSI status:  */
#define	ST_RESET		0x00
#define	ST_RESET_EAF		0x01
#define	ST_SELECT_OK		0x11
#define	ST_SELECT_XFER_OK	0x16
#define	ST_TRANSFER_OK		0x18	/*  + the phase now requested  */
#define	ST_MSG_IN_PAUSED	0x20
#define	ST_INVALID_COMMAND	0x40
#define	ST_SELECT_TIMEOUT	0x42
#define	ST_UNEXPECTED_PHASE	0x48	/*  + the phase  */
#define	ST_DISCONNECT		0x85
#define	ST_REQ			0x88	/*  + the phase  */

/*  Command phase register:  */
#define	CP_SELECTED		0x10
#define	CP_IDENTIFY		0x20
#define	CP_CDB_0		0x30
#define	CP_TRANSFER_COUNT	0x46
#define	CP_RECEIVE_STATUS	0x47
#define	CP_STATUS_RECEIVED	0x50
#define	CP_COMMAND_COMPLETE	0x60

/*  SCSI bus phases (MSG, C/D, I/O):  */
#define	PH_DATA_OUT		0
#define	PH_DATA_IN		1
#define	PH_COMMAND		2
#define	PH_STATUS		3
#define	PH_MSG_OUT		6
#define	PH_MSG_IN		7
#define	PH_FREE			-1

#define	N_IRQ_FIFO		4

struct wd33c93_data {
	struct machine	*machine;
	int		subsys;
	int		chip;		/*  0: 33C93, 1: 33C93A, 2: 33C93B  */
	int		id_base;	/*  its bus's first disk ID  */

	struct interrupt irq;
	int		irq_asserted;

	wd33c93_dma_t	dma;
	void		*dma_extra;

	uint8_t		addr;
	uint8_t		reg[32];
	uint8_t		aux;

	/*  Interrupt causes that wait for the host:  */
	uint8_t		irq_fifo[N_IRQ_FIFO];
	int		irq_fifo_len;

	/*  The command that runs:  */
	int		active;
	uint8_t		cmd;
	int		start_phase;	/*  of a Transfer Info command  */
	int		sbt_left;

	/*  The target:  */
	int		target;		/*  its ID, or -1 when bus free  */
	int		phase;
	int		ack_wait;	/*  a message was read; ACK is held  */
	unsigned char	reply[8];	/*  the target's answer to the  */
	size_t		reply_len;	/*  host's messages, if any  */
	size_t		reply_pos;
	struct scsi_transfer *xfer;
	unsigned char	cdb[16];
	size_t		cdb_len;
	size_t		pos;		/*  in the data  */
	unsigned char	msg_out[8];
	size_t		msg_out_len;
};


static uint32_t wd_count(struct wd33c93_data *d)
{
	return (d->reg[WD_COUNT_MSB] << 16) | (d->reg[WD_COUNT] << 8) |
	    d->reg[WD_COUNT_LSB];
}

static void wd_set_count(struct wd33c93_data *d, uint32_t count)
{
	d->reg[WD_COUNT_MSB] = count >> 16;
	d->reg[WD_COUNT] = count >> 8;
	d->reg[WD_COUNT_LSB] = count;
}


/*****************************************************************************/
/*  Interrupts  */


static void wd_irq_push(struct wd33c93_data *d, uint8_t status)
{
	if (d->irq_fifo_len < N_IRQ_FIFO)
		d->irq_fifo[d->irq_fifo_len++] = status;
}

/*  The command is over, with this status:  */
static void wd_finish(struct wd33c93_data *d, uint8_t status)
{
	d->active = 0;
	d->aux &= ~(AUX_BSY | AUX_CIP | AUX_DBR);
	wd_irq_push(d, status);
}

/*  Raises the next interrupt that waits, if the host has none now:  */
static void wd_irq_next(struct wd33c93_data *d)
{
	if (d->aux & AUX_INT || d->irq_fifo_len == 0)
		return;

	d->reg[WD_SCSI_STATUS] = d->irq_fifo[0];
	d->irq_fifo_len --;
	memmove(d->irq_fifo, d->irq_fifo + 1, d->irq_fifo_len);

	debugmsg(d->subsys, "", VERBOSITY_DEBUG, "interrupt, status 0x%02x",
	    d->reg[WD_SCSI_STATUS]);

	d->aux |= AUX_INT;
	if (!d->irq_asserted)
		INTERRUPT_ASSERT(d->irq);
	d->irq_asserted = 1;
}

DEVICE_TICK(wd33c93)
{
	wd_irq_next((struct wd33c93_data *) extra);
}


/*****************************************************************************/
/*  The target  */


static void tgt_free(struct wd33c93_data *d)
{
	if (d->xfer != NULL)
		scsi_transfer_free(d->xfer);
	d->xfer = NULL;
	d->target = -1;
	d->phase = PH_FREE;
	d->ack_wait = 0;
	d->reply_len = d->reply_pos = 0;
}

static int tgt_select(struct wd33c93_data *d, int id, int atn)
{
	tgt_free(d);

	if (!diskimage_exist(d->machine, id + d->id_base, DISKIMAGE_SCSI))
		return 0;

	d->target = id + d->id_base;
	d->xfer = scsi_transfer_alloc();
	d->cdb_len = 0;
	d->msg_out_len = 0;
	d->pos = 0;
	d->phase = atn? PH_MSG_OUT : PH_COMMAND;
	return 1;
}

static size_t cdb_length(uint8_t opcode)
{
	switch (opcode >> 5) {
	case 0:	return 6;
	case 1:
	case 2:	return 10;
	case 5:	return 12;
	}
	return 6;
}

/*  Runs the command, and goes to the phase that follows it:  */
static void tgt_execute(struct cpu *cpu, struct wd33c93_data *d)
{
	struct scsi_transfer *x = d->xfer;
	int res;

	if (x->cmd == NULL) {
		scsi_transfer_allocbuf(&x->cmd_len, &x->cmd, d->cdb_len, 0);
		memcpy(x->cmd, d->cdb, d->cdb_len);
	}

	res = diskimage_scsicommand(cpu, d->target, DISKIMAGE_SCSI, x);

	debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
	    "target %i: cdb %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x"
	    " -> %i, %i bytes in, %i bytes out, status 0x%02x", d->target,
	    d->cdb[0], d->cdb[1], d->cdb[2], d->cdb[3], d->cdb[4], d->cdb[5],
	    d->cdb[6], d->cdb[7], d->cdb[8], d->cdb[9], res,
	    x->data_in != NULL? (int) x->data_in_len : 0,
	    res == 2? (int) x->data_out_len : 0,
	    x->status != NULL? x->status[0] : 0xff);

	d->pos = 0;
	if (res == 2) {
		/*  The command needs data from the host first.  */
		size_t len = x->data_out_len;
		x->data_out_len = 0;
		scsi_transfer_allocbuf(&x->data_out_len, &x->data_out,
		    len, 1);
		d->phase = PH_DATA_OUT;
		return;
	}

	if (x->status == NULL) {
		scsi_transfer_allocbuf(&x->status_len, &x->status, 1, 0);
		x->status[0] = 0x02;		/*  check condition  */
	}
	if (x->msg_in == NULL) {
		scsi_transfer_allocbuf(&x->msg_in_len, &x->msg_in, 1, 1);
	}

	/*  A target sends no more than the command allows it to:  */
	if (x->data_in != NULL) {
		size_t alloc = x->data_in_len;

		switch (d->cdb[0]) {
		case SCSICMD_REQUEST_SENSE:
		case SCSICMD_INQUIRY:
		case SCSICMD_MODE_SENSE:
			alloc = d->cdb[4];
			break;
		case SCSICMD_MODE_SENSE10:
			alloc = (d->cdb[7] << 8) | d->cdb[8];
			break;
		}
		if (x->data_in_len > alloc)
			x->data_in_len = alloc;
	}

	if (res != 0 && x->data_in != NULL && x->data_in_len > 0)
		d->phase = PH_DATA_IN;
	else
		d->phase = PH_STATUS;
}

/*  How many bytes the target moves in this phase before it changes:  */
static size_t tgt_remaining(struct wd33c93_data *d)
{
	switch (d->phase) {
	case PH_DATA_IN:
		return d->xfer->data_in_len - d->pos;
	case PH_DATA_OUT:
		return d->xfer->data_out_len - d->pos;
	case PH_COMMAND:
		return d->cdb_len == 0? 1 :
		    cdb_length(d->cdb[0]) - d->cdb_len;
	case PH_FREE:
		return 0;
	}
	return 1;
}

/*  A byte from the host to the target:  */
static void tgt_put(struct cpu *cpu, struct wd33c93_data *d, uint8_t b)
{
	struct scsi_transfer *x = d->xfer;

	switch (d->phase) {

	case PH_MSG_OUT:
		/*  (The messages end when the host lets go of ATN: see
		    tgt_msg_out_end().)  */
		if (d->msg_out_len < sizeof(d->msg_out))
			d->msg_out[d->msg_out_len++] = b;
		break;

	case PH_COMMAND:
		if (d->cdb_len < sizeof(d->cdb))
			d->cdb[d->cdb_len++] = b;
		if (d->cdb_len >= cdb_length(d->cdb[0]))
			tgt_execute(cpu, d);
		break;

	case PH_DATA_OUT:
		x->data_out[d->pos++] = b;
		if (d->pos >= x->data_out_len) {
			x->data_out_offset = x->data_out_len;
			tgt_execute(cpu, d);
		}
		break;
	}
}

/*
 *  The host has sent its messages (Identify, and perhaps more).  To a
 *  synchronous data transfer request the target answers with the same
 *  message (it takes the host's period and offset; the driver of IRIX 3.3
 *  can't go on after another answer), and to other extended messages (a
 *  wide transfer request) with Message Reject.  Then it wants the command.
 */
static void tgt_msg_out_end(struct wd33c93_data *d)
{
	size_t i = 0;

	if (d->phase != PH_MSG_OUT)
		return;

	d->reply_len = d->reply_pos = 0;

	while (i < d->msg_out_len) {
		unsigned char *m = &d->msg_out[i];
		size_t len;

		if (m[0] != 0x01) {
			/*  Identify, or another message of one byte  */
			i ++;
			continue;
		}

		len = i + 1 < d->msg_out_len? m[1] : 0;
		if (len == 3 && i + 5 <= d->msg_out_len && m[2] == 0x01) {
			memcpy(d->reply, m, 5);
			d->reply_len = 5;
		} else {
			d->reply[0] = 0x07;
			d->reply_len = 1;
		}
		break;
	}

	d->msg_out_len = 0;
	d->phase = d->reply_len > 0? PH_MSG_IN : PH_COMMAND;
}

/*  A byte from the target to the host:  */
static uint8_t tgt_get(struct wd33c93_data *d)
{
	struct scsi_transfer *x = d->xfer;
	uint8_t b = 0;

	switch (d->phase) {

	case PH_DATA_IN:
		b = x->data_in[d->pos++];
		if (d->pos >= x->data_in_len)
			d->phase = PH_STATUS;
		break;

	case PH_STATUS:
		b = x->status[0];
		d->phase = PH_MSG_IN;
		break;

	case PH_MSG_IN:
		if (d->reply_len > 0)
			b = d->reply[d->reply_pos++];
		else
			b = x->msg_in[0];
		d->ack_wait = 1;
		break;
	}

	return b;
}

/*
 *  ACK goes away after a message byte: after its answer to the host's
 *  messages the target wants the command, and after Command Complete it
 *  leaves the bus.
 */
static void tgt_ack(struct wd33c93_data *d)
{
	if (!d->ack_wait)
		return;
	d->ack_wait = 0;

	if (d->reply_len > 0) {
		if (d->reply_pos >= d->reply_len) {
			d->reply_len = d->reply_pos = 0;
			d->phase = PH_COMMAND;
		}
		return;
	}

	tgt_free(d);
}

/*  Moves n bytes of a data phase through the board's DMA:  */
static void tgt_dma(struct cpu *cpu, struct wd33c93_data *d, size_t n)
{
	struct scsi_transfer *x = d->xfer;

	if (d->phase == PH_DATA_IN) {
		d->dma(d->dma_extra, cpu, x->data_in + d->pos, n, 1);
		d->pos += n;
		if (d->pos >= x->data_in_len)
			d->phase = PH_STATUS;
	} else {
		d->dma(d->dma_extra, cpu, x->data_out + d->pos, n, 0);
		d->pos += n;
		if (d->pos >= x->data_out_len) {
			x->data_out_offset = x->data_out_len;
			tgt_execute(cpu, d);
		}
	}
}


/*****************************************************************************/
/*  Commands  */


static int wd_is_sat(struct wd33c93_data *d)
{
	int cc = d->cmd & 0x7f;
	return cc == CMD_SELECT_ATN_XFER || cc == CMD_SELECT_XFER;
}

static int wd_phase_is_in(int phase)
{
	return phase == PH_DATA_IN || phase == PH_STATUS ||
	    phase == PH_MSG_IN;
}

/*
 *  wd_run():
 *
 *  Goes on with the command that runs, until it ends or waits for the
 *  host to read or write the data register.
 */
static void wd_run(struct cpu *cpu, struct wd33c93_data *d)
{
	int sat = wd_is_sat(d);
	int cc = d->cmd & 0x7f;
	size_t i, n;
	uint32_t count;

	while (d->active) {
		d->aux &= ~AUX_DBR;

		if (d->phase == PH_FREE) {
			wd_finish(d, ST_DISCONNECT);
			return;
		}

		if (sat) switch (d->phase) {

		case PH_MSG_OUT:
			tgt_put(cpu, d, 0x80 | (d->reg[WD_TARGET_LUN] & 7));
			tgt_msg_out_end(d);
			d->reg[WD_COMMAND_PHASE] = CP_IDENTIFY;
			continue;

		case PH_COMMAND:
			n = cdb_length(d->reg[WD_CDB_1]);
			if (d->chip > 0 && d->reg[WD_OWN_ID] & 0x0f &&
			    (d->reg[WD_CDB_1] >> 5) > 2)
				n = d->reg[WD_OWN_ID] & 0x0f;
			for (i = 0; i < n && d->phase == PH_COMMAND; i++)
				tgt_put(cpu, d, d->reg[WD_CDB_1 + i]);
			d->reg[WD_COMMAND_PHASE] = CP_CDB_0 + n;
			continue;

		case PH_STATUS:
			d->reg[WD_COMMAND_PHASE] = CP_RECEIVE_STATUS;
			d->reg[WD_TARGET_LUN] = tgt_get(d);
			d->reg[WD_COMMAND_PHASE] = CP_STATUS_RECEIVED;
			continue;

		case PH_MSG_IN:
			tgt_get(d);
			tgt_ack(d);
			d->reg[WD_COMMAND_PHASE] = CP_COMMAND_COMPLETE;
			wd_finish(d, ST_SELECT_XFER_OK);
			/*  Without "ending disconnect interrupt", the
			    disconnect is reported too:  */
			if (!(d->reg[WD_CONTROL] & CONTROL_EDI))
				wd_irq_push(d, ST_DISCONNECT);
			return;
		}

		/*  A phase of a Transfer command, or the data phase of
		    Select and Transfer:  */
		if (!sat && d->phase != d->start_phase) {
			wd_finish(d, ST_TRANSFER_OK | d->phase);
			return;
		}

		if (d->cmd & CMD_SBT && !sat)
			count = d->sbt_left;
		else
			count = wd_count(d);

		if (count == 0) {
			/*  The last message byte goes out without ATN:  */
			if (d->phase == PH_MSG_OUT && d->msg_out_len > 0) {
				tgt_msg_out_end(d);
				continue;
			}
			if (sat) {
				d->reg[WD_COMMAND_PHASE] = CP_TRANSFER_COUNT;
				wd_finish(d, ST_UNEXPECTED_PHASE | d->phase);
			} else
				wd_finish(d, ST_TRANSFER_OK | d->phase);
			return;
		}

		if (cc == CMD_TRANSFER_PAD) {
			/*  Zeroes out, or data in that goes nowhere:  */
			n = tgt_remaining(d);
			if (n > count)
				n = count;
			for (i = 0; i < n; i++)
				if (wd_phase_is_in(d->phase))
					tgt_get(d);
				else
					tgt_put(cpu, d, 0);
			wd_set_count(d, count - n);
			if (d->ack_wait) {
				wd_finish(d, ST_MSG_IN_PAUSED);
				return;
			}
			continue;
		}

		if (d->reg[WD_CONTROL] & CONTROL_DM && d->dma != NULL &&
		    !(d->cmd & CMD_SBT) &&
		    (d->phase == PH_DATA_IN || d->phase == PH_DATA_OUT)) {
			n = tgt_remaining(d);
			if (n > count)
				n = count;
			tgt_dma(cpu, d, n);
			wd_set_count(d, count - n);
			continue;
		}

		/*  The host moves the next byte:  */
		d->aux |= AUX_DBR;
		return;
	}
}

/*  The host has moved a byte through the data register:  */
static void wd_byte_done(struct cpu *cpu, struct wd33c93_data *d)
{
	d->aux &= ~AUX_DBR;

	if (d->cmd & CMD_SBT && !wd_is_sat(d))
		d->sbt_left = 0;
	else
		wd_set_count(d, wd_count(d) - 1);

	/*
	 *  The last byte of a transfer of messages from the target holds
	 *  ACK, and the command ends (the host can then refuse the message
	 *  before it lets go of ACK).  The chip lets go of ACK by itself
	 *  after the bytes before the last.
	 */
	if (d->ack_wait && !wd_is_sat(d)) {
		if (d->cmd & CMD_SBT || wd_count(d) == 0) {
			wd_finish(d, ST_MSG_IN_PAUSED);
			return;
		}
		tgt_ack(d);
	}

	wd_run(cpu, d);
}

static void wd_chip_reset(struct wd33c93_data *d)
{
	memset(&d->reg[WD_CONTROL], 0, WD_SOURCE_ID - WD_CONTROL);
	d->reg[WD_COMMAND] = 0;
	d->aux = 0;
	d->active = 0;
	d->irq_fifo_len = 0;
	tgt_free(d);

	if (d->irq_asserted)
		INTERRUPT_DEASSERT(d->irq);
	d->irq_asserted = 0;
}

static void wd_command(struct cpu *cpu, struct wd33c93_data *d, uint8_t cmd)
{
	int cc = cmd & 0x7f;
	int id = d->reg[WD_DEST_ID] & 7;

	debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_DEBUG,
	    "command 0x%02x (target %i, count %i, phase 0x%02x, control "
	    "0x%02x)", cmd, id, (int) wd_count(d), d->reg[WD_COMMAND_PHASE],
	    d->reg[WD_CONTROL]);

	if (cc == CMD_RESET) {
		wd_chip_reset(d);
		wd_irq_push(d, d->chip > 0 && d->reg[WD_OWN_ID] & OWN_ID_EAF?
		    ST_RESET_EAF : ST_RESET);
		return;
	}

	/*
	 *  After a selection, or after a message, the target asks for its
	 *  next phase, which is an interrupt.  A host that already knows
	 *  the phase sends the Transfer command without waiting for it;
	 *  then there is no such interrupt.
	 */
	if (cc == CMD_TRANSFER_INFO || cc == CMD_TRANSFER_PAD) {
		int i, n = 0;

		for (i = 0; i < d->irq_fifo_len; i++)
			if ((d->irq_fifo[i] & 0xf8) != ST_REQ)
				d->irq_fifo[n++] = d->irq_fifo[i];
		d->irq_fifo_len = n;

		if (d->aux & AUX_INT &&
		    (d->reg[WD_SCSI_STATUS] & 0xf8) == ST_REQ) {
			d->aux &= ~AUX_INT;
			if (d->irq_asserted)
				INTERRUPT_DEASSERT(d->irq);
			d->irq_asserted = 0;
		}
	}

	/*
	 *  A command while an interrupt waits is ignored, but the command
	 *  register holds it: the driver of IRIX 3.3 then reads it back,
	 *  takes the interrupt, and writes the same command again (Negate
	 *  ACK, after the answer to a synchronous request).  So the register
	 *  shows every command, also Abort, Assert ATN, Negate ACK and
	 *  Disconnect; only after Reset it is 0.  (This is inferred from that
	 *  driver, not checked against the data sheet.)
	 */
	d->reg[WD_COMMAND] = cmd;
	if (d->aux & AUX_INT) {
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_WARNING,
		    "command 0x%02x while an interrupt is pending", cmd);
		d->aux |= AUX_LCI;
		return;
	}
	d->aux &= ~AUX_LCI;

	switch (cc) {

	case CMD_ABORT:
		d->active = 0;
		d->aux &= ~(AUX_BSY | AUX_CIP | AUX_DBR);
		return;

	case CMD_ASSERT_ATN:
		return;

	case CMD_NEGATE_ACK:
		if (d->ack_wait) {
			tgt_ack(d);
			wd_irq_push(d, d->phase == PH_FREE? ST_DISCONNECT :
			    ST_REQ | d->phase);
		}
		return;

	case CMD_DISCONNECT:
		tgt_free(d);
		d->active = 0;
		d->aux &= ~(AUX_BSY | AUX_CIP | AUX_DBR);
		return;
	}

	d->cmd = cmd;
	d->active = 1;
	d->aux |= AUX_BSY;

	switch (cc) {

	case CMD_SELECT_ATN:
	case CMD_SELECT:
		if (!tgt_select(d, id, cc == CMD_SELECT_ATN)) {
			wd_finish(d, ST_SELECT_TIMEOUT);
			return;
		}
		d->reg[WD_COMMAND_PHASE] = CP_SELECTED;
		wd_finish(d, ST_SELECT_OK);
		/*  ... and the target asks for its first phase:  */
		wd_irq_push(d, ST_REQ | d->phase);
		return;

	case CMD_SELECT_ATN_XFER:
	case CMD_SELECT_XFER:
		/*  A new command, or one that goes on after an interrupt:  */
		if (d->target < 0) {
			if ((d->reg[WD_TARGET_LUN] & 7) != 0 ||
			    !tgt_select(d, id, cc == CMD_SELECT_ATN_XFER)) {
				wd_finish(d, ST_SELECT_TIMEOUT);
				return;
			}
			d->reg[WD_COMMAND_PHASE] = CP_SELECTED;
		}
		wd_run(cpu, d);
		return;

	case CMD_TRANSFER_INFO:
	case CMD_TRANSFER_PAD:
		if (d->target < 0) {
			wd_finish(d, ST_DISCONNECT);
			return;
		}
		d->start_phase = d->phase;
		d->sbt_left = 1;
		wd_run(cpu, d);
		return;

	default:
		debugmsg_cpu(cpu, d->subsys, "", VERBOSITY_ERROR,
		    "unimplemented command 0x%02x", cmd);
		wd_finish(d, ST_INVALID_COMMAND);
	}
}


/*****************************************************************************/
/*  The host's side  */


/*
 *  The address port reads as the auxiliary status register.  A host that
 *  polls it for an interrupt gets the interrupt now, not at the next tick.
 */
uint8_t dev_wd33c93_aux_r(struct wd33c93_data *d)
{
	wd_irq_next(d);
	return d->aux;
}

void dev_wd33c93_addr_w(struct wd33c93_data *d, uint8_t idata)
{
	d->addr = idata & 31;
}

uint8_t dev_wd33c93_reg_r(struct cpu *cpu, struct wd33c93_data *d)
{
	uint8_t odata;

	switch (d->addr) {

	case WD_DATA:
		if (!(d->aux & AUX_DBR) || !wd_phase_is_in(d->phase))
			return d->reg[WD_DATA];
		odata = d->reg[WD_DATA] = tgt_get(d);
		wd_byte_done(cpu, d);
		return odata;

	case WD_AUX_STATUS:
		return d->aux;

	case WD_COMMAND:
		return d->reg[WD_COMMAND];

	case WD_SCSI_STATUS:
		/*
		 *  Reading the status takes the interrupt away, unless
		 *  another cause waits (the disconnect that follows a
		 *  command, which hosts look for right away): then that
		 *  is the status now.
		 */
		odata = d->reg[WD_SCSI_STATUS];
		d->addr = (d->addr + 1) & 31;
		if (d->aux & AUX_INT && d->irq_fifo_len > 0) {
			d->reg[WD_SCSI_STATUS] = d->irq_fifo[0];
			d->irq_fifo_len --;
			memmove(d->irq_fifo, d->irq_fifo + 1,
			    d->irq_fifo_len);
			return odata;
		}
		d->aux &= ~AUX_INT;
		if (d->irq_asserted)
			INTERRUPT_DEASSERT(d->irq);
		d->irq_asserted = 0;
		return odata;
	}

	odata = d->reg[d->addr];
	d->addr = (d->addr + 1) & 31;
	return odata;
}

void dev_wd33c93_reg_w(struct cpu *cpu, struct wd33c93_data *d, uint8_t idata)
{
	switch (d->addr) {

	case WD_DATA:
		d->reg[WD_DATA] = idata;
		if (!(d->aux & AUX_DBR) || wd_phase_is_in(d->phase))
			return;
		tgt_put(cpu, d, idata);
		wd_byte_done(cpu, d);
		return;

	case WD_COMMAND:
		wd_command(cpu, d, idata);
		return;

	case WD_AUX_STATUS:
		return;

	case WD_SCSI_STATUS:
		break;

	case WD_QUEUE_TAG:
		if (d->chip == 2)
			d->reg[d->addr] = idata;
		break;

	default:
		d->reg[d->addr] = idata;
	}

	d->addr = (d->addr + 1) & 31;
}


/*
 *  dev_wd33c93_reset_line():
 *
 *  The chip's reset pin.  When it is let go, the chip interrupts with the
 *  status "reset".
 */
void dev_wd33c93_reset_line(struct wd33c93_data *d, int asserted)
{
	wd_chip_reset(d);
	memset(d->reg, 0, sizeof(d->reg));
	if (!asserted)
		wd_irq_push(d, ST_RESET);
}


/*
 *  dev_wd33c93_reg_selected():
 *
 *  The register that the host reads or writes next.
 */
int dev_wd33c93_reg_selected(struct wd33c93_data *d)
{
	return d->addr;
}


/*
 *  dev_wd33c93_irq_now():
 *
 *  Raises an interrupt that waits for the next tick at once, for a host that
 *  looks for it sooner than that.
 */
void dev_wd33c93_irq_now(struct wd33c93_data *d)
{
	wd_irq_next(d);
}


/*
 *  dev_wd33c93_init():
 *
 *  chip is 0 for a WD33C93, 1 for a WD33C93A, and 2 for a WD33C93B.  dma
 *  moves data between the chip and the memory that the board's DMA
 *  registers point to.
 */
struct wd33c93_data *dev_wd33c93_init(struct machine *machine,
	const char *irq_path, int chip, wd33c93_dma_t dma, void *dma_extra)
{
	struct wd33c93_data *d;

	CHECK_ALLOCATION(d = (struct wd33c93_data *) malloc(sizeof(*d)));
	memset(d, 0, sizeof(*d));
	d->machine = machine;
	d->subsys = debugmsg_register_subsystem("wd33c93");
	d->chip = chip;
	d->dma = dma;
	d->dma_extra = dma_extra;
	d->target = -1;
	d->phase = PH_FREE;

	INTERRUPT_CONNECT(irq_path, d->irq);

	machine_add_tickfunction(machine, dev_wd33c93_tick, d, WD_TICK_SHIFT);

	return d;
}


/*
 *  A second controller on its own bus: its disks are GXemul's SCSI disks
 *  id_base to id_base + 7.
 */
void dev_wd33c93_set_id_base(struct wd33c93_data *d, int id_base)
{
	d->id_base = id_base;
}
