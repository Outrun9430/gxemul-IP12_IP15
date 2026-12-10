/*
 *  Copyright (C) 2003-2009  Anders Gavare.  All rights reserved.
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
 *  MIPS-specific memory routines. Included from cpu_mips.c.
 */

#include <sys/types.h>
#ifndef _WIN32
#include <sys/mman.h>
#endif


/*
 *  memory_cache_R3000():
 *
 *  R2000/R3000 specific cache handling.
 *
 *  The caches are emulated only while they are isolated (the status
 *  register's IsC bit), which is when a guest sizes, tests or flushes
 *  them.  Then no load or store reaches memory:
 *
 *	o)  A store of a whole word writes a cache line (lines are one word
 *	    long), and makes it valid for that address.  A store of a part
 *	    of a word makes the line invalid: this is how guests flush.
 *
 *	o)  A load returns what the line holds, whatever its address was,
 *	    and the status register's CM bit tells whether it was a miss
 *	    (the line is not valid, or for another address).
 *
 *	o)  With SwC (swap caches) set, this is done with the instruction
 *	    cache.
 *
 *  When the caches are not isolated, loads and stores go to memory, and
 *  the caches keep what they had.
 *
 *  Return value is 1 if a jump to do_return_ok is supposed to happen directly
 *  after this routine is finished, 0 otherwise.
 */
static void r3000_stale_isolated_store(struct cpu *cpu, int line,
	size_t len);

int memory_cache_R3000(struct cpu *cpu, int cache, uint64_t paddr,
	int writeflag, size_t len, unsigned char *data)
{
	uint64_t *status = &cpu->cd.mips.coproc[0]->reg[COP0_STATUS];
	struct r3000_cache_line *lines;
	uint32_t tag;
	int which, addr, line;
	unsigned int i;

	if (len > 4 || cache != CACHE_DATA)
		return 0;

	if (!(*status & MIPS1_ISOL_CACHES))
		return 0;

	which = *status & MIPS1_SWAP_CACHES? CACHE_INSTRUCTION : CACHE_DATA;
	addr = paddr & cpu->cd.mips.cache_mask[which];
	line = addr / cpu->cd.mips.cache_linesize[which];
	tag = paddr & ~(uint64_t) cpu->cd.mips.cache_mask[which];
	lines = (struct r3000_cache_line *) cpu->cd.mips.cache_tags[which];

	if (writeflag == MEM_READ) {
		for (i=0; i<len; i++)
			data[i] = cpu->cd.mips.cache[which][(addr+i) &
			    cpu->cd.mips.cache_mask[which]];

		*status &= ~MIPS1_CACHE_MISS;
		if (!lines[line].tag_valid || lines[line].tag_paddr != tag)
			*status |= MIPS1_CACHE_MISS;
	} else {
		for (i=0; i<len; i++)
			cpu->cd.mips.cache[which][(addr+i) &
			    cpu->cd.mips.cache_mask[which]] = data[i];

		lines[line].tag_paddr = tag;
		lines[line].tag_valid = len == 4;

		/*  The instruction cache: translations made from it are
		    out of date, and a whole word may differ from memory,
		    which code at cached addresses must then run:  */
		if (which == CACHE_INSTRUCTION) {
			cpu->cd.mips.icache_dirty = 1;
			if (len == 4)
				cpu->cd.mips.icache_until = cpu->ninstrs +
				    R3000_ICACHE_LIFETIME;
		}

		if (cpu->cd.mips.r3000_stale != NULL)
			r3000_stale_isolated_store(cpu, line, len);
	}

	return 1;
}


/*
 *  memory_r3000_stale():
 *
 *  A model of the one case where an R2000/R3000's data cache and memory
 *  are known to differ: a store through kseg1 (which does not go through
 *  the cache) to a word that the cache has.  The cache then keeps its
 *  (stale) word, and a cached load returns that, not what is in memory.
 *  Power-on tests check this (the SGI Personal IRIS PROM's data cache test).
 *
 *  Cached loads and stores are not seen here when they go straight to host
 *  memory.  So it is not known which words the cache really has, and this
 *  is assumed:
 *
 *	o)  A page of RAM which has had no cached access (since the last
 *	    flush of the whole cache) has nothing in the cache.
 *
 *	o)  Any other word is in the cache when a store through kseg1 hits
 *	    it.  The word then stays stale until a cached store to it (of a
 *	    whole word: cache and memory are the same again; of a part of
 *	    it: the cache line is invalid), until the line is flushed, or
 *	    until R3000_STALE_LIFETIME instructions have run (other words
 *	    have taken its cache line by then).
 *
 *  A guest which does not flush between such a store and a cached load
 *  can not rely on what it gets on a real machine either.
 *
 *  This is called by memory_rw, with the cache not isolated, for loads and
 *  stores of RAM.  Returns 1 if it has done a load.  *mapflags tells
 *  whether the page can be mapped for direct access (R3000_STALE_*).
 */
#define	R3000_STALE_LIFETIME	2000000

static void r3000_stale_remove(struct cpu *cpu, int line)
{
	struct r3000_stale *st = cpu->cd.mips.r3000_stale;

	if (!st->valid[line])
		return;

	st->valid[line] = 0;
	st->n_stale --;
	st->page_stale[st->paddr[line] >> 12] --;
}

static void r3000_iso_set(struct r3000_stale *st, int line, int on)
{
	if (st->iso[line] == on)
		return;
	st->iso[line] = on;
	st->n_iso += on? 1 : -1;
}

static void r3000_stale_isolated_store(struct cpu *cpu, int line, size_t len)
{
	struct r3000_stale *st = cpu->cd.mips.r3000_stale;

	r3000_stale_remove(cpu, line);

	/*  A whole word: the line now has a tag and data of its own  */
	r3000_iso_set(st, line, len == 4);
	if (len == 4)
		st->iso_when = cpu->ninstrs;

	if (len == 4) {
		st->flush_run = 0;
		return;
	}

	/*  A flush of the whole cache goes from line to line:  */
	if (line == st->flush_line + 1 || line == st->flush_line - 1)
		st->flush_run ++;
	else if (line != st->flush_line)
		st->flush_run = 1;
	st->flush_line = line;

	if (st->flush_run < st->n_lines)
		return;

	/*  The cache is empty.  Start again to find the pages that have
	    cached accesses:  */
	st->flush_run = 0;
	memset(st->page_cached, 0, st->n_pages);
	cpu->invalidate_translation_caches(cpu, 0, INVALIDATE_ALL);
}

int memory_r3000_stale(struct cpu *cpu, uint64_t vaddr, uint64_t paddr,
	int writeflag, size_t len, unsigned char *data, int *mapflags)
{
	struct r3000_stale *st = cpu->cd.mips.r3000_stale;
	int which = cpu->cd.mips.r3000_stale_swapped? CACHE_INSTRUCTION :
	    CACHE_DATA;
	uint32_t page = paddr >> 12, word = paddr & ~3;
	int line = (paddr & cpu->cd.mips.cache_mask[which]) >> 2;
	int64_t now = cpu->ninstrs;
	int expired;

	if (page >= st->n_pages)
		return 0;

	/*  Forget old stale words now and then:  */
	if (st->n_stale > 0 && now - st->last_sweep > R3000_STALE_LIFETIME) {
		int i;
		for (i = 0; i < st->n_lines; i++)
			if (st->valid[i] &&
			    now - st->when[i] > R3000_STALE_LIFETIME)
				r3000_stale_remove(cpu, i);
		st->last_sweep = now;
	}

	expired = st->valid[line] &&
	    now - st->when[line] > R3000_STALE_LIFETIME;

	if ((vaddr & 0xe0000000ULL) == 0xa0000000ULL) {
		/*  Not through the cache:  */
		unsigned char *p;

		if (!st->page_cached[page])
			return 0;

		*mapflags |= R3000_STALE_READONLY;

		if (writeflag == MEM_READ || len > 4)
			return 0;

		if (st->valid[line] && st->paddr[line] == word && !expired)
			return 0;

		/*  The cache keeps what memory has now:  */
		r3000_stale_remove(cpu, line);
		p = memory_paddr_to_hostaddr(cpu->mem, word, MEM_READ);
		if (p != NULL)
			memcpy(&st->value[line], p, sizeof(uint32_t));
		else
			st->value[line] = 0;
		st->paddr[line] = word;
		st->when[line] = now;
		st->valid[line] = 1;
		st->n_stale ++;
		if (st->page_stale[page] ++ == 0)
			cpu->invalidate_translation_caches(cpu,
			    paddr & ~0xfffULL, INVALIDATE_PADDR);

		return 0;
	}

	/*
	 *  Through the cache, while some lines have what isolated stores
	 *  of whole words put there (a cache test): no direct loads and
	 *  stores (the cache was isolated, so nothing is mapped now), and
	 *  a load of such a line hits (the cache's data) or misses (it
	 *  now has memory's word), which the status register's CM bit
	 *  tells, as the PROMs' cache tests check.  The lines are
	 *  forgotten after R3000_STALE_LIFETIME instructions.
	 */
	if (st->n_iso > 0 && len <= 4) {
		uint64_t *status = &cpu->cd.mips.coproc[0]->reg[COP0_STATUS];
		struct r3000_cache_line *lines = (struct r3000_cache_line *)
		    cpu->cd.mips.cache_tags[which];
		uint32_t mask = cpu->cd.mips.cache_mask[which];
		uint32_t tag = paddr & ~(uint64_t) mask;

		if (now - st->iso_when > R3000_STALE_LIFETIME) {
			memset(st->iso, 0, st->n_lines);
			st->n_iso = 0;
		} else {
			*mapflags |= R3000_STALE_NO_MAP;
			if (writeflag == MEM_READ)
				*status &= ~MIPS1_CACHE_MISS;
		}

		if (st->iso[line] && writeflag == MEM_READ) {
			if (lines[line].tag_valid &&
			    lines[line].tag_paddr == tag) {
				unsigned int i;
				for (i = 0; i < len; i++)
					data[i] = cpu->cd.mips.cache[
					    which][(paddr + i) & mask];
				return 1;
			}
			*status |= MIPS1_CACHE_MISS;
		}

		if (st->iso[line]) {
			/*  The line now has memory's word (or the stored one;
			    a store of part of a word makes it invalid):  */
			unsigned char *p = memory_paddr_to_hostaddr(cpu->mem,
			    word, MEM_READ);
			r3000_iso_set(st, line, 0);
			if (p != NULL)
				memcpy(cpu->cd.mips.cache[which] +
				    (word & mask), p, 4);
			if (writeflag == MEM_WRITE && len == 4)
				memcpy(cpu->cd.mips.cache[which] +
				    (word & mask), data, 4);
			lines[line].tag_paddr = tag;
			lines[line].tag_valid = writeflag == MEM_READ ||
			    len == 4;
		}
	}

	/*  Through the cache:  */
	if (!st->page_cached[page]) {
		/*  From now on, stores through kseg1 to this page must
		    come here:  */
		st->page_cached[page] = 1;
		cpu->invalidate_translation_caches(cpu, paddr & ~0xfffULL,
		    INVALIDATE_PADDR);
	}

	if (st->page_stale[page] == 0)
		return 0;

	*mapflags |= R3000_STALE_NO_MAP;

	if (!st->valid[line] || st->paddr[line] != word || len > 4)
		return 0;

	if (expired) {
		r3000_stale_remove(cpu, line);
		return 0;
	}

	if (writeflag == MEM_READ) {
		unsigned char *p = memory_paddr_to_hostaddr(cpu->mem, word,
		    MEM_READ);

		if (p == NULL || memcmp(p, &st->value[line], 4) != 0)
			debugmsg_cpu(cpu, SUBSYS_CPU, "r3000 cache",
			    VERBOSITY_DEBUG, "stale word at 0x%08x "
			    "(vaddr 0x%08x)", (int) word, (int) vaddr);

		memcpy(data, (unsigned char *) &st->value[line] + (paddr & 3),
		    len);
		return 1;
	}

	/*  A store makes the cache line the same as memory, or invalid:  */
	r3000_stale_remove(cpu, line);
	return 0;
}


#define TRANSLATE_ADDRESS	translate_v2p_mmu3k
#define	V2P_MMU3K
#include "memory_mips_v2p.c"
#undef TRANSLATE_ADDRESS
#undef V2P_MMU3K

#define TRANSLATE_ADDRESS	translate_v2p_mmu8k
#define	V2P_MMU8K
#include "memory_mips_v2p.c"
#undef TRANSLATE_ADDRESS
#undef V2P_MMU8K

#define TRANSLATE_ADDRESS	translate_v2p_mmu10k
#define	V2P_MMU10K
#include "memory_mips_v2p.c"
#undef TRANSLATE_ADDRESS
#undef V2P_MMU10K

/*  Almost generic  :-)  */
#define TRANSLATE_ADDRESS	translate_v2p_mmu4100
#define	V2P_MMU4100
#include "memory_mips_v2p.c"
#undef TRANSLATE_ADDRESS
#undef V2P_MMU4100

#define TRANSLATE_ADDRESS	translate_v2p_generic
#include "memory_mips_v2p.c"


