#ifdef quick_pc_to_pointers
#undef quick_pc_to_pointers
#endif
#ifdef QUICK_PC_TO_POINTERS_MIPS
#undef QUICK_PC_TO_POINTERS_MIPS
#endif

#ifdef MODE32
#ifdef DYNTRANS_M88K
#define	quick_pc_to_pointers(cpu) {					\
	uint32_t pc_tmp32 = cpu->pc;					\
	struct DYNTRANS_TC_PHYSPAGE *ppp_tmp = NULL;			\
	if (cpu->cd.m88k.cr[M88K_CR_PSR] & M88K_PSR_MODE)		\
		ppp_tmp = cpu->cd.DYNTRANS_ARCH.phys_page[pc_tmp32 >> 12]; \
	if (ppp_tmp != NULL) {						\
		cpu->cd.DYNTRANS_ARCH.cur_ic_page = &ppp_tmp->ics[0];	\
		cpu->cd.DYNTRANS_ARCH.next_ic =				\
		    cpu->cd.DYNTRANS_ARCH.cur_ic_page +			\
		    DYNTRANS_PC_TO_IC_ENTRY(pc_tmp32);			\
	} else								\
		DYNTRANS_PC_TO_POINTERS(cpu);				\
}
#else
#ifdef DYNTRANS_MIPS
/*  (A page in the quick lookup is never an R3000 instruction cache page.)  */
#define	QUICK_PC_TO_POINTERS_MIPS(cpu)	cpu->cd.mips.icache_on_fake = 0;
#else
#define	QUICK_PC_TO_POINTERS_MIPS(cpu)
#endif
#define	quick_pc_to_pointers(cpu) {					\
	uint32_t pc_tmp32 = cpu->pc;					\
	struct DYNTRANS_TC_PHYSPAGE *ppp_tmp;				\
	ppp_tmp = cpu->cd.DYNTRANS_ARCH.phys_page[pc_tmp32 >> 12];	\
	if (ppp_tmp != NULL) {						\
		QUICK_PC_TO_POINTERS_MIPS(cpu)				\
		cpu->cd.DYNTRANS_ARCH.cur_ic_page = &ppp_tmp->ics[0];	\
		cpu->cd.DYNTRANS_ARCH.next_ic =				\
		    cpu->cd.DYNTRANS_ARCH.cur_ic_page +			\
		    DYNTRANS_PC_TO_IC_ENTRY(pc_tmp32);			\
	} else								\
		DYNTRANS_PC_TO_POINTERS(cpu);				\
}
#endif

#ifndef quick_pc_to_pointers_arm
#define	quick_pc_to_pointers_arm(cpu) {					\
	if (cpu->cd.arm.cpsr & ARM_FLAG_T) {				\
		cpu->cd.arm.next_ic = &nothing_call;			\
	} else								\
		quick_pc_to_pointers(cpu);				\
}
#endif

#else
#define quick_pc_to_pointers(cpu)	DYNTRANS_PC_TO_POINTERS(cpu)
#endif


