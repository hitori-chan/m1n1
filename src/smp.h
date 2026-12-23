/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef __SMP_H__
#define __SMP_H__

#include "smp_asm.h"
#include "types.h"
#include "utils.h"

/* Read and written with the MMU on and off: mapped uncached */
#define SMP_SHARED __attribute__((section(".data.smp_shared")))

extern u8 secondary_stacks[MAX_CPUS][SECONDARY_STACK_SIZE];
extern u8 secondary_stacks_el3[MAX_EL3_CPUS][SECONDARY_STACK_SIZE];

void smp_secondary_entry(void);
void smp_secondary_prep_el3(void);

int smp_init(void);
void smp_start_secondaries(void);
void smp_stop_secondaries(bool deep_sleep);

#define smp_call0(i, f)          smp_call4(i, f, 0, 0, 0, 0)
#define smp_call1(i, f, a)       smp_call4(i, f, a, 0, 0, 0)
#define smp_call2(i, f, a, b)    smp_call4(i, f, a, b, 0, 0)
#define smp_call3(i, f, a, b, c) smp_call4(i, f, a, b, c, 0)

void smp_call4(int cpu, void *func, u64 arg0, u64 arg1, u64 arg2, u64 arg3);

u64 smp_wait(int cpu);

bool smp_is_alive(int cpu);
uint64_t smp_get_mpidr(int cpu);
u64 smp_get_release_addr(int cpu);
bool smp_boot_cpu_resumes(void);
bool smp_os_exception(u64 *regs, bool serror, int el12);
void smp_boot_cpu_resume(void);
u64 smp_get_impl_reg(int cpu);
u64 smp_get_start_base(int cpu);
u32 smp_get_start_bit(int cpu);
void smp_set_wfe_mode(bool new_mode);
void smp_send_ipi(int cpu);

static inline int smp_id(void)
{
    if (in_el3())
        return mrs(TPIDR_EL3);
    else if (in_el2())
        return mrs(TPIDR_EL2);
    else
        return mrs(TPIDR_EL1);
}

extern int boot_cpu_idx;
#endif
