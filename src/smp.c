/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "smp.h"
#include "adt.h"
#include "aic.h"
#include "aic_regs.h"
#include "cpu_regs.h"
#include "exception.h"
#include "gxf.h"
#include "iodev.h"
#include "memory.h"
#include "pmgr.h"
#include "soc.h"
#include "string.h"
#include "types.h"
#include "utils.h"

#define CPU_START_OFF_S5L8960X 0x30000
#define CPU_START_OFF_S8000    0xd4000
#define CPU_START_OFF_T8103    0x54000
#define CPU_START_OFF_T8112    0x34000
#define CPU_START_OFF_T6020    0x28000
#define CPU_START_OFF_T6031    0x88000

#define CPU_REG_CORE    GENMASK(7, 0)
#define CPU_REG_CLUSTER GENMASK(10, 8)
#define CPU_REG_DIE     GENMASK(14, 11)

#define SMP_SHARED __attribute__((section(".data.smp_shared")))

#define RVBAR_LOCK BIT(0)
#define RVBAR_ADDR GENMASK(47, 12)

struct spin_table {
    u64 mpidr;
    u64 flag;
    u64 target;
    u64 args[4];
    u64 retval;
};

void *_reset_stack SMP_SHARED;
void *_reset_stack_el1 SMP_SHARED;

#define DUMMY_STACK_SIZE 0x1000
u8 dummy_stack[DUMMY_STACK_SIZE];     // Highest EL
u8 dummy_stack_el1[DUMMY_STACK_SIZE]; // EL1 stack if EL3 exists

u8 secondary_stacks[MAX_CPUS][SECONDARY_STACK_SIZE] ALIGNED(0x4000);
u8 secondary_stacks_el3[MAX_EL3_CPUS][SECONDARY_STACK_SIZE] ALIGNED(0x4000);

static bool wfe_mode SMP_SHARED = false;

static int target_cpu SMP_SHARED;
static int cpu_nodes[MAX_CPUS];
static struct spin_table spin_table[MAX_CPUS] SMP_SHARED;

struct cpu_info {
    bool valid;
    u8 die;
    u8 cluster;
    u8 core;
    u8 start_bit;
    u64 impl_reg;
};

static bool smp_initialized = false;
static u64 cpu_start_base;
static struct cpu_info cpu_info[MAX_CPUS];

// Used from start.S to find the correct stack after the first entry
struct smp_reset_stack {
    u64 mpidr;
    u64 stack;
};

struct smp_reset_stack smp_reset_stacks[MAX_CPUS] SMP_SHARED = {
    [0 ... MAX_CPUS - 1] = {.mpidr = ~0ULL, .stack = 0},
};

extern u8 _vectors_start[0];
extern u8 _stack_bot[0];
int boot_cpu_idx SMP_SHARED = -1;
u64 boot_cpu_mpidr SMP_SHARED = 0;

void smp_secondary_entry(void)
{
    u64 mpidr = mrs(MPIDR_EL1) & 0xFFFFFF;
    int index = target_cpu;

    // target_cpu identifies us during the initial start handshake, but may
    // be stale on an RVBAR re-entry after deep wfi
    for (int i = 0; i < MAX_CPUS; i++) {
        if (smp_reset_stacks[i].mpidr == mpidr) {
            index = i;
            break;
        }
    }

    smp_reset_stacks[index].stack = (u64)secondary_stacks[index] + SECONDARY_STACK_SIZE;
    smp_reset_stacks[index].mpidr = mpidr;
    sysop("dsb sy");

    struct spin_table *me = &spin_table[index];

    if (in_el2())
        msr(TPIDR_EL2, index);
    else
        msr(TPIDR_EL1, index);

    printf("  Index: %d (table: %p)\n\n", index, me);

    me->mpidr = mpidr;

    sysop("dmb sy");
    me->flag++;
    sysop("dmb sy");
    u64 target;
    if (!cpu_features->fast_ipi)
        aic_write(AIC_IPI_MASK_SET, AIC_IPI_SELF); // we only use the "other" IPI

    while (1) {
        while (!(target = me->target)) {
            if (wfe_mode) {
                sysop("wfe");
            } else {
                deep_wfi();

                if (cpu_features->fast_ipi) {
                    msr(SYS_IMP_APL_IPI_SR_EL1, 1);
                } else {
                    aic_ack(); // Actually read IPI reason
                    aic_write(AIC_IPI_ACK, AIC_IPI_OTHER);
                    aic_write(AIC_IPI_MASK_CLR, AIC_IPI_OTHER);
                }
            }
            sysop("isb");
        }
        sysop("dmb sy");
        me->flag++;
        sysop("dmb sy");
        me->retval = ((u64 (*)(u64 a, u64 b, u64 c, u64 d))target)(me->args[0], me->args[1],
                                                                   me->args[2], me->args[3]);
        sysop("dmb sy");
        me->target = 0;
        sysop("dmb sy");
    }
}

void smp_secondary_prep_el3(void)
{
    msr(TPIDR_EL3, target_cpu);
    return;
}

static void smp_start_cpu(int index, const struct cpu_info *cpu)
{
    int i;

    if (index >= MAX_CPUS)
        return;

    if (has_el3() && index >= MAX_EL3_CPUS)
        return;

    if (spin_table[index].flag)
        return;

    if (!cpu_features->apple_sysregs_unlocked &&
        (read64(cpu->impl_reg) & RVBAR_ADDR) != (u64)_vectors_start) {
        printf("Failed! \n    RVBAR (=0x%lx) is locked and differs from entry point (=0x%lx)\n",
               read64(cpu->impl_reg) & RVBAR_ADDR, (u64)_vectors_start);
    }

    printf("Starting CPU %d (%d:%d:%d)... ", index, cpu->die, cpu->cluster, cpu->core);

    memset(&spin_table[index], 0, sizeof(struct spin_table));

    target_cpu = index;
    if (has_el3()) {
        _reset_stack = secondary_stacks_el3[index] + SECONDARY_STACK_SIZE; // EL3
        _reset_stack_el1 = secondary_stacks[index] + SECONDARY_STACK_SIZE; // EL1
    } else
        _reset_stack = secondary_stacks[index] + SECONDARY_STACK_SIZE;

    sysop("dsb sy");

    if (cpu_features->apple_sysregs_unlocked) {
        // This also clears RVBAR_LOCK, so that HV can set RVBAR later when the core is running
        write64(cpu->impl_reg, (u64)_vectors_start);
    }

    u64 start_base = cpu_start_base + cpu->die * PMGR_DIE_OFFSET;

    // Some kind of system level startup/status bit
    // Without this, IRQs don't work
    write32(start_base + 0x4, BIT(cpu->start_bit));

    // Actually start the core
    write32(start_base + 0x8 + 4 * cpu->cluster, 1 << cpu->core);

    for (i = 0; i < 100; i++) {
        sysop("dmb ld");
        if (spin_table[index].flag)
            break;
        udelay(1000);
    }

    if (i >= 100)
        printf("Failed!\n");
    else
        printf("  Started.\n");

    _reset_stack = dummy_stack + DUMMY_STACK_SIZE;
    _reset_stack_el1 = dummy_stack_el1 + DUMMY_STACK_SIZE;
}

static void smp_stop_cpu(int index, const struct cpu_info *cpu, bool deep_sleep)
{
    int i;

    if (index >= MAX_CPUS)
        return;

    if (!spin_table[index].flag)
        return;

    printf("Stopping CPU %d (%d:%d:%d)... ", index, cpu->die, cpu->cluster, cpu->core);

    u64 start_base = cpu_start_base + cpu->die * PMGR_DIE_OFFSET;

    // Request CPU stop
    write32(start_base + 0x0, BIT(cpu->start_bit));

    u64 dsleep = deep_sleep;
    // Put the CPU to sleep
    smp_call1(index, cpu_sleep, dsleep);

    // If going into deep sleep, powering off the last core in a cluster kills our register
    // access, so just wait a bit.
    if (deep_sleep) {
        udelay(10000);
        printf("  Presumed stopped.\n");
        memset(&spin_table[index], 0, sizeof(struct spin_table));
        return;
    }

    // Check that it actually shut down
    for (i = 0; i < 50; i++) {
        sysop("dmb ld");
        if (!(read64(cpu->impl_reg + 0x100) & 0xff))
            break;
        udelay(1000);
    }

    if (i >= 50) {
        printf("Failed!\n");
    } else {
        printf("  Stopped.\n");

        memset(&spin_table[index], 0, sizeof(struct spin_table));
    }
}

int smp_init(void)
{
    if (smp_initialized)
        return 0;

    int pmgr_path[8];
    u64 pmgr_reg;
    u64 cpu_start_off;

    int pmgr_node = pmgr_adt_path_offset_trace(adt, pmgr_path);
    if (pmgr_node < 0) {
        printf("Error getting %s node\n", pmgr_name);
        return -1;
    }

    // A core's bit in the start block's first two words, as ApplePMGR numbers
    // it: the pmgr node's "clusters" has a word a cluster, the core count in
    // its low half and the cluster's first bit in its high half (0: the
    // cluster's index times the largest count). Without it, 4 a cluster.
    u32 clusters_len = 0, cluster_max = 4;
    const u32 *clusters = adt_getprop(adt, pmgr_node, "clusters", &clusters_len);
    clusters_len /= sizeof(u32);
    for (u32 i = 0; clusters && i < clusters_len; i++)
        cluster_max = max(cluster_max, clusters[i] & 0xffff);
    if (adt_get_reg(adt, pmgr_path, "reg", 0, &pmgr_reg, NULL) < 0) {
        printf("Error getting %s regs\n", pmgr_name);
        return -1;
    }

    int arm_io_node;
    if ((arm_io_node = adt_path_offset(adt, "/arm-io")) < 0) {
        printf("Error getting /arm-io node\n");
        return -1;
    }

    int node = adt_path_offset(adt, "/cpus");
    if (node < 0) {
        printf("Error getting /cpus node\n");
        return -1;
    }

    memset(cpu_nodes, 0, sizeof(cpu_nodes));
    memset(cpu_info, 0, sizeof(cpu_info));

    switch (chip_id) {
        case S5L8960X:
        case T7000:
        case T7001:
            cpu_start_off = CPU_START_OFF_S5L8960X;
            break;
        case S8000:
        case S8001:
        case S8003:
        case T8010:
        case T8011:
        case T8012:
        case T8015:
            cpu_start_off = CPU_START_OFF_S8000;
            break;
        case T8103:
        case T6000:
        case T6001:
        case T6002:
            cpu_start_off = CPU_START_OFF_T8103;
            break;
        case T8112:
        case T8122:
        case T8132:
        case T8140:
        case T8142:
        case T8152:
            cpu_start_off = CPU_START_OFF_T8112;
            break;
        case T6020:
        case T6021:
        case T6022:
            cpu_start_off = CPU_START_OFF_T6020;
            break;
        case T6030:
            cpu_start_off = CPU_START_OFF_T8112;
            break;
        case T6031:
        case T6032:
        case T6034:
        case T6040:
        case T6041:
        case T6050:
        case T6051:
            cpu_start_off = CPU_START_OFF_T6031;
            break;
        default:
            printf("CPU start offset is unknown for this SoC!\n");
            return -1;
    }

    ADT_FOREACH_CHILD(adt, node)
    {
        u32 cpu_id;

        if (ADT_GETPROP(adt, node, "cpu-id", &cpu_id) < 0)
            if (ADT_GETPROP(adt, node, "reg", &cpu_id) < 0)
                continue;

        if (cpu_id >= MAX_CPUS) {
            printf("cpu-id %d exceeds max CPU count %d: increase MAX_CPUS\n", cpu_id, MAX_CPUS);
            continue;
        }

        cpu_nodes[cpu_id] = node;
    }

    /* The boot cpu id never changes once set */
    if (boot_cpu_idx == -1) {
        /* Figure out which CPU we are on by seeing which CPU is running */

        /* This seems silly but it's what XNU does */
        for (int i = 0; i < MAX_CPUS; i++) {
            int cpu_node = cpu_nodes[i];
            if (!cpu_node)
                continue;
            const char *state = adt_getprop(adt, cpu_node, "state", NULL);
            if (!state)
                continue;
            if (strcmp(state, "running") == 0) {
                boot_cpu_idx = i;
                boot_cpu_mpidr = mrs(MPIDR_EL1);
                if (in_el2())
                    msr(TPIDR_EL2, boot_cpu_idx);
                else
                    msr(TPIDR_EL1, boot_cpu_idx);
                break;
            }
        }
    }

    if (boot_cpu_idx == -1) {
        printf(
            "Could not find currently running CPU in cpu table, can't start other processors!\n");
        return -1;
    }

    spin_table[boot_cpu_idx].mpidr = mrs(MPIDR_EL1) & 0xFFFFFF;
    smp_reset_stacks[boot_cpu_idx].stack = (u64)_stack_bot;
    smp_reset_stacks[boot_cpu_idx].mpidr = spin_table[boot_cpu_idx].mpidr;
    sysop("dsb sy");

    for (int i = 0; i < MAX_CPUS; i++) {
        int cpu_node = cpu_nodes[i];

        if (!cpu_node)
            continue;

        u32 reg;
        u64 cpu_impl_reg[2];
        if (ADT_GETPROP(adt, cpu_node, "reg", &reg) < 0)
            continue;
        if (ADT_GETPROP_ARRAY(adt, cpu_node, "cpu-impl-reg", cpu_impl_reg) < 0) {
            u32 reg_len;
            const u64 *regs = adt_getprop(adt, arm_io_node, "reg", &reg_len);
            if (!regs)
                continue;
            u32 index = 2 * i + 2;
            if (reg_len < index)
                continue;
            memcpy(cpu_impl_reg, &regs[index], 16);
        }

        cpu_info[i].valid = true;
        cpu_info[i].core = FIELD_GET(CPU_REG_CORE, reg);
        cpu_info[i].cluster = FIELD_GET(CPU_REG_CLUSTER, reg);
        cpu_info[i].die = FIELD_GET(CPU_REG_DIE, reg);
        cpu_info[i].impl_reg = cpu_impl_reg[0];
        cpu_info[i].start_bit = cpu_info[i].cluster * cluster_max + cpu_info[i].core;
        if (clusters && cpu_info[i].cluster < clusters_len && clusters[cpu_info[i].cluster] >> 16)
            cpu_info[i].start_bit = (clusters[cpu_info[i].cluster] >> 16) + cpu_info[i].core;
    }

    cpu_start_base = pmgr_reg + cpu_start_off;
    smp_initialized = true;

    return 0;
}

void smp_start_secondaries(void)
{
    printf("Starting secondary CPUs...\n");

    if (!smp_initialized)
        return;

    for (int i = 0; i < MAX_CPUS; i++) {
        struct cpu_info *cpu = &cpu_info[i];

        if (!cpu->valid)
            continue;

        if (i == boot_cpu_idx) {
            // Check if already locked
            if (FIELD_GET(RVBAR_LOCK, read64(cpu->impl_reg)))
                continue;

            // Unlocked, write _vectors_start into boot CPU's rvbar
            write64(cpu->impl_reg, (u64)_vectors_start);
            sysop("dmb sy");

            continue;
        }

        smp_start_cpu(i, cpu);
    }
}

void smp_stop_secondaries(bool deep_sleep)
{
    printf("Stopping secondary CPUs...\n");

    if (!smp_initialized)
        return;

    smp_set_wfe_mode(true);

    for (int i = 0; i < MAX_CPUS; i++) {
        struct cpu_info *cpu = &cpu_info[i];

        if (!cpu->valid || i == boot_cpu_idx)
            continue;

        smp_stop_cpu(i, cpu, deep_sleep);
    }
}

void smp_send_ipi(int cpu)
{
    if (cpu >= MAX_CPUS)
        return;

    u64 mpidr = spin_table[cpu].mpidr;
    if (cpu_features->fast_ipi) {
        msr(SYS_IMP_APL_IPI_RR_GLOBAL_EL1, (mpidr & 0xff) | ((mpidr & 0xff00) << 8));
    } else {
        aic_write(AIC_IPI_SEND, AIC_IPI_SEND_CPU(cpu));
    }
}

void smp_call4(int cpu, void *func, u64 arg0, u64 arg1, u64 arg2, u64 arg3)
{
    if (cpu >= MAX_CPUS)
        return;

    struct spin_table *target = &spin_table[cpu];

    if (cpu == boot_cpu_idx)
        return;

    u64 flag = target->flag;
    target->args[0] = arg0;
    target->args[1] = arg1;
    target->args[2] = arg2;
    target->args[3] = arg3;
    sysop("dmb sy");
    target->target = (u64)func;
    sysop("dsb sy");

    if (wfe_mode)
        sysop("sev");
    else
        smp_send_ipi(cpu);

    while (target->flag == flag)
        sysop("dmb sy");
}

u64 smp_wait(int cpu)
{
    if (cpu >= MAX_CPUS)
        return 0;

    struct spin_table *target = &spin_table[cpu];

    while (target->target)
        sysop("dmb sy");

    return target->retval;
}

void smp_set_wfe_mode(bool new_mode)
{
    wfe_mode = new_mode;
    sysop("dsb sy");

    for (int cpu = 0; cpu < MAX_CPUS; cpu++)
        if (cpu != boot_cpu_idx && smp_is_alive(cpu))
            smp_send_ipi(cpu);

    sysop("sev");
}

bool smp_is_alive(int cpu)
{
    if (cpu >= MAX_CPUS)
        return false;

    return spin_table[cpu].flag;
}

uint64_t smp_get_mpidr(int cpu)
{
    if (cpu >= MAX_CPUS)
        return 0;

    return spin_table[cpu].mpidr;
}

/*
 * What an OS needs to take a secondary down and bring it back as
 * smp_stop_cpu() and smp_start_cpu() do: the core's implementation register
 * (its state at + 0x100), its die's start registers and its bit in their
 * first two words. A core that comes
 * back enters at RVBAR, so passes through smp_secondary_entry() to the
 * release address it was given. 0 where that has not run: only the M3 Max
 * has (t6034).
 */
u64 smp_get_impl_reg(int cpu)
{
    if (cpu >= MAX_CPUS || !cpu_info[cpu].valid || !cpu_features->apple_sysregs_unlocked)
        return 0;
    if (chip_id != T6031 && chip_id != T6034)
        return 0;

    return cpu_info[cpu].impl_reg;
}

u64 smp_get_start_base(int cpu)
{
    if (!smp_get_impl_reg(cpu))
        return 0;

    return cpu_start_base + cpu_info[cpu].die * PMGR_DIE_OFFSET;
}

u32 smp_get_start_bit(int cpu)
{
    return cpu_info[cpu].start_bit;
}

/*
 * The boot CPU's way back from a power-down the OS asked for (a suspend to RAM). It comes in
 * at RVBAR like any core; where the OS left an address in the boot CPU's release slot, it goes
 * there with the MMU off, as a secondary goes to the OS at its first start, instead of
 * starting m1n1 again on its old state. The slot is cleared first: a reset the OS did not
 * ask for starts m1n1.
 */
/*
 * [tr] s2ram marker: a core entering at the reset vector while the boot CPU's slot holds the OS's
 * resume address (a wake from a suspend to RAM) clears macOS's deadline word and re-arms WD1:
 * 100 s on the boot CPU, 170 s on any other. The time of the reset that follows says who woke.
 */
void smp_s2r_mark(void)
{
    u64 wdt = 0x2a02d4000;

    if (boot_cpu_idx < 0 || !spin_table[boot_cpu_idx].target)
        return;
    write32(0x2a02c0008, 0);
    write32(wdt + 0x1c, 0);
    write32(wdt + 0x10, 0);
    write32(wdt + 0x14, 24000000u * (is_boot_cpu() ? 100u : 170u));
    write32(wdt + 0x1c, 4);
}

void smp_boot_cpu_resume(void)
{
    if (boot_cpu_idx < 0)
        return;

    struct spin_table *me = &spin_table[boot_cpu_idx];
    u64 target = me->target;

    if (!target)
        return;

    me->target = 0;
    sysop("dsb sy");
    ((void (*)(u64, u64, u64, u64))target)(me->args[0], me->args[1], me->args[2], me->args[3]);
}

/*
 * [tr] An exception on a secondary while the OS runs: a core on its way back from a power-down,
 * between the vectors set here and the OS's own. The first one's registers go where the OS finds
 * them, through the core's slot (the word after the release address's arguments): the consoles are
 * off, and a reboot says nothing. A pending SError is taken once: its error is cleared and the core
 * goes on. The 16th, or anything synchronous, leaves the core here.
 */
#define SMP_EXC_MAGIC   0x6d316e3165786331 /* "m1n1exc1" */
#define SMP_EXC_SERRORS 16

struct smp_exc {
    u64 magic;
    u64 count;
    u64 kind; /* 1 synchronous, 2 SError; bit 8: the core stays here */
    u64 esr;
    u64 elr; /* less m1n1's base */
    u64 far;
    u64 spsr;
    u64 lr; /* less m1n1's base */
    u64 l2c_sts;
    u64 l2c_adr;
    u64 l2c_inf;
    u64 lsu_sts;
    u64 fed_sts;
    u64 mmu_sts;
    u64 cnt;
    u64 mpidr;
};

static struct smp_exc smp_exc[MAX_CPUS] SMP_SHARED ALIGNED(64);

bool smp_os_exception(u64 *regs, bool serror, int el12)
{
    u64 mpidr = mrs(MPIDR_EL1) & 0xFFFFFF, l2c_sts;
    struct smp_exc *e;
    int i;

    if (!iodev_console_is_off() || is_boot_cpu() || !cpu_features->apple_sysregs_unlocked ||
        !in_el2() || in_gl12())
        return false;
    for (i = 0; i < MAX_CPUS; i++)
        if (smp_reset_stacks[i].mpidr == mpidr)
            break;
    if (i == MAX_CPUS)
        return false;

    e = &smp_exc[i];
    l2c_sts = mrs(SYS_IMP_APL_L2C_ERR_STS);
    if (e->magic != SMP_EXC_MAGIC) {
        e->count = 0;
        e->kind = serror ? 2 : 1;
        e->esr = el12 ? mrs(ESR_EL12) : mrs(ESR_EL2);
        e->elr = (el12 ? mrs(ELR_EL12) : mrs(ELR_EL2)) - (u64)_base;
        e->far = el12 ? mrs(FAR_EL12) : mrs(FAR_EL2);
        e->spsr = el12 ? mrs(SPSR_EL12) : mrs(SPSR_EL2);
        e->lr = regs[30] - (u64)_base;
        e->l2c_sts = l2c_sts;
        e->l2c_adr = mrs(SYS_IMP_APL_L2C_ERR_ADR);
        e->l2c_inf = mrs(SYS_IMP_APL_L2C_ERR_INF);
        if (is_ecore()) {
            e->lsu_sts = mrs(SYS_IMP_APL_E_LSU_ERR_STS);
            e->fed_sts = mrs(SYS_IMP_APL_E_FED_ERR_STS);
            e->mmu_sts = mrs(SYS_IMP_APL_E_MMU_ERR_STS);
        } else {
            e->lsu_sts = mrs(SYS_IMP_APL_LSU_ERR_STS);
            e->fed_sts = mrs(SYS_IMP_APL_FED_ERR_STS);
            e->mmu_sts = mrs(SYS_IMP_APL_MMU_ERR_STS);
        }
        e->cnt = mrs(CNTPCT_EL0);
        e->mpidr = mpidr;
        e->magic = SMP_EXC_MAGIC;
    }
    e->count++;
    if (!serror || e->count >= SMP_EXC_SERRORS)
        e->kind |= BIT(8);
    dc_cvac_range(e, sizeof(*e));
    sysop("dsb sy");
    spin_table[i].retval = (u64)e;
    dc_cvac_range(&spin_table[i], sizeof(spin_table[i]));

    msr(SYS_IMP_APL_L2C_ERR_STS, l2c_sts); // write 1 to clear, as print_regs() does
    sysop("dsb sy");
    sysop("isb");

    if (!(e->kind & BIT(8)))
        return true;

    msr(DAIF, 7 << 6);
    while (1)
        sysop("wfe");
}

u64 smp_get_release_addr(int cpu)
{
    struct spin_table *target = &spin_table[cpu];

    if (cpu >= MAX_CPUS)
        return 0;

    target->args[0] = 0;
    target->args[1] = 0;
    target->args[2] = 0;
    target->args[3] = 0;
    return (u64)&target->target;
}
