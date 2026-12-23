/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "cpu_regs.h"
#include "types.h"
#include "utils.h"

static void init_common_sawtooth(void)
{
    reg_set(SYS_IMP_APL_EHID0, EHID0_BLI_UNK32);
}

void init_t8122_sawtooth(void)
{
    reg_clr(SYS_IMP_APL_EHID9, EHID9_DEV_2_THROTTLE_ENABLE);
    reg_clr(SYS_IMP_APL_EHID9, BIT(53));
    reg_mask(SYS_IMP_APL_EHID9, EHID9_DEV_2_THROTTLE_LIMIT_MASK, EHID9_DEV_2_THROTTLE_LIMIT(8));
    reg_set(SYS_IMP_APL_EHID10, BIT(47));
    reg_set(SYS_IMP_APL_EHID7, BIT(6));
}

void init_t6030_sawtooth(__always_unused int rev)
{
    init_common_sawtooth();
    reg_mask(SYS_IMP_APL_EHID9, EHID9_DEV_2_THROTTLE_LIMIT_MASK, EHID9_DEV_2_THROTTLE_LIMIT(62));
    reg_set(SYS_IMP_APL_EHID9, EHID9_DEV_2_THROTTLE_ENABLE);

    reg_set(SYS_IMP_APL_EHID18, EHID18_BLZ_UNK34);

    reg_mask(SYS_IMP_APL_HID5, HID5_BLZ_UNK_19_18_MASK, HID5_BLZ_UNK19);
}

void init_t6031_sawtooth(__always_unused int rev)
{
    init_common_sawtooth();

    reg_mask(SYS_IMP_APL_EHID9, EHID9_DEV_2_THROTTLE_LIMIT_MASK, EHID9_DEV_2_THROTTLE_LIMIT(28));
    reg_set(SYS_IMP_APL_EHID9, EHID9_DEV_2_THROTTLE_ENABLE);
    reg_set(SYS_IMP_APL_EHID18, EHID18_BLZ_UNK34);

    /*
     * As macOS at every core start. EHID7 bit 6 turns off a load's three-cycle path into the next
     * load's address (four with it): CoreMark is 7 % slower for it, and macOS sets it on every M3's
     * E cores all the same, so the path is taken to be faulty.
     */
    reg_set(SYS_IMP_APL_EHID7, BIT(6));
    reg_clr(SYS_IMP_APL_EHID9, BIT(52));
    reg_set(SYS_IMP_APL_EHID10, BIT(47));

    reg_mask(SYS_IMP_APL_HID5, HID5_BLZ_UNK_19_18_MASK, HID5_BLZ_UNK19);
}
