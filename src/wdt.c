/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "wdt.h"
#include "adt.h"
#include "smp.h"
#include "types.h"
#include "utils.h"

#define WDT_COUNT 0x10
#define WDT_ALARM 0x14
#define WDT_CTL   0x1c

/* Far more than a wake needs to reach the OS */
#define WDT_WAKE_S 100
#define WDT_HZ     24000000u

/* Read at the reset vector too, with the MMU off */
static u64 wdt_base SMP_SHARED = 0;
static u64 wdt_2nd SMP_SHARED = 0;

void wdt_disable(void)
{
    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/wdt", path);

    if (node < 0) {
        printf("WDT node not found!\n");
        return;
    }

    if (adt_get_reg(adt, path, "reg", 0, &wdt_base, NULL)) {
        printf("Failed to get WDT reg property!\n");
        return;
    }

    printf("Primary WDT register @ 0x%lx\n", wdt_base);
    /* [tr] armed for 170 s, not disabled: a hang before the OS's own driver takes it over is a reset */
    write32(wdt_base + WDT_CTL, 0);
    write32(wdt_base + WDT_COUNT, 0);
    write32(wdt_base + WDT_ALARM, 170 * 24000000u);
    write32(wdt_base + WDT_CTL, 4);
    printf("[tr] Primary WDT: 170 s\n");

    // disable secondary watchdog if wdt-version is 2 or 3
    u32 wdt_version;
    if (ADT_GETPROP(adt, node, "wdt-version", &wdt_version) < 0)
        return;

    if (wdt_version == 2 || wdt_version == 3) {
        if (adt_get_reg(adt, path, "reg", 2, &wdt_2nd, NULL)) {
            printf("Failed to get WDT reg[2] property!\n");
            return;
        }

        printf("Secondary WDT register @ 0x%lx\n", wdt_2nd);
        write32(wdt_2nd, 0);
        printf("Secondary WDT disabled\n");
    }
}

/*
 * First of all on the way back from the OS's suspend to RAM: the watchdog, off since the OS
 * powered the SoC down, ends a hang from here to the OS's own. The second one, the SMC's deadline,
 * may still stand from the sleep.
 */
void wdt_wake(void)
{
    if (wdt_base) {
        write32(wdt_base + WDT_CTL, 0);
        write32(wdt_base + WDT_COUNT, 0);
        write32(wdt_base + WDT_ALARM, WDT_WAKE_S * WDT_HZ);
        write32(wdt_base + WDT_CTL, 4);
    }
    if (wdt_2nd)
        write32(wdt_2nd, 0);
}

void wdt_reboot(void)
{
    if (!wdt_base)
        return;

    write32(wdt_base + WDT_ALARM, 0x100000);
    write32(wdt_base + WDT_COUNT, 0);
    write32(wdt_base + WDT_CTL, 4);
}
