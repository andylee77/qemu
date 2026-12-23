/*
 * Holds on the guest's clock while the host does a device's work
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/thread.h"
#include "system/cpus.h"
#include "system/cpu-timers.h"
#include "system/runstate.h"
#include "hw/misc/ingenic-hold.h"

static QemuMutex hold_lock;     /* a hold may come without the BQL */
static int holds;

/*
 * Whether ingenic_hold_pause() paused the vCPUs (under the BQL):
 * cpu_resume() resets a vCPU's pending exception, so one still running must
 * not be resumed
 */
static bool paused;

static void __attribute__((constructor)) ingenic_hold_init(void)
{
    qemu_mutex_init(&hold_lock);
}

void ingenic_hold(void)
{
    qemu_mutex_lock(&hold_lock);
    if (holds++ == 0 && runstate_is_running()) {
        cpu_disable_ticks();
    }
    qemu_mutex_unlock(&hold_lock);
}

void ingenic_hold_release(void)
{
    qemu_mutex_lock(&hold_lock);
    /* a stop in the meantime has the clock and the vCPUs: cont restarts them */
    if (--holds == 0 && runstate_is_running()) {
        cpu_enable_ticks();
        if (paused) {
            paused = false;
            resume_all_vcpus();
        }
    }
    qemu_mutex_unlock(&hold_lock);
}

void ingenic_hold_pause(void)
{
    if (qatomic_read(&holds) && runstate_is_running() && !paused) {
        paused = true;
        pause_all_vcpus();
    }
}

void ingenic_hold_stopped(void)
{
    paused = false;
}
