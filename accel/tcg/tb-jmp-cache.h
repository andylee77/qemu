/*
 * The per-CPU TranslationBlock jump cache.
 *
 *  Copyright (c) 2003 Fabrice Bellard
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef ACCEL_TCG_TB_JMP_CACHE_H
#define ACCEL_TCG_TB_JMP_CACHE_H

#include "qemu/bitmap.h"
#include "qemu/rcu.h"
#include "exec/cpu-common.h"

/* A guest system with a camera's software goes through 9000 TBs in seconds */
#define TB_JMP_CACHE_BITS 14
#define TB_JMP_CACHE_SIZE (1 << TB_JMP_CACHE_BITS)

/* A flush empties the groups of 64 slots in which one was filled */
#define TB_JMP_GROUP_BITS 6
#define TB_JMP_GROUP_SIZE (1 << TB_JMP_GROUP_BITS)
#define TB_JMP_GROUPS (TB_JMP_CACHE_SIZE >> TB_JMP_GROUP_BITS)

/*
 * Invalidated in parallel; all accesses to 'tb' must be atomic.
 * A valid entry is read/written by a single CPU, therefore there is
 * no need for qatomic_rcu_read() and pc is always consistent with a
 * non-NULL value of 'tb'.  Strictly speaking pc is only needed for
 * CF_PCREL, but it's used always for simplicity.  Its high half can hold
 * an address space, see tb_jmp_cache_key().
 */
typedef struct CPUJumpCache {
    struct rcu_head rcu;
#ifndef CONFIG_USER_ONLY
    /*
     * The groups filled since the last flush. Not atomic: the CPU itself
     * fills and flushes. Another thread may flush only while this CPU does
     * not run, for example with the machine stopped, as for a system reset,
     * or in an exclusive section, as tb_flush__exclusive_or_serial(). The
     * reset of a CPU that may run is queued on its own thread, as
     * ingenic-xburst2-ccu does for a released core.
     */
    DECLARE_BITMAP(filled, TB_JMP_GROUPS);
#endif
    struct {
        TranslationBlock *tb;
        vaddr pc;
    } array[TB_JMP_CACHE_SIZE];
} CPUJumpCache;

/* What an entry's pc has to be for @pc, in the address space of @cpu now */
static inline vaddr tb_jmp_cache_key(const CPUState *cpu, vaddr pc)
{
    if (cpu->tb_jmp_space &&
        (pc < cpu->tb_jmp_shared_first || pc > cpu->tb_jmp_shared_last)) {
        return pc | cpu->tb_jmp_space;
    }
    return pc;
}

/*
 * Put @tb in slot @hash, for an entry whose pc is @key. Not inline: this is
 * for a lookup that missed, and one that hits is faster without it.
 */
void tb_jmp_cache_fill(CPUJumpCache *jc, uint32_t hash, vaddr key,
                       TranslationBlock *tb);

#endif /* ACCEL_TCG_TB_JMP_CACHE_H */
