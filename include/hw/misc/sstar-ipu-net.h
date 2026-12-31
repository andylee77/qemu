/*
 * SigmaStar Infinity6C IPU: the network in a command stream
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_SSTAR_IPU_NET_H
#define HW_MISC_SSTAR_IPU_NET_H

/*
 * A network as the engine's command stream and page table give it. Nothing
 * here knows a device or guest memory: the caller brings the bytes and
 * takes the outputs away. A net is used by one thread at a time.
 */
typedef struct SStarIpuNet SStarIpuNet;

/* A stretch of bytes the net reads or writes */
typedef struct SStarIpuRange {
    uint32_t off, len;
} SStarIpuRange;

#define SSTAR_IPU_STREAM_MAX    (4 * 1024 * 1024)
#define SSTAR_IPU_TABLE_MIN     10
#define SSTAR_IPU_TABLE_MAX     (128 * 1024)
#define SSTAR_IPU_OUTPUTS       3

/*
 * Read the network. Takes over @stream and @table (g_malloc'ed), of a size
 * within the limits above. sstar_ipu_net_error() says whether the net can
 * be run. NULL only if @cancel was set meanwhile.
 */
SStarIpuNet *sstar_ipu_net_new(uint8_t *stream, uint32_t stream_len,
                               uint8_t *table, uint32_t table_len,
                               const bool *cancel);
void sstar_ipu_net_free(SStarIpuNet *net);

/* Whether @net was read from these bytes */
bool sstar_ipu_net_matches(const SStarIpuNet *net,
                           const uint8_t *stream, uint32_t stream_len,
                           const uint8_t *table, uint32_t table_len);

/*
 * The check that failed and in which layer, or NULL. An error of the
 * stream is there from the start and stays; one of the weights and tables
 * is found by sstar_ipu_net_run() and goes when they change.
 */
const char *sstar_ipu_net_error(const SStarIpuNet *net, unsigned *layer);
/* Whether there is an error that stays */
bool sstar_ipu_net_broken(const SStarIpuNet *net);

/*
 * The layers, and the multiplications that a picture's convolutions are by
 * their definition: the channels that pad a tensor are not counted
 */
void sstar_ipu_net_size(const SStarIpuNet *net, unsigned *layers,
                        uint64_t *mults);

/*
 * What the net reads of section 0 (the weights and tables): @n ranges in
 * ascending order, inside the @size bytes from its start
 */
const SStarIpuRange *sstar_ipu_net_section0(const SStarIpuNet *net,
                                            unsigned *n, uint32_t *size);

/* The bytes the net reads of its picture, from the first on */
uint32_t sstar_ipu_net_picture(const SStarIpuNet *net);

/*
 * Compute the outputs from @section0 (g_malloc'ed and taken over, @size
 * bytes as above, 0 where it is in no range) and @picture. False on an
 * error, or if @cancel was set meanwhile.
 */
bool sstar_ipu_net_run(SStarIpuNet *net, uint8_t *section0,
                       const uint8_t *picture, const bool *cancel);

/*
 * Output @i of the last run: its bytes from the first on, and the @n
 * ranges of them, in ascending order, that the network writes
 */
const uint8_t *sstar_ipu_net_output(const SStarIpuNet *net, unsigned i,
                                    const SStarIpuRange **ranges,
                                    unsigned *n);

#endif /* HW_MISC_SSTAR_IPU_NET_H */
