/*
 * SigmaStar Infinity6C crypto engine (AESDMA): AES, SHA and RSA
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * sha1_block() and sha256_block() are adapted from
 * hw/misc/ingenic-hash.c:
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * One RIU bank holds a random number register, a SHA-1/SHA-256 engine
 * with its own DMA reader, an RSA modular exponentiation engine behind an
 * indirect window, and an AES engine with its own DMA. Registers are 16
 * bits in the RIU's 4-byte slots:
 *
 *   0x00  RNG: bit 7 enable; 0x02 a random value; 0x03 bit 0 ready
 *   0x08  SHA control: bit 0 fire, 6 clear, 7 reset, 9 SHA-256 (else
 *         SHA-1), 11 no scatter-gather, 13 start from the hash in 0x10,
 *         14 manual (the message is whole blocks, padded by software)
 *   0x0A, 0x0B  message address; 0x0C, 0x0D  length in bytes;
 *         0x0E bits 11:8  address bits 35:32
 *   0x0F  SHA status: bit 0 ready
 *   0x10-0x1F  the hash: the digest's bytes as one big-endian number,
 *         register 0x10 + i holding its bits 16i + 15:16i; SHA-1's sits
 *         in the top five words
 *   0x20  RSA window open (bit 0); 0x21 bit 1 write, 2 address auto
 *         increment, 3 an access on the write of 0x24; 0x22 the word
 *         address; 0x23, 0x24 data to write, bits 15:0 and 31:16;
 *         0x25, 0x26 the word at the address, bits 15:0 and 31:16
 *   0x27  RSA: bit 0 start, bit 1 interrupt clear
 *   0x28  RSA control: bit 0 reset, 1 the OTP key, 2 a public key,
 *         14:8 the length in words, less one
 *   0x29  RSA status: bit 0 busy, 1 done, 2 in reset
 *   0x2E, 0x2F  SHA word count: 4-byte words hashed so far
 *   0x50  AES DMA: bit 0 start, 7 soft reset, 8 write the result out
 *   0x51  cipher: bit 8 AES, 9 decrypt, 13:12 mode (0 ECB, 1 CTR, 2 CBC)
 *   0x52, 0x53  source; 0x54, 0x55  length; 0x56, 0x57 destination;
 *         0x58, 0x59  destination's last byte; 0x5A, 0x5B bits 35:32
 *   0x5E  bit 7 interrupt enable
 *   0x60-0x67  key: bytes 2i, 2i + 1 in register 0x67 - i, high byte
 *         first; with 0x77 bit 11 set, the key's bytes from 16 on
 *   0x68-0x6F  IV or counter, the same way from 0x6F
 *   0x77  bits 13:12 key length (0 128, 1 192, 2 256); bit 11 above
 *   0x79  bits 6:5 key source: 0 the registers
 *   0x7F  AES status: bit 0 done
 *
 * Every operation ends at the write that starts it. Addresses are bus
 * addresses, CPU addresses less 0x20000000. The RSA memory holds E at
 * word 0x00, N at 0x40, the base A at 0x80 and the result Z at 0xC0,
 * least significant word first; the engine computes Z = A^E mod N. That
 * takes GMP: in a build without it Z is 0, with a warning.
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "crypto/aes.h"
#include "crypto/hash.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/sstar-aesdma.h"
#include "hw/misc/sstar-riu.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#ifdef CONFIG_GMP
#include <gmp.h>
#endif

#define R_RNG_CTRL      0x00
#define R_RNG_DATA      0x02
#define R_RNG_STS       0x03
#define R_SHA_CTRL      0x08
#define R_SHA_ADDR_L    0x0a
#define R_SHA_ADDR_H    0x0b
#define R_SHA_LEN_L     0x0c
#define R_SHA_LEN_H     0x0d
#define R_SHA_ADDR_X    0x0e
#define R_SHA_STS       0x0f
#define R_SHA_HASH      0x10
#define R_RSA_IND       0x20
#define R_RSA_IND_MODE  0x21
#define R_RSA_IND_ADDR  0x22
#define R_RSA_WDATA_L   0x23
#define R_RSA_WDATA_H   0x24
#define R_RSA_RDATA_L   0x25
#define R_RSA_RDATA_H   0x26
#define R_RSA_START     0x27
#define R_RSA_CTRL      0x28
#define R_RSA_STS       0x29
#define R_SHA_CNT_L     0x2e
#define R_SHA_CNT_H     0x2f
#define R_AES_DMA       0x50
#define R_AES_CIPHER    0x51
#define R_AES_SRC_L     0x52
#define R_AES_SRC_H     0x53
#define R_AES_LEN_L     0x54
#define R_AES_LEN_H     0x55
#define R_AES_DST_L     0x56
#define R_AES_DST_H     0x57
#define R_AES_END_L     0x58
#define R_AES_END_H     0x59
#define R_AES_SRC_X     0x5a
#define R_AES_DST_X     0x5b
#define R_AES_INT       0x5e
#define R_AES_KEY       0x60
#define R_AES_IV        0x68
#define R_AES_ENG3      0x77
#define R_AES_KEY_SEL   0x79
#define R_AES_STS       0x7f

#define RNG_READY       BIT(0)
#define SHA_FIRE        BIT(0)
#define SHA_CLR         BIT(6)
#define SHA_RST         BIT(7)
#define SHA_SHA256      BIT(9)
#define SHA_INIT_HASH   BIT(13)
#define SHA_MANUAL      BIT(14)
#define SHA_READY       BIT(0)
#define RSA_IND_START   BIT(0)
#define RSA_IND_WRITE   BIT(1)
#define RSA_IND_AUTOINC BIT(2)
#define RSA_IND_AUTOST  BIT(3)
#define RSA_EXP_START   BIT(0)
#define RSA_INT_CLR     BIT(1)
#define RSA_RST         BIT(0)
#define RSA_HW_KEY      BIT(1)
#define RSA_DONE        BIT(1)
#define AES_FILE_ST     BIT(0)
#define AES_SW_RST      BIT(7)
#define AES_FOUT_EN     BIT(8)
#define AES_EN          BIT(8)
#define AES_DECRYPT     BIT(9)
#define AES_INT_EN      BIT(7)
#define AES_KEY_UPPER   BIT(11)
#define AES_DONE        BIT(0)
/* Bit 8 of the status reads 1 at rest; no source names it */
#define AES_STS_IDLE    0x0100

#define RSA_E           0x00
#define RSA_N           0x40
#define RSA_A           0x80
#define RSA_Z           0xc0
#define RSA_MAX_WORDS   64

/* The largest message or file one run takes; larger is a guest error */
#define AESDMA_MAX_LEN  (16 * 1024 * 1024)

enum { MODE_ECB, MODE_CTR, MODE_CBC };

static void aesdma_update_irq(SStarAesdmaState *s)
{
    qemu_set_irq(s->irq, s->aes_done && (s->regs[R_AES_INT] & AES_INT_EN));
}

static uint32_t reg32(SStarAesdmaState *s, int lo)
{
    return s->regs[lo] | s->regs[lo + 1] << 16;
}

static bool aesdma_dma(SStarAesdmaState *s, uint64_t bus, void *buf,
                       uint32_t len, DMADirection dir)
{
    MemTxResult r = dma_memory_rw(&address_space_memory, s->dram_base + bus,
                                  buf, len, dir, MEMTXATTRS_UNSPECIFIED);

    if (r != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: DMA %s 0x%" PRIx64 "+0x%x "
                      "failed\n", TYPE_SSTAR_AESDMA,
                      dir == DMA_DIRECTION_TO_DEVICE ? "from" : "to",
                      bus, len);
        return false;
    }
    return true;
}

/* SHA */

static const uint32_t sha1_iv[5] = {
    0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476, 0xc3d2e1f0,
};

static const uint32_t sha256_iv[8] = {
    0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
    0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
};

static const uint32_t sha256_k[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
    0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
    0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
    0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
    0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
    0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
    0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
    0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
};

/*
 * The compression functions of FIPS 180-4, one 64-byte block. QEMU's
 * crypto layer gives whole digests only, and the engine's manual mode
 * continues from a hash software hands it.
 */
static void sha1_block(uint32_t *h, const uint8_t *p)
{
    uint32_t w[80], a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];

    for (int t = 0; t < 80; t++) {
        uint32_t f, k, tmp;

        w[t] = t < 16 ? ldl_be_p(p + 4 * t)
                      : rol32(w[t - 3] ^ w[t - 8] ^ w[t - 14] ^ w[t - 16], 1);
        if (t < 20) {
            f = (b & c) | (~b & d);
            k = 0x5a827999;
        } else if (t < 40) {
            f = b ^ c ^ d;
            k = 0x6ed9eba1;
        } else if (t < 60) {
            f = (b & c) | (b & d) | (c & d);
            k = 0x8f1bbcdc;
        } else {
            f = b ^ c ^ d;
            k = 0xca62c1d6;
        }
        tmp = rol32(a, 5) + f + e + k + w[t];
        e = d;
        d = c;
        c = rol32(b, 30);
        b = a;
        a = tmp;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
}

static void sha256_block(uint32_t *h, const uint8_t *p)
{
    uint32_t w[64], v[8];

    for (int t = 0; t < 64; t++) {
        if (t < 16) {
            w[t] = ldl_be_p(p + 4 * t);
        } else {
            uint32_t s0 = ror32(w[t - 15], 7) ^ ror32(w[t - 15], 18) ^
                          (w[t - 15] >> 3);
            uint32_t s1 = ror32(w[t - 2], 17) ^ ror32(w[t - 2], 19) ^
                          (w[t - 2] >> 10);

            w[t] = w[t - 16] + s0 + w[t - 7] + s1;
        }
    }
    memcpy(v, h, sizeof(v));
    for (int t = 0; t < 64; t++) {
        uint32_t s1 = ror32(v[4], 6) ^ ror32(v[4], 11) ^ ror32(v[4], 25);
        uint32_t ch = (v[4] & v[5]) ^ (~v[4] & v[6]);
        uint32_t t1 = v[7] + s1 + ch + sha256_k[t] + w[t];
        uint32_t s0 = ror32(v[0], 2) ^ ror32(v[0], 13) ^ ror32(v[0], 22);
        uint32_t maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);

        memmove(v + 1, v, 7 * sizeof(v[0]));
        v[4] += t1;
        v[0] = t1 + s0 + maj;
    }
    for (int i = 0; i < 8; i++) {
        h[i] += v[i];
    }
}

/* State word k is bits 32 * (7 - k) + 31:32 * (7 - k) of the hash */
static void sha_get_hash(SStarAesdmaState *s, uint32_t *h, int words)
{
    for (int k = 0; k < words; k++) {
        int r = R_SHA_HASH + 2 * (7 - k);

        h[k] = s->regs[r] | s->regs[r + 1] << 16;
    }
}

static void sha_set_hash(SStarAesdmaState *s, const uint32_t *h, int words)
{
    memset(&s->regs[R_SHA_HASH], 0, 16 * sizeof(s->regs[0]));
    for (int k = 0; k < words; k++) {
        int r = R_SHA_HASH + 2 * (7 - k);

        s->regs[r] = h[k];
        s->regs[r + 1] = h[k] >> 16;
    }
}

static void aesdma_sha(SStarAesdmaState *s)
{
    uint16_t ctl = s->regs[R_SHA_CTRL];
    bool sha256 = ctl & SHA_SHA256;
    int words = sha256 ? 8 : 5;
    uint64_t bus = reg32(s, R_SHA_ADDR_L) |
                   (uint64_t)extract32(s->regs[R_SHA_ADDR_X], 8, 4) << 32;
    uint32_t len = reg32(s, R_SHA_LEN_L);
    uint64_t done = 0;
    g_autofree uint8_t *msg = NULL;
    uint32_t h[8];
    uint32_t full, tail;
    uint8_t pad[128];

    if (len > AESDMA_MAX_LEN) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: SHA of 0x%x bytes, more than "
                      "this model takes\n", TYPE_SSTAR_AESDMA, len);
        goto out;
    }
    msg = g_malloc(len + 1);
    if (!aesdma_dma(s, bus, msg, len, DMA_DIRECTION_TO_DEVICE)) {
        goto out;
    }

    if (!(ctl & (SHA_INIT_HASH | SHA_MANUAL))) {
        /* A whole message from the standard start: QEMU's own hash */
        g_autofree uint8_t *md = NULL;
        size_t mdlen;

        if (qcrypto_hash_bytes(sha256 ? QCRYPTO_HASH_ALGO_SHA256
                                      : QCRYPTO_HASH_ALGO_SHA1,
                               msg, len, &md, &mdlen, &error_abort) == 0) {
            for (int k = 0; k < words; k++) {
                h[k] = ldl_be_p(md + 4 * k);
            }
            sha_set_hash(s, h, words);
        }
        done = len;
        goto count;
    }

    if (ctl & SHA_INIT_HASH) {
        sha_get_hash(s, h, words);
        done = (uint64_t)reg32(s, R_SHA_CNT_L) * 4;
    } else {
        memcpy(h, sha256 ? sha256_iv : sha1_iv, words * sizeof(h[0]));
    }
    full = len & ~63;
    tail = len & 63;
    for (uint32_t off = 0; off < full; off += 64) {
        (sha256 ? sha256_block : sha1_block)(h, msg + off);
    }
    done += full;
    if (!(ctl & SHA_MANUAL)) {
        /* The engine pads: 0x80, zeros, the message's length in bits */
        int padlen = tail < 56 ? 64 : 128;

        memset(pad, 0, sizeof(pad));
        memcpy(pad, msg + full, tail);
        pad[tail] = 0x80;
        done += tail;
        stq_be_p(pad + padlen - 8, done * 8);
        for (int off = 0; off < padlen; off += 64) {
            (sha256 ? sha256_block : sha1_block)(h, pad + off);
        }
    } else if (tail) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: manual SHA of 0x%x bytes: the "
                      "last %u are not a whole block and are left out\n",
                      TYPE_SSTAR_AESDMA, len, tail);
    }
    sha_set_hash(s, h, words);
count:
    s->regs[R_SHA_CNT_L] = done / 4;
    s->regs[R_SHA_CNT_H] = done / 4 >> 16;
out:
    s->regs[R_SHA_STS] = SHA_READY;
}

/* RSA */

#ifdef CONFIG_GMP
static void aesdma_rsa_exp(SStarAesdmaState *s, int n)
{
    mpz_t e, mod, a, z;
    size_t count = 0;

    mpz_inits(e, mod, a, z, NULL);
    mpz_import(e, n, -1, 4, 0, 0, &s->rsa_mem[RSA_E]);
    mpz_import(mod, n, -1, 4, 0, 0, &s->rsa_mem[RSA_N]);
    mpz_import(a, n, -1, 4, 0, 0, &s->rsa_mem[RSA_A]);
    if (mpz_sgn(mod) > 0) {
        mpz_powm(z, a, e, mod);
        mpz_export(&s->rsa_mem[RSA_Z], &count, -1, 4, 0, 0, z);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: RSA with a modulus of 0\n",
                      TYPE_SSTAR_AESDMA);
    }
    mpz_clears(e, mod, a, z, NULL);
}
#else
static void aesdma_rsa_exp(SStarAesdmaState *s, int n)
{
    warn_report_once("%s: this QEMU was built without GMP, so the crypto "
                     "engine has no RSA: every result is 0",
                     TYPE_SSTAR_AESDMA);
}
#endif

static void aesdma_rsa(SStarAesdmaState *s)
{
    uint16_t ctl = s->regs[R_RSA_CTRL];
    int n = MIN(extract32(ctl, 8, 7) + 1, RSA_MAX_WORDS);

    memset(&s->rsa_mem[RSA_Z], 0, RSA_MAX_WORDS * sizeof(uint32_t));
    if (ctl & RSA_HW_KEY) {
        qemu_log_mask(LOG_UNIMP, "%s: the RSA key in OTP is not modelled\n",
                      TYPE_SSTAR_AESDMA);
    } else {
        aesdma_rsa_exp(s, n);
    }
    s->regs[R_RSA_STS] = RSA_DONE;
}

/* AES */

static void aes_reg_bytes(const uint16_t *regs, int top, int n, uint8_t *b)
{
    for (int i = 0; i < n; i++) {
        stw_be_p(b + 2 * i, regs[top - i]);
    }
}

static void aesdma_aes(SStarAesdmaState *s)
{
    uint16_t cipher = s->regs[R_AES_CIPHER];
    int mode = extract32(cipher, 12, 2);
    bool decrypt = (cipher & AES_DECRYPT) && mode != MODE_CTR;
    uint64_t src = reg32(s, R_AES_SRC_L) |
                   (uint64_t)extract32(s->regs[R_AES_SRC_X], 0, 4) << 32;
    uint64_t dst = reg32(s, R_AES_DST_L) |
                   (uint64_t)extract32(s->regs[R_AES_DST_X], 0, 4) << 32;
    uint64_t end = reg32(s, R_AES_END_L) |
                   (uint64_t)extract32(s->regs[R_AES_DST_X], 8, 4) << 32;
    uint32_t len = reg32(s, R_AES_LEN_L);
    static const int key_bits[] = { 128, 192, 256, 128 };
    int bits = key_bits[extract32(s->regs[R_AES_ENG3], 12, 2)];
    g_autofree uint8_t *buf = NULL;
    uint8_t key[32] = { 0 }, iv[16], ks[16], prev[16];
    AES_KEY ak;

    if (!(cipher & AES_EN)) {
        qemu_log_mask(LOG_UNIMP, "%s: DES is not modelled\n",
                      TYPE_SSTAR_AESDMA);
        goto done;
    }
    if (mode > MODE_CBC) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: chain mode 3\n",
                      TYPE_SSTAR_AESDMA);
        goto done;
    }
    if (len > AESDMA_MAX_LEN) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: AES of 0x%x bytes, more than "
                      "this model takes\n", TYPE_SSTAR_AESDMA, len);
        goto done;
    }
    if (extract32(s->regs[R_AES_KEY_SEL], 5, 2)) {
        qemu_log_mask(LOG_UNIMP, "%s: OTP and hardware keys are not "
                      "modelled; the key is 0\n", TYPE_SSTAR_AESDMA);
    } else {
        aes_reg_bytes(s->regs, R_AES_KEY + 7, 8, key);
        aes_reg_bytes(s->key_hi, 7, (bits - 128) / 16, key + 16);
    }
    aes_reg_bytes(s->regs, R_AES_IV + 7, 8, iv);
    if (decrypt) {
        AES_set_decrypt_key(key, bits, &ak);
    } else {
        AES_set_encrypt_key(key, bits, &ak);
    }

    buf = g_malloc(len + 1);
    if (!aesdma_dma(s, src, buf, len, DMA_DIRECTION_TO_DEVICE)) {
        goto done;
    }
    /* ECB and CBC take whole blocks; a partial last block passes as is */
    for (uint32_t off = 0; off < len; off += 16) {
        uint8_t *blk = buf + off;
        uint32_t n = MIN(16, len - off);

        switch (mode) {
        case MODE_ECB:
            if (n == 16) {
                (decrypt ? AES_decrypt : AES_encrypt)(blk, blk, &ak);
            }
            break;
        case MODE_CBC:
            if (n < 16) {
                break;
            }
            if (decrypt) {
                memcpy(prev, blk, 16);
                AES_decrypt(blk, blk, &ak);
                for (int i = 0; i < 16; i++) {
                    blk[i] ^= iv[i];
                }
                memcpy(iv, prev, 16);
            } else {
                for (int i = 0; i < 16; i++) {
                    blk[i] ^= iv[i];
                }
                AES_encrypt(blk, blk, &ak);
                memcpy(iv, blk, 16);
            }
            break;
        case MODE_CTR:
            /* The counter is the whole IV, big-endian */
            AES_encrypt(iv, ks, &ak);
            for (uint32_t i = 0; i < n; i++) {
                blk[i] ^= ks[i];
            }
            for (int i = 15; i >= 0 && !++iv[i]; i--) {
                /* carry */
            }
            break;
        }
    }
    if (s->regs[R_AES_DMA] & AES_FOUT_EN) {
        uint64_t room = end >= dst ? end - dst + 1 : 0;

        aesdma_dma(s, dst, buf, MIN(len, room), DMA_DIRECTION_FROM_DEVICE);
    }
done:
    s->aes_done = true;
    aesdma_update_irq(s);
}

static void aesdma_soft_reset(SStarAesdmaState *s)
{
    s->aes_done = false;
    aesdma_update_irq(s);
}

static uint64_t aesdma_read(void *opaque, hwaddr addr, unsigned size)
{
    SStarAesdmaState *s = SSTAR_AESDMA(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    uint16_t v = s->regs[r];
    uint32_t w = s->rsa_mem[s->regs[R_RSA_IND_ADDR] & 0xff];

    switch (r) {
    case R_RNG_DATA:
        qemu_guest_getrandom_nofail(&v, sizeof(v));
        break;
    case R_RNG_STS:
        v = RNG_READY;
        break;
    case R_RSA_RDATA_L:
        v = w;
        break;
    case R_RSA_RDATA_H:
        v = w >> 16;
        break;
    case R_RSA_START:
        v = 0;
        break;
    case R_AES_KEY ... R_AES_KEY + 7:
        if (s->regs[R_AES_ENG3] & AES_KEY_UPPER) {
            v = s->key_hi[r - R_AES_KEY];
        }
        break;
    case R_AES_STS:
        v = AES_STS_IDLE | AES_DONE;
        break;
    }
    return sstar_riu_slot_read(v, addr, size);
}

static void aesdma_write(void *opaque, hwaddr addr, uint64_t value,
                         unsigned size)
{
    SStarAesdmaState *s = SSTAR_AESDMA(opaque);
    unsigned r = SSTAR_RIU_REG(addr);
    bool upper = r >= R_AES_KEY && r < R_AES_KEY + 8 &&
                 (s->regs[R_AES_ENG3] & AES_KEY_UPPER);
    uint16_t old = upper ? s->key_hi[r - R_AES_KEY] : s->regs[r];
    uint16_t v = sstar_riu_slot_write(old, addr, size, value);
    uint16_t mode = s->regs[R_RSA_IND_MODE];
    uint8_t ia = s->regs[R_RSA_IND_ADDR];

    switch (r) {
    case R_RNG_DATA:
    case R_RNG_STS:
    case R_SHA_STS:
    case R_RSA_RDATA_L:
    case R_RSA_RDATA_H:
    case R_RSA_STS:
    case R_AES_STS:
        break;
    case R_SHA_CTRL:
        s->regs[r] = v;
        if (v & SHA_RST) {
            s->regs[R_SHA_STS] = 0;
        }
        if ((v & SHA_CLR) && !(old & SHA_CLR)) {
            s->regs[R_SHA_STS] &= ~SHA_READY;
        }
        if ((v & SHA_FIRE) && !(old & SHA_FIRE) && !(v & SHA_RST)) {
            aesdma_sha(s);
        }
        break;
    case R_RSA_WDATA_H:
        s->regs[r] = v;
        if ((s->regs[R_RSA_IND] & RSA_IND_START) && (mode & RSA_IND_WRITE) &&
            (mode & RSA_IND_AUTOST)) {
            s->rsa_mem[ia] = s->regs[R_RSA_WDATA_L] | v << 16;
            if (mode & RSA_IND_AUTOINC) {
                s->regs[R_RSA_IND_ADDR] = (uint8_t)(ia + 1);
            }
        }
        break;
    case R_RSA_START:
        if (v & RSA_INT_CLR) {
            s->regs[R_RSA_STS] &= ~RSA_DONE;
        }
        if (v & RSA_EXP_START) {
            aesdma_rsa(s);
        }
        break;
    case R_RSA_CTRL:
        s->regs[r] = v;
        if (v & RSA_RST) {
            /* not confirmed on silicon: the reset clears the memory */
            memset(s->rsa_mem, 0, sizeof(s->rsa_mem));
            s->regs[R_RSA_STS] = 0;
        }
        break;
    case R_AES_DMA:
        s->regs[r] = v;
        if (v & AES_SW_RST) {
            aesdma_soft_reset(s);
        } else if ((v & AES_FILE_ST) && !(old & AES_FILE_ST)) {
            aesdma_aes(s);
        }
        break;
    case R_AES_INT:
        s->regs[r] = v;
        aesdma_update_irq(s);
        break;
    case R_AES_KEY ... R_AES_KEY + 7:
        if (upper) {
            s->key_hi[r - R_AES_KEY] = v;
        } else {
            s->regs[r] = v;
        }
        break;
    default:
        s->regs[r] = v;
        break;
    }
}

static const MemoryRegionOps aesdma_ops = {
    .read = aesdma_read,
    .write = aesdma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void sstar_aesdma_reset_hold(Object *obj, ResetType type)
{
    SStarAesdmaState *s = SSTAR_AESDMA(obj);

    /* not confirmed on silicon: every register resets to 0 */
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->key_hi, 0, sizeof(s->key_hi));
    memset(s->rsa_mem, 0, sizeof(s->rsa_mem));
    s->aes_done = false;
    aesdma_update_irq(s);
}

static void sstar_aesdma_init(Object *obj)
{
    SStarAesdmaState *s = SSTAR_AESDMA(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &aesdma_ops, s, TYPE_SSTAR_AESDMA,
                          SSTAR_AESDMA_IOSIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static const VMStateDescription vmstate_sstar_aesdma = {
    .name = TYPE_SSTAR_AESDMA,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, SStarAesdmaState, SSTAR_AESDMA_NUM_REGS),
        VMSTATE_UINT16_ARRAY(key_hi, SStarAesdmaState, 8),
        VMSTATE_UINT32_ARRAY(rsa_mem, SStarAesdmaState,
                             SSTAR_AESDMA_RSA_WORDS),
        VMSTATE_BOOL(aes_done, SStarAesdmaState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property sstar_aesdma_props[] = {
    DEFINE_PROP_UINT64("dram-base", SStarAesdmaState, dram_base, 0x20000000),
};

static void sstar_aesdma_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->vmsd = &vmstate_sstar_aesdma;
    device_class_set_props(dc, sstar_aesdma_props);
    rc->phases.hold = sstar_aesdma_reset_hold;
}

static const TypeInfo sstar_aesdma_types[] = {
    {
        .name = TYPE_SSTAR_AESDMA,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(SStarAesdmaState),
        .instance_init = sstar_aesdma_init,
        .class_init = sstar_aesdma_class_init,
    },
};

DEFINE_TYPES(sstar_aesdma_types)
