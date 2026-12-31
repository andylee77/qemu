/*
 * QTest testcase for the SigmaStar Infinity6C's crypto engine (AESDMA)
 *
 * Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

/*
 * Bank 0x1122, main intc line 23 (GIC SPI 55), no firmware. Known
 * answers on guest memory through the engines' DMA: AES-128 and
 * AES-256 ECB (FIPS 197 C.1, C.3) and the interrupt after a run, CBC
 * and CTR (SP 800-38A F.2.1, F.5.1), each also decrypted; SHA-1 and
 * SHA-256 of "abc" and SHA-256 of the 448-bit message (FIPS 180-4
 * examples), the last also as two manual blocks padded by software and
 * chained through the initial hash; RSA-2048, a private-key operation
 * and the public one that undoes it, in a build with GMP.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "libqtest.h"

#define RIU                 0x1F000000
#define REG(bank, r)        (RIU + (bank) * 0x200 + (r) * 4)
#define INTC_IRQ_MASK(k)    REG(0x1009, 0x54 + (k) / 16)
#define SPI_IRQ(k)          (32 + (k))
#define AES_LINE            23

#define AESDMA(r)           REG(0x1122, (r))
#define SHA_CTRL            0x08
#define SHA_ADDR_L          0x0a
#define SHA_LEN_L           0x0c
#define SHA_STS             0x0f
#define SHA_HASH            0x10
#define RSA_IND             0x20
#define RSA_IND_MODE        0x21
#define RSA_IND_ADDR        0x22
#define RSA_WDATA_L         0x23
#define RSA_WDATA_H         0x24
#define RSA_RDATA_L         0x25
#define RSA_RDATA_H         0x26
#define RSA_START           0x27
#define RSA_CTRL            0x28
#define RSA_STS             0x29
#define SHA_CNT_L           0x2e
#define AES_DMA             0x50
#define AES_CIPHER          0x51
#define AES_SRC_L           0x52
#define AES_LEN_L           0x54
#define AES_DST_L           0x56
#define AES_END_L           0x58
#define AES_INT             0x5e
#define AES_KEY             0x60
#define AES_IV              0x68
#define AES_ENG3            0x77
#define AES_STS             0x7f

#define SHA_FIRE            0x0001
#define SHA_CLR             0x0040
#define SHA_RST             0x0080
#define SHA_SHA256          0x0200
#define SHA_NO_SG           0x0800
#define SHA_INIT_HASH       0x2000
#define SHA_MANUAL          0x4000
#define AES_FILE_ST         0x0001
#define AES_SW_RST          0x0080
#define AES_FOUT_EN         0x0100
#define AES_EN              0x0100
#define AES_DECRYPT         0x0200
#define AES_ECB             0x0000
#define AES_CTR             0x1000
#define AES_CBC             0x2000
#define AES_INT_EN          0x0080
#define AES_KEY_UPPER       0x0800
#define AES_KEY_256         0x2000
#define RSA_IND_WRITE       0x0002
#define RSA_IND_AUTOINC     0x0004
#define RSA_IND_AUTOST      0x0008
#define RSA_EXP_START       0x0001
#define RSA_INT_CLR         0x0002
#define RSA_RST             0x0001
#define RSA_DONE            0x0002

#define DRAM                0x20000000
#define SRC                 0x00400000      /* bus addresses */
#define DST                 0x00410000

static void wr(QTestState *qts, int r, uint16_t v)
{
    qtest_writew(qts, AESDMA(r), v);
}

static uint16_t rd(QTestState *qts, int r)
{
    return qtest_readw(qts, AESDMA(r));
}

static void wr32(QTestState *qts, int r, uint32_t v)
{
    wr(qts, r, v);
    wr(qts, r + 1, v >> 16);
}

static size_t unhex(const char *h, uint8_t *b)
{
    size_t n = strlen(h) / 2;

    for (size_t i = 0; i < n; i++) {
        sscanf(h + 2 * i, "%2hhx", &b[i]);
    }
    return n;
}

static void assert_mem(QTestState *qts, uint32_t bus, const char *want)
{
    uint8_t w[256], got[256];
    size_t n = unhex(want, w);

    qtest_memread(qts, DRAM + bus, got, n);
    g_assert_cmpmem(got, n, w, n);
}

/* Bytes 2i, 2i + 1 of the key or IV go to register top - i */
static void load_bytes(QTestState *qts, int top, const uint8_t *b, int n)
{
    for (int i = 0; i < n / 2; i++) {
        wr(qts, top - i, b[2 * i] << 8 | b[2 * i + 1]);
    }
}

static void aes_run(QTestState *qts, const char *key, const char *iv,
                    uint16_t cipher, const char *in, const char *want)
{
    uint8_t k[32], v[16], buf[64];
    size_t klen = unhex(key, k);
    size_t len = unhex(in, buf);

    qtest_memwrite(qts, DRAM + SRC, buf, len);
    wr(qts, AES_DMA, AES_SW_RST);
    wr(qts, AES_DMA, 0);
    wr32(qts, AES_SRC_L, SRC);
    wr32(qts, AES_LEN_L, len);
    wr32(qts, AES_DST_L, DST);
    wr32(qts, AES_END_L, DST + len - 1);
    wr(qts, AES_ENG3, klen == 32 ? AES_KEY_256 : 0);
    load_bytes(qts, AES_KEY + 7, k, 16);
    if (klen > 16) {
        wr(qts, AES_ENG3, AES_KEY_256 | AES_KEY_UPPER);
        load_bytes(qts, AES_KEY + 7, k + 16, klen - 16);
    }
    if (iv) {
        unhex(iv, v);
        load_bytes(qts, AES_IV + 7, v, 16);
    }
    wr(qts, AES_CIPHER, AES_EN | cipher);
    wr(qts, AES_DMA, AES_FOUT_EN);
    wr(qts, AES_DMA, AES_FOUT_EN | AES_FILE_ST);
    wr(qts, AES_DMA, AES_FOUT_EN);
    g_assert_cmphex(rd(qts, AES_STS) & 1, ==, 1);
    assert_mem(qts, DST, want);
}

static void test_aes(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");
    const char *k128 = "2b7e151628aed2a6abf7158809cf4f3c";
    const char *pt = "6bc1bee22e409f96e93d7e117393172a"
                     "ae2d8a571e03ac9c9eb76fac45af8e51";
    const char *cbc = "7649abac8119b246cee98e9b12e9197d"
                      "5086cb9b507219ee95db113a917678b2";
    const char *ctr = "874d6191b620e3261bef6864990db6ce"
                      "9806f66b7970fdff8617187bb9fffdff";

    g_assert_cmphex(rd(qts, AES_STS), ==, 0x0101);
    aes_run(qts, "000102030405060708090a0b0c0d0e0f", NULL, AES_ECB,
            "00112233445566778899aabbccddeeff",
            "69c4e0d86a7b0430d8cdb78070b4c55a");
    aes_run(qts, "000102030405060708090a0b0c0d0e0f", NULL,
            AES_ECB | AES_DECRYPT, "69c4e0d86a7b0430d8cdb78070b4c55a",
            "00112233445566778899aabbccddeeff");
    aes_run(qts, "000102030405060708090a0b0c0d0e0f"
            "101112131415161718191a1b1c1d1e1f", NULL, AES_ECB,
            "00112233445566778899aabbccddeeff",
            "8ea2b7ca516745bfeafc49904b496089");
    aes_run(qts, k128, "000102030405060708090a0b0c0d0e0f", AES_CBC, pt, cbc);
    aes_run(qts, k128, "000102030405060708090a0b0c0d0e0f",
            AES_CBC | AES_DECRYPT, cbc, pt);
    aes_run(qts, k128, "f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff", AES_CTR, pt, ctr);
    aes_run(qts, k128, "f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff", AES_CTR, ctr, pt);
    qtest_quit(qts);
}

/*
 * The key's two halves show at the same registers. A byte written to one
 * keeps the other byte of that half
 */
static void test_aes_key_bytes(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    for (int i = 0; i < 8; i++) {
        uint64_t reg = AESDMA(AES_KEY + i);

        wr(qts, AES_ENG3, 0);
        wr(qts, AES_KEY + i, 0x1122);
        wr(qts, AES_ENG3, AES_KEY_UPPER);
        wr(qts, AES_KEY + i, 0xaabb);
        qtest_writeb(qts, reg, 0xcc);
        g_assert_cmphex(rd(qts, AES_KEY + i), ==, 0xaacc);
        qtest_writeb(qts, reg + 1, 0xdd);
        g_assert_cmphex(rd(qts, AES_KEY + i), ==, 0xddcc);
        wr(qts, AES_ENG3, 0);
        g_assert_cmphex(rd(qts, AES_KEY + i), ==, 0x1122);
        qtest_writeb(qts, reg + 1, 0x33);
        g_assert_cmphex(rd(qts, AES_KEY + i), ==, 0x3322);
        wr(qts, AES_ENG3, AES_KEY_UPPER);
        g_assert_cmphex(rd(qts, AES_KEY + i), ==, 0xddcc);
    }
    qtest_quit(qts);
}

/* The output stops at the destination's end address, the last byte of it */
static void test_aes_end(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");
    const char *key = "2b7e151628aed2a6abf7158809cf4f3c";
    const char *pt = "6bc1bee22e409f96e93d7e117393172a"
                     "ae2d8a571e03ac9c9eb76fac45af8e51";
    const char *ecb = "3ad77bb40d7a3660a89ecaf32466ef97";
    uint8_t got[32], fill[32];

    aes_run(qts, key, NULL, AES_ECB, pt,
            "3ad77bb40d7a3660a89ecaf32466ef97"
            "f5d3d58503b9699de785895a96fdbaaf");

    /* Again, with room for the first block, then for none */
    memset(fill, 0xa5, sizeof(fill));
    qtest_memwrite(qts, DRAM + DST, fill, sizeof(fill));
    wr32(qts, AES_END_L, DST + 15);
    wr(qts, AES_DMA, AES_FOUT_EN | AES_FILE_ST);
    wr(qts, AES_DMA, AES_FOUT_EN);
    assert_mem(qts, DST, ecb);
    qtest_memread(qts, DRAM + DST + 16, got, 16);
    g_assert_cmpmem(got, 16, fill, 16);

    qtest_memwrite(qts, DRAM + DST, fill, sizeof(fill));
    wr32(qts, AES_END_L, DST - 1);
    wr(qts, AES_DMA, AES_FOUT_EN | AES_FILE_ST);
    wr(qts, AES_DMA, AES_FOUT_EN);
    qtest_memread(qts, DRAM + DST, got, sizeof(got));
    g_assert_cmpmem(got, sizeof(got), fill, sizeof(fill));
    qtest_quit(qts);
}

static void test_aes_irq(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");

    qtest_irq_intercept_in(qts, "/machine/gic");
    qtest_writew(qts, INTC_IRQ_MASK(AES_LINE),
                 0xffff & ~(1 << (AES_LINE % 16)));
    /* High from the end of a run to the soft reset, while enabled */
    wr(qts, AES_INT, AES_INT_EN);
    aes_run(qts, "000102030405060708090a0b0c0d0e0f", NULL, AES_ECB,
            "00112233445566778899aabbccddeeff",
            "69c4e0d86a7b0430d8cdb78070b4c55a");
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(AES_LINE)));
    wr(qts, AES_INT, 0);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(AES_LINE)));
    wr(qts, AES_INT, AES_INT_EN);
    g_assert_true(qtest_get_irq(qts, SPI_IRQ(AES_LINE)));
    wr(qts, AES_DMA, AES_SW_RST);
    g_assert_false(qtest_get_irq(qts, SPI_IRQ(AES_LINE)));
    qtest_quit(qts);
}

/* The digest's bytes, read as the vendor driver reads them */
static void sha_digest(QTestState *qts, uint8_t *md)
{
    for (int i = 0; i < 16; i++) {
        uint16_t v = rd(qts, SHA_HASH + 15 - i);

        md[2 * i] = v >> 8;
        md[2 * i + 1] = v;
    }
}

static void sha_fire(QTestState *qts, uint16_t mode)
{
    wr(qts, SHA_CTRL, SHA_NO_SG | mode);
    wr(qts, SHA_CTRL, SHA_NO_SG | mode | SHA_FIRE);
    g_assert_cmphex(rd(qts, SHA_STS) & 1, ==, 1);
    wr(qts, SHA_CTRL, SHA_NO_SG | mode);
    wr(qts, SHA_CTRL, SHA_NO_SG | mode | SHA_CLR);
    g_assert_cmphex(rd(qts, SHA_STS) & 1, ==, 0);
}

static void sha_run(QTestState *qts, uint16_t mode, const void *msg,
                    size_t len)
{
    qtest_memwrite(qts, DRAM + SRC, msg, len);
    wr(qts, SHA_CTRL, SHA_RST);
    wr(qts, SHA_CTRL, 0);
    wr32(qts, SHA_ADDR_L, SRC);
    wr32(qts, SHA_LEN_L, len);
    sha_fire(qts, mode);
}

/* SHA-1's 20 bytes are the first of the 32 */
static void assert_digest(QTestState *qts, const char *want)
{
    uint8_t md[32], w[32];
    size_t n = unhex(want, w);

    sha_digest(qts, md);
    g_assert_cmpmem(md, n, w, n);
}

static void test_sha(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");
    const char *m448 =
        "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    const char *d448 =
        "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1";
    uint8_t blocks[128] = { 0 };
    uint8_t mid[32];

    sha_run(qts, 0, "abc", 3);
    assert_digest(qts, "a9993e364706816aba3e25717850c26c9cd0d89d");
    g_assert_cmphex(rd(qts, SHA_HASH), ==, 0);
    sha_run(qts, SHA_SHA256, "abc", 3);
    assert_digest(qts, "ba7816bf8f01cfea414140de5dae2223"
                  "b00361a396177a9cb410ff61f20015ad");
    sha_run(qts, SHA_SHA256, m448, 56);
    assert_digest(qts, d448);
    g_assert_cmphex(rd(qts, SHA_CNT_L), ==, 56 / 4);

    /* Manual: two blocks padded here, the second from the first's hash */
    memcpy(blocks, m448, 56);
    blocks[56] = 0x80;
    blocks[126] = (56 * 8) >> 8;
    blocks[127] = (uint8_t)(56 * 8);
    sha_run(qts, SHA_SHA256 | SHA_MANUAL, blocks, 64);
    sha_digest(qts, mid);
    wr(qts, SHA_CTRL, SHA_RST);
    wr(qts, SHA_CTRL, 0);
    for (int i = 0; i < 16; i++) {
        wr(qts, SHA_HASH + 15 - i, mid[2 * i] << 8 | mid[2 * i + 1]);
    }
    wr32(qts, SHA_CNT_L, 64 / 4);
    qtest_memwrite(qts, DRAM + SRC, blocks + 64, 64);
    wr32(qts, SHA_ADDR_L, SRC);
    wr32(qts, SHA_LEN_L, 64);
    sha_fire(qts, SHA_SHA256 | SHA_MANUAL | SHA_INIT_HASH);
    assert_digest(qts, d448);
    g_assert_cmphex(rd(qts, SHA_CNT_L), ==, 128 / 4);
    qtest_quit(qts);
}

/*
 * A hash started from the registers and padded by the engine: with the
 * standard start there and nothing hashed before, the plain digest. A
 * tail of 56 bytes leaves its block no room for the length, one of 3 does
 */
static void test_sha_init_pad(void)
{
    QTestState *qts = qtest_init("-machine ssc377d");
    static const struct {
        const char *msg, *digest;
    } t[] = {
        { "abc", "ba7816bf8f01cfea414140de5dae2223"
                 "b00361a396177a9cb410ff61f20015ad" },
        { "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq",
          "248d6a61d20638b8e5c026930c3e6039"
          "a33ce45964ff2167f6ecedd419db06c1" },
    };
    uint8_t iv[32];

    unhex("6a09e667bb67ae853c6ef372a54ff53a"
          "510e527f9b05688c1f83d9ab5be0cd19", iv);
    for (int i = 0; i < ARRAY_SIZE(t); i++) {
        size_t len = strlen(t[i].msg);

        qtest_memwrite(qts, DRAM + SRC, t[i].msg, len);
        wr(qts, SHA_CTRL, SHA_RST);
        wr(qts, SHA_CTRL, 0);
        load_bytes(qts, SHA_HASH + 15, iv, sizeof(iv));
        wr32(qts, SHA_CNT_L, 0);
        wr32(qts, SHA_ADDR_L, SRC);
        wr32(qts, SHA_LEN_L, len);
        sha_fire(qts, SHA_SHA256 | SHA_INIT_HASH);
        assert_digest(qts, t[i].digest);
    }
    qtest_quit(qts);
}

/* RSA-2048: N, a private exponent D, and S = A^D mod N */
static const char rsa_n[] =
    "9c737bef00c8c2a3b55de04f5b19623cf1fe326b6c064efe0b40e1372c0160b8"
    "697e5b27fde8ffe4ff43d309ecd6c40786cf729fecbc4f234dfad40461abf648"
    "c2e33fcec8865eba9c619b9c1bfa05ecfc851d822bb129e8863a623bd4adc23b"
    "432a15ff8714205410e2c60542af1f6bbc90c7ae5cedacf8bc88cd4d115f159a"
    "d3f199811ae2e00355ca536ee18282c2c052ec465fa8b14354d581e7662d9097"
    "7b51405f9f5f95b3fcfe67b6224903fcb161c52984a12314ae972d5f2269c6bb"
    "a831f0e3c40b397259195e53a2c306253e12e2a92e53bebce72cd64e0f4fd8a5"
    "b3814d25a4b2507a1bccb906e5f453921eaa8f512422ec09a4fabdaa0dcfbf11";
static const char rsa_d[] =
    "079fca1b9ad86dc1d01a17cf0e33b5b99e1a62e720bfcaf42ee4b5c4fc4841e8"
    "22bdf55fc4cc28c2465d4e08c709ad4a679baeec93bb16893428e3d1a5d7dd3b"
    "ed01698fe06e49ea02aa700ca2c163ae099d4c1396a0fed795c8fd1608d681e7"
    "64edc55e2b3d44190cac9c754fab5c96e1bcd57a4e0d8817240aefa450932768"
    "8d55870a86a6b3f9e22ffca4e35c3be0fcbd82c455885b8a1907e8f9964217a8"
    "b2d79d22da907207316b75dd922b3055c886fd34546ee04c2bc7000886cbcd99"
    "8e8f9bbed9d31ca889bb4620a3d8c5009fd633bf77b411b06d0357194bf1ac8d"
    "0b260d1937058eaf8496b0d1ebf1a098e4ab614b05d29f19e30d8f1675dd2245";
static const char rsa_s[] =
    "03621b60a3b1c8b9382757ad411e2a85d2dcdf56e3aada2da34753c08cea07d1"
    "fcf64aa388962cd33c6ce52b6e0c1cd8bc71a8b86e43103ec137e75d0a048a14"
    "30fbcebde3cde44c8f6dae04103ae962c86ff665549df7a15d46d6ec387365cc"
    "8d2cbdfa21607c5701ed16f6bf8f8f723f00229e198d7f9d629d7c448293206b"
    "cdbc3fd828164c7988ceb1907cd350c51818ea1a88daa723acc1329bfd428ba1"
    "4b36b4bc4642d67dd7555a66a45d314129cc1e5591011734be9b7b3591cfca13"
    "2cef9a6e487949cf41b21940682e7a192b91439473f0542761a807dd8712be71"
    "4475d5e8a2080c25a82337737e0d993d8117250a518cb6ce9e134bbe7f8f2e60";

#define RSA_E               0x00
#define RSA_N               0x40
#define RSA_A               0x80
#define RSA_Z               0xc0
#define RSA_WORDS           64

/* A big-endian number's bytes as words, least significant first */
static void be_words(const uint8_t *b, uint32_t *w)
{
    for (int i = 0; i < RSA_WORDS; i++) {
        w[i] = ldl_be_p(b + 4 * (RSA_WORDS - 1 - i));
    }
}

static void hex_words(const char *h, uint32_t *w)
{
    uint8_t b[RSA_WORDS * 4];

    unhex(h, b);
    be_words(b, w);
}

static void rsa_load(QTestState *qts, int addr, const uint32_t *w, int n)
{
    wr(qts, RSA_IND_MODE, RSA_IND_WRITE | RSA_IND_AUTOINC | RSA_IND_AUTOST);
    wr(qts, RSA_IND_ADDR, addr);
    wr(qts, RSA_IND, 1);
    for (int i = 0; i < n; i++) {
        wr(qts, RSA_WDATA_L, w[i]);
        wr(qts, RSA_WDATA_H, w[i] >> 16);
    }
    wr(qts, RSA_IND, 0);
}

static void rsa_run(QTestState *qts, const uint32_t *e, int elen,
                    const uint32_t *a, uint32_t *z)
{
    uint32_t n[RSA_WORDS];

    hex_words(rsa_n, n);
    wr(qts, RSA_CTRL, RSA_RST);
    wr(qts, RSA_CTRL, 0);
    wr(qts, RSA_CTRL, (RSA_WORDS - 1) << 8);
    rsa_load(qts, RSA_N, n, RSA_WORDS);
    rsa_load(qts, RSA_E, e, elen);
    rsa_load(qts, RSA_A, a, RSA_WORDS);
    wr(qts, RSA_START, RSA_EXP_START);
    g_assert_cmphex(rd(qts, RSA_STS) & RSA_DONE, ==, RSA_DONE);
    wr(qts, RSA_IND_MODE, RSA_IND_AUTOINC);
    for (int i = 0; i < RSA_WORDS; i++) {
        wr(qts, RSA_IND_ADDR, RSA_Z + i);
        wr(qts, RSA_IND, 1);
        z[i] = rd(qts, RSA_RDATA_L) | rd(qts, RSA_RDATA_H) << 16;
    }
    wr(qts, RSA_IND, 0);
    wr(qts, RSA_START, RSA_INT_CLR);
    g_assert_cmphex(rd(qts, RSA_STS) & RSA_DONE, ==, 0);
}

static void test_rsa(void)
{
    QTestState *qts;
    uint32_t a[RSA_WORDS], d[RSA_WORDS], s[RSA_WORDS];
    uint32_t z[RSA_WORDS], back[RSA_WORDS];
    uint32_t e = 65537;
    uint8_t ab[RSA_WORDS * 4];

#ifndef CONFIG_GMP
    g_test_skip("a build without GMP has no RSA");
    return;
#endif
    qts = qtest_init("-machine ssc377d");

    /* A: 00 01, 200 bytes of ff, then 00 01 02 ... 35 */
    ab[0] = 0;
    ab[1] = 1;
    memset(ab + 2, 0xff, 200);
    for (int i = 0; i < 54; i++) {
        ab[202 + i] = i;
    }
    be_words(ab, a);
    hex_words(rsa_d, d);
    hex_words(rsa_s, s);

    rsa_run(qts, d, RSA_WORDS, a, z);
    g_assert_cmpmem(z, sizeof(z), s, sizeof(s));
    rsa_run(qts, &e, 1, z, back);
    g_assert_cmpmem(back, sizeof(back), a, sizeof(a));
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);

    qtest_add_func("sigmastar-i6c/crypto/aes", test_aes);
    qtest_add_func("sigmastar-i6c/crypto/aes-key-bytes", test_aes_key_bytes);
    qtest_add_func("sigmastar-i6c/crypto/aes-end", test_aes_end);
    qtest_add_func("sigmastar-i6c/crypto/aes-irq", test_aes_irq);
    qtest_add_func("sigmastar-i6c/crypto/sha", test_sha);
    qtest_add_func("sigmastar-i6c/crypto/sha-init-pad", test_sha_init_pad);
    qtest_add_func("sigmastar-i6c/crypto/rsa", test_rsa);
    return g_test_run();
}
