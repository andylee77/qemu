/*
 * Ingenic UART
 *
 * A 16550 at a 4-byte register stride with Ingenic's changes, as measured
 * on a T31X and a T41NQ:
 *  - a 127-byte transmit FIFO counted by UTCR (without the byte on the
 *    line) and a 64-byte receive FIFO counted by URCR;
 *  - the transmit data request is a level, set while 32 bytes or fewer
 *    wait, and reading UIIR does not clear it;
 *  - receive triggers of 1, 8, 16 and 32 bytes, and a receive timeout of
 *    4 x word length + 12 bit times from the last start bit, enabled by
 *    UIER.RTOIE rather than the data-ready enable;
 *  - a bit takes UMR (64 if 0) cycles of the divided 24 MHz clock, one
 *    more where UACR has the bit's position set; the receiver needs four;
 *  - ULSR.FIFOE flags an overrun, or a break byte still in the FIFO;
 *  - UFCR.UME gates both directions;
 *  - the receive FIFO is a 64-byte ring and URCR a 7-bit count with no
 *    guard: reading URBR in FIFO mode with the FIFO empty takes the stale
 *    byte at the read pointer, URCR wraps to 127 and ULSR.DR sets, and
 *    bytes still land until the count comes back round to 64;
 *  - each ring entry keeps its error flags (a break's BI and FE) until it
 *    is written again. ULSR takes them when the entry comes to the head
 *    with URCR not 0, a stale entry of a wrapped count too, though FIFOE
 *    counts only unread ones, and keeps them through the read and a FIFO
 *    reset until ULSR is read. The byte URBR gives is latched as the head
 *    moves: a receive FIFO reset leaves the old one for an empty read, a
 *    byte landing in an empty FIFO replaces it;
 *  - out of FIFO mode URCR reads 0 and every byte lands in entry 0, a
 *    second one before the read lost to an overrun; a read gives the
 *    latched byte and latches entry 1, without its flags, for every empty
 *    read after. Leaving FIFO mode latches entry 0 and keeps ULSR.DR if
 *    bytes were left, though a byte may land; entering it latches nothing;
 *  - a break begun in loopback lands one break entry however long it lasts;
 *  - with its CPM clock gated (the "clock" input low) every register
 *    reads 0 and drops a write, and what it held comes back when the
 *    clock does (a T10L, T21N, T23DL, T31X, T32LQ, T40XP, T41LQ, A1N);
 *  - 0x34, undocumented, resets to 0x231c and keeps bits 31:30 and 15:0.
 *    With bit 31 set no received byte reaches the receive FIFO, and one
 *    from the line (not in loopback) sets ULSR.DR until bit 31 is cleared,
 *    though nothing was stored (a T23N, T31X, T40N, T41LQ and A1N console
 *    UART alike): a driver that reads while DR is set takes stale bytes.
 *    Bits 15:0 are a time in cycles of the divided clock (24 MHz over the
 *    divisor, before UMR), counted from a write that changes
 *    bits 31:30 and leaves 31 set, to an equal compare against the live
 *    field. A write that clears bit 31, or bit 30 while 31 stays set,
 *    flips a hidden latch if bit 30 was set and keeps it if not, while that
 *    time runs; once it is over such a write clears the latch. Latched,
 *    the receiver loses every byte whatever bit 31 reads, and with bits
 *    31:30 both set ULSR.DR reads 1. UFCR.UME clear ends the time and the
 *    latch. This rule fits every sequence measured on a T31X UART0 and
 *    UART2, and a T23N, T40N, T41LQ and A1N (UART2, the T41LQ's UART5,
 *    the T23N's UART0 too) run the same sequences and time; what the
 *    register is for is not known.
 * In DMA mode (UFCR.DME) the "dreq" outputs request a transfer: TX while
 * TDRQ is set and UIER.TDRIE clear, RX at the trigger level unless FIFOE
 * is set, which raises the line status interrupt instead (the manual's
 * account; not measured).
 * Bytes take the line rate unless the "line-rate" property is off; it can
 * be switched while the guest runs, to move a file over the console fast.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qapi/error.h"
#include "hw/char/ingenic-uart.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "chardev/char-serial.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "trace.h"

#define UART_RBR        0x00    /* THR on write; DLL with LCR.DLAB */
#define UART_IER        0x04    /* DLH with LCR.DLAB */
#define UART_IIR        0x08    /* FCR on write */
#define UART_LCR        0x0c
#define UART_MCR        0x10
#define UART_LSR        0x14
#define UART_MSR        0x18
#define UART_SPR        0x1c
#define UART_ISR        0x20
#define UART_UMR        0x24
#define UART_UACR       0x28
#define UART_R34        0x34    /* undocumented */
#define UART_RCR        0x40
#define UART_TCR        0x44

#define IER_RDRIE       0x01
#define IER_TDRIE       0x02
#define IER_RLSIE       0x04
#define IER_MSIE        0x08
#define IER_RTOIE       0x10

#define IIR_NO_INT      0x01
#define IIR_MSI         0x00
#define IIR_THRI        0x02
#define IIR_RDI         0x04
#define IIR_RLSI        0x06
#define IIR_CTI         0x0c
#define IIR_FIFO        0xc0

#define FCR_FME         0x01
#define FCR_RFRT        0x02
#define FCR_TFRT        0x04
#define FCR_DME         0x08
#define FCR_UME         0x10
#define FCR_RDTR        0xc0

#define LCR_WLS         0x03
#define LCR_STOP        0x04
#define LCR_PARE        0x08
#define LCR_PARM        0x10
#define LCR_SBK         0x40
#define LCR_DLAB        0x80

#define R34_RESET       0x231c
#define R34_MASK        0xc000ffff
#define R34_RX_DROP     (1u << 31)
#define R34_B30         (1u << 30)
#define R34_TIME        0xffff

#define MCR_MASK        0xdf
#define MCR_LOOP        0x10

#define LSR_DR          0x01
#define LSR_OE          0x02
#define LSR_PE          0x04
#define LSR_FE          0x08
#define LSR_BI          0x10
#define LSR_TDRQ        0x20
#define LSR_TEMT        0x40
#define LSR_FIFOE       0x80
#define LSR_ERRORS      0x1e

#define MSR_DELTAS      0x0f
#define MSR_TERI        0x04
#define MSR_RI          0x40

#define TX_FIFO_SIZE    127
#define RX_FIFO_SIZE    64
#define RX_COUNT_MASK   0x7f
#define TDRQ_LEVEL      32

static const uint8_t rx_trigger[4] = { 1, 8, 16, 32 };

static void uart_tx_kick(IngenicUartState *s);

static bool uart_fifo_mode(IngenicUartState *s)
{
    return s->fcr & FCR_FME;
}

/* The divided clock runs; without line-rate pacing nothing waits for it */
static bool uart_clock_runs(IngenicUartState *s)
{
    return (s->fcr & FCR_UME) && (s->divider || !s->line_rate);
}

static bool uart_rx_samples(IngenicUartState *s)
{
    return uart_clock_runs(s) && (s->umr == 0 || s->umr >= 4);
}

static bool uart_rx_listens(IngenicUartState *s)
{
    return uart_rx_samples(s) && !(s->mcr & MCR_LOOP);
}

static unsigned uart_word_length(IngenicUartState *s)
{
    return 5 + (s->lcr & LCR_WLS);
}

/* Start, data, parity and stop bits, in half bits (5-bit words stop at 1.5) */
static unsigned uart_frame_halfbits(IngenicUartState *s)
{
    unsigned wl = uart_word_length(s);
    unsigned h = 2 * (1 + wl + !!(s->lcr & LCR_PARE));

    if (s->lcr & LCR_STOP) {
        return h + (wl == 5 ? 3 : 4);
    }
    return h + 2;
}

static int64_t uart_frame_ns(IngenicUartState *s)
{
    unsigned m = s->umr ? s->umr : 64;
    unsigned h = uart_frame_halfbits(s);
    uint32_t extra = s->uacr & MAKE_64BIT_MASK(0, DIV_ROUND_UP(h, 2));
    uint64_t halfcycles = (uint64_t)m * h + 2 * ctpop32(extra);

    return muldiv64(halfcycles * s->divider, NANOSECONDS_PER_SECOND,
                    2ULL * s->clock_freq);
}

/* Byte landed to timeout: 4 x word length + 12 bits after its start bit */
static int64_t uart_timeout_ns(IngenicUartState *s)
{
    unsigned h = uart_frame_halfbits(s);
    unsigned t = 2 * (4 * uart_word_length(s) + 12);

    return muldiv64(uart_frame_ns(s), t - h, h);
}

/* Count the divided clock into the 0x34 time, ending it on an equal */
static void uart_r34_settle(IngenicUartState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t cycles, d;

    if (!s->r34_timing || !s->divider || !(s->fcr & FCR_UME) || s->gated) {
        s->r34_stamp = now;
        return;
    }
    cycles = muldiv64(now - s->r34_stamp, s->clock_freq,
                      NANOSECONDS_PER_SECOND) / s->divider;
    d = ((s->r34 & R34_TIME) - s->r34_cycles) & R34_TIME;
    if (d <= cycles) {
        s->r34_timing = false;
    }
    s->r34_cycles = (s->r34_cycles + cycles) & R34_TIME;
    s->r34_stamp += muldiv64(cycles * s->divider, NANOSECONDS_PER_SECOND,
                             s->clock_freq);
}

static void uart_write_r34(IngenicUartState *s, uint32_t val)
{
    uint32_t old = s->r34;

    uart_r34_settle(s);
    if ((old & R34_RX_DROP) &&
        (!(val & R34_RX_DROP) || ((old & R34_B30) && !(val & R34_B30)))) {
        s->r34_latched = s->r34_timing && (s->r34_latched ^ !!(old & R34_B30));
    }
    if ((val & R34_RX_DROP) && ((old ^ val) & (R34_RX_DROP | R34_B30))) {
        s->r34_timing = true;
        s->r34_cycles = 0;
        s->r34_stamp = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    }
    if (!(val & R34_RX_DROP)) {
        s->r34_line_dr = false;
    }
    s->r34 = val;
}

static void uart_r34_clear(IngenicUartState *s)
{
    s->r34_latched = false;
    s->r34_timing = false;
}

static void uart_rx_reset(IngenicUartState *s)
{
    s->rx_rp = 0;
    s->rx_wp = 0;
    s->rx_count = 0;
    s->rx_held = false;
}

/* A ring entry becomes the next URBR byte; its error flags ULSR's if counted */
static void uart_rx_load(IngenicUartState *s, unsigned slot)
{
    s->rx_out = s->rx_ram[slot];
    if (s->rx_count) {
        s->lsr |= s->rx_flags[slot];
    }
}

static void uart_rx_push(IngenicUartState *s, uint8_t byte, uint8_t flags)
{
    s->rx_ram[s->rx_wp] = byte;
    s->rx_flags[s->rx_wp] = flags;
    if (!uart_fifo_mode(s)) {
        s->rx_count = 1;
        s->rx_held = true;
        uart_rx_load(s, s->rx_wp);
        return;
    }
    s->rx_wp = (s->rx_wp + 1) % RX_FIFO_SIZE;
    s->rx_count = (s->rx_count + 1) & RX_COUNT_MASK;
    if (s->rx_count == 1) {
        uart_rx_load(s, s->rx_rp);
    }
}

/*
 * No check for empty: the silicon has none (see the header). Out of FIFO
 * mode the read pointer stays put and the entry after it, without its
 * flags, is what the next read gives.
 */
static uint8_t uart_rx_pop(IngenicUartState *s)
{
    uint8_t byte = s->rx_out;

    if (!uart_fifo_mode(s)) {
        s->rx_out = s->rx_ram[(s->rx_rp + 1) % RX_FIFO_SIZE];
        s->rx_count = 0;
        s->rx_held = false;
        return byte;
    }
    s->rx_rp = (s->rx_rp + 1) % RX_FIFO_SIZE;
    s->rx_count = (s->rx_count - 1) & RX_COUNT_MASK;
    uart_rx_load(s, s->rx_rp);
    return byte;
}

/* Room before the count reaches 64, which it may do from above */
static unsigned uart_rx_room(IngenicUartState *s)
{
    if (!uart_fifo_mode(s)) {
        return !s->rx_held;
    }
    return (RX_FIFO_SIZE - s->rx_count) & RX_COUNT_MASK;
}

static bool uart_tdrq(IngenicUartState *s)
{
    if (uart_fifo_mode(s)) {
        return fifo8_num_used(&s->tx_fifo) <= TDRQ_LEVEL;
    }
    return fifo8_is_empty(&s->tx_fifo);
}

static uint8_t uart_lsr(IngenicUartState *s)
{
    uint8_t lsr = s->lsr;

    if (s->rx_count || s->r34_line_dr ||
        (s->r34_latched && (s->r34 & (R34_RX_DROP | R34_B30)) ==
         (R34_RX_DROP | R34_B30))) {
        lsr |= LSR_DR;
    }
    if (uart_tdrq(s)) {
        lsr |= LSR_TDRQ;
    }
    if (fifo8_is_empty(&s->tx_fifo) && !s->tx_busy) {
        lsr |= LSR_TEMT;
    }
    if (uart_fifo_mode(s) && (s->rx_err_pos || (s->lsr & LSR_OE))) {
        lsr |= LSR_FIFOE;
    }
    return lsr;
}

static bool uart_dma_mode(IngenicUartState *s)
{
    return (s->fcr & (FCR_FME | FCR_DME)) == (FCR_FME | FCR_DME);
}

static bool uart_rx_triggered(IngenicUartState *s)
{
    unsigned rx = s->rx_count;

    return rx && (!uart_fifo_mode(s) || rx >= rx_trigger[s->fcr >> 6]);
}

static uint8_t uart_iir(IngenicUartState *s)
{
    uint8_t lsr = uart_lsr(s);
    uint8_t err = LSR_ERRORS | (uart_dma_mode(s) ? LSR_FIFOE : 0);

    if ((s->ier & IER_RLSIE) && (lsr & err)) {
        return IIR_RLSI;
    }
    if ((s->ier & IER_RTOIE) && s->timeout_pending) {
        return IIR_CTI;
    }
    if ((s->ier & IER_RDRIE) && uart_rx_triggered(s)) {
        return IIR_RDI;
    }
    if ((s->ier & IER_TDRIE) && (lsr & LSR_TDRQ)) {
        return IIR_THRI;
    }
    if ((s->ier & IER_MSIE) && (s->msr & MSR_DELTAS)) {
        return IIR_MSI;
    }
    return IIR_NO_INT;
}

static void uart_update_irq(IngenicUartState *s)
{
    bool dma = uart_dma_mode(s);

    qemu_set_irq(s->irq, uart_iir(s) != IIR_NO_INT);
    qemu_set_irq(s->dreq[0], dma && !(s->ier & IER_TDRIE) && uart_tdrq(s));
    qemu_set_irq(s->dreq[1], dma && uart_rx_triggered(s) &&
                 !(uart_lsr(s) & LSR_FIFOE));
}

static void uart_update_params(IngenicUartState *s)
{
    QEMUSerialSetParams ssp = {
        .data_bits = uart_word_length(s),
        .stop_bits = s->lcr & LCR_STOP ? 2 : 1,
        .parity = !(s->lcr & LCR_PARE) ? 'N' : s->lcr & LCR_PARM ? 'E' : 'O',
    };
    int64_t ns = s->divider ? uart_frame_ns(s) : 0;

    if (ns) {
        ssp.speed = NANOSECONDS_PER_SECOND * uart_frame_halfbits(s) / (2 * ns);
        qemu_chr_fe_ioctl(&s->chr, CHR_IOCTL_SERIAL_SET_PARAMS, &ssp);
    }
}

/* In loopback the modem inputs follow the outputs: DTR, RTS, OUT1, OUT2 */
static void uart_loop_modem(IngenicUartState *s)
{
    uint8_t in = 0, delta;

    if (s->mcr & MCR_LOOP) {
        in = ((s->mcr & 0x0c) << 4) | ((s->mcr & 0x02) << 3) |
             ((s->mcr & 0x01) << 5);
    }
    delta = (in ^ s->msr) >> 4;
    if ((delta & (MSR_RI >> 4)) && (in & MSR_RI)) {
        delta &= ~MSR_TERI;     /* trailing edge only */
    }
    s->msr = in | ((s->msr | delta) & MSR_DELTAS);
}

static void uart_rx_land(IngenicUartState *s, uint8_t byte, bool brk,
                         bool line)
{
    if (s->r34 & R34_RX_DROP) {
        s->r34_line_dr |= line;
        return;
    }
    if (s->r34_latched) {
        return;
    }
    if (uart_fifo_mode(s) ? s->rx_count == RX_FIFO_SIZE : s->rx_held) {
        s->lsr |= LSR_OE;
    } else {
        uart_rx_push(s, byte, brk ? LSR_BI | LSR_FE : 0);
        if (brk) {
            s->rx_err_pos = s->rx_count;
        }
    }
    s->timeout_pending = false;
    if (uart_fifo_mode(s)) {
        timer_mod(s->timeout_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + uart_timeout_ns(s));
    }
}

static gboolean uart_watch_cb(void *do_not_use, GIOCondition cond,
                              void *opaque);

/* The stop bit has gone: pass the byte on, or hold it for a full backend */
static void uart_tx_shift_out(IngenicUartState *s)
{
    if (s->mcr & MCR_LOOP) {
        if (uart_rx_samples(s)) {
            uart_rx_land(s, s->tsr, false, false);
        }
    } else {
        int rc = qemu_chr_fe_write(&s->chr, &s->tsr, 1);

        if (rc == 0 || (rc < 0 && errno == EAGAIN)) {
            s->watch_tag = qemu_chr_fe_add_watch(&s->chr, G_IO_OUT | G_IO_HUP,
                                                 uart_watch_cb, s);
            if (s->watch_tag) {
                return;
            }
        }
    }
    s->tx_busy = false;
}

static gboolean uart_watch_cb(void *do_not_use, GIOCondition cond,
                              void *opaque)
{
    IngenicUartState *s = opaque;

    s->watch_tag = 0;
    uart_tx_shift_out(s);
    uart_tx_kick(s);
    return G_SOURCE_REMOVE;
}

static void uart_tx_kick(IngenicUartState *s)
{
    while (!s->tx_busy && uart_clock_runs(s) && !fifo8_is_empty(&s->tx_fifo)) {
        s->tsr = fifo8_pop(&s->tx_fifo);
        s->tx_busy = true;
        if (s->line_rate) {
            timer_mod(s->tx_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + uart_frame_ns(s));
            break;
        }
        uart_tx_shift_out(s);
    }
    uart_update_irq(s);
}

static void uart_tx_timer_cb(void *opaque)
{
    IngenicUartState *s = opaque;

    uart_tx_shift_out(s);
    uart_tx_kick(s);
}

static void uart_rx_timer_cb(void *opaque)
{
    IngenicUartState *s = opaque;

    s->rx_busy = false;
    uart_rx_land(s, s->rsr, false, true);
    uart_update_irq(s);
    qemu_chr_fe_accept_input(&s->chr);
}

static void uart_timeout_cb(void *opaque)
{
    IngenicUartState *s = opaque;

    if (s->rx_count) {
        s->timeout_pending = true;
        uart_update_irq(s);
    }
}

static int uart_can_receive(void *opaque)
{
    IngenicUartState *s = opaque;
    unsigned room = uart_rx_room(s);

    /* A full FIFO holds the backend off rather than overrunning */
    if (!uart_rx_listens(s) || s->rx_busy) {
        return 0;
    }
    return s->line_rate ? !!room : room;
}

static void uart_receive(void *opaque, const uint8_t *buf, int size)
{
    IngenicUartState *s = opaque;

    if (s->line_rate) {
        s->rsr = buf[0];
        s->rx_busy = true;
        timer_mod(s->rx_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + uart_frame_ns(s));
        return;
    }
    for (int i = 0; i < size; i++) {
        uart_rx_land(s, buf[i], false, true);
    }
    uart_update_irq(s);
}

static void uart_event(void *opaque, QEMUChrEvent event)
{
    IngenicUartState *s = opaque;

    if (event == CHR_EVENT_BREAK && uart_rx_listens(s)) {
        uart_rx_land(s, 0, true, true);
        uart_update_irq(s);
    }
}

static uint8_t uart_read_rbr(IngenicUartState *s)
{
    uint8_t ret = uart_rx_pop(s);

    if (s->rx_err_pos) {
        s->rx_err_pos--;
    }
    s->timeout_pending = false;
    if (!s->rx_count) {
        timer_del(s->timeout_timer);
    } else if (uart_fifo_mode(s)) {
        timer_mod(s->timeout_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + uart_timeout_ns(s));
    }
    uart_update_irq(s);
    qemu_chr_fe_accept_input(&s->chr);
    return ret;
}

static uint64_t uart_read(void *opaque, hwaddr addr, unsigned size)
{
    IngenicUartState *s = opaque;
    uint32_t ret = 0;

    switch (addr) {
    case UART_RBR:
        ret = s->lcr & LCR_DLAB ? s->divider & 0xff : uart_read_rbr(s);
        break;
    case UART_IER:
        ret = s->lcr & LCR_DLAB ? s->divider >> 8 : s->ier;
        break;
    case UART_IIR:
        ret = uart_iir(s) | (uart_fifo_mode(s) ? IIR_FIFO : 0);
        break;
    case UART_LCR:
        ret = s->lcr;
        break;
    case UART_MCR:
        ret = s->mcr;
        break;
    case UART_LSR:
        ret = uart_lsr(s);
        if (s->lsr) {
            s->lsr = 0;
            uart_update_irq(s);
        }
        break;
    case UART_MSR:
        ret = s->msr;
        if (s->msr & MSR_DELTAS) {
            s->msr &= ~MSR_DELTAS;
            uart_update_irq(s);
        }
        break;
    case UART_SPR:
        ret = s->spr;
        break;
    case UART_ISR:
        ret = s->isr;
        break;
    case UART_UMR:
        ret = s->umr;
        break;
    case UART_UACR:
        ret = s->uacr;
        break;
    case UART_R34:
        ret = s->r34;
        break;
    case UART_RCR:
        ret = uart_fifo_mode(s) ? s->rx_count : 0;
        break;
    case UART_TCR:
        ret = uart_fifo_mode(s) ? fifo8_num_used(&s->tx_fifo) : 0;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: read of unknown offset 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        break;
    }
    trace_ingenic_uart_read(addr, ret);
    return ret;
}

static void uart_write_thr(IngenicUartState *s, uint8_t val)
{
    if (!uart_fifo_mode(s)) {
        fifo8_reset(&s->tx_fifo);
    } else if (fifo8_is_full(&s->tx_fifo)) {
        /* The ring's count wraps to zero: what was queued is lost */
        qemu_log_mask(LOG_GUEST_ERROR, "ingenic-uart: TX FIFO overfilled\n");
        fifo8_reset(&s->tx_fifo);
        uart_update_irq(s);
        return;
    }
    fifo8_push(&s->tx_fifo, val);
    uart_tx_kick(s);
}

static void uart_write_fcr(IngenicUartState *s, uint8_t val)
{
    bool leave_fifo = uart_fifo_mode(s) && !(val & FCR_FME);

    if ((val ^ s->fcr) & FCR_FME) {
        val |= FCR_RFRT | FCR_TFRT;
    }
    if (val & FCR_RFRT) {
        unsigned count = s->rx_count;

        uart_rx_reset(s);
        /* What the FIFO held still reads as data ready, until a read */
        if (leave_fifo) {
            s->rx_count = count;
        }
        s->rx_err_pos = 0;
        s->timeout_pending = false;
        timer_del(s->timeout_timer);
    }
    if (val & FCR_TFRT) {
        fifo8_reset(&s->tx_fifo);
    }
    if (!(val & FCR_UME)) {
        uart_r34_clear(s);
    } else if (!(s->fcr & FCR_UME)) {
        uart_r34_settle(s);
    }
    s->fcr = val & (FCR_FME | FCR_DME | FCR_UME | FCR_RDTR);
    if (leave_fifo) {
        uart_rx_load(s, s->rx_rp);
    }
    uart_tx_kick(s);
    qemu_chr_fe_accept_input(&s->chr);
}

static void uart_write(void *opaque, hwaddr addr, uint64_t val64,
                       bool ier_stored)
{
    IngenicUartState *s = opaque;
    uint32_t val = val64;

    trace_ingenic_uart_write(addr, val);
    switch (addr) {
    case UART_RBR:
        if (s->lcr & LCR_DLAB) {
            uart_r34_settle(s);
            s->divider = deposit32(s->divider, 0, 8, val);
            uart_update_params(s);
            uart_tx_kick(s);
            qemu_chr_fe_accept_input(&s->chr);
        } else {
            uart_write_thr(s, val);
        }
        break;
    case UART_IER:
        if (!ier_stored && (s->lcr & LCR_DLAB)) {
            uart_r34_settle(s);
            s->divider = deposit32(s->divider, 8, 8, val);
            uart_update_params(s);
            uart_tx_kick(s);
            qemu_chr_fe_accept_input(&s->chr);
        } else {
            if (!ier_stored) {
                qatomic_set(&s->ier, val & 0x1f);
            }
            uart_update_irq(s);
        }
        break;
    case UART_IIR:
        uart_write_fcr(s, val);
        break;
    case UART_LCR:
        if (((val ^ s->lcr) & LCR_SBK) && (s->mcr & MCR_LOOP)) {
            /* However long it lasts, a looped-back break lands one entry */
            if ((val & LCR_SBK) && uart_rx_samples(s)) {
                uart_rx_land(s, 0, true, false);
            }
        } else if ((val ^ s->lcr) & LCR_SBK) {
            int brk = !!(val & LCR_SBK);

            qemu_chr_fe_ioctl(&s->chr, CHR_IOCTL_SERIAL_SET_BREAK, &brk);
        }
        s->lcr = val;
        uart_update_irq(s);
        uart_update_params(s);
        break;
    case UART_MCR:
        s->mcr = val & MCR_MASK;
        uart_loop_modem(s);
        uart_update_irq(s);
        qemu_chr_fe_accept_input(&s->chr);
        break;
    case UART_SPR:
        s->spr = val;
        break;
    case UART_ISR:
        s->isr = val & 0x1f;
        break;
    case UART_UMR:
        s->umr = val & 0x3f;
        uart_update_params(s);
        qemu_chr_fe_accept_input(&s->chr);
        break;
    case UART_UACR:
        s->uacr = val & 0xfff;
        uart_update_params(s);
        break;
    case UART_R34:
        uart_write_r34(s, val & R34_MASK);
        uart_update_irq(s);
        break;
    case UART_LSR:
    case UART_MSR:
    case UART_RCR:
    case UART_TCR:
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: write of unknown offset 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        break;
    }
}

/*
 * The bus handlers run without the BQL and take it themselves. A vCPU
 * waiting for the BQL, which timers and I/O hold for as long as they run,
 * must not let a later IER write from the other vCPU land first: the
 * vendor 4.4 driver keeps IER's TDRIE bit in a shadow, takes no lock in
 * its interrupt handler, and stops transmitting for good if the two
 * disagree (the transmit data request enable of the console goes off
 * while the shadow says on, and only a received byte moves the console
 * on). On silicon the writes reach the UART in the order the cores issue
 * them (a T41NQ console took a million one-byte writes from the other core
 * without a stall), so IER takes its value here, as the write arrives. The
 * region being lockless also keeps TCG from leaving the block between the
 * shadow's store and this one. A vCPU thread the host stops right there
 * can still land its write late.
 */
static uint64_t uart_bus_read(void *opaque, hwaddr addr, unsigned size)
{
    IngenicUartState *s = opaque;
    bool locked = bql_locked();
    uint64_t ret;

    if (!locked) {
        bql_lock();
    }
    ret = s->gated ? 0 : uart_read(opaque, addr, size);
    if (!locked) {
        bql_unlock();
    }
    return ret;
}

static void uart_bus_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    IngenicUartState *s = opaque;
    bool locked = bql_locked();
    /* The other vCPU may flip DLAB while this one waits for the BQL */
    bool ier = addr == UART_IER && !qatomic_read(&s->gated) &&
               !(qatomic_read(&s->lcr) & LCR_DLAB);

    if (ier) {
        qatomic_set(&s->ier, val & 0x1f);
    }
    if (!locked) {
        bql_lock();
    }
    if (!s->gated) {
        uart_write(opaque, addr, val, ier);
    }
    if (!locked) {
        bql_unlock();
    }
}

static const MemoryRegionOps uart_ops = {
    .read = uart_bus_read,
    .write = uart_bus_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

/* The UART as U-Boot leaves it: 115200 8N1 from 24 MHz, FIFOs on */
static void uart_boot_state(IngenicUartState *s)
{
    static const struct {
        uint8_t off, val;
    } seq[] = {
        { UART_LCR, LCR_DLAB }, { UART_RBR, 13 }, { UART_IER, 0 },
        { UART_LCR, 0x03 },
        { UART_IIR, FCR_UME | FCR_FME | FCR_RFRT | FCR_TFRT },
    };

    for (int i = 0; i < ARRAY_SIZE(seq); i++) {
        uart_write(s, seq[i].off, seq[i].val, false);
    }
}

static void uart_reset_hold(Object *obj, ResetType type)
{
    IngenicUartState *s = INGENIC_UART(obj);

    s->divider = 0;
    s->ier = 0;
    s->fcr = 0;
    s->lcr = 0;
    s->mcr = 0;
    s->lsr = 0;
    s->msr = 0;
    s->spr = 0;
    s->isr = 0;
    s->umr = 0x10;
    s->uacr = 0;
    s->r34 = R34_RESET;
    uart_r34_clear(s);
    s->r34_line_dr = false;
    fifo8_reset(&s->tx_fifo);
    uart_rx_reset(s);
    s->tx_busy = false;
    s->rx_busy = false;
    s->timeout_pending = false;
    s->rx_err_pos = 0;
    timer_del(s->tx_timer);
    timer_del(s->rx_timer);
    timer_del(s->timeout_timer);
    g_clear_handle_id(&s->watch_tag, g_source_remove);
    qemu_set_irq(s->irq, 0);
    qemu_set_irq(s->dreq[0], 0);
    qemu_set_irq(s->dreq[1], 0);
    if (s->boot_state) {
        uart_boot_state(s);
    }
}

static void uart_clock_in(void *opaque, int n, int level)
{
    IngenicUartState *s = opaque;

    uart_r34_settle(s);
    s->gated = !level;
}

static int uart_post_load(void *opaque, int version_id)
{
    IngenicUartState *s = opaque;

    /* A byte held for a full backend: try it again */
    if (s->tx_busy && !timer_pending(s->tx_timer)) {
        timer_mod(s->tx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
    return 0;
}

static const VMStateDescription vmstate_ingenic_uart = {
    .name = TYPE_INGENIC_UART,
    .version_id = 5,
    .minimum_version_id = 5,
    .post_load = uart_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(divider, IngenicUartState),
        VMSTATE_UINT8(ier, IngenicUartState),
        VMSTATE_UINT8(fcr, IngenicUartState),
        VMSTATE_UINT8(lcr, IngenicUartState),
        VMSTATE_UINT8(mcr, IngenicUartState),
        VMSTATE_UINT8(lsr, IngenicUartState),
        VMSTATE_UINT8(msr, IngenicUartState),
        VMSTATE_UINT8(spr, IngenicUartState),
        VMSTATE_UINT8(isr, IngenicUartState),
        VMSTATE_UINT8(umr, IngenicUartState),
        VMSTATE_UINT16(uacr, IngenicUartState),
        VMSTATE_FIFO8(tx_fifo, IngenicUartState),
        VMSTATE_UINT8_ARRAY(rx_ram, IngenicUartState, RX_FIFO_SIZE),
        VMSTATE_UINT8(rx_rp, IngenicUartState),
        VMSTATE_UINT8(rx_wp, IngenicUartState),
        VMSTATE_UINT8(rx_count, IngenicUartState),
        VMSTATE_UINT8(tsr, IngenicUartState),
        VMSTATE_UINT8(rsr, IngenicUartState),
        VMSTATE_BOOL(tx_busy, IngenicUartState),
        VMSTATE_BOOL(rx_busy, IngenicUartState),
        VMSTATE_BOOL(timeout_pending, IngenicUartState),
        VMSTATE_UINT8(rx_err_pos, IngenicUartState),
        VMSTATE_TIMER_PTR(tx_timer, IngenicUartState),
        VMSTATE_TIMER_PTR(rx_timer, IngenicUartState),
        VMSTATE_TIMER_PTR(timeout_timer, IngenicUartState),
        VMSTATE_BOOL_V(gated, IngenicUartState, 2),
        VMSTATE_UINT32_V(r34, IngenicUartState, 3),
        VMSTATE_BOOL(r34_timing, IngenicUartState),
        VMSTATE_BOOL(r34_latched, IngenicUartState),
        VMSTATE_BOOL(r34_line_dr, IngenicUartState),
        VMSTATE_UINT16(r34_cycles, IngenicUartState),
        VMSTATE_INT64(r34_stamp, IngenicUartState),
        VMSTATE_UINT8_ARRAY_V(rx_flags, IngenicUartState, RX_FIFO_SIZE, 5),
        VMSTATE_UINT8_V(rx_out, IngenicUartState, 5),
        VMSTATE_BOOL_V(rx_held, IngenicUartState, 5),
        VMSTATE_END_OF_LIST()
    }
};

static void uart_realize(DeviceState *dev, Error **errp)
{
    IngenicUartState *s = INGENIC_UART(dev);

    if (!s->clock_freq) {
        error_setg(errp, "clock-frequency must be set");
        return;
    }
    fifo8_create(&s->tx_fifo, TX_FIFO_SIZE);
    s->tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, uart_tx_timer_cb, s);
    s->rx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, uart_rx_timer_cb, s);
    s->timeout_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, uart_timeout_cb, s);
    qemu_chr_fe_set_handlers(&s->chr, uart_can_receive, uart_receive,
                             uart_event, NULL, s, NULL, true);
}

static void uart_unrealize(DeviceState *dev)
{
    IngenicUartState *s = INGENIC_UART(dev);

    qemu_chr_fe_deinit(&s->chr, false);
    g_clear_handle_id(&s->watch_tag, g_source_remove);
    timer_free(s->tx_timer);
    timer_free(s->rx_timer);
    timer_free(s->timeout_timer);
    fifo8_destroy(&s->tx_fifo);
}

static bool uart_get_line_rate(Object *obj, Error **errp)
{
    return INGENIC_UART(obj)->line_rate;
}

/* Turned off, the byte on each line arrives now and the rest follow at once */
static void uart_set_line_rate(Object *obj, bool on, Error **errp)
{
    IngenicUartState *s = INGENIC_UART(obj);

    s->line_rate = on;
    if (on || !DEVICE(obj)->realized) {
        return;
    }
    if (s->tx_busy && timer_pending(s->tx_timer)) {
        timer_del(s->tx_timer);
        uart_tx_timer_cb(s);
    }
    if (s->rx_busy && timer_pending(s->rx_timer)) {
        timer_del(s->rx_timer);
        uart_rx_timer_cb(s);
    }
}

static void uart_init(Object *obj)
{
    IngenicUartState *s = INGENIC_UART(obj);

    memory_region_init_io(&s->mmio, obj, &uart_ops, s, TYPE_INGENIC_UART,
                          4 * KiB);
    memory_region_enable_lockless_io(&s->mmio);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), s->dreq, "dreq", 2);
    qdev_init_gpio_in_named(DEVICE(obj), uart_clock_in, "clock", 1);
    s->line_rate = true;
    object_property_add_bool(obj, "line-rate", uart_get_line_rate,
                             uart_set_line_rate);
}

static const Property uart_properties[] = {
    DEFINE_PROP_CHR("chardev", IngenicUartState, chr),
    DEFINE_PROP_UINT32("clock-frequency", IngenicUartState, clock_freq,
                       24000000),
};

static void uart_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = uart_realize;
    dc->unrealize = uart_unrealize;
    dc->vmsd = &vmstate_ingenic_uart;
    rc->phases.hold = uart_reset_hold;
    device_class_set_props(dc, uart_properties);
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
}

static const TypeInfo uart_info = {
    .name = TYPE_INGENIC_UART,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IngenicUartState),
    .instance_init = uart_init,
    .class_init = uart_class_init,
};

static void uart_register_types(void)
{
    type_register_static(&uart_info);
}

type_init(uart_register_types)

/* Every part numbers UART n's DMA requests 0x14 - 2n (TX) and 0x15 - 2n (RX) */
DeviceState *ingenic_uart_create(MemoryRegion *mem, hwaddr base,
                                 qemu_irq irq, Chardev *chr, const char *name,
                                 DeviceState *pdma, unsigned index)
{
    DeviceState *dev = qdev_new(TYPE_INGENIC_UART);

    qdev_prop_set_chr(dev, "chardev", chr);
    object_property_add_child(qdev_get_machine(), name, OBJECT(dev));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0, irq);
    for (int d = 0; d < 2; d++) {
        qdev_connect_gpio_out_named(dev, "dreq", d,
            qdev_get_gpio_in_named(pdma, "dreq", 0x14 - 2 * index + d));
    }
    memory_region_add_subregion(mem, base,
                                sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0));
    return dev;
}

/*
 * Have every reset leave the UART at base as U-Boot does, for a direct
 * -kernel boot. The board's reset handlers run before the devices' own
 * resets, which would undo anything they set.
 */
void ingenic_uart_boot_setup(hwaddr base)
{
    MemoryRegionSection sec = memory_region_find(get_system_memory(),
                                                 base, 4);
    IngenicUartState *s = sec.mr
        ? (IngenicUartState *)object_dynamic_cast(sec.mr->owner,
                                                   TYPE_INGENIC_UART)
        : NULL;

    if (sec.mr) {
        memory_region_unref(sec.mr);
    }
    assert(s);
    s->boot_state = true;
}
