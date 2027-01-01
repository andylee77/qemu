# Ingenic XBurst1 helper scripts

Companion scripts for booting and driving the Ingenic T-series machine
types (`ingenic-t10` through `ingenic-t33`) provided by this QEMU fork.
Distributed alongside the `qemu-system-mipsel` binary in release tarballs;
also usable in-tree from the build directory. The Linux tarballs also carry
`qemu-system-aarch64` with the SigmaStar Infinity6C machines (`ssc377d`
and its siblings), described in [SigmaStar Infinity6C](#sigmastar-infinity6c).

## Release binaries

The Linux binaries need glib, pixman and libslirp
(`libglib2.0-0 libpixman-1-0 libslirp0` on Debian and Ubuntu).
The Windows build carries the DLLs it needs next to the `.exe`.
Not every release has a macOS build: see
[Building on macOS](#building-on-macos). The Linux and macOS ones also
carry `qemu-system-riscv32`, which runs the RISC-V
cores of the T31, T23, T32, T33, T40, T41 and A1 (see
[Zeratul fast boot](#zeratul-fast-boot)); Windows cannot share its memory
with them.

Per-machine memory maps and the state of every block (modelled,
register-accurate, register-less window, stub), generated from the model
by `devdoc.py`, are in [devices/](devices/index.md), with the boot paths
and how the models were checked in [devices/README.md](devices/README.md).
`devdoc.py --check` fails when the pages are stale; CI runs it. The
SigmaStar machines' pages are in [devices/sigmastar/](devices/sigmastar/index.md),
written and checked the same way by `sigmastar-devdoc.py`.

## Building and testing

To build what the Linux releases ship (the A1's video decoder model decodes
with a static FFmpeg's H.264 and HEVC decoders; without it the decoder's
jobs complete with a mid-grey picture):

```sh
sh .github/scripts/build-ffmpeg.sh "$HOME/ffmpeg"
mkdir build && cd build
PKG_CONFIG_PATH="$HOME/ffmpeg/lib/pkgconfig" ../configure \
    --target-list=mipsel-softmmu,riscv32-softmmu,nds32-softmmu,aarch64-softmmu \
    --with-devices-aarch64=sigmastar --enable-slirp \
    --enable-ingenic-vdec-avcodec
ninja qemu-system-mipsel qemu-system-riscv32 qemu-system-nds32 \
    qemu-system-aarch64
```

`--with-devices-aarch64=sigmastar` builds the SigmaStar machines alone
into `qemu-system-aarch64` (`configs/devices/aarch64-softmmu/sigmastar.mak`)
rather than every ARM board; leave `aarch64-softmmu` out for the Ingenic
machines only.

### Building on macOS

With Homebrew, and without the SigmaStar machines:

```sh
brew install ninja pkg-config glib pixman libslirp dtc gmp
sh .github/scripts/build-ffmpeg.sh "$HOME/ffmpeg"
mkdir build && cd build
PKG_CONFIG_PATH="$HOME/ffmpeg/lib/pkgconfig" ../configure \
    --target-list=mipsel-softmmu,riscv32-softmmu,nds32-softmmu \
    --disable-docs --disable-werror --enable-slirp \
    --enable-ingenic-vdec-avcodec
ninja qemu-system-mipsel qemu-system-riscv32 qemu-system-nds32
```

### Before a change goes in

- `JOBS=4 sh .github/scripts/run-qtests.sh build qtest-logs` builds and
  runs every `tests/qtest/ingenic-*-test` against
  `build/qemu-system-mipsel` and every `tests/qtest/sigmastar-*-test`
  against `build/qemu-system-aarch64`, each under a 10 minute limit
  (`TIMEOUT`), with each test's log in `qtest-logs/`. A test that fails
  among the others runs once more alone and is reported as a flake if it
  passes then. A family whose binary is not built is skipped, and the
  summary says so. A new `ingenic-*-test.c` or `sigmastar-*-test.c`
  needs no edit to the script.
- `python3 contrib/ingenic/devdoc.py --check --qemu
  build/qemu-system-mipsel` fails when the device pages are stale; without
  `--check` it writes them. `python3 contrib/ingenic/sigmastar-devdoc.py
  --check --qemu build/qemu-system-aarch64` does the same for the
  SigmaStar pages.
- `scripts/checkpatch.pl` is clean on each commit, one change a commit
  under a `subsystem: summary` subject, as QEMU's
  [style](../../docs/devel/style.rst) and
  [patch](../../docs/devel/submitting-a-patch.rst) guides ask.
- Function multiversioning (`target_clones`) needs an ifunc resolver,
  which the Windows build lacks: guard it with `CONFIG_LINUX`.

CI (`.github/workflows/build-ingenic.yml`) builds for Linux x86_64 and
aarch64 and Windows (the SigmaStar machines for Linux only), runs
the Ingenic and SigmaStar qtests on both Linux builds and the
device-page checks on x86_64, and checks that the Linux binaries start
on Debian 12 and 13 and Ubuntu 24.04 and 26.04. It runs on an
`thingino-*` tag, which also publishes the release, and on demand on any
branch, a fork's included:

```sh
gh workflow run build-ingenic.yml --ref my-branch
```

One more job, `wasm`, builds the WebAssembly emulator described below. It
gates nothing: no other job waits on it, its failure does not fail the
run, and what it uploads (`wasm64-qemu-system-mipsel`) is not a release
asset.

### Building for WebAssembly

The tree builds `qemu-system-mipsel` for WebAssembly (wasm64) with
Emscripten: QEMU's Emscripten host support, a few fixes to it, and a TCG
backend (`tcg/wasm64`, Kohei Tokunaga's series) that interprets a
translation block until it has run 6000 times and then compiles it to a
WebAssembly module of its own. It is the source of the browser build of
thingino images, <https://github.com/thingino/qemu-web>. The tree's
Emscripten container has the compiler and the static libraries the build
links (zlib, libffi, pixman, GMP, glib):

```sh
docker build -t qemu-wasm64 \
    -f tests/docker/dockerfiles/emsdk-wasm64-cross.docker \
    tests/docker/dockerfiles
mkdir build-wasm emcache
docker run --rm --user "$(id -u):$(id -g)" \
    -e HOME=/tmp -e EM_CACHE=/emcache \
    -v "$PWD:/src" -v "$PWD/build-wasm:/build" \
    -v "$PWD/emcache:/emcache" -w /build qemu-wasm64 sh -ec '
        emconfigure /src/configure --cpu=wasm64 --static \
            --target-list=mipsel-softmmu \
            --disable-docs --disable-tools --disable-plugins \
            --disable-werror
        ninja qemu-system-mipsel.js'
```

That leaves `qemu-system-mipsel.js` and `qemu-system-mipsel.wasm` in
`build-wasm`. It has no user network (the container has no libslirp) and
no FFmpeg for the A1's decoder.

- Node.js: 23 or newer for wasm64; 24 is what it is tried on.
  `node scripts/run-emscripten.mjs build-wasm/qemu-system-mipsel.js --
  -M ingenic-t31 ...` runs it on a terminal, with the guest's files in a
  package made by Emscripten's `file_packager.py` (`--preload`). The
  monitor's `quit` does not end it: send the node process SIGINT.
- A browser: one with 64-bit WebAssembly memory (memory64) and
  `SharedArrayBuffer`, which the emulator's threads need, so the page has
  to be cross-origin isolated (`Cross-Origin-Opener-Policy: same-origin`,
  `Cross-Origin-Embedder-Policy: require-corp`).
  `--enable-wasm64-32bit-address-limit` is the series' option for an
  engine without memory64; it is not tried here.
- Input: nothing can wait on a file descriptor there (`qemu_poll_ns()`
  sleeps up to 1 ms and reports none ready), so the page or script hands
  a chardev its bytes itself: the chardev's id into `qemu_wasm_chr_idbuf()`,
  the bytes into `qemu_wasm_chr_inbuf()` (both in the exported `HEAPU8`),
  then `qemu_wasm_chr_input(len)`, which queues them for a bottom half of
  the main loop and returns how many it queued (`chardev/char-wasm.c`).
- The backend does not implement these TCG operations and leaves them to
  the generic expansions: deposit, unsigned extract and extract2, add and subtract with carry, not, andc, orc, eqv,
  nand and nor, the double-word multiplies and divides and the high
  halves of a multiply, the byte swaps, minimum and maximum, bit reversal,
  lea, and 128-bit guest loads and stores.

It is slow beside a native build: a thingino T31X image takes minutes to
reach its shell under Node.js, and longer in a browser.

## Scripts

| Script           | Purpose |
|------------------|---------|
| `qemu-bsp.sh`    | Main launcher. Auto-detects machine type from `-V <variant>`, sets up SSH and other port forwards, Wi-Fi, console socket/TCP, USB storage. |
| `qemu-uboot.sh`  | Start QEMU, wait for U-Boot prompt, send commands, capture output. Useful for scripting flash provisioning. |
| `qemu_drive.py`  | Connect to a UART chardev (UNIX socket or TCP), feed commands from stdin, append output to a log file. Pairs with `qemu-bsp.sh -c` / `-T`. |
| `qemu-boot.exp`  | Expect-based wrapper: wait for U-Boot, interrupt autoboot. |
| `qemu-cmd.exp`   | Expect-based wrapper: send a single U-Boot command, capture response. |
| `isp-trace.py`   | Read the ISP and sensor trace events: each frame's changes, snapshots, diffs between two runs, waveforms, a live page. See [ISP trace](#isp-trace). |

## Quick start

Boot a thingino firmware image on T31:

```bash
./qemu-bsp.sh -i thingino-cam.bin
ssh -p 2230 root@localhost   # password: root
```

Boot a different SoC family by selecting a variant — the machine type is
auto-detected from the `-V` prefix:

```bash
./qemu-bsp.sh -i thingino-t20.bin -V t20x      # ingenic-t20
./qemu-bsp.sh -i thingino-t21.bin -V t21n      # ingenic-t21
./qemu-bsp.sh -i thingino-t23.bin -V t23n      # ingenic-t23
./qemu-bsp.sh -i thingino-t30.bin -V t30x      # ingenic-t30
./qemu-bsp.sh -i thingino-t31.bin -V t31x      # ingenic-t31 (default)
./qemu-bsp.sh -i thingino-t10.bin -V t10l      # ingenic-t10
```

Run `./qemu-bsp.sh -h` for the full option list.

## Docker

`docker/Dockerfile` builds `qemu-system-mipsel`, `qemu-system-riscv32`
and the plugins from this tree, the way the releases are configured but
without the A1 decoder's FFmpeg. It lays them out as the release tarball
does, with `qemu-bsp.sh` as the entry point, so the container takes the
script's options:

```sh
docker build -f contrib/ingenic/docker/Dockerfile -t qemu-ingenic .
cp thingino-cam.bin /srv/cams/cam.bin          # a copy: QEMU writes to it
docker run --rm -it --init -v /srv/cams:/work -p 2230:2230 qemu-ingenic \
    -i /work/cam.bin -V t31x -L 0.0.0.0
```

The forwards listen on every address already, so `-p` publishes them
as they are. The console stays on stdio (`-it`) unless `-T` moves it
to a port on 127.0.0.1, which `-p` cannot reach: pass `-L 0.0.0.0`
with it, and publish that port on 127.0.0.1 only, as it is a root
shell. `-F HOSTPORT:GUESTPORT` adds forwards past SSH,
such as the web UI and RTSP, and `-W` puts the network on a Wi-Fi chip
for cameras without Ethernet (see [Wi-Fi](#wi-fi)):

```sh
docker run -d --init --name cam -v /srv/cams:/work \
    -p 2230:2230 -p 8088:8088 -p 8554:8554 -p 127.0.0.1:3331:3331 \
    qemu-ingenic -i /work/cam.bin -V t41nq -L 0.0.0.0 -T 3331 \
    -F 8088:80 -F 8554:554 -W atbm6062s,bus=msc1,ssid=thingino,psk=thingino123 \
    -E "-device image-sensor,model=os04d10,bus=i2c0"
```

`docker/compose.yaml` runs that camera as a service. Chrome will not
open some ports (10080 among them), so pick the web UI's host port with
that in mind. The emulation is CPU-bound: a T41 encoding 1440p keeps
two to three host cores busy.

## Supported variants

| Family | Variants |
|--------|----------|
| T10    | t10, t10l, t10n, t10a |
| T20    | t20n, t20x, t20l, t20z |
| T21    | t21n, t21l, t21z |
| T23    | t23n, t23x, t23dl, t23zn |
| T30    | t30n, t30x, t30l, t30a, t30z |
| T31    | t31n, t31x, t31l, t31a, t31zl, t31zx, t31al, t31zc, t31lc |
| C100   | c100 (a T31 machine) |
| T32    | t32nq, t32lq, t32xq, t32zn |
| T32Pro | t32prozl, t32prozn, t32prozx, t32provl, t32provn, t32provx, t32provnp, t32proa (a T32 machine) |
| CW080  | cw080sn, cw080snp (a T32 machine) |
| T33    | t33n, t33zl, t33zn |
| T40    | t40n, t40nn, t40xp, t40a |
| T41    | t41nq, t41lq, t41zn, t41xq, t41zx |
| A1     | a1n, a1l, a1x, a1a, a1nt |

A name that is not in the tables is an error that lists the ones that are
(the empty name is the machine's default).
The variant selects EFUSE/PRid bits and PLL config, read by the
firmware's `soc` tool and libimp, and how much DDR the part has: QEMU
warns when `-m` gives less, as firmware built for the part stops early
without it. Without `-m` each machine has its default RAM, and
`ingenic-t20` and `ingenic-t30` are a t20x and a t30x. The first 256 MiB
of RAM sit below the peripherals, all an XBurst1 SoC takes; on the T40,
T41 and A1 all of it shows again from 0x20000000, where Linux on a
512 MiB T40A or A1X finds the rest (at most 512 MiB on a T40 or T41,
1 GiB on an A1). Above the RAM, up to those 256 MiB, the DDR controller
reads 0 and drops writes, with no bus error and no mirror of the RAM, as
a T23DL (32 MB), T31X and T40N do: a vendor SPL that probes past the RAM
to size it carries on. The XBurst1 parts show their RAM again at
0x20000000 too, with the same hole above it (measured on a T20X, T21N,
T23N, T30X, T31X and T32LQ): a 3.10 kernel's `dma_common_mmap()` hands
user space that alias of a KSEG1 buffer. A T32 shows it at 0x30000000,
0x40000000 and 0x80000000 as well.

Every machine reports the model's own chip ID in eFuse words 0 to 2
unless `efuse-chipid` gives one, as 24 hex digits (words 0 to 2):
`-global ingenic-t31.efuse-chipid=51454d550badcafe12345678` on the T10 to
T33, `ingenic-t40.` on the T40 and T41, `ingenic-a1.` on the A1, so that
several machines in one test are told apart. The words Ingenic computes
from the chip ID follow it: the MXU licence in word 15 of a T20, T21, T30
or T31, and the words the fast-boot SDKs check (see
[Zeratul fast boot](#zeratul-fast-boot)). `efuse-file=<path>` loads a
chip's whole array instead, from a dump of its words (little-endian, from
word 0), in place of every word the model gives. The T21, T23 and T31
windows show 32 words (0x200-0x27f; the key hash is words 16 to 23) and
then read word 4 in every word up to 0x2ff, as a locked T31 and a T21N, T23N
and T23DL do (the T30's window is modelled to word 23 only: none has been
read further).

## Locating the QEMU binary

`qemu-bsp.sh` looks for `qemu-system-mipsel` in this order:

1. `$QEMU` environment variable
2. Same directory as the script (release tarball layout)
3. `../../build/qemu-system-mipsel` (in-tree dev layout)
4. `$PATH`

Set `QEMU=/some/other/path` to override.

## Useful environment overrides

```bash
QEMU=...      # path to qemu-system-mipsel
KERNEL=...    # path to uImage (required in linux mode)
UBOOT=...     # path to u-boot-spl ELF (required in uboot mode)
FLASH=...     # path to flash image (required in linux/uboot mode)
CMDLINE=...   # kernel command line (linux mode only; sensible default)
```

## Console scripting

```bash
# Expose UART1 as a UNIX socket and drive it from Python:
./qemu-bsp.sh -i fw.bin -c /tmp/qemu.sock &
echo "uname -a" | ./qemu_drive.py /tmp/qemu.sock

# Or as TCP for the /uart Claude skill:
./qemu-bsp.sh -i fw.bin -T 3331
```

## SPI NOR

The NOR part follows the image: an image of exactly 8 MiB is a W25Q64
(EF 4017), otherwise the smallest of 16, 32 and 64 MiB that holds it,
answering RDID as a W25Q128, GD25Q256 or W25Q512. The part ignores the
address bits above its size, so a read, program or erase beyond the end
lands at the address modulo the size, and a read running off the end
continues at 0. Firmware that
only knows the chip its board shipped with gets that one with `jedec-id`,
as datasheets print the ID: `-global ingenic-a1-sfc.jedec-id=0xc22019`
(a Macronix MX25L25645G) on the T40, T41 and A1,
`-global ingenic-t31-sfc.jedec-id=...` on the XBurst1 machines.

The T40, T41 and A1 NOR also answers the GigaDevice block protection that
the 4.4 `sfc-nor` driver exercises at probe: with SR3.WPS set every 4 KiB
sector (64 KiB blocks, 4 KiB in the first and last 64 KiB) powers up locked
and a program or erase of a locked one is ignored, until `0x39` unlocks it
(`0x36` locks, `0x3d` reads the lock, `0x7e` and `0x98` lock and unlock
all). The extended address register (`0xc5`, `0xc8`) is stored and read
back but does not change addressing, which the 4-byte mode makes moot.

## SPI NAND

`nand-id=0xc851` puts a GigaDevice GD5F1GQ5UE (128 MiB) on the flash
controller in place of the NOR: `-global ingenic-t31-sfc.nand-id=0xc851`
on the XBurst1 machines (T10 to T33), `-global ingenic-a1-sfc.nand-id=0xc851`
on the T40, T41 and A1. `nand-part` names the part instead (any of the
SPI NAND parts thingino's U-Boot and vendor kernels carry, such as
`W25N01GV` or `MX35LF1GE4AB`), with its ID, geometry, planes, ECC status
bits and timing; `nand-blocks` overrides its size in blocks. The image
holds the page data back to back, as thingino's and Ingenic's NAND images
do; `nand-layout=raw` takes a programmer's dump instead, each page
followed by its spare area. Pad the image to the chip size with 0xff, or
what the guest writes past its end is lost when QEMU exits.

Reads, programs and erases keep the chip busy for the part's tRD, tPROG
and tBERS (`nand-busy=off` ends them at once). `nand-bad-blocks=3,40`
marks blocks bad (the factory marker; they also fail erases and
programs), `nand-erase-fail-blocks=7` fails the erase of the blocks it
lists and nothing else, as a worn block does on silicon, so that the
driver's own bad-block marker program still lands (it replaces its list;
an empty one clears it), and `nand-ecc-correctable` and
`nand-ecc-uncorrectable` take lists of pages whose reads report corrected
or uncorrectable bit errors until their block is erased. All four can also
be set while the guest runs, with
`qom-set /machine/soc/sfc nand-bad-blocks 7` in the monitor.

```bash
head -c $(( (128 << 20) - $(stat -c %s fw.bin) )) /dev/zero | tr '\0' '\377' >> fw.bin
qemu-system-mipsel -M ingenic-t41 -m 128M -display none \
    -global ingenic-a1-sfc.nand-id=0xc851 \
    -drive file=fw.bin,format=raw,if=none,id=flash0 \
    -serial null -serial stdio
```

## Boot ROM and secure boot

Without `-bios` the machine loads the SPL from the flash image itself.
With `-bios` it runs a chip's real 32 KiB boot ROM instead (mapped at
0x1fc00000, the CPU starting at 0xbfc00000, its clock 24 MHz until the
SPL sets the PLLs), which boots as the chip does: from the source its
boot-select pads pick, then through its secure boot when the eFuse turns
it on. The pads are PC's (the T20's too: its ports are 0x100 apart and the
select is at 0x10010200), set with `-global ingenic-gpio.in-pc=<mask>` (see [Test inputs](#test-inputs)): `0xfffffffd`
(PC1 low) boots from SPI NOR, falling back to the SD card when the flash
holds nothing to boot, and `0xfffffffc` (PC1 and PC0 low) boots straight
from the SD card.
`ingenic-gpio.pinval=<mask>` sets every port's pads at once: with
`0xfffffffd` PA1, PB1 and the rest read low too, whatever the board wires
to them.

Secure boot is off unless the eFuse says otherwise:

| SoC | Security fuse | Key hash |
|---|---|---|
| T10 to T33 (`ingenic-t31.`) | `efuse-security=` is word 4; bit 16 turns secure boot on (a T32NQ with it on reads 0x21030000, a T31X 0x01000000) | `efuse-keyhash=`, words 16 to 23 |
| T40, T41 (`ingenic-t40.`) | `efuse-security=` (a T40N and T40XP read 0x01010000, the default; a Wyze Cam 4's T41NQ 0x00000003) | `efuse-keyhash=`, at 0x280 |

The key hash is the SHA-256 of the 256-byte RSA modulus the vendor's SPL
carries at 0x300, 64 hex digits. With it fused the ROM hashes the SPL
on the SHA engine and checks its RSA-PSS signature on the RSA engine,
both modelled, and boots it only if they match. A ROM that refuses an
SPL stops: the T31's blinks PB23 and PB24, and the T32's prints a code on
UART1 for each attempt (2349 accepted, 234b key hash mismatch, 234f bad
signature). On the T32, `efuse-fdekey=` sets words 40 to 47, the key its
vendor's dm-crypt reads.

A T31LC leaves the factory with secure boot on, so only Ingenic's signed
SPL boots it. That SPL also starts the T31's RISC-V core (`-R` runs it,
see [Zeratul fast boot](#zeratul-fast-boot)) with a firmware that loops
for as long as the chip runs, watching the ISP's three output sizes and
the encoder: above 2304x1296 it gates the ISP's clock (CLKGR bit 23),
and when bit 28 of the encoder's 0x13208200 is set, the encoder's (CLKGR1
bit 0). A T31LC image, its own key fused:

```bash
key=$(python3 -c "import hashlib,sys; print(hashlib.sha256(open(sys.argv[1],'rb').read()[0x300:0x400]).hexdigest())" t31lc.bin)
qemu-system-mipsel -M ingenic-t31 -m 64M -display none \
    -global ingenic-t31.soc-variant=t31lc \
    -bios t31_bootrom.bin -global ingenic-gpio.in-pc=0xfffffffd \
    -global ingenic-t31.efuse-security=0x01010000 \
    -global ingenic-t31.efuse-keyhash=$key \
    -drive file=t31lc.bin,format=raw,if=none,id=flash0 \
    -serial null -serial stdio
```

A T31LC camera's sensor is the firmware's own choice: its sinfo module
probes its list in order (a mis2008 at 0x30 first, an os02g10 at 0x3c
among the last), so add the one the board carries with
`-device image-sensor,model=<sensor>,bus=i2c0` or the ISP gets no frames.
A Jooan's firmware takes either of those two and streams two H.264
channels (1920x1080 and 640x360) with each.

Linux gates the static memory controller's clock (CLKGR0 bit 0, the A1's bit
7) on the parts whose kernel names it, and with it the bootrom: `devmem
0x1fc00000` then reads one and the same word at every address, as on the
chip. Clear the bit to read the ROM.

A T33L camera's own flash boots the same way, through the T33's bootrom.
Give it its chip's ID (eFuse words 0 to 2, 24 hex digits), its board's
inputs and its sensor, and run its TNPU core (`-N`, see below). PC1 low
boots from NOR; its factory-reset key, PA22, is active high and held low
by the board, so with every pad high the app takes it as held and resets
itself. The app feeds the watchdog only while its person detector, on the
TNPU, answers.

```bash
./qemu-bsp.sh -i t33l.bin -M ingenic-t33 -V t33l -m 64M -N -E "-bios t33_bootrom.bin \
    -global ingenic-t31.efuse-chipid=<24 hex digits> \
    -global ingenic-gpio.in-pc=0xfffffffd -global ingenic-gpio.in-pa=0xffbfffff \
    -device image-sensor,model=cv2005,bus=i2c0"
```

The hash engine (0x13480000) sits behind CLKGR0 bit 18 (SC_HASH) on a T31:
the bootrom leaves it set, and while it is set every offset reads
0x00108001 and takes no write, as on a T31X. Open, a block written with no
INIT starts from the SHA-256 IV, +0x14 and +0x1c read 0xdeadbeef, and a
store to +0x1c does nothing. The other parts have the registers but no gate
(measured on a T31X only).

On a T40 the 256 bytes at 0x1000f000, below GPIO port A, read 0 and drop
stores with no fault and no log, as on a T40XP; a T41 is not measured and
still faults the load.

Above the RAM and its aliases (from 0x30000000 on the T20 to T33, from
0x20000000 on the T40 and T41) up to 0xffffffff nothing answers on silicon
and a load never takes a bus error; it returns stale bus data. The model
reads 0 there and drops stores, under the RAM, its aliases and a T32LQ's
mirrors. Below 0x20000000 the unmapped windows are unchanged.

## Video

The camera pipeline of every T-series SoC and of the T40 and T41 is
emulated, from an image sensor on I2C through the ISP to the hardware
encoders, so the vendor drivers and `libimp` stream H.264, H.265 and
JPEG unmodified. Give the board its sensor with `-device image-sensor`:

```bash
./qemu-bsp.sh -i thingino-t31.bin -V t31x -E "-device image-sensor,model=gc2053,bus=i2c0"
```

The sensor answers at its usual I2C address with the chip ID its vendor
driver probes for, and sends frames while that driver has it streaming.
On the T10 to T31 it answers only while its MCLK reaches it, as on
silicon: PA15 on pin function 1 (the vendor kernels' `MCLK_PORTA`), and on
the T31 a CIMCDR divider that runs (its change enable written back to 0,
STOP clear, its source PLL on). `reset=18o` adds a reset pin that holds it
while driven active (`o` for active low, `O` for active high);
`mclk-gate=off` answers without the clock. The T32, T33, T40, T41 and A1
sensors answer as before: their MCLK pads are not known to the model.
On the T21, T23, T31, T32 and T33 it also needs its MCLK, which tx-isp
stops while the ISP is closed, and on all of them but the T21 a MIPI
sensor's frames need the CSI receiver out of reset, which tx-isp leaves
it only while the ISP is open. It sees eight colour bars over a luma
ramp, crossed by a white stripe every two seconds. Its options:

- `model`: cv2003, cv2005, cv8001, gc1084, gc13b0, gc2023, gc2053,
  gc2063, gc2083, gc3003a, gc4023, gc4653, gc4663, gc5603, gc5613,
  gc8613a, imx307, imx327, imx335, imx415, imx681, jxf22, jxf23, jxf28,
  jxf37, jxh42, jxh62, jxh63p, jxk04, jxq03, jxq03p, mis2008, mis20c1,
  os02b10, os02g10, os02n10, os03b10, os04d10, os05a10, os08a10,
  ov2710, ov2735b, ov9712, ov9732, ov9750, ps5250, ps5260, sc1235,
  sc1a4t, sc2135, sc2232, sc2232h, sc2235, sc223a, sc2300, sc2310,
  sc231hai, sc2331, sc2332, sc2336, sc2336p, sc301iot, sc3235, sc3332,
  sc3335, sc3336, sc3338, sc401ai, sc4236, sc431hai, sc4336, sc4336p,
  sc438hai, sc500ai, sc5235, sc5336, sc8238, sc830ai or sc835hai (the
  imx335, imx415 and sc438hai as the SigmaStar Infinity6C drivers run
  them, see [SigmaStar Infinity6C](#sigmastar-infinity6c))
- `bus`: the I2C bus the board's sensor sits on: `i2c0` on most
  cameras, `i2c1` on some T40 boards
- `address`: another I2C address, for a board that straps the sensor
  differently (the model's usual one by default): 0x36 for the imx327
  of thingino's T23, T30 and T31 drivers
- `fps`: the most frames a second the sensor sends, unset by default.
  Where the model knows its driver's modes (it has a line time) the frame
  rate follows the registers the guest wrote, frame length over line
  rate, so `set_fps` moves it. Up to 30 a second, and above that only in
  the modes whose rows say so, to 60 at most (the gc4653's 1080p and 720p,
  the gc4023's 120 fps window, the imx307's crop, the sc830ai's and
  sc4336p's 60, the sc3338's 100) or 45 (the T23 sc3336's table);
  elsewhere, and before a mode is written, 30. A mode above 30 loads the
  host (the 1280x360 window of the gc4023 at 120 fps is 4 times slower
  to boot and the guest never catches up), so `fps` given replaces the
  row's limit: `fps=15` for a host too slow for a mode, `fps=120` to let
  that window run. On a model with no line time it is the rate, above
  30 too
- `input`: the video input it feeds, 0 by default: on a board with more
  than one sensor, the VIC each sensor's frames go through. Input 1 sees
  the scene mirrored, 2 upside down and 3 both, so that a stream shows
  which sensor sent it
- `noise=on`: luma noise that changes every frame, for pictures an
  encoder cannot code small
- `light`: the scene's brightness in percent, 100 by default: a well-lit
  room. The cv2003, cv2005, gc2053, gc2063, gc2083, gc4023, gc4653,
  gc4663, imx307, imx327, imx335, imx415, jxf22, jxf23, jxf37, jxh42,
  jxh62, jxh63p, jxq03, jxq03p, mis20c1, os02b10, os02g10, os03b10,
  os08c10, ov2735b, ps5250, ps5260, sc1235, sc1a4t, sc2235, sc223a,
  sc2300, sc2331, sc2332, sc2336, sc2336p, sc301iot, sc3235, sc3332,
  sc3335, sc3336, sc3338, sc401ai, sc4236, sc4336, sc4336p, sc438hai,
  sc5235 and sc5336 follow
  their exposure registers, so the picture brightens and darkens with
  what AE sets, in linear light, and AE answers `light`; it can change
  while the guest runs (given `id=cam`,
  `qom-set /machine/peripheral/cam light 5` for dusk)
- `mains-hz`: the mains the light runs on, 50 or 60, off (0) by default.
  The light then pulses at twice that (100 or 120 Hz) as
  `1 - d cos(2 pi 2f t)`, a mean of 1 whatever the depth `d`: a rectified
  sine (sin squared) at 100%. That shape is a choice, lamps differ. Each
  line takes in the mean of it over its own integration time, which starts
  at the frame's start (frame number times the frame period) plus the line
  number times the line time, so the picture, the ISP's statistics and the
  raw frames carry horizontal bands where the integration time is not a
  whole number of the pulse's periods, none where it is, and the bands
  drift from frame to frame by what the frame period leaves over. The
  integration time is the one the exposure registers have latched (two
  frames after the write, as on silicon), so it follows what AE or
  anti-flicker picks; it applies to the models `light` lists, once the
  guest has written an integration time. The picture's rows are taken as
  the frame's lines in order, blanking counted, and the line time is the
  model's. In WDR the long exposure's bands show in the fused picture and
  each exposure's alone in its own; the IR LEDs do not flicker. With it
  off every frame is as before
- `flicker-depth`: how far the light swings, percent of its mean, 100 by
  default, used with `mains-hz`. Both can change while the guest runs
  (`qom-set /machine/peripheral/cam mains-hz 50`)
- `scene`: a YUV4MPEG2 file or FIFO to see instead of the bars (below)

A board's only sensor feeds whichever VIC its driver starts. The T40
also takes a second sensor, through VIC 1 into its second pipeline with
channels and statistics of its own, as an eufy T8416 runs its sc830ai and
sc3338 in its dual (allcached) mode:

```bash
-device image-sensor,model=sc830ai,bus=i2c1 \
-device image-sensor,model=sc3338,bus=i2c3,address=0x32,input=1
```

A third sensor (`input=2`, the T40's DVP port) feeds VIC 2, which has no
pipeline: its frames reach memory only raw, through the VIC's own capture,
as libimp's ISP bypass and tx-isp's `snapraw` take them (every VIC has
one: `echo snapraw 0 1 > /proc/jz/isp/isp-w02` saves a raw frame of
sensor 0). Raw frames are 16 bits a pixel, the sensor's bits at the top,
in the sensor's own Bayer order (below). Joint mode, two sensors'
pictures in one buffer, needs nothing more: the driver sets both pipelines' channels into it.

A T40's frame leaves its AF, ADR and defog statistics in memory beside
AE's and AWB's (pipeline 0's only), and its LCE and GSM histograms in the
RAMs behind 0x501a0 to 0x50218 (with two sensors, both pipelines'), in the
T41's layout: its driver unpacks them the same way and a T40XP's buffers
have those sizes, but what is in them was not compared. The driver works
on all five each frame, as it does on the part, which takes a guest more
of the host's time than AE and AWB alone. The LCE's local contrast curves
that come out of it do not change the model's picture.
When its driver stops the ISP with the sensor still sending, as the
gc4653's does, the rows of zones that had come of the last frame are in
memory and nothing follows: 0x24 bit 0 puts every register but the VICs'
back, so that a frame after the next clock-on finds no buffer
(`ingenic-isp-stop-test`). A driver that gives the buffers back before it
stops the ISP, as tx-isp does, has its next owner's memory written to
there, on the camera as here.

A T23 runs two or three sensors through its one VIC behind a MIPI switch,
the sensors taking turns frame by frame. Its dual-sensor tx-isp has the
VIC flip the switch itself, on the pin its `mipi_switch_gpio` parameter
names (GPIO 7 by default); given the switch's GPIOs instead (libimp's
`IMP_ISP_MultiCamera_SetSwitchgpio`, raptor's `[mipi_switch]`, which a
third sensor needs), it flips those after every frame. A T23 with a
sensor on input 1 is behind a switch as it is, and the VIC-flipped one
needs nothing more than each sensor's `input` (an okam QC5's two
os02n10 on I2C0 and I2C1); give the SoC the switch's GPIO with
`-global ingenic-t31.mipi-switch=N` (`mipi-switch2` for a third sensor)
for the driver that flips GPIOs, each sensor's input the switch position
that selects it; each streams at half the rate given (a third with
three). A jooan W8U, its main sensor at 0 on GPIO 7:

```bash
-device image-sensor,model=sc2336p,bus=i2c0,fps=30 \
-device image-sensor,model=sc2336p,bus=i2c0,address=0x32,input=1,fps=30 \
-global ingenic-t31.mipi-switch=7
```

Three sensors, as the T23 SDK 1.3.0's `sample-Encoder-Treble-Ivdc` runs
them on the dual-sensor tx-isp (switch GPIOs 6 and 7 in states 1, 2 and
3, all three mains over IVDC with `direct_mode=3`; the sample's second
and third sensors moved from I2C1 to I2C0):

```bash
-device image-sensor,model=jxh63p,bus=i2c0,address=0x40,input=1,fps=45 \
-device image-sensor,model=jxh63p,bus=i2c0,address=0x42,input=2,fps=45 \
-device image-sensor,model=jxh63p,bus=i2c0,address=0x46,input=3,fps=45 \
-global ingenic-t31.mipi-switch=6 -global ingenic-t31.mipi-switch2=7
```

The driver counts each frame in two interrupts and puts a frame it was
not ready for into the other sensor's buffers, so here VIC 0 holds each
frame until the guest has served the last one, set each channel up for
the next sensor and queued its buffers: the frame rate follows the guest.
With the VIC flipping the switch, a guest that begins to later than the
frame was due has it skipped, as a T23N does, and the same sensor's next
one comes, on the sensor's own time (`-trace ingenic_isp_skip`). The part
wants the guest ready before the frame starts, 1.2 ms after the last with
two os02n10, which none is here: with two sensors it has until the frame's
end. With this driver on one sensor the part's own limit holds, 0.8 ms
before the first line.
The W8U's thingino profile streams all four channels as it is (direct
mode 0). In direct mode 2 the two 1080p mains share the IVDC ring, and
the frames wait for the Helix too (below): mains and subs come out at the
same rate, the guest's.

The T32, T33 and T32 Pro run up to four sensors through their two VICs,
each with two inputs behind a switch of its own: inputs 0 and 1 on I2C0
and I2C1 at the sensor's own address, inputs 2 and 3 on the same buses
at its second one (0x3f for a gc2063, 0x10 for a gc5613), as the SDK's
three- and four-sensor demos have them. The core
takes their frames in turn, one per start from the driver (0x2c on a
T32, its top register list on a T33 and a T32 Pro). The T33's three gc2063:

```bash
-device image-sensor,model=gc2063,bus=i2c0 \
-device image-sensor,model=gc2063,bus=i2c1,input=1 \
-device image-sensor,model=gc2063,bus=i2c0,address=0x3f,input=2
```

The T33's and T32 Pro's cores hand the driver its defog statistics too:
once the driver has set its buffers (0xa210 to 0xa21c) the model fills
the next of them at each frame's statistics with three 21-bit sums (B, G
and R) for each of 10 x 18 zones and raises bit 10 of the system
interrupt (0x30028), where `tisp_defog_get_data` reads them. This follows
the driver alone: no T33 or T32 Pro has been measured for it, and 0xa20c
(the buffers less one) and 0xa208 (the sums' right shift) are taken to
work as the T41's 0xc28c and 0xc284 do (`ingenic-isp-stats-test`).

A T41's frame raises its interrupts in steps, two of the VIC (`isp-w02`)
and seven of the core (`isp-m0`), as a T41LQ counts them; a T41NQ counts
7.65 of the core. Each step waits up to 2 ms for the guest to serve the
last one, so a guest slower than the part counts most of them (6.0 to 6.5
of the core on a host that keeps up, 4 on one that does not), and a
frame's buffers are handed over a few milliseconds after they are filled.

A T31's core raises the end of a frame in steps that follow its clock, as they
come rows of its own apart, and its start 0.7 ms after the VIC's interrupt. A
T31X at 1440p and 30 fps counts 5.9 core interrupts a frame with the ISP at
300 MHz, 6.7 at 240, 7.1 at 200, 7.7 at 150 and 7.9 at 133, and one of the
VIC; the guest counts 6, 7, 7, 8 and 8. The steps wait for the guest in the
same way, but the channels' done come at their time whatever it has served, as
the driver has only until the next frame to queue a buffer. The start waits
for the VIC's interrupt to be served, as the core's handler would else clear
it: a slow guest counted as few as 7 of the VIC's a second. A T40's first
pipeline takes the steps of a T40XP, six of the core and two of the VIC; that
part counts 6.4 to 7.0 of the core, the guest 6.8 (`ingenic-isp-irq-test`).

A T32's, a T23's and a T21's take the steps noted at each run of the driver's
handlers on a T32LQ, a T23N and a T21N, the core's in rows of its own clock as
the T31's (`ingenic-isp-steps-test`). With several sensors on a T32 the bits
of a frame still come together, as they do on the parts not named here. A
frame of one streaming sensor, of the core and of the VIC:

| | the part, with a streamer | the guest |
|---|---|---|
| T32LQ | 6.6, 2.0 | 5.0, 2.0 |
| T23N | 4.8, 2.0 | 5.0, 2.0 |
| T21N | 3.2, 2.7 | 3.0, 3.0 |

What a T32 has beyond the guest are the interrupts of its LSF (bit 30) and its
TMO's second pass (31), which the driver starts from the LCE's and the TMO's
statistics (8 and 9). Those are not modelled, nor are a T21's ADR and defog
statistics (20, 21), and their bits do not rise.

A T32's, a T40's and a T41's channel queues each finished frame's address
until the driver reads it, five at most. Their tx-isp reads one an interrupt
for some channels (the T32's all three with one sensor, the T40's 1 and 2,
the T41's 0 and 2), so where a guest serves two frames' interrupts as one,
an address stays behind until the stream restarts, and with two buffers the
stream runs at half its rate from there, or stops the second time, as on the
cameras; a T32's main over IVDC keeps its rate. The status word tells: the
channel's +0x7c, on a T32 +0x3c (0x133f023c is the T32's channel 1,
0x1331627c the T40's, 0x133f017c the T41's 0), keeps reading 0x100 in bits
11:0 where 0x001 is empty. A driver that reads until the queue is empty
recovers. The model is kinder in one thing: a buffer given back while a
frame runs still takes that frame, unless an address was left behind. And a
T32's next frame waits for a guest whose CPU the host kept from serving the
last one's; interrupts the guest itself holds off for a frame (some 40 ms at
30 fps, a long line on the serial console) cost what they do on the camera
(`ingenic-isp-done-test`).

The encoders behind them:

| SoC                       | Encoders                 | Output             |
|---------------------------|--------------------------|--------------------|
| T10, T20, T21, T23        | HELIX                    | H.264, JPEG        |
| T30                       | HELIX, RADIX             | H.264, H.265, JPEG |
| T31, T40                  | Allegro EL150            | H.264, H.265, JPEG |
| T41                       | Allegro EL200            | H.264, H.265, JPEG |
| T32, T33, T32Pro, CW080   | HERA, JPEG engine        | H.264, H.265, JPEG |

The IPU blends `libimp`'s OSD, and the ISP draws its own on the T23,
T32, T33, T40 and T41, as each of them draws it. In the ISP's direct
mode (`direct_mode=1`) the T23, T32, T33 and T41 send the main channel to
the encoder through the IVDC line ring rather than through memory. The
encoders run on the host CPU, so a 4K stream or a noisy one may come out
below the sensor's frame rate.
An H.265 picture is coded on several host threads, `h265-threads` on
`ingenic-avpu`, `ingenic-hera` and `ingenic-radix` (0, the default, is
the host's cores up to 8; 1 codes on the thread that was called alone):
rows of CTBs make their mode decisions and reconstruction in a wavefront,
a CTB once the row above has made the one to its upper right, while the
calling thread writes the bits in order. The stream is the same bytes at
any count. In a P picture a thread cannot know whether a neighbour ends
skipped or intra, so it goes on from what the entropy coder would most
likely decide, counting bits as it would write them; the coder checks each
block against its final neighbours and makes it again where they differ.
A block that skipping all but reproduces is left for the coder to make,
which it does only when it cannot show that skipping wins, so a still
scene costs little. On a 4-core host a thingino T32 with its 4K main
stream over IVDC (`direct_mode=1`) at 20 frames a second has them coded at
their rate with 4 threads and 19 with 2, where one thread of the former
coder took about 6 of every 20: the rest overflow the IVDC.
The ISP's frames run in QEMU's main loop: a frame the host takes longer
over than its period (two sensors of 8 and 3 megapixels, as an eufy T8416
boots with) is followed by an idle gap as long as the work, so the guest's
CPUs get at least half the host's time and the camera still boots. Under
`-icount` the frames keep the sensor's period.

`silicon-time=on` on `ingenic-avpu` (off by default) gives each H.264 and
H.265 job the part's own time in guest time, from START to its interrupt,
as measured on a T31X (a 1080p P picture: 16.2 ms in H.264, 19.2 ms in
H.265): while the host still codes a job whose time is up, the guest's
clock stands still. The encoder's jobs then take the part's time whatever
the host, and the guest runs slower than real time on a host slower than
the part. A thread of the encoder's own watches each job's time, stops the
clock as it comes and completes the job, so a main loop busy with an ISP
frame delays the interrupt neither in guest time nor in wall time. `-trace
ingenic_avpu_late` gives each interrupt's delay in both, and `-trace
ingenic_avpu_done` each job's completion in guest time, so a test can count
the frames in a second of guest time rather than of wall time.

The guest's own code still runs at the host's speed, in guest time: a T31X
coding 2560x1440 and a small stream at 30 fps has about 5 ms a frame for it,
so on a host slower than that it drops frames. With `-icount
shift=1,sleep=on` as well, guest time follows the instructions the guest
runs and it holds the 30, slower than real time. Under qtest and `-icount`
the main loop's timer keeps the job's time, and under `-icount` the CPUs
wait as the clock does.

`silicon-time=on` on `ingenic-hera` (off by default, the T32 only) gives a
T32's jobs at least the part's time: H.264 from memory 1.69 us a macroblock,
and a main over IVDC until 55 lines after its frame's last, as measured on a
T32LQ. HERA codes one job at a time, so another channel's fits only into the
vertical blank or waits a whole main frame, and its buffer then misses the
next frame but one: a sub stream with two buffers loses every third frame if
the guest's threads are too slow for the blank (1.3 ms). A T32LQ lost them
under 7.4 (main 30, sub 20.0; 30.0 with libimp's `FS(n)-tick` threads at FIFO
priority 2) and none under the vendor's 4.4. The option doesn't show which
guest would: the model draws the main as its job starts, 4 to 5 ms of the
guest's CPU, and most runs lose the frames under either kernel. Without the
option neither does. A job the host codes slower takes longer: the guest's
clock doesn't wait for it.

An H.264 P picture is by default what the model began as: each
macroblock skipped, coded with no motion, or intra. `h264-motion=search`
on `ingenic-avpu` and `ingenic-hera` (`off` is the default) has it search
for motion as a T31's AVPU does (whole-sample candidates on a quincunx
lattice in a window of -16 to +15 samples round the last picture's vector
on a grid of 8, the neighbours' vectors, then two rings of quarter samples;
8x8 transforms; the vector buffer at entry word 0x2e then holds them, and
holds zeros without it). A macroblock P_Skip's vector leaves no level in is
skipped before any search, as the T31 does. Against 79 High sequences a T31
coded, QP 22 to 42, the model agrees with its choice of skip, coded and intra
on 90% of macroblocks of 41 of them and 86% of the 38 that move more, all of
which its rules were fitted to, with P pictures 1.01 and 1.02 times its bytes; the
stand-in's are 3 and 6 times too big. On a 4-core aarch64 host a stock T31LC at
QP 44 comes out at about two thirds of the stand-in's encoded frames.
`h264-threads` (default 1, own property so the H.265
wavefront's count stays) spreads the search over that many threads at the
host's cores' expense, and did not raise the stock camera's frames. Use it
to check a stream's size or how a decoder takes a moving scene.
`h264-motion=fast` makes the search's decisions without its scan: no motion,
the prediction, the last picture's and the neighbours' vectors, then a walk
from the best of them inside the same window where that does not match well.
On the same two sets it agrees on 90 and 84%, with 1.04 and 1.15 times the
bytes and a PSNR 0.2 to 0.3 dB below the T31's. A 1080p P picture at QP 28
takes a 2.1 GHz Xeon 15 to 37 ms, where the stand-in takes 16 to 78 and the
search 16 to 70; at QP 15, where little can be skipped, noise and motion take
up to 1.7 times the stand-in's time.
An H.265 P picture is by default each block skipped or intra, every vector
zero. `h265-motion=search` on `ingenic-avpu` and `ingenic-hera` (`off` is the
default, and codes what it always did) has it search for motion as a T31's
AVPU does, as far as measured with synthetic pictures on one: whole-sample
candidates over 16 below to 15 above the window's centre, and a coarse
search at half size over 32 to 31, the centre being the vector the last
picture had at the same 16x16 on a grid of 8; the neighbours' and that
picture's vectors; a ring of halves and one of quarters. The coding blocks
are 32x32, or four of 16x16 where their vectors differ or a flat quarter
beside a textured one would take the textured one's quantization error;
each is skipped, merged with a neighbour's vector, coded as the difference
from the AMVP predictor (with or without a residual) or intra, by SSD and
bits. The streams decode bit for bit in ffmpeg: the merge, AMVP and temporal
candidates are those of a decoder for one reference picture, and the slice
header's temporal vector prediction is the T31's (the HERA's is assumed
alike). With a guest's `mv` buffer (entry word 0x2e) the model writes the
AVPU's records: four words for each 16x16 unit, in CTB order and the units of
a CTB in Z order, the first the vector (x in bits 0 to 15, y in 16 to 31, in
quarter samples) and the third 0x100 where the block is inter. The search
decides every block in order on one thread, by the bits the coder's contexts
make of it; the other `h265-threads` code the rows ahead of it by a guess of
those and leave it the vectors and residuals they found, so the stream is the
same on any number. A 1080p P picture at QP 28 takes a 2.1 GHz Xeon 119 to
239 ms on one thread and 56 to 93 on four, against 71 to 146 and 34 to 62
for the stand-in.
`h265-motion=fast` (on `ingenic-radix` too) walks to the whole-sample
vectors, from the last picture's and at half size first, where the search
scans, and skips a CTB whose first merge candidate leaves no level before
it looks for a vector; it is the search in everything else. Against 95
sequences a T31 coded, of still, moving and noisy pictures, its P pictures
come to 1.14 times the camera's bytes (the search 1.04, off 7.8, and off
1.5 dB worse). It takes 24 to 75 ms and 15 to 31 where the search and off
take the above; on the clean bars at QP 15, where off skips nearly all, it
takes 36 and 30 ms to off's 31 and 21. Not modelled: partitions below the
coding block, bi-prediction and the T31's choice of when the record's 0x100
is set.
The HERA hands a picture over in the halves `libimp` asks for (250 KiB
each by default), stopping at each until `libimp` has copied it. A T33L's
core stops a little past a half, the bytes already in the next one and
counted in the length: `bsfull-overshoot` on `ingenic-hera` is how far,
33 by default (a T33L's first stop; 32 to 96 over the stops read), 0 for
a stop at the half's end (`ingenic-hera-bsfull-test`).
On the T33 and the T32 Pro, 0x10168 and 0x1016c read where the last
picture's reconstruction ended, in the ring where there is one: their
`libimp` (2.0.2.1) reads the two after every picture and lists them as the
next picture's reconstruction address and then its reference. A T32LQ
reads 0 there, and so does the model's T32. The positions are the model's
own, where its rows ended: silicon compresses its reconstruction, and what
a T33L reads there was not captured (`ingenic-hera-odma-test`).
`capture=DIR` on `ingenic-avpu` leaves each job's slice data, its NV12
source and its settings (and, for a job coded as H.264 or H.265, here and on
the Helix, HERA and RADIX, `<name>-<seq>.rec`: its reconstruction as NV12 of
the picture's size, with the loop filter, which is what the next P picture
predicts from and what a decoder gives for the captured stream; a command
list of several slices leaves their data joined and a `slices` setting,
`first:rows:bytes` for each); an H.264 job's settings carry `mb_kind`, a hex
digit for each macroblock (0 I4x4, 1 I8x8, 2 I16x16, 3 P16x16, 4 skipped,
plus 8 for an 8x8 transform), which the byte-exact checks against silicon
read. `x-h264-types=<digits>` is for those checks only: a digit (0, 1, 2)
a macroblock in raster order forces the intra kinds an I picture codes,
silicon's own, so the slice data can be compared byte for byte; it is
not for guests.
Over IVDC a late picture is dropped, not delayed: the T23's driver
cancels a job that starts more than 500 lines into its frame (dmesg
`valid_data_line = ...`), 50 ms after it (`time = ...`) or after an
overflow (`overflow_cnt = ...`), and `libimp` then predicts the pictures
after it from the wrong rows of its reference ring until its next IDR.
So on the T23 a frame's lines wait for the Helix to take it, and the ISP
holds its next frame while the Helix codes the last (up to a frame time)
or the IVDC waits (up to 50 ms): the rate follows the encoder and the
guest, and a cancel comes from the guest falling further behind. The
OSD has to be the ISP's there: the frames reach `libimp` with no buffer,
at physical 0, and its IPU OSD writes over the kernel there.
`-trace 'ingenic_ivdc_*'` shows each frame, how many lines in an encoder
took it and the line counts the T23's driver checks;
`-trace 'ingenic_helix_*'` each Helix job's size, its source, reference
and reconstruction addresses, host time and macroblock counts.

How the stream leaves the camera is up to its firmware. A thingino
image with a wired interface serves RTSP on port 554: forward it when
QEMU starts (the Ethernet MAC takes the netdev `n0`) and watch:

```bash
qemu-system-mipsel -M ingenic-t31 -m 128M -display none \
    -drive file=fw.bin,format=raw,if=none,id=flash0 \
    -serial null -serial stdio \
    -netdev user,id=n0,hostfwd=tcp::8554-:554 \
    -device image-sensor,model=gc2053,bus=i2c0
ffplay -rtsp_transport tcp rtsp://thingino:thingino@127.0.0.1:8554/ch0
```

### Stream tap

Whatever the firmware does with its streams, the encoders can write them
to the host, with nothing in the guest changed: a stock image whose
streams go only to its vendor's cloud is watched the same way. Set
`x-stream-tap` to a directory on the encoder (the property is
experimental, and off by default; off, an encoder does nothing for it):

```bash
-global ingenic-avpu.x-stream-tap=/tmp/tap     # T31, T40, T41
-global ingenic-helix.x-stream-tap=/tmp/tap    # T10 to T30, the T41's JPEG engine
-global ingenic-hera.x-stream-tap=/tmp/tap     # T32, T33 (and ingenic-jpeg, its JPEG)
-global ingenic-radix.x-stream-tap=/tmp/tap    # T30's H.265
```

Each stream the guest codes becomes `<encoder>-<n>.h264`, `.h265` or
`.mjpg` there (JPEG files back to back; a snapshot is one), `<n>` counting
the encoder's streams from 0 in the order their first pictures are
written. The file grows with every picture; follow it with

```bash
ffplay -f h264 -follow 1 -i file:/tmp/tap/avpu-0.h264
```

or make a FIFO at the stream's path first (`mkfifo /tmp/tap/avpu-0.h264`)
and play that. A FIFO gets pictures once a player has it open, from an IDR
picture on, and drops them, to resume at the next IDR picture, while the
player is behind: the guest never waits for it. A video file starts at the
first IDR picture that comes with its parameter sets.

The output is what the guest's application receives. A core writes only an
H.264 or H.265 picture's slice data; the parameter sets and the slice
header are libimp's, so the tap joins both:

* AVPU (T31, T40, T41): libimp writes the headers into the stream buffer
  right before the slice data's offset (the command list's), H.264 before
  the job (`0x220` bytes are left for them), H.265 after it. The stream is
  the command list's channel buffer.
  libimp writes an H.264 IDR picture's PPS extension byte (High profile)
  some time after the job, so a High profile IDR picture waits until its
  PPS is whole (seen on a Wyze Cam 4's second stream: its PPS lacked the
  byte in the tap's first looks and had it in what the guest's streamer
  handed out).
* HELIX (T10 to T23, T30 JPEG), HERA (T32, T33), RADIX (T30): libimp keeps no
  header in front of the core's window. It copies the slice data (the
  window is shared by all channels) and builds the NALs, with the 03
  bytes, in its own stream buffer. The tap finds the escaped slice data in
  the guest memory written since its last look, and takes the NALs' start
  code and header from before it. Where libimp's ring is in user-space
  pages (the T30's SDK demo), the picture lies in pages that are not next
  to each other in RAM, and the tap follows it from each page to the one
  that starts with the next bytes. The stream is the
  channel's reconstruction ring (HELIX where it has one). Where the core
  adds the 03 bytes itself (the T33's HERA lists ask for it), libimp adds
  none and the tap looks for the slice data as the core wrote it.
* JPEG: the AVPU and the T32's engine write the whole file. HELIX writes
  the scan; libimp's JFIF header and EOI are found round it.

A picture is written once the bytes before its data are a slice NAL's start
code and header (for H.265 one a decoder takes as the first slice of a
picture: libimp may copy the data a moment before it writes the header, and
what the buffer held then can look like a start code), with the parameter sets that go with an IDR picture
(`ingenic_enc_tap_*` trace events show each picture and each drop); one
that does not show up in memory within 8 seconds of guest time is dropped
with a warning (a busy host starves the guest, and libimp hands a picture
over more than a second late then; the trace shows how long each waited). Streams that share an encoder and a size, on an encoder
that cannot tell them apart (a HELIX without a ring), are one stream. On,
the tap costs a copy of each picture, a look at the pages written in the
last 2 ms of guest time, and the guest's first write to each page after a
look going the slow way.

### Frame tap

The ISP's pictures can be written to the host the same way, ahead of any
encoder: each ISP channel's picture and the raw frame of each VIC. Set
`x-frame-tap` to a directory on the ISP (experimental, off by default; off,
the ISP does nothing for it and renders nothing extra):

```bash
-global ingenic-isp.x-frame-tap=/tmp/tap       # T21 to T41, and the T30's multi-scaler
-global ingenic-t20-isp.x-frame-tap=/tmp/tap   # T10, T20, and the T30's Apical core
```

A T30 has both devices: the channels come from the multi-scaler
(`ingenic-isp`), the raw frame from the Apical core (`ingenic-t20-isp`).

* `isp-<pipe>-<chan>.y4m`: each channel's picture as the ISP puts it out
  (its crop window of the scaled frame, with the overlays), the NV12 the
  guest's buffer gets written as a YUV4MPEG2 stream, 4:2:0 planar, at
  the sensor's frame rate. A channel an IVDC takes straight to the encoder
  (direct mode: T23, T32, T33, T41) writes no buffer, but its picture is
  drawn for the tap all the same. A T10 or T20's channels are its FR, DS1
  and DS2 writers, 0 to 2. An ISP with one pipeline (all but the T40)
  takes several sensors' frames in turn through it, so `<pipe>` is the
  sensor's input there: `isp-1-0.y4m` is the second sensor's main channel.
* `raw-<n>-<W>x<H>-<pixfmt>.raw`: the frame VIC `<n>` takes from the
  sensor, as 16-bit little-endian samples, frames back to back, the
  sensor's bits (the VIC's 8, 10 or 12) left justified in 16 with the low
  bits 0, the way the VIC's raw capture writes them. `<pixfmt>` is ffmpeg's
  name for the sensor's Bayer order, such as `bayer_bggr16le` (on a T10,
  T20 or T30 10-bit samples, before any black level or gain).

A file starts with the channel's or VIC's first frame and grows with each
one. A new size (the guest reconfigures a channel) goes on in a new file:
`isp-0-0-1.y4m`, the next size in a `.raw`'s name. Play them while the
guest runs:

```bash
ffplay -follow 1 -i file:/tmp/tap/isp-0-0.y4m
ffplay -follow 1 -framerate 25 -f rawvideo -video_size 1920x1080 \
    -pixel_format bayer_bggr16le -i file:/tmp/tap/raw-0-1920x1080-bayer_bggr16le.raw
```

The raw file's size and pixel format are in its name; ffmpeg and ffplay
debayer it themselves (`-pixel_format bayer_bggr16le`). The y4m header
carries the sensor's frame rate, so a channel that drops frames plays
faster than the guest sees it. At 1080p a file grows by 3 MB a frame (raw:
4 MB) as fast as the guest runs, so for more than a few seconds use a FIFO
(below) and a player or `ffmpeg -frames:v N`.

A FIFO made beforehand at `isp-<pipe>-<chan>.y4m` or `raw-<n>.raw` is used
instead of a file: it gets the stream (a `.y4m` with its header first) once
a reader has it open, drops a frame that finds the last not yet read, and
never makes the guest wait. `mkfifo /tmp/tap/isp-0-0.y4m` and then
`ffplay /tmp/tap/isp-0-0.y4m`, or
`ffmpeg -i /tmp/tap/isp-0-0.y4m -frames:v 5 f%02d.png` for five frames.

Cost: off, nothing. On, each channel's picture is copied (and converted to
planar); the raw frame, and the picture of a channel an IVDC takes, are
rendered a second time, which at 1080p and up can take longer than the
guest's frame time. A render over 10 ms of host time is followed by a pause
as long, in which those frames are skipped, so the tap takes half the host
at most; on a slow host the raw file has fewer frames than the guest's VIC
saw. A FIFO or file nobody reads is not written to.

### Scene from a video

With `scene=` the sensor sees a video instead of the bars, in every
picture the guest gets: each ISP channel, the raw Bayer frames, the AE
and AWB statistics, and so what the encoders code. The source is
YUV4MPEG2, 4:2:0, the format the frame tap writes; ffmpeg decodes
outside and QEMU takes no decoder. The bars stay the default, and show
too until a FIFO's first frame arrives.

A file loops, the guest's frame n showing the file's frame n modulo its
frames, so a run repeats exactly:

```bash
ffmpeg -i clip.mp4 -vf fps=25 -pix_fmt yuv420p -f yuv4mpegpipe clip.y4m
-device image-sensor,model=gc2053,bus=i2c0,fps=25,scene=clip.y4m
```

A FIFO is live: a thread of the model reads it as ffmpeg writes, keeps the
latest frame and a partial frame until it completes, and takes up a writer that goes
away and comes back (the picture stays as it was meanwhile; a new header
may change the size). The guest never waits on it. Start the writer
before or after the guest; `-re` keeps ffmpeg at the video's own pace,
as a camera is:

```bash
mkfifo /tmp/scene.y4m
-device image-sensor,model=gc2053,bus=i2c0,fps=25,scene=/tmp/scene.y4m
ffmpeg -re -stream_loop -1 -i clip.mp4 -vf fps=25 -pix_fmt yuv420p \
    -f yuv4mpegpipe -y /tmp/scene.y4m                  # a video file
ffmpeg -re -loop 1 -i face.jpg -vf fps=25 -pix_fmt yuv420p \
    -f yuv4mpegpipe -y /tmp/scene.y4m                  # a still picture
ffmpeg -f v4l2 -i /dev/video0 -vf fps=25 -pix_fmt yuv420p \
    -f yuv4mpegpipe -y /tmp/scene.y4m                  # a USB camera
ffmpeg -rtsp_transport tcp -i rtsp://camera/stream -vf fps=25 \
    -pix_fmt yuv420p -f yuv4mpegpipe -y /tmp/scene.y4m # a camera's stream
```

Each render takes the frame at the size it asks for (main, sub and raw
from one source), averaging the source pixels each lands on, so a source
of the main channel's size and aspect shows undistorted. The light and
its ramp, `kelvin`, IR and the IR-cut filter, `noise`, `sensor-noise`,
each input's mirror and flip, `stamp` and `info` apply on top, as on the bars;
`object` is the bars' and `grey` replaces the scene. A file or stream that
is not 4:2:0 YUV4MPEG2 is refused at start (`-pix_fmt yuv420p`).

Raw frames (the VICs' raw capture, the T41's and T32's raw WDMA, a T10's,
T20's or T30's raw writer, the frame tap's `.raw` files) come in the
sensor's own Bayer order, as on silicon, where the ISP's order register
changes nothing in the raw frame. Each model
has the order its vendor drivers give for the unmirrored, unflipped
readout (BGGR for most, RGGB for the gc2053 and gc4023, GRBG for the
gc4653); `bayer=rggb`, `grbg`, `gbrg` or `bggr` sets another. A real
sensor's order moves with its own mirror and flip, which the model does
not follow.

The ISP core's own order register sets the order its demosaic works in,
and the pictures follow it, as measured on a T31X, a T41NQ and a T40XP: a
T31's and T23's 0x008 and a T41's and T40's 0x088, bits 4:0, code 0 RGGB,
1 BGGR, 2 GRBG, 3 GBRG (a T41's and T40's 0x008 is not it and reads 0; a
T40's 0x078 reads 0 too). A T21's 0x008 and a T32's and T33's 0x078 are
that register on the drivers' word and by the values and masks a T21N and a
T32LQ read back (0x008 keeps 5 bits; 0x078 and 0x088 keep bits 4:0, 8, 9,
12, 16 and 20), but their sensors' test patterns (a grey ramp) show no
order, so the effect there is assumed, as is the T33's. A T33's driver
writes it to 0x08 instead in its IPC mode, which is not modelled. A T40's
2 and 3 are not told apart on silicon (its sensor is RGGB, and both turn it
magenta). An order that is
not the one the sensor's driver says gives what a demosaic in it makes of
the frame: red and blue swapped when the greens stay where they are, a
magenta cast when they move. The NV12 channels, the statistics and the
RDMA's frames follow; the raw taps stay the sensor's. Codes of 4 and up
are accepted and do nothing (`-d unimp`). The order counts once the guest
has written the register; a guest that never does gets the sensor's.

The driver's order is the model's for most parts. For those whose drivers
switch the media bus code with the flip (jxf37, jxh62, jxf22, os02g10,
os02n10, os03b10, ov2735b, gc2023, cv2003, cv8001) it follows the flip registers the guest has
written, as the drivers' set_vflip say, the 3.10 and 4.4 ones both where
they differ, so a sensor flipped before streaming or as it runs keeps its
colours and an order written as frames run shows, as it does on silicon.
The unflipped order counts as well on a flipped sensor, as some drivers of
the same sensor (the jxf37p's, the jxf23's 3.10 one) flip and keep it.
The gc5603's code also goes with its mode (GRBG, but BGGR in the T41's
2960x1666 and 40 fps modes), which the model does not tell: both count as
what its driver says. A sensor's `bayer=` that its guest's driver does not
say now shows on the parts that follow the register (the driver's order is
the table's, not the property's).

The T10's, T20's and T30's 0x80018 (the Apical core's order: 0 RGGB, 1
GRBG, 2 GBRG, 3 BGGR; a T30X's driver writes the same, and a T30X also
reads 1 in 0x008) keeps its low two bits (measured on a T20X and a T30X) and
moves no picture: the SC4236's and JXF23's test patterns are grey or not
found, so what the demosaic does with it is unmeasured. The A1 has no ISP
(`ingenic-isp-bayer-test`).

### Text over the picture

`info=on` writes over the sensor's picture what it was taken from: the SoC,
the sensor's model, the size the video input takes, the frame rate the
sensor is set to (by the guest's registers, or `fps=`) and the one measured
in guest time over the last second, the frame's number, and the integration
time and gain the guest set for that frame (in WDR, the long exposure's).
What is not known is left out, such as the exposure of a sensor whose
registers are not modelled. The text grows with the picture and stands on the
edge between the bars and the ramp, upright on a mirrored input too; in a
picture under 368 columns or 154 rows it is moved or cut off.

```bash
-device image-sensor,id=cam,model=gc2053,bus=i2c0,info=on
```

In the monitor `qom-set /machine/peripheral/cam info on` (or `off`) switches
it while the machine runs. `vendor=` and `soc=` replace the names the machine
gives; an empty one is left out.

AE and AWB measure the picture without the text, and so do the AF and motion
statistics of the T10, T20 and T30 and the WDR statistics of the T31 and T41.
The other statistics (AF, tone mapping, defog), raw frames and the guest's
own motion detection see it. A `usb-uvc-camera` with `sensor=` shows it
without the size and the rates, unless the SoC's video input takes the same
sensor.

### Lens and autofocus

`lens=on` makes the picture as sharp as the lens is well focused. The focus
and the zoom are places in steps from the lens' stops, the best focus follows
from the zoom and the subject's distance, and the picture is blurred (a box
blur of the luma and the chroma) by an amount that grows with the distance
from it; every statistic that reads the picture follows. With `texture`, the
AF sums of the T31, T23, T21, T32, T40 and T41 and the zone contrasts of the
T10, T20 and T30 each have one peak over the focus' whole travel, at the best
place, falling off to both sides (`ingenic-sensor-lens-test` reads them in the
ISPs' registers; a guest's own autofocus has been run on a T31 only, below).
Without `lens` and `texture` the picture is as it was, byte for byte, at no
cost.

| Property | Meaning |
|---|---|
| `lens` | blur the picture by the focus' error |
| `focus`, `zoom` | the lens' places in steps, `qom-set` at run time |
| `subject-distance` | the subject's distance in mm (0: far away); a nearer subject needs the focus further out, more so with the zoom in |
| `lens-blur` | the blur radius for a step of error, in 1/1000 pixel at 1920 pixels across (150 by default), growing with the focal length |
| `texture` | luma levels of hard-edged texture (blocks of 1 to 64 pixels) added to the bars' picture, so that there is something to focus on; 0 (off) by default, 40 is plenty |

The curves are invented, not measured on a lens: a 4x zoom of 400 steps over
2.8 to 12 mm, the focus' step 10 micrometres, and a tracking curve (the best
focus at the zoom's every place for a far subject) fitted to where a Vanhua
Z55D's stock firmware drives its focus motor along the zoom. The field of
view does not change with the zoom (that would need the picture resampled
every frame), nor does the light. With a still scene (`motion=off`) a
blurred picture is kept, for each of four sizes it is drawn at, until
something changes; a moving one is blurred every frame. With `texture=40` a
T31X guest at 1920x1080 needed about 20 ms a frame for the ISP's work with a
still scene and 30 ms with a moving one, against 11 ms without the lens:
its main stream fell from 28 to about 19 and 13 frames a second on a 4 CPU
host. Without `lens` nothing is lost.

`ms419xx` takes `lens=<the sensor's id>` with `lens-zoom=` and `lens-focus=`
naming the motor (0 for A and B, 1 for C and D) that moves each: its
position in `lens-step` units (64 by default, the vendor's step) is the
lens' place, and `lens=on` is set on the sensor. A chip's two motors may be
the zoom and the focus, or each of two chips one; the sensor comes first on
the command line. A `gpio-stepper` does the same with `lens=`, `lens-axis=`
(`focus` or `zoom`) and `lens-step=` (its half steps to a step of the lens).
For a motor of another kind `qom-set /machine/peripheral/cam focus 120` does
the same.

```bash
-device image-sensor,model=gc4653,bus=i2c0,id=cam,lens=on,texture=40,motion=off \
-device ingenic-gpio-spi,id=lens-spi,clk=61,mosi=59,miso=60,cs=62,cs-high=on,mode=3 \
-device ms419xx,id=lens,bus=lens-spi,cs=0,vd-pin=63,out-lead=on,range-ab=25664,range-cd=76864,pi-ab-pin=54,pi-ab-pos=14016,pi-ab-level=1,pi-cd-pin=51,pi-cd-pos=19776,pi-cd-level=1,lens=cam,lens-zoom=0,lens-focus=1
qom-set /machine/peripheral/cam subject-distance 1500
qom-get /machine/peripheral/cam focus
```

On a Vanhua Z55D that is its stock firmware's lens (zoom on AB, focus on CD,
`-global ingenic-gpio.in-pa=0xfffebdff` as above), whose own autofocus
runs after the app's start-up calibration: after every zoom move, and when
the picture changes (a `qom-set` of the focus or the subject's distance),
it ended within two steps of the best focus in 23 of 25 runs (kicks of the
focus by up to 40 steps, a subject at 1 m, zooming from either side); a kick
of 60 at the tele stop, next to the lower stop, was not recovered (39 off),
nor was the zoom move after it (12 off). A guest's own search
reads the AF statistics (the T31's zone sums, `IMP_ISP_Tuning_GetAfHist`)
and moves the focus motor: `qom-get /machine/peripheral/lens steps-cd` and
the `focus` of the sensor say where it is, and the best place, which
the zoom and `subject-distance` set, is the focus at which the statistics
peak. The best place for a far subject follows the zoom's place z in steps:
`8 + 528.6 * (1 - (z / 400) ^ 3.76)` (a fit to what the stock firmware does;
invented as a lens, not measured), and a subject at d millimetres adds
`100 * f * f / (d - f)` with f the focal length, `2.8 + 9.2 * z / 400` mm
(d - f at least f).

The lens blurs the picture the sensor sees, before a sensor's samples and
the ISP's demosaic: an ISP whose Bayer order only swaps red and blue keeps the
peak, one that puts the greens elsewhere than the sensor has them makes a
zipper on the coloured areas that no focus takes out, and the statistics
have no peak.

### Lens correction

The T21's, T23's, T31's, T40's and T41's ISPs correct lens distortion along
each row (the HLDC, `hw/misc/ingenic-isp-hldc.c`) once its bypass bit is
clear: bit 20 of 0x40 on the T40 and T41 (0x6c for the T40's second
pipeline), bit 18 of 0x0c on the T23 and T31, bit 13 of 0x0c on the T21. The
block is at 0x15000 (T40, T41; 0x15080 for the T40's second pipeline),
0x9000 (T23, T31) or 0x2200 (T21), ten settings at 0x04 to 0x28 (k1 and k2, zoom, norm,
centre, the luma's then the chroma's) that take effect at a frame start
once asked for: through 0x44 bit 0 (luma) and 1 (chroma), or on the T21,
which has no 0x44, bits 0 and 4 of 0x00.

What tx-isp does with it, read from the vendor drivers and the sensor IQ
files: every IQ file of the T21 (36 checked) and T23 (33) and all but one of
the T31's (sc4236) and T40's (sc223a) bypass it, and the T41's tx-isp leaves
it bypassed; the T23's and T40's libimp can program it
(`IMP_ISP_Tuning_SetHLDCAttr`), the T31's and T21's only the tuning file's
block. A T41NQ, a T31X and a T40N have been measured: the settings read the
active copy and a write shows once 0x44 asks and a frame starts (which
clears 0x44; the T31 reads both its bits back, the T40 and T41 bit 0), 0x00
keeps 0x00010001, the T40's second block resets as the T41's, and the T31's
state words (0x2c to 0x40) differ from the T41's. The T41NQ's masks, remap
and stall rule, the T21's and T23's registers, the T21's latch and the T40's
second pipeline taking its frame size from its channel 0 are assumed. `ingenic-isp-hldc-test` runs each part's block and frames
through the correction against a reference remap.

### A1 video decoder

The A1's VC8000D decoder (0x13100000, IRQ 42) is modelled the way the
vendor `vdec.ko` and `libimp` drive it: the kernel starts a command-buffer
sequencer (VCMD), `libimp` fills the buffers with register writes to the
decoder core, and a core's enable bit decodes one picture of the stream
ring it was given: every slice of the picture, written to the picture
address as NV12 in the coded size, the stream position left where the
next picture starts. H.264 and HEVC (8-bit 4:2:0) are decoded; the
other codecs, the MMU and the reference-frame compression are not
modelled (a job in another mode only completes).

libimp reads a channel's pictures from a post-processor unit, not from the
decoder's pictures. Two units (register words 0x140 and 0x156; libimp uses
the one a channel's number differs from) take a window of the decoded
picture, scale it to the channel's output size and write it as NV12 or
NV21 to their own buffers. Measured against a bench A1N running the same
libimp calls: at the source size the output is byte-identical to FFmpeg's
NV12; a downscale is a separable polyphase filter, 8 bits between the
passes, with the coefficient table libimp builds in RAM (the registers give
its base, the tap counts and the step), and 98 to 99.5 percent of its
bytes equal the hardware's on 100x56 to 500x280 outputs of 640x360 and
1080p streams, the rest off by one. An upscale is Catmull-Rom
horizontally and a smoothstep blend of two rows vertically, 99.7 to 100
percent of bytes equal to the hardware's from 1.09x to 3x. Both are fitted
to the bench's output, not read from documentation. A downscale whose
unit has no tap count or table (libimp's second channel, unit 0, as
sample-pip's 640x360 window of a 1080p stream programs it: ratio words in
the step register, nothing at 0x1b5-0x1bc) is a box filter in fixed point,
taken in columns of 64 source samples as the hardware does: every byte
equals an A1N's, at ratios from 1.001:1 to 80:1. The units' tiled, planar
and RGB outputs are logged as unimplemented. HEVC pictures are written at the job
that decodes them (the SPS libavcodec sees asks for no reordering).

The bitstream decoding is libavcodec's, linked only when QEMU is
configured with `--enable-ingenic-vdec-avcodec` (off by default; it needs
the libavcodec 61 and libavutil development files). Without it the
device answers the same protocol and completes every picture as mid-grey,
and logs once that decoding is not built in. With it, pictures are
bit-exact with FFmpeg's decoder on the same stream (checked on the
SDK's 640x360 Main-profile H.264 and Main HEVC streams, whose decode
order is display order: a stream with reordered pictures would come out
in decode order, as the hardware writes it). One decoder is kept per
stream ring, and QEMU refuses to migrate while one is open.

A job whose buffer holds no parameter sets, as a V4L2 stateless driver
(mainline's hantro driver with the VC8000D variant) gives it, with the
slices alone and the references named by address, takes another way.
The model writes a stream of its own for libavcodec: the parameter sets
from the job's registers (sizes, tools, QP, chroma offsets, scaling
lists, and for H.264 the table behind register 175), every slice header
read with the lengths and flags the registers give and written again for
them, and the slice data behind it as they are. The reference lists are
written out in full for each slice, the registers' initial list with the
slice's own list modification applied. A table per decoder, from the
address of each picture it made to its picture order count and frame
number, finds the decoder of a job by the references it names, so
interleaved streams and buffers that change from picture to picture work,
and a core reset or the clock gate does not empty it. A reference the
decoder does not have (after a system reset, a snapshot load, a picture
that was never decoded) is put in for H.264 as an I_PCM picture made from
the 4x4 tiles in guest memory (uncompressed references, register 3 bit 8;
grey when they are compressed); for HEVC it is left to libavcodec, which
makes a grey one, and the pictures after it differ from the core's until
the next IRAP. Temporal direct prediction (H.264) and temporal motion
vector prediction (HEVC) that take their vectors from such a picture give
a different picture and the log says so. Interlaced, monochrome and
high-bit-depth jobs, long-term references (taken as short-term ones) and
tiles with columns of different widths (taken as uniform) are not
modelled. A snapshot of a machine whose decoders were fed slices alone can
be taken: the decoders are not in it, and the next jobs find their
references in guest memory as above. Measured: the 288 pictures of 12
generated streams (7 H.264 with B pictures, weighted prediction and
scaling lists, 5 HEVC with temporal motion vectors, slices and scaling
lists) decoded one picture a job with the slices alone are byte for byte
the A1N's, also with a new buffer for each picture and two streams at
once. Not measured, assumed from mainline's driver: the bit order of the
long-term flags and the PCM and tile fields; the scaling lists' order in
the table is checked on symmetric lists only.

A job takes the time it does on an A1N, in guest time: 498 us for a
640x368 H.264 P picture, 4.1 ms for a 1080p H.265 one, more for a large
intra. The host mostly takes longer. It decodes on a thread of its own, and
past the job's time the guest's clock stands still until the picture is
there, so the guest runs slower than real time while it decodes: with the
SDK's 16 windows of 640x360 at 25 fps (400 pictures a second), at about half
speed on four 2.1 GHz host cores. The IPU's jobs hold the clock the same
way. `-global ingenic-a1-vc8000d.silicon-time=off` lets the guest's clock
run with the host's: the guest keeps real time and gets fewer pictures. A
full queue then takes the guest 100 ms, and libimp logs `decode error!
rv=-99` and drops frames when a stream's next picture comes before its last
job is back.

The guest's own code runs at the host's speed. On a host whose CPUs are all
busy its vCPUs wait for one, and libimp's threads would come late by the
guest's clock. So while the decoder is in use the clock also leaves out what
the vCPUs waited for a host CPU (from `/proc`, so on Linux hosts only): the
guest gets slower, not late. With eight busy loops on four CPUs the 16
windows run at a third of real time. On other hosts, or for a guest that
does not depend on the host's load at all, `-icount shift=1,sleep=on` makes
guest time follow the guest's instructions.

The release builds have it: they link a static libavcodec and libavutil
from FFmpeg 7.1.5, unmodified, with only the H.264 and HEVC decoders
(`.github/scripts/build-ffmpeg.sh`), so they need no FFmpeg installed.
FFmpeg is LGPL 2.1 or later; its source is
<https://ffmpeg.org/releases/ffmpeg-7.1.5.tar.xz>. The same script builds
it for a local static build: `build-ffmpeg.sh $HOME/ffmpeg`, then
`PKG_CONFIG_PATH=$HOME/ffmpeg/lib/pkgconfig ../configure
--enable-ingenic-vdec-avcodec ...`.

The identity is what a bench A1N reads after `vdec.ko` has initialised:
VCMD +0x00 is 0x43421200, so the driver takes the new command protocol,
in which the interrupt handler finds the finished buffer by the id the
sequencer leaves in +0x68 (a JMP sets it from its fourth word); +0x04 is
0x20200618 and +0x08 to +0x3c are the read-only capability words, the
core's ID is 0x80018000 with build id 0x1f87, and the cache channel's
version is 5. Before the driver's init an A1N reads 0 in +0x08 to +0x38,
+0x3c 0x00400000, +0x40 0x20, +0x4c 0x80008000 and +0x5c 0x00100000;
`vdec.ko` neither reads nor writes the capability words or +0x3c, so the
model shows them from the first start of the sequencer (the last write of
the init), which is an assumption: the bench can say when they appear.

The sequencer ends a chain as an A1N does: at a JMP with no next buffer yet
it waits, with status (+0x44) bit 6 and +0x3c reading 0x00400073. `vdec.ko`
fills that JMP in for the next job and raises the count at +0x60, and the
sequencer goes on: a JMP is taken only while +0x60 is above the buffers run
so far, +0x0c, which a start keeps. Raised with the JMP still not ready, that
is a command error (bit 3), as is a word 0. An END gives bit 0, a stop
through +0x40 adds bit 4, and all of these leave it idle with the start bit
clear. A JMP with its interrupt bit raises bit 6 as it is taken, unless the
sequencer waited at it. A STALL on the core waits for bit 8 of the core's
register 1, for ever if no job sets it; a stop in one takes effect at the
command after it. +0x64 bit 8 masks the core's own interrupt, which else
holds the line up. A line `vcmd irq_status=0x..` of `vdec.ko` tells of one of
the bits 0 to 5. Assumed: bit 1 for a bus error, and that a command after a
stopped stall, unless it is none, is not run and gives bit 4.

A libimp of the 1.5 series (a stock A1 NVR image's) runs a job in decoding
mode 0 for every channel it creates. Mode 0 is not modelled (the job only
completes); the stock libimp is not known to take it in a bare sample, where
it picks mode 0xf like the SDK's. The windows of such an image were wrong
before the post-processor existed because their buffers were never written.

Trace the jobs with `-trace 'ingenic_a1_vc8000d_*'`: the command buffers,
each NAL unit the job walks, the job's stream and output addresses, and
a CRC of every picture written, luma and chroma, to compare with a host
decode (`ffmpeg -apply_cropping 0 -f rawvideo`).

## SD card

`-drive file=card.img,format=raw,if=sd` puts a card in the first slot
(MSC0); a second such drive goes in MSC1. A vendor kernel does not look
for a card until the socket's switch says one is in: its board data names
a card-detect GPIO, low while a card is in, and the driver waits on that
pin. A machine with a card drive wires the switch to the card-detect pin
of the part's reference board in the vendor kernel, which a stock kernel
uses unless its camera's board moved the switch:

| Machine | Card-detect pin | Reference board |
|---|---|---|
| `ingenic-t10`, `ingenic-t20`, `ingenic-t23`, `ingenic-t30`, `ingenic-t31` | PB27 (59) | Mango, Bull, Pike, Monkey, Swan |
| `ingenic-t21` | PB20 (52) | Turkey |
| `ingenic-t32`, `ingenic-t33` | PB28 (60) | Goat |
| `ingenic-t40` | PC6 (70) | Shark |
| `ingenic-t41` | PB27 (59) | Marmot (Tomcat has PB26) |
| `ingenic-a1` | PC11 (75) | Calf |

Many cameras put the switch on another pin, and then the kernel still
sees no card (`jzmmc_v1.2 jzmmc_v1.2.0: register success!` and no
`mmc0: new ... card` after it). Name the camera's pin with `sd-cd`, a
property of the SoC (`ingenic-t31.` for T10 to T33, `ingenic-t40.` for T40
and T41, `ingenic-a1.`), as a port and bit or as the kernel's GPIO number,
32 * port + bit:

```bash
qemu-system-mipsel -M ingenic-t23 ... \
    -drive file=card.img,format=raw,if=sd \
    -global ingenic-t31.sd-cd=PB29      # or 61
```

`sd-cd=none` wires the switch to no pin, for a board without one or one
whose pin reads high with a card in (set that level with `in-pb`, below);
`auto`, the default, is the table above. The pin has to be the one the
guest kernel waits on: a 3.10 kernel has it in its board file
(`GPIO_MMC_CD_N`), a 4.4 one in its device tree (`ingenic,cd-gpios` of
`msc0`), thingino in `gpio.mmc_cd` of the camera's `thingino.json`. For a
stock image without its sources, boot it and ask the GPIO which pins the
kernel made interrupts of: the card-detect pin is one of the few, on the
port the board data would have it (port B on most cameras):

```bash
(qemu) qom-get /machine/soc/gpio int-pb
536870912                               # 0x20000000: PB29
```

A vendor dump's pin is often not the reference board's: a T23 camera needed
PB17, where the default is PB27. The pin trace (below) finds it from one
boot: start with `-chardev file,id=gpiotrace,path=gpio.jsonl -global
ingenic-gpio.trace=gpiotrace` and look in `gpio.jsonl` for the line with
`"fn":"irq"` whose `t` falls where the MMC driver probes (`jzmmc` on the
console): the `pin` it names is the one for `sd-cd`.

The switch only pulls the pad low for a guest that reads it: a pin the
guest drives as an output is not disturbed.

The pin follows the card: the monitor's `eject sd0` lets it go high and
`change sd0 card.img raw` pulls it low again, which a kernel takes as a
card removed and inserted. Without a card drive the machine has no socket
and no pin is wired.

## Test inputs

Buttons, card-detect switches and light sensors are inputs a test drives
from outside, through QOM properties of the SoC. `in-pa` to `in-pf` are
the levels outside drives onto each port's pads, one bit per pin, all
high (pulled up) until set; a pad set up as a GPIO output reads what it
drives. A switch that is closed from power-on, such as a button held
through the boot, is set with `-global`, so U-Boot sees it too; a reset
keeps these levels, as it does not reach outside the chip:

```bash
qemu-system-mipsel -M ingenic-t41 ... \
    -global ingenic-gpio.in-pb=0xf7ffffff         # PB27 low: a reset button held
```

A pad's internal pull does not show in what it reads unless the pad is
named in `float-pa` to `float-pf`, the pads nothing outside holds: such a
pad reads 0 while its pull-down is on (a reset leaves some so) and high
otherwise, and `in-pX` or a device on the pad can still take it low. The
boards' own pull-up resistors are not modelled, which is why no pad floats
by default: a button or a card-detect pad would read pressed, or a card in.

```bash
    -global ingenic-gpio.float-pc=0x00007800      # PC11 to PC14 are free pads
```

While the guest runs, set them from the QEMU monitor; with the console on
stdio, put the monitor on a socket
(`-monitor unix:qemu.mon,server=on,wait=off`, or `-E` that to
`qemu-bsp.sh`) and reach it with `socat - unix:qemu.mon`:

```bash
(qemu) qom-set /machine/soc/gpio in-pb 0xefffffff   # PB28 low: press a button
(qemu) qom-set /machine/soc/sadc aux0 300           # darken channel 0's photoresistor
```

`aux0` to `aux7` are the 12-bit samples of the SADC's channels, 2025 by
default: a bright room to a photoresistor.

## Silicon corpora

What the tests pin to silicon, so a model change that departs from a part
is a failing test on every build. None of it is a camera picture or vendor
code: inputs are generated in the test (xorshift noise or gradients), and
only what the part answered is kept, as a CRC32 or a register value.

| Where | Part | What | Origin |
|---|---|---|---|
| `tests/qtest/ingenic-ldc-test.c` | T32LQ (T41's engine takes the same jobs) | CRC32 of the output of 640x360 LDC jobs: noise, and gradients of 16 and 64 levels a pixel, with and without a 128 offset, for zoom alone, k1 alone and the vendor's table | the part's LDC run from user space over `/dev/mem`, Nov 2026 |
| `tests/qtest/ingenic-ldc-test.c` | T30X | CRC32 of two 1280x720 jobs | same method |
| `tests/qtest/ingenic-ldc-corpus-test.c`, `ingenic-ldc-corpus-data.inc` | T30X | 40712 LDC jobs on a zeroed picture (registers and tables, as the change from the job before) and whether each ended or hung the part, and the CRC32 of the output of 50 noise-picture jobs | the part's LDC driven over `/dev/mem` with one-register sweeps and the vendor job, Nov 2026; written by `contrib/ingenic/ldc-corpus.py`; the default run is a 1904-job subset, `LDC_CORPUS_FULL=1` runs all |
| `tests/qtest/ingenic-isp-stage-test.c`, `ingenic-isp-stage-sweep.inc` | T32LQ | CRC32 of a window of the YDNS's and BCSH's output at 76 settings, on noise, cells and blocks of 2560x1440 | NV12 put in behind the noise reducer by the part's raw RDMA, Dec 2026 |
| `tests/qtest/ingenic-avpu-h264-test.c`, `ingenic-avpu-h264-full.inc` | T31X | CRC32 of the whole slice data of 31 I pictures of 640x352, Main and High, QP 22 to 42: patterns, noise, stripes and flat grey, with the part's macroblock kinds | generated pictures put into the vendor library's encode jobs, Oct 2026 |
| `tests/qtest/ingenic-avpu-jpeg-test.c` | T40XP | CRC32 of 13 JPEG files up to 1920x1088, with restart intervals, strides wider than the picture and sizes that end within an MCU | the part's JPEG core run through its driver, Dec 2026 |
| `tests/qtest/ingenic-census-test.c`, `ingenic-census-regs.inc` | T10L, T20X, T21N, T23N, T23DL, T30X, T31X, T32LQ, T40N, T40XP, T41NQ, T41LQ, A1N | about 3000 peripheral registers (address, value): AES, AIC, DES, DMIC, DRAWBOX, DTRNG, GPIO, HASH, I2C, I2D, INTC, IVDC, the T40's and T41's core OSTs, GMAC, MSC, PDMA, SADC, SFC, SSI, TCU, UART and the A1's, T32's and T41's ASDMIC | each part's registers read at the U-Boot prompt (reads only, no side effects), Oct to Nov 2026, kept where the model at reset read the same, twice |

The census table holds the registers on which the silicon and the model
agreed when the census ran. A register the firmware had programmed before
the read, and that the model leaves at its reset value, is not there; the
CPM has its own test, the RTC counts, and the eFuse differs per chip, so
those blocks are left out. A block the model stubs as zeroes appears where
the silicon read zero too, and the test cannot tell the two apart. The
other tests of this directory that check CRC32s, ramps and register values
against a part (JPEG, IPU, I2D, HLDC, CPM, UART and the others) name their
origin in their own headers.

Left out: the T32's k2-alone jobs, whose top rows (and a few others) the
part fills from its line buffer's earlier contents, and the out-of-range-zoom
job but for its first columns, where a few rows of the next column differ;
the lens-correction (HLDC) captures and the ISP statistics
captures, which are sensor pictures of a scene.

The stock firmware and vendor library dumps stay out of the tree as well:
they are vendor code, and this is a public repository. No qtest and no CI
job reads them, so a build without them runs every test. What depends on
them:

- Values the tests and models carry, taken from a dump: what libimp
  programs (its quality 75 JPEG quantizers, the IPU's conversions, the
  settings it leaves a T23N's or T31's ISP streaming with, the headers it
  writes round an encoder's stream) and the replies of Wyze's MCU firmware
  02.01.09. A test names the source in its header. The test keeps the
  value, so it runs without the dump; a change to such a value is checked
  against the dump by hand.
- `contrib/ingenic/wco2-sleep-e2e.py`, which runs the sleep and wake cycle
  on a stock Wyze Cam Outdoor v2 image.
- A stock image booted to its app, the check a change to a model is tried
  on before it goes in (a Jooan T31LC streaming, a T33L's detector on the
  TNPU, the A1's watchdog runs), and an ISP trace of a stock driver to
  diff against another.

Some rules rest on captures of a camera's view, which stay private too, and
their qtests compare the model with a second implementation of the rule, not
with a part's bytes. A change to one of these passes if the test is changed
along with it, so check it against a new capture:

| Rule | Measured on | Test |
|---|---|---|
| The lens correction's (HLDC) remap and what stops it | T41NQ | `ingenic-t41-hldc-test.c`, `ingenic-isp-hldc-test.c` |
| The noise reducer's (MDNS) weights, limits and motion gate, and the T31's smoothing and sharpening | T23N, T31, T32LQ, T40XP, T41LQ | `ingenic-isp-mdns-test.c` |
| The layouts, tags and counts of the AE, AWB, AF, ADR, defog, TMO, LCE and WDR statistics | T20X, T21N, T31X, T32LQ, T41NQ | `ingenic-isp-stats-test.c` |

They are kept outside the repository and its releases. Read your own from
the camera's flash (with a programmer, or the `mtd` partitions from a shell
on the camera), and boot a copy: the guest's flash writes go to the image.
Then:

```bash
./qemu-bsp.sh -i stock.bin -V <variant>       # boot to the app, console on stdio
contrib/ingenic/wco2-sleep-e2e.py wco2.bin --wdt-scale 10
contrib/ingenic/isp-trace.py diff stock.log open.log --at stream
```

## Pin trace

`-global ingenic-gpio.trace=<chardev>` logs every pin whose function or
level changes, one JSON line each:

```bash
qemu-system-mipsel -M ingenic-t31 ... \
    -chardev file,id=gpiotrace,path=gpio.jsonl -global ingenic-gpio.trace=gpiotrace
```

```json
{"t":0,"reset":true,"ports":3}
{"t":488804570,"pin":"PA23","gpio":23,"fn":"func","func":1,"pc":"0x87fac260"}
{"t":11904180350,"pin":"PA18","gpio":18,"fn":"out","lvl":1,"pc":"0x80017874"}
{"t":80215212363,"pin":"PB28","gpio":60,"fn":"irq","trig":"low","mask":0,"lvl":0,"src":"ext"}
```

`t` is QEMU's virtual time in ns. `fn` is what the pin now is: `func`, a
device function (`func` 0 to 3); `out` or `in` with its level; or `irq`
with its trigger (`low`, `high`, `falling` or `rising`), `mask` and
level. `pc` is the guest PC that made the change, as of the start of its
translation block; `"src":"ext"` marks a level driven from outside, by a
test input or a device on the wire. A reset writes the `reset` line, and
a pin keeps its reset state until it is logged.

## PWM trace

The timer unit's channels and the PWM block's (T32, T33, T41, A1) compute
the level each would drive at its pad, as a T31X, T40XP, T41NQ and T32LQ
drive theirs at U-Boot. Each channel's output reads as QOM properties,
`pwmN-level`, `pwmN-period-ns` and `pwmN-high-ns` (0 while the level
holds), under `/machine/soc/tcu` and `/machine/soc/pwm`, and with `trace`
set to a chardev each change is a JSON line. A pad in its PWM function
reads the channel's level; in any other function it reads what outside
holds on it. On the T21, PWM6 is PC15's function 1, as a T21N has it, not
function 0, where the data sheet lists it (`ingenic-pwm-pad-test`):

```bash
qemu-system-mipsel -M ingenic-t41 ... \
    -chardev file,id=tcutrace,path=tcu.jsonl -global ingenic-tcu.trace=tcutrace \
    -chardev file,id=pwmtrace,path=pwm.jsonl -global ingenic-pwm.trace=pwmtrace
```

```json
{"t":0,"reset":true,"channels":16}
{"t":48224695078,"pwm":0,"lvl":0,"period":3799188,"high":1424695,"edge":2372209,"pc":"0x55ecd7c0"}
{"t":49269497394,"pwm":0,"lvl":0,"period":3799188,"high":2374492,"edge":1396908,"src":"hw"}
{"t":50291474965,"pwm":0,"lvl":1,"src":"hw"}
```

`lvl` is the level now; while the output toggles, `period` and `high` are
its period and high time in ns and `edge` the ns until its level next
changes, so a line describes every edge until the next line for that
channel (`"tcu":N` for the timer unit's). `pc` is the guest PC behind the
change, `"src":"hw"` a change the block makes itself, as a stop at the end
of a period or a `PWMUPDATE` taking effect.

`pin-trace.py` reads the GPIO, timer unit and PWM traces together:

```bash
contrib/ingenic/pin-trace.py log gpio.jsonl pwm.jsonl
contrib/ingenic/pin-trace.py vcd gpio.jsonl pwm.jsonl -o pins.vcd
contrib/ingenic/pin-trace.py serve gpio.jsonl pwm.jsonl
```

`log` prints each change in time order, `vcd` the pins and every PWM edge
as waveforms (a pin in a device function as `z`), beside each channel's
share of time high as a real signal, and `serve` a live page of the PWM
outputs' frequency and duty and the pins' state, following the files as
they grow.

## ISP trace

The ISP models' trace events show what a driver programs and what the
hardware does with it, for the stock tx-isp and any other driver alike:

- `ingenic_isp_*`, the T21's, T23's, T31's, T32's, T33's, T32 Pro's,
  T40's and T41's ISP and the T30's multi-scaler: `_read` and `_write`,
  each register access with the guest PC behind it (as of the start of
  its translation block) and the register's name where the model knows
  it (`ch1.y_push`, `p1.int_sta` for pipeline 1, `vic0.ctrl`, `ae+0x2c`,
  `osd.pic0.3+0x4`); `_shadow`, each (value, offset) pair through the
  shadow port as the register it lands in; `_rcfg` and `_rcfg_write`, the
  register lists a T33's or T32 Pro's core loads and what they write;
  `_frame`, `_vic` and `_vic_wait`, frames as they start, VICs starting
  and stopping and why one takes no frame (its sensor in standby or
  without its clock, the CSI receiver held in reset, no sensor);
  `_raise`, `_irq` and `_vic_irq`, the status bits the hardware sets and
  the interrupt lines; `_chan_push`, `_chan_done`, `_chan_drop`,
  `_chan_pop`, `_chan_clear` and `_ivdc`, channel buffers queued, filled
  or dropped (and why), read back and cleared, and frames over IVDC;
  `_clock`, `_reset`, `_csi`, `_mclk` and `_switch`, the ISP's clock gate
  and soft reset, the CSI receiver's reset, the sensor's clock and a MIPI
  switch
- `ingenic_t20_isp_*`, the T10's, T20's and T30's Apical ISP: `_read`
  and `_write` (the VIC, the glue's `top.*`, the core's interrupt slots
  and ports and its writers by name), `_vic`, `_frame` (a frame's start
  and, half a frame later, its output), `_event` (an Apical event and the
  interrupt slots it latches in), `_writer` (a video DMA writer moving to
  its next bank) and `_irq`; `ingenic_t30_ncu_write` the T30's noise
  reducer
- `image_sensor_*`: `_write` and `_read`, each register by its address (a
  banked part's as page << 8 | register), `_stream`, frames on or off,
  and `_exposure`, the integration time and gain as they change, on the
  parts whose exposure registers are known
- `ingenic_ldc_read` and `ingenic_ldc_write`: each access to the LDC
  engine (the T30's, the T32's and T33's, the T41's), with the model's
  name, the offset and the value

The model applies a shadow write at once: when silicon latches one, at
frame start or a sync, is not modelled. Reads are most of a log (the
Apical firmware polls): `-trace '-ingenic_isp_read'` after the pattern
leaves them out.

`isp-trace.py` reads such a log:

```bash
qemu-system-mipsel -M ingenic-t31 ... -device image-sensor,model=gc2053,bus=i2c0 \
    -msg timestamp=on -trace 'ingenic_isp_*' -trace 'image_sensor_*' -D isp.log
contrib/ingenic/isp-trace.py log isp.log
contrib/ingenic/isp-trace.py snapshot isp.log --at frame:30
contrib/ingenic/isp-trace.py diff stock.log other.log --at stream
contrib/ingenic/isp-trace.py vcd isp.log -o isp.vcd
contrib/ingenic/isp-trace.py serve isp.log
```

A register's state there is what was last written to it, by the driver,
through the shadow port or by a register list. `log` prints each frame's
events as they come and then every register the frame left changed, from
its value before the frame to its last (`--writes` every write, `--pc`
the PC behind it, `--irq`, `--channels` and `--reads` more). `snapshot`
gives each register's value at a point, `stream` (as a VIC starts),
`frame:N` (as VIC 0's frame N starts) or `end`, and how and in which
frame it got there. `diff` compares two logs' snapshots at the same
point, as a stock driver against another for the same camera would be:
the values that differ say what one sets and the other does not, rather
than in what order. Both leave out the registers that hold no state
(status, clears, FIFO pushes, ports) unless `--all`; `diff
--no-addresses` leaves out buffer addresses, which differ between any two
runs, and `--ignore` whatever else matches. `vcd` writes the registers that change as waveforms, beside the
frame counts and the sensor's exposure and gain. `serve` shows the
registers on a live page as the log grows: those changed this frame and
recently highlighted, the events and the exposure. With `/proc/modules`
and a module's symbols, a PC names the driver function behind a write.

## Wi-Fi

AICSemi's AIC8800, AIC8800D80, AIC8800D40L, AIC8800DC and AIC8800DW,
AltoBeam's ATBM60xx, Broadcom's BCM43438 and BCM43436, HiSilicon's Hi3881
and WS73V100, Huge-IC's TXW901U, iComm-semi's SSV6155P, SSV6158 and SSV6355,
MediaTek's MT7601U, Ralink's RT5370, Realtek's RTL8189FS, RTL8189ES, RTL8192FS,
RTL8188FU, RTL8188EUS and RTL8733BU, Seekwave's SWT6621S, WuQi's
WQ9001 and ZTop's ZT9101 chips are emulated as their Linux drivers see them, with a WPA2
access point on the air for the camera to join.
The firmware a driver uploads is accepted and ignored; the model
answers in its place. SDIO parts go on
the controller the camera wires them to, usually `msc1`: the MSC on the
T10 to T31, the SDHCI on the T32, T33, T40 and T41. USB parts go on the
OTG port, with `port=1` so no hub comes between:

| Device | Bus | Driver (thingino package) |
|---|---|---|
| `aic8800` | USB | aic8800 with the AIC8800 USB model (cameras named aic8800d) |
| `aic8800d80` | USB | aic8800 with the AIC8800D80 USB model (cameras named aic8800u) |
| `aic8800d40l` | USB | aic8800 with the AIC8800D40L USB model: A69C:8D40 as its boot ROM, A69C:8D41 once the firmware runs, which the D80 driver takes for a D80 and a D81; the chip id is the SDIO D40L's below |
| `aic8800d80-sdio` | SDIO | aic8800 with the AIC8800D80 SDIO model (cameras named aic8800d40) |
| `aic8800d40l-sdio` | SDIO | the same chip answering as a plain U02 (revision byte 3), for a 2024 vendor BSP that knows no H variant: the eufy T8416's `aic8800_bsp` reads the H variant's 0xc3 as an unsupported revision and asks for `fw_patch_table.bin` instead of the `_8800d80_u02` tables (the reboot loop of its app) |
| `aic8800dc`, `aic8800dw` | USB | aic8800 with the AIC8800DC USB model (cameras named aic8800dc; a DW is a DC without Bluetooth) |
| `atbm6031` | SDIO | atbm6031, and atbm6031x built without Bluetooth (the Wi-Fi-only firmware) |
| `atbm6031x` | SDIO | atbm6031x built with `BR2_PACKAGE_THINGINO_BLUETOOTH` (the Eufy T8410C BLE profile): the 6031X die the driver tells by its efuse, with a BLE controller (below) |
| `atbm6041` | SDIO | wifi-atbm6041 (its 60xx driver downloads firmware); the eufy T86P2's atbm6041_wifi_sdio (IoT firmware, nothing downloaded) |
| `atbm6441` | SDIO | wifi-atbm6441 (the Jooan S7-U's IoT driver), with the MCU below |
| `atbm6062s`, `atbm6162s` | SDIO | atbm6062s, atbm6162s (Wi-Fi 6 driver); the 6162S answers as a Pan v4 unit does: chip version 0x30, extended capabilities 2, efuse trims 5, 0x38, 5, 6, 6, 0x25, 0, 0 and then `mac=` (the MAC is the property, 52:54:00 by default) |
| `atbm6012b`, `atbm6012bx`, `atbm6032`, `atbm6132u` | USB | same names |
| `atbm6062u`, `atbm6062cu`, `atbm6132cu`, `atbm6132cu-6162` | USB | same names (Wi-Fi 6 driver) |
| `mt7601u` | USB | mt7601u, mt7601sta (MediaTek's STA driver; cameras named mt7601, mt7601u, mt7601sta) |
| `rt5370` | USB | rt2800usb (the in-tree rt2x00 driver, thingino's wifi-rt5370; cameras named rt5370), station mode with the chip's hardware CCMP keys; the 3.10 driver's "TX status timeout" lines under load are its 100 ms limit on a busy CPU, no frame is lost |
| `zt9101` | USB | zt9101_ztopmac_usb (thingino's wifi-zt9101; cameras named zt9101uv20), as station and access point with the chip's CCMP keys; a ZT9101UV20, or with `version=30` a ZT9101UV30, which loads the driver's other firmware. As an access point that hears no frame (18 s with no station, 90 s with a silent one) the driver restarts the chip, and a joined client joins again |
| `rtl8189fs`, `rtl8189es`, `rtl8192fs` | SDIO | rtl8189fs, rtl8189es, rtl8192fs (cameras named rtl8189ftv, rtl8189etv) |
| `rtl8188fu` | USB | rtl8188fu (cameras named rtl8188ftv) |
| `rtl8188eu` | USB | rtl8188eus (cameras named rtl8188eu, rtl8188eus) |
| `rtl8733bu` | USB | rtl8733bu (cameras named rtl8131bu, rtl8731, rtl8731bu) |
| `bcm43438`, `bcm43436` | SDIO | syn4343 (the A1 and B0 parts; the driver picks the firmware by revision) |
| `bcm43362` | SDIO | the AP6181's chip, with the in-tree brcmfmac (firmware brcmfmac43362-sdio) |
| `hi3881` | SDIO | hi3881 (its access point is ap0) |
| `ssv6155p` | USB | ssv6x5x with SV6155P or SV6256P (cameras named ssv6155, ssv6155p, ssv6256p) |
| `ssv6158` | SDIO | ssv6158 |
| `ssv6355` | USB | ssv6x5x with SV6355 |
| `swt6621s` | USB | swt6621s (its boot ROM leaves the bus after EXEC, back with four interfaces) |
| `txw901u` | USB | txw901u (its boot ROM runs the firmware with a reset, back on the bus) |
| `wq9001` | USB | wq9001 (its own access point is wlan1) |
| `ws73v100` | USB | ws73v100 (its boot ROM leaves the bus on QUIT, back with five endpoints) |

The Bluetooth LE controller of the `atbm6031x` and of the Wi-Fi 6 parts
(`atbm6062s`, `atbm6162s`, `atbm6062u`, `atbm6062cu`, `atbm6132cu`,
`atbm6132cu-6162`) answers the HCI packets the driver's BLE host (NimBLE in
user space, over `/dev/atbm_ioctl`) sends in WSM request 0x900, with command
complete and status events in 0x904 and events and ACL data in 0x903, each
led by the HCI packet type. It takes the host's start-up commands (reset,
event masks, local version and features, buffer sizes, LE features, BD_ADDR,
the last the chip's MAC reversed), legacy advertising (random address,
parameters, data, scan response, enable), scan parameters and enable (no
device is ever reported), the address resolution enable and clear, any
vendor command (accepted: the stock Wyze Bulb Cam's host sends two, 0xff01
and 0xff05, and scans every few seconds) and a disconnect, and it sends a
credit back for every ACL packet. The 6031X's driver waits for a confirm of
each packet; the Wi-Fi 6 drivers do not, and a confirm makes them warn. Its
version (5.0), features, buffer sizes (251 bytes, 8 packets) and connection
parameters (30 ms, 2 s timeout) are assumed, not measured. With
`ble-phone-ssid=` (and `ble-phone-psk=`, `ble-phone-mac=`, else the chip's
MAC plus one) a phone connects 500 ms after the host starts advertising,
finds the Improv Wi-Fi service (its UUID) by ATT discovery, or leaves a
device that has none (the stock bulb's advertising has a name and a
manufacturer field only), subscribes to its state, error and result, writes
the Wi-Fi settings command, and disconnects once the state turns to
provisioned. What a phone's own stack would add (pairing, fragmented ATT
PDUs, scan reports, several connections, connection updates) is not
modelled.

`atbm6132cu-6162` is the ATBM6132CU part paired with Bluetooth, which
takes USB id 0x6162 in place of 0x6055 (the atbm6132cu package with its
6162 option).

The USB parts reset their firmware with the machine. A camera's chip has a
supply of its own (the W7's enable pin is a GPIO of the SoC, which the
reset leaves alone as far as is known), and on the Wansview W7 (T31L,
ATBM6012B, kernel 7.4 or 3.10) a `reboot` with the module loaded hangs the
board until it is power cycled, while after `rmmod` or with a `.shutdown`
that does the driver's handshake it restarts. `keep-state=on` on a USB
part leaves the firmware running over a bus reset, with what it had
queued: the first read of bulk IN after the reboot returns the old startup
indication, until the driver holds the CPU. It also puts the address of the
shutdown mailbox into the startup indication (the driver does the handshake
only when it is not zero): the host writes 0x87690121 there and rings
EP0, the firmware stops, nothing more is queued and the answer 0x87690122
is read four bytes on. The mailbox address is a guess (the words are the
driver's). The model does not hang: where the board hangs, whether in the
restart or in the next boot, is not known, and a guest with the property on
reboots as it does without it. The default is the firmware reset with the
machine.

The ATBM6041 and ATBM6441 are AltoBeam's Hera parts, chip version 0x64.
Their own firmware runs from flash, which is what their IoT drivers
(eufy's atbm6041_wifi_sdio, thingino's atbm6441_wifi_sdio) take for
granted: nothing is downloaded, four messages the driver drops come
first (once after power: the I/O reset a host enumerates the card with
does not restart the firmware), and the host hands the firmware an SSID and a key in a join
request and hears the outcome in an event, scans and checks its
keep-alive the same way. The firmware has a network stack of its own:
once the link is up it takes a DHCP lease on `netdev`, and the event
that tells the host of the connection comes with that lease in it
(address, mask, gateway, name servers), which is where a camera's
interface gets its address. With no DHCP server behind the access point
the firmware keeps asking and the host hears of no connection. Two requests the firmware takes without an
answer, and so does the model: the host's word that its network is up
(0x3d) and data for the firmware's application (0x28). The firmware
has 32 input buffers, and tells the driver how many it has posted again
in an event (id 3) each time ten more are: after the host read a
request's answer, or at once for a request without one. A host config
request (0x05) with bit 0 of its first flag word turns the event off. A
6041 whose driver does download firmware (the
60xx one) gets the 60xx model's dialect instead; the chip tells by the
download. The 6441 adds the MCU of a battery camera: `chardev=` is the
UART it reports on (0x7b frames: PIR motion, the charger, a power info
request answered with `battery=` and `battery-mv=`), and the GPIO lines
`pir` and `charger` in and `wake` out. While the host sleeps (a power
save mode of light sleep or deep) the chip wakes it, over `wake` and with
an event that says why, for the reasons the host allowed: the PIR, a
frame carrying the heartbeat's wake key, a keep-alive left unanswered.

The ATBM6461 is the 6441's successor in the Wansview A1, a T23 battery
camera with the chip on `msc1`. Its driver is the IoT one, which
downloads nothing, but it sends the Wi-Fi 6 drivers' message header and
reaches the low-power core in the chip (the RTOS) through a general
command rather than over a UART. The command carries what the camera's
librtos library packs: a magic, the command id, a CRC and the payload.
What the model answers: the version (`qemu`), `battery=`, `battery-mv=`
and `charging=` as the battery status, the settings the camera writes
(PIR, detect range, RTC mode, upgrade interval, firmware date) read back
where the firmware reads them, and success to the rest.
A connect command (`wifi_connect` in the camera's `mcu_test`) joins the
`ssid` network the way the IoT firmware's join does. The driver reads no
chip version; the model has a stock 6461's, 0xb3. The SDIO ID is the
6441's, which its driver accepts along with every other.

The RTOS has the camera's master watchdog, as the stock firmware (1.0.6u7)
has it: a 12 s timer that starts when the chip switches the SoC's supply
on, which is the machine's start here. Command 0x13 (`mcu_test
--wdt_disable`, thingino's `z7682_disable_wdt`) stops it, 0x12 starts it
over, 0x14 gives a period in seconds and 0x15 feeds a running one. Nothing
else does: the chip does not notice the SoC reboot, so a watchdog that was
stopped stays stopped and a running one keeps its deadline across a reset
of the machine. When it expires the firmware reboots the whole chip, the
SoC loses its supply with it and both start over with the watchdog armed
again; the model resets the machine at the expiry (a camera gets about
0.6 s more and then a second or two without power). `mcu-wdt-ms=` is the
period at the chip's start (12000; 0 is no watchdog), and
`on-chip-reset=ignore` leaves the SoC running, as one fed from elsewhere
does: it finds the firmware restarted, the interface's registers reset and
a new startup indication (`soc-reset` is the default). The timer runs on
the virtual clock, so it stops with the machine; a guest that never sends
0x13 (U-Boot's prompt, a failsafe shell, a kernel without the driver) is
reset every 12 s as the camera is, and `mcu-wdt-ms=0` is for those. The
real firmware on `-M atbm6461` does the same through its link
(`atbm-hera-link-sdio`'s `on-chip-reset=`).

The RTL8192FS's efuse holds the device's `mac`; its driver turns down a
locally administered address, QEMU's default 52:54:00 one among them,
and makes up one of its own. `rtl8733bu` is the family's Wi-Fi-only
part at 0BDA:F72B, as the RTL8731BU in thingino's cameras enumerates:
dual-band, no Bluetooth.

The Realtek parts come up with a plain module's efuse: the id, what the
driver needs of the part, the USB ids and `mac=`. The 8188F family
(`rtl8188fu` and the SDIO `rtl8189fs`) carries only the id, the USB ids
and the MAC. A camera whose firmware reads more of its efuse than that
takes it from its own dump: `efuse-file=<path>` on any Realtek device is
a logical map as a driver reads it out, 1 to 512 bytes with 0xff for a
byte left unprogrammed (a shorter file is padded, a longer one or one
whose packets do not fit the physical efuse is refused). It replaces the
built-in map, so its id and MAC are the ones the guest reads and `mac=`
is not overlaid.

The dump comes from the camera: `iwpriv wlan0 efuse_get rmap,0,512` prints
the logical map as hexadecimal bytes after a colon, the way a camera's own
scripts read it; strip the `0x` and the spaces and turn the digits into
bytes (`xxd -r -p`). A TP-Link Tapo camera such as the C210 (an
RTL8188FTV) needs it: its `is_cal` script wants a `TP` magic at logical
0x100 and compares the 20-byte device id at 0xea with the one in its own
factory-info sector, writing the efuse's over it when they differ. The
firmware also reads the chip's USB `idVendor`/`idProduct` from
`/sys/bus/usb/devices/1-1/`, so the part has to be the first device on the
OTG root port: give it `port=1` as above, or a hub answers there in its
place and the firmware takes it for an unknown chip. The camera rejoins
the network it was paired to, so its `ssid` and `psk` are that network's,
not a fresh one's:

```bash
qemu-system-mipsel -M ingenic-t23 ... \
    -device rtl8188fu,bus=usb-bus.0,port=1,efuse-file=c210-efuse.bin,ssid=...,psk=...
```

The Broadcom parts are FullMAC: the model plays their firmware, joining
the access point itself and leaving the 4-way handshake to the camera's
supplicant. They ask for service on the SDIO card interrupt, or, once
the driver sets CCCR 0xf2, on a GPIO of their own, and are powered from
another: `host-wake-pin` and `reg-on-pin` on the SoC's GPIO controller,
39 and 48 by default as thingino's syn4343 package has them (-1 leaves
a pin unwired).

The SSV6355 is FullMAC too, its firmware played the same way; for an
access point of its own the camera answers the management frames.

So is the AIC8800D80. It comes up as its boot ROM, A69C:8D80, which
takes the firmware; started, the chip leaves the bus and comes back as
A69C:8D81, with two Bluetooth interfaces nothing drives. The
AIC8800D40L on USB does the same as A69C:8D40 and A69C:8D41, the ids its
D80 driver lists beside the D80's.

```bash
# a T31 camera with an SDIO ATBM6031
qemu-system-mipsel -M ingenic-t31 ... \
    -device atbm6031,bus=msc1,netdev=w0,ssid=thingino,psk=thingino123 \
    -netdev user,id=w0,hostfwd=tcp:127.0.0.1:2222-:22
# a T23 camera with a USB ATBM6012B-X
qemu-system-mipsel -M ingenic-t23 ... \
    -device atbm6012bx,bus=usb-bus.0,port=1,netdev=w0,ssid=thingino,psk=thingino123 \
    -netdev user,id=w0
# a T32 camera with an SDIO ATBM6162S on the SDHCI
qemu-system-mipsel -M ingenic-t32 ... \
    -device atbm6162s,bus=msc1,netdev=w0,ssid=thingino,psk=thingino123 \
    -netdev user,id=w0
```

The access point is `ssid` (default `qemu`) on 2.4 GHz `channel` 6 with
BSSID `bssid` (default 52:54:00:77:69:01): open without `psk`, WPA2-PSK
with CCMP when given a passphrase of 8 to 63 characters or a 64-digit
hex PMK. The camera scans and finds it, authenticates, associates and
completes the 4-way handshake; a wrong passphrase fails the handshake
after four tries and a deauthentication, as on a real access point. Data
then reaches the netdev as Ethernet frames, so `-netdev user` gives the
camera DHCP, DNS and host forwards. The access point takes one station
and speaks 802.11b/g only.

When the camera runs an access point of its own, as thingino's setup
portal does, a client can join it the way a phone would: give the chip
`client-netdev`, and `client-mac` set to the address that netdev sends
from. Once the chip has its BSS up, the client authenticates,
associates and carries the netdev's traffic. A user netdev on the
portal's subnet makes the client a host the portal can be reached
through, its MAC 52:55 followed by the `host` address:

```bash
qemu-system-mipsel -M ingenic-t31 ... \
    -device atbm6031,bus=msc1,netdev=w0,ssid=thingino,psk=thingino123,client-netdev=c0,client-mac=52:55:ac:10:00:fa \
    -netdev user,id=w0 \
    -netdev user,id=c0,net=172.16.0.0/24,host=172.16.0.250,ipv6=off,hostfwd=tcp:127.0.0.1:8080-172.16.0.1:80
```

The portal then answers on port 8080, and what it is told takes the
camera onto the `ssid` network when it reboots. The client joins open
networks, and WPA2-PSK ones with CCMP on the chips that give it a
passphrase as `client-psk`: the MT7601U, whose driver runs no open
access point, and the Hi3881.

`-trace 'wifi_ap_*'` follows the station through the handshake and
`-trace 'wifi_client_*'` the client through joining. Each chip has its
own: `aic_*` the AIC8800's firmware messages, frames, station state and
returns to the bus; `atbm_*` the ATBM driver's messages and register
traffic; `rtl_*` the Realtek chip's frames, channel changes and SDIO or
USB register traffic; `bcm_*` the Broadcom dongle's ioctls, events and
SDPCM frames; `ssv_*` the iComm-semi chip's host commands, or the
SSV6355's firmware messages and station state, its frames and USB or
SDIO register traffic; `mt7601u_*` the MT7601U's registers, MCU
commands, frames and channels; `rt5370_*` the RT5370's registers, frames
and channels; `wq9001_*` the WQ9001's firmware, IPC
messages, events, registers and frames; `hi3881_*` the Hi3881's
download, HCC packets, scans and frames; `txw901u_*` the TXW901U's boot
ROM, commands and frames; `ws73_*` the WS73V100's boot, HCC traffic,
messages and frames; `swt_*` the SWT6621S's boot ROM, commands,
events and frames; and `zt9101_*` the ZT9101's registers, firmware
download, MCU commands, keys, frames and channels.

`-d guest_errors` names a transfer whose buffer a driver got wrong: the
MSC's descriptor DMA and the SDHCI's SDMA and ADMA log the address and
length of one that is not in RAM (what `virt_to_phys()` makes of a
pointer that was never a kernel address) or in the first page, where the
exception vectors are, by any address that memory answers at
(`ingenic-msc: DMA to 0x000004d8, 512 bytes: in the first page`). The
transfer still runs as the controller would run it; an SDIO driver
handed an sk_buff of another kernel's layout shows up this way. The
SDHCI's line is `sdhci: DMA to 0x000004d8, 512 bytes: below the machine's
first DMA address`: its `dma-floor` property is the lowest address a
buffer may have, one page on the Ingenic SoCs and 0, no such check, on
any other machine.

## USB UVC camera

`usb-uvc-camera` is a UVC 1.1 webcam for the guest's USB host: the
guest's uvcvideo driver binds to it, `/dev/video0` appears and a V4L2
program gets frames. It is built for the A1's three DWC2 hosts (the SDK's
`sample-usbcamera` wants one) and goes on any DWC2 bus:

```bash
qemu-system-mipsel -M ingenic-a1 ... \
    -device usb-uvc-camera,bus=usb-bus.1,port=1
```

The three A1 hosts' buses are `usb-bus.0`, `usb-bus.1` and `usb-bus.2`,
for OTG0 (0x13600000), OTG1 and OTG2. The guest's kernel needs `CONFIG_USB_VIDEO_CLASS` and the V4L2 core: the
SDK's A1 kernel has no media support, so its demo image cannot bind the
camera as shipped.

The descriptors are an interface association with a video control
interface (a camera terminal, a processing unit with brightness and
contrast, a USB output terminal) and a video streaming interface with
three formats: MJPEG at 1920x1080, 1280x720, 640x480, 640x360 and
320x240; YUYV and NV12 at 640x480, 640x360 and 320x240. Every size
runs at 30, 15 or 1 frames a second. The stream is bulk, with 12-byte
payload headers (FID, EOF, PTS and SCR) and 16 KiB payloads
(`payload=`); a payload that ends on a packet boundary is followed by a
zero-length packet. Isochronous streaming is not modelled, and neither
is H.264: the sample's `1` type (H.264) finds no such format.

The pictures are a colour-bar pattern that scrolls, with a square that
bounces; the frame number is stamped in the top left corner, as 16
binary cells (the most significant first, white for a 1) over six
decimal digits, so a test sees whether the picture moves. `stamp=off`
leaves it out. `sensor=ID` takes the scene of an `image-sensor` device
instead, its light, its video file and its noise included. The
brightness and contrast controls act on the luma. MJPEG is encoded by
the model itself (baseline, `quality=` 1 to 100, 85 by default), one
picture when the guest asks for it, so a 1080p stream costs the host
about 40 ms a picture. It is 4:2:2, as webcams send it, because that is
what the A1's JPEG block decodes into YUYV (a 4:2:0 file, which
`mjpeg-422=off` gives, comes out of it with its chroma scrambled).

## Board I2C devices

Some boards put an I2C bus on plain GPIOs, not on a controller's pads, as
the kernel's `i2c-gpio` does. `ingenic-gpio-i2c` is that bus, on any
Ingenic machine; the guest bit-bangs it through the GPIO registers.

| Property | Meaning |
|---|---|
| `sda`, `scl` | the two GPIO numbers (port * 32 + pad: PB25 is 57) |
| `gpio` | the GPIO controller, when there is more than one (rare) |
| `id` | the bus's name for `bus=`; `gpio-i2c<sda>` without one |

Any number can coexist, each on its own two pads. A Wyze Cam Outdoor v2
(T31ZX) has a CellWise CW2015 battery gauge on PB25 and PB26 (the kernel's
`/dev/i2c-1`, `1-0062`) and its board MCU on PB22 and PB19 (`/dev/i2c-2`):

```bash
-device ingenic-gpio-i2c,id=i2c-gpio1,sda=57,scl=58 \
-device cw2015,id=gauge,bus=i2c-gpio1,voltage-mv=3900
```

`cw2015` is the gauge, at 0x62 unless given an `address`. It follows the
CW2015-DS V2.1 datasheet: it powers up asleep (MODE 0xc0), a write of 0 to
MODE wakes it, VCELL and SOC arrive 10 ms later and every 250 ms after,
and a quick start or a POR in MODE restarts them (a POR also puts it back
to sleep). The 64-byte profile at 0x10 and UFG in CONFIG are kept through
a POR, as the part keeps them in flash. ALRT in RRT_ALRT sets when SOC
falls to ATHD or below and only the host clears it; the `alrt` output is
its pin, low while it is set. The battery is set with `qom-set` while the
guest runs:

| Property | Meaning |
|---|---|
| `voltage-mv` | the cell voltage (default 4000); under 2500 the part sleeps |
| `soc` | the charge in percent; -1 (default), the part estimates it from the voltage |
| `rrt` | the remaining run time in minutes (default 0) |

```bash
qom-set /machine/peripheral/gauge voltage-mv 3600
```

## EEPROM and external RTC

Vendor SDKs test two parts that a camera board may carry on an I2C bus; the
models are off until a `-device` adds them (`-E` for `qemu-bsp.sh`).

`at24c-eeprom` is the AT24C series. The SDKs' `sample_eeprom` binds a 24C16
at I2C adapter 1, address 0x50:

```bash
-device at24c-eeprom,bus=i2c1,address=0x50,rom-size=2048
```

A 24C04, 24C08 or 24C16 (`rom-size` 512, 1024, 2048) has a one-byte word
address and takes the bits above it from the I2C address, so it answers on
2, 4 or 8 addresses from `address` up (0x50 to 0x57 for a 24C16, whose
`address` must be a multiple of that count); 256 bytes or fewer is one
address, 4096 and more a two-byte word address. `page-size=16` makes a
write wrap inside its page as the part does (default 0: no page edge).
`drive=` keeps the contents in a file of `rom-size` bytes; `writable=off`
write-protects it. Writes take no time.

`pcf8563` is the NXP PCF8563 RTC (the HYM8563 has the same registers), at
0x51 unless given an `address`, for the Linux `rtc-pcf8563` driver and the
SDK's `sample-alarm` on a board without the SoC's own RTC:

```bash
-device pcf8563,bus=i2c1,int-pin=40
```

| Property | Meaning |
|---|---|
| `vl` | start with the VL flag set, as a part first powered (default off: the clock is valid and is the host's) |
| `int-pin` | the SoC GPIO the INT pin goes to (port * 32 + pad; default -1, none); INT is open-drain, low while active |
| `gpio` | the GPIO controller, when there is more than one |

The time is the host clock (`-rtc base=...,clock=vm` moves it) plus the
offset a write of the time sets. The registers keep their values over a
machine reset, as the part is not reset by the SoC. The alarm (minute,
hour, day, weekday) sets AF when the minute increments to a match, as the
data sheet says, so an alarm set for the minute that is running waits for
its next turn; the part has no seconds alarm. The countdown timer runs its
four clocks, TF and INT as a level or a pulse (TI_TP). Not modelled: CLKOUT
(its bits read back), the EXT_CLK test mode and POR override.

Camera board pin wiring is up to the kernel's device tree or board file
(the IRQ for `rtc-pcf8563` is the pad `int-pin` names).

## Motors

The SDK's pan and tilt samples drive three kinds of hardware; each has a
device, so the samples' drivers load, move something and stop at a limit.

**Stepper coils on GPIO pads** (`sample_motor`, `sample_motor2` of every
part). `gpio-stepper` watches four pads, the four coils of a unipolar
motor in the order its half-step table (1000, 1100, 0100, 0110, 0010, 0011,
0001, 1001) energises them, and moves the rotor one step each time the
table index goes up or down (two for a full step). With two pads it is a
quadrature pair. It samples the pads `settle-us` after the last change, as
a driver sets its four pins one at a time.

| Property | Meaning |
|---|---|
| `phase0` to `phase3` | the GPIO numbers (port * 32 + pad: PB22 is 54); `phase2` and `phase3` left out make two |
| `range`, `start` | the rotor runs 0 to `range` (0: no stop) from `start`; a step into a stop is lost and counted in `stalls` |
| `min-pin`, `max-pin` | limit switches on pads of the same controller, closed (level `limit-level`, 0) within `limit-margin` steps of an end |
| `position` | read (and `qom-set`, to place the rotor) the position in half steps; `moved`, `stalls` and `glitches` count |
| `lens`, `lens-axis`, `lens-step` | the position in steps of `lens-step` is the `focus` or the `zoom` (`lens-axis`) of the image sensor named by `lens`, as for the `ms419xx` |

A pad takes one device, so each motor has pads of its own. The position
is traced as `gpio_stepper_move` (`-trace 'gpio_stepper_*'`). The sample
drivers' pins:

| Part | Sample | Horizontal coils, in table order | Vertical coils | Switches |
|---|---|---|---|---|
| T10 to T40 | `sample_motor` | PB22 PB21 PB20 PB19 | PC11 PC12 PC15 PC16 | none (the driver counts steps) |
| T10 to T40 | `sample_motor2` | same | same | PC13 PC14 horizontal, PC18 PB28 vertical, active low |
| T32 | `sample_motor2` | PC3 PC2 PC1 PC0 | PC7 PC6 PC5 PC4 | PC8 PC9, PC10 PC11 |
| T41 | `sample_motor2` | PD3 PD2 PD1 PD0 | PD7 PD6 PD5 PD4 | PD8 PD9, PD10 PD11 |
| T41 | `sample_motor` | PD12 PD11 PD10 PD9 | PD16 PD15 PD14 PD13 | none |

(The T32 and T41 drivers put their table's bit 0 on the first pin where
the others put bit 3, so their coils are given last to first.)

The T40's `sample_motor2` as the SDK ships it gets no interrupt from PC13,
PC14 and PC18: after it has requested them it asks for their pull-ups with
`jzgpio_set_func(GPIO_PORT_C, GPIO_PULL_UP, ...)`, which that kernel does
not know as a pull and answers by clearing the pads' PxINT. With those
bits set again (`devmem 0x10012014 32 0x46000`) all four switches
interrupt and the sample calibrates and stops at both ends.

```bash
-device gpio-stepper,id=h,phase0=54,phase1=53,phase2=52,phase3=51,range=4300 \
-device gpio-stepper,id=v,phase0=75,phase1=76,phase2=79,phase3=80,range=300
```

**SPI drivers.** `ms419xx` (`sample_motor3`, T21 to T41) follows RuiMeng's
MS41929 datasheet (V1.2): 24-bit frames LSB first with chip select high,
registers 0x0b, 0x20 to 0x2a and 0x2c with the datasheet's initial values
and kept bits, and two micro-stepping motors. Each active edge of its
`vd-pin` (the driver's VDFZ: PB31, PC20 on the T21 and T30, PB25 on the
T23; the rising edge unless MODESEL_FZ is set) starts a move after the DT1
and DT2 waits: PSUM * 8 256ths of a sine cycle (a full step is 64, what
the vendor driver counts as one) at 3 * INTCT / `oscin` each, whatever the
division, and what is left when the next edge comes is cancelled. The
`position-ab` and `position-cd` properties count forward (CCWCW 0) up, and
the vendor driver's right or up is reverse, so its coordinate is `range`
less the model's. `reset-pin` (PA17; PB26 on the T23) gives the initial values
back while at `reset-level` (high: the datasheet's RSTB is active low, but
the driver pulses it high and leaves it low). `range` is the stop. `tmi8152`
(`sample_motor4`) and `tmi8160` (`sample_motor5`, the T41's TMI8153 under its
older name, also `tmi8153`) are two-channel micro-stepping drivers with
8-bit registers, a revolution counter and a count to run to (`step-us` a
step), and an IR-cut bridge (`ircut`). `tmi8160` follows the TMI8160
datasheet (V1.2): its register list with the ID 0x8160, the defaults, the
reserved addresses and the continuous bytes; the datasheet has no bit
fields, so the bits are the SDK driver's. The TMI8152 follows the
TMI8150B datasheet (V0.3) where it has text (CS active low, the IR-cut
table, 64 to 512 micro steps), a reverse engineered driver's behaviour
(github.com/sstepansky/tmi8152-spi-dev: ID 0x8150, a signed 13-bit counter,
low-power bit) and the SDK driver for the rest. The SDK samples put `ms419xx` on SSI0 and,
on the T41, the other two on SSI1; the T32's samples put all three on SSI0:

```bash
-device ms419xx,bus=ssi0,cs=0,vd-pin=63,reset-pin=17,id=ms,range=61888
-device tmi8160,bus=ssi1,cs=0,id=tmi
qom-get /machine/peripheral/ms position-ab
qom-get /machine/peripheral/tmi position-1
```

The SDK drivers add their own device on chip select 0, so the guest's
device tree must leave it free: a `spidev` child there takes the chip
select first (thingino's `qemu_t32nq` and `qemu_t41nq` images leave it
free).

`ms419xx` takes a `variant`: `ms41929` (the default) is the two-motor part
above; `ms41939` follows RuiMeng's MS41939 sheet (V2.7, 2024.07.04): one
stepper, the beta motor (C and D, registers 0x27 to 0x2a), the 0x0b, 0x20,
0x21 and 0x2c of the larger part, and no 0x22 to 0x25 (a write is dropped
and a read gives 0, motor AB never moves). The IR-cut bridge is register
0x2c as written (`ircut`). The MS41908 of Panasonic's AN41908A (what the
Vanhua Z55D's lens driver is named after) has no sheet in the tree: the
part on that board is an MS41929, and the driver's writes that the
MS41929 sheet lacks (the iris registers from 0x00, written only when the
lens table has an iris) are dropped.

| Property | Meaning |
|---|---|
| `range-ab`, `range-cd` | a stop of one motor, in 256ths of a cycle (-1: `range`) |
| `pi-ab-pin`, `pi-cd-pin` | a home sensor on this pad of the SoC's GPIO controller |
| `pi-ab-pos`, `pi-cd-pos`, `pi-ab-level`, `pi-cd-level` | the pad reads `pi-*-level` while the motor is below `pi-*-pos`, the other level from there up |
| `pi-led` | the sensor reads its upper level while D11 (LEDB, the photo interrupter's LED) of the motor's drive register is clear: assumed, the sheets give the bit its name only |
| `steps-ab`, `steps-cd` | the positions in PSUM units (8 of the 256ths) |
| `position-ab`, `position-cd` | read, and `qom-set` to put a lens away from its stop |
| `out-lead` | a read's first data byte is the low byte of the register already for the command byte's exchange, for `ingenic-gpio-spi` |

`ingenic-gpio-spi` is a bit-banged SPI bus on pads of the GPIO controller,
the counterpart of `ingenic-gpio-i2c`, for a driver that wiggles plain GPIOs:

| Property | Meaning |
|---|---|
| `clk`, `mosi` | the GPIO numbers |
| `miso`, `cs` | the same, or left out; MISO is driven only while the chip is selected |
| `mode` | SPI mode 0 to 3 (CPOL << 1 \| CPHA), 0 by default |
| `cs-high` | chip select is active high (default low) |
| `cs-invert` | the devices get the opposite of the pad's level |
| `lsb-first` | bytes are assembled LSB first (default MSB first) |
| `id` | the bus's name for `bus=`; `gpio-spi<clk>` without one |

A byte is exchanged when its eighth bit is in and the reply is shifted out
from the next bit, one on each sampling edge. For the lens drivers' chips,
which put D0 on SOUT while the last command bit is clocked, that is right
with `out-lead=on`.

A Vanhua Z55D (T31X, GC4653, a zoom lens on an MS41929; the stock firmware's
`ants_spi_ms41908` takes its pads as `PIN_* = pad * 100`: CLK PB29, MOSI
PB27, MISO PB28, CS PB30, VD_FZ PB31, zoom PI PB22, focus PI PB19). Zoom is
motor AB (register 0x24) and focus motor CD (0x29): the stock driver finds
each home sensor, with the flag at 219 steps for the zoom and 309 for the
focus (a step is 64 units; the stops 401 and 1201 steps are taken from the
lens table, the sensors' places are assumed). Two pads of the SoC read as
pressed buttons unless held low: PA9, PA14 and PA16 here (`in-pa`), or the
app's factory reset key goes off every 5 seconds.

```bash
-device image-sensor,model=gc4653,bus=i2c0 \
-device ingenic-gpio-spi,id=lens-spi,clk=61,mosi=59,miso=60,cs=62,cs-high=on,mode=3 \
-device ms419xx,id=lens,bus=lens-spi,cs=0,vd-pin=63,out-lead=on,range-ab=25664,range-cd=76864,pi-ab-pin=54,pi-ab-pos=14016,pi-ab-level=1,pi-cd-pin=51,pi-cd-pos=19776,pi-cd-level=1 \
-global ingenic-gpio.in-pa=0xfffebdff
qom-get /machine/peripheral/lens steps-ab
```

An EZVIZ CS-MY3-3WHY (a T31 with a JXQ03P, a PCF85163 clock, a 10/100 Ethernet
PHY and an RTL8188FTV on USB) pans through an MS41939 and tilts through four
pads. Its stock SPL powers the board off (an RTC hibernate) unless eFuse word
13 is not zero, which a T31X reads and a T31ZX does: boot it as a
`t31zx`. The kernel registers SSI channel 1 only: the `ez_ms419x9` driver
bit-bangs the chip select on PB30 and sets the chip up with the table it
shares with the larger parts (0x22 to 0x25 are written, and dropped by an
MS41939), drives motor CD only and reads the IR-cut bridge (0x2c) back, so
the device sits on a `cs` no SSI controller wires and takes PB30 as its
`cs-pin`. The pan is 179 units a degree, the tilt 11.3 half steps. The
clock is a PCF8563 at 0x51 on the kernel's i2c-gpio bus (PB25 and PB26);
the NXP PCF85163 is taken for the same registers, which is assumed (the
only public description found repeats the PCF8563's). The kernel talks to
its PHY as an RTL8201F when `phy-id` says so (it pages register 17 then, as
the board's driver does; with the model's 0x00000128 it takes another path).
The wire gets an address by DHCP from the user-mode network, so the net is
the app's own 192.0.0.0/24.

```bash
-M ingenic-t31 -m 128M -global ingenic-t31.soc-variant=t31zx \
-netdev user,id=n0,net=192.0.0.0/24,host=192.0.0.2,restrict=on \
-global ingenic-gmac.phy-id=0x001cc816 \
-device image-sensor,model=jxq03p,bus=i2c0 \
-device ingenic-gpio-i2c,id=i2c-gpio1,sda=57,scl=58 -device pcf8563,bus=i2c-gpio1 \
-device ms419xx,id=pan,bus=ssi1,cs=2,cs-pin=62,variant=ms41939,vd-pin=49,reset-pin=50,range-cd=32000 \
-device gpio-stepper,id=tilt,phase0=51,phase1=54,phase2=52,phase3=53,range=900 \
-netdev user,id=w0,restrict=on -device rtl8188fu,bus=usb-bus.0,port=1,netdev=w0,ssid=lab,psk=passphrase1
```

The app's start-up self test drives the pan to its stop and across, and
the tilt up and back; `t_tool 2562 MOTOR <0 pan, 1 tilt> <angle> <0|1> <speed 1..3>`
from a shell moves them, `t_tool 2562 RTC 0` reads the clock the app
takes its time from.

A 360 AP6PCM03 (a T31X, a GC4653, an ATBM6031 on `msc1`, Ethernet, a pan and
tilt of two steppers) boots its stock firmware to the app with:

```bash
-M ingenic-t31 -m 128M -global ingenic-t31.soc-variant=t31x \
-device image-sensor,id=cam,model=gc4653,bus=i2c0,ircut=59,,60,irled=14 \
-netdev user,id=n0,restrict=on -netdev user,id=w0,restrict=on \
-device atbm6031,bus=msc1,netdev=w0,ssid=lab,psk=passphrase1,legacy-config=on \
-device gpio-stepper,id=ptz,phase0=49,phase1=50,phase2=57,phase3=58
```

Three things keep the app from its video without them. Its sinfo module
finds the sensor (at 0x29, after a miss at 0x30) only when the model is on
`bus=i2c0`; without it the encoder channels fail to add and the app loops
on setting the IR cut. The app reads wlan0's MAC for its SDK: with no Wi-Fi
chip that string is empty, the SDK refuses it (`sdk init failed. ec=-1006`),
the app exits and its watchdog starts it again every 31 s. And the chip's
2021 driver (SVN 1997) takes the low 16 bits of the startup indication's
config word as the station count and stops on more than 14, which the
default word (0x0808) is: `legacy-config=on` gives it 8. With the
three, the app starts three encoder channels (2560x1440, 640x360 and a
2304x1296 JPEG) and waits for a phone to scan its QR code
(`recv bind request qrcode info`); the cloud is out of reach. A flash whose
`mtd` partition was erased boots the app's first-run files again and probes
the sensor right after `modprobe sinfo`, which can come before mdev has made
`/dev/sinfo`: `sample_sinfo /system_rw/sensor_name` by hand then settles it.

The IR cut is two pads of a bridge, the IR LED a third: PB27 (59) pulsed high
300 ms puts the filter in (day), PB28 (60) pulsed 300 ms takes it out
(night), and PA14 (14) goes low 100 ms after the day pulse and high 100 ms
after the night one. All three are low otherwise; the app sets them low
when it starts and pulses 59 twice, 2.4 s apart. `ircut=59,,60` and
`irled=14` on the sensor follow them. Day and night are the app's own
(`software_ir_process` of its video library, once a second) from the ISP's
EV and white balance gains, not the SADC: night is an EV of 684801 or more,
or 235500 with a blue gain under 123, three checks in a row. The model's EV
with the bars is 1414 at `light` 100, 5746 at 20, 20101 at 5, 94102 at 1
and 370623 at 0, so the bars never get there; a dark `scene=` (flat Y 10,
U 200, V 110) gives 726344 and then night, a bright one (Y 235) 281 and
day. The LED lights the scene in the model, so a dark scene drops out of
night now and then and comes back.

The pan and tilt share four pads, PB17 PB18 PB25 PB26 (49, 50, 57, 58) in
the half-step table's order, and PB30 (62) picks the axis: low for the pan,
high for the tilt. The app homes both some 10 s after it starts, the pan
first (about 3000 pad changes), then the tilt (700). One `gpio-stepper`
sees the two axes as one rotor.

**I2C driver.** `ms32006` (`sample_motor_i2c`, T23 and T32) is a two-channel
stepper driver at 0x10 on the sample's bus, `/dev/i2c-1` on the T23 and
`/dev/i2c-2` on the T32: `-device ms32006,bus=i2c1,id=mot` (`bus=i2c2` on
the T32) (wired as the T23 PIKE board's: SDATA and SCLK on the SoC's I2C, a 24 MHz clock on PB27's PWM2). Its `position-a` and `position-b` follow the steps
started through registers 0x01 to 0x09.

The `motor-iic` device (also at 0x10 by default, `-device motor-iic,bus=i2c2,id=mot`)
is the chip behind a Veepai T23N PTZ firmware's `motor_iic.ko`: its registers
are not the MS32006's (the same addresses mean other things), two banks with a
word port that takes a ramp and a step count, and a position counter the module
polls; `position-x` and `position-y` follow it. Its source header lists each
register with the function that uses it.

The MS32006's registers and the TMI8152's map are taken from the drivers
that use them (no datasheet is in the archive), as each device's
source header says; no TMI8152C I2C sample is in the T32/T33 SDK, so there
is no TMI8152C model.

## SPI slave

The T31, T32 and T33 can be an SPI slave too (SSI_SLV), each with a port
that puts its pins on a chip select of the SoC's own SPI master, as the SDK's
loop test wires a board: `ingenic-ssi-slv-port` on the T31 and
`ingenic-sslv-port` on the T32 and T33, whose slave is another block.

```bash
-device ingenic-sslv-port,bus=ssi0,cs=1
```

The SDK's `sample_ssi` (T32, T33) is a driver for the slave, `spi_slv.ko`, a
program that reads it and `spidev_test` for the master. The driver asks for a
clock `gate_ssi_slv`, which the 4.4 kernels call `gate_slv`: the slave's
device tree node needs `clocks = <&clock CLK_GATE_SLV>` with that name. Its
program uses the DMA calls, which the driver as shipped is built without.

## Audio

Every T-series SoC's audio controller (AIC) and internal codec are
emulated, as are the A1's AIC0 and codec, and the digital microphone (DMIC)
of the T30, T31, T32, T32 Pro, T40 and T41 (the T33 has none), so the SDK's `audio.ko` and
`libimp` record and play at the rate the driver sets: the codec's rate on
the T series, 1/256 of the CPM's I2S0 clocks on the A1, whose AIC is the
I2S master. The A1's AIC1 feeds HDMI (`hdmi_audio.ko` enables it with no
codec on its pins) at the CPM's I2S1 clock over 64 times I2SDIV's DV, which
is 4 at reset: its frames go to the
HDMI transmitter's audio sink, which counts them while the transmitter's
audio path is enabled (HDMI mode, locked PHY, audio clock on, an I2S input
enabled in AUD_CONF0) and plays nothing. The counts are QOM properties of
`/machine/soc/hdmi` (`audio-frames`, `-dropped`, `-nonzero`, `-active`,
`-peak`, `-crossings`, `-rate`; `qom-get` from the monitor), so a test can
tell that a tone arrived and at what pitch. The speaker goes to an audiodev,
for instance a WAV file. The
TX FIFO level in AICSR follows the frames played, not the last threshold
crossing.
A microphone hears the audiodev's input unless its device's `mic` sets a
test tone (`tone[:<Hz>[:<dBFS>]]`, 1 kHz at -20 dBFS by default) or a
16-bit PCM WAV file to loop: `ingenic-aic` for the codec, `ingenic-dmic`
for the T30, T31 and T40 DMIC, `ingenic-as-dmic` for the T32, T32 Pro and
T41 one.

```bash
qemu-system-mipsel -M ingenic-t31 ... \
    -audiodev wav,id=snd0,path=speaker.wav -machine audiodev=snd0 \
    -global ingenic-aic.mic=tone:1000 -global ingenic-dmic.mic=tone:700
```

Gains, mutes and filters are registers only; vendor `libimp` adds its own
software gain, 10 dB at raptor's default volume. The 4.4 kernels'
`audio.ko` drives the DMIC only when loaded with `dmic_enable=1`; the 3.10
ones need `CONFIG_JZ_TS_DMIC` (thingino's `BR2_THINGINO_AUDIO_DMIC`).

## A1 display

The A1's HDMI transmitter (`ingenic-a1-hdmi`: the controller at 0x13380000
and its PHY at 0x10075000) has a monitor on it, as the SDK's `vo.ko` and
U-Boot's VO driver use it: the receiver sense and PLL lock they poll, the
DDC master that reads the EDID, the interrupt on a finished transfer, and
the HPD pin on PB31. The monitor's EDID is 256 bytes (a base block with the
preferred mode, and a CEA-861 block with an HDMI vendor block and the
SDK's modes), from `xres` and `yres` (1920 by 1080) or a file:
`-global ingenic-a1-hdmi.edid-file=monitor.bin`. Unplug and plug it with
`qom-set /machine/soc/hdmi connected false` (or `true`): the HPD pin
follows and the driver's hot-plug thread sees it. The transmitter itself
sees the monitor only with PB31 on its function 1, as on an A1N (`vo.ko` has
the pin as a GPIO): PHY_STAT0 (+0xc010) bit 1. Its bits 7:4 are the
receiver senses, 0xf3 in all with the PHY locked and the pin on function 1.
+0x410 latches the PHY's events, and its lock and senses as it powers up.

The A1's video display engine (`ingenic-a1-vde`, 0x13300000, IRQ 20) runs
frames at the rate of the timing the driver programs (the standard modes'
totals; `-global ingenic-a1-vde.refresh-hz=N` sets it), with the frame
interrupts in an A1N's order (mixer done 150 us before the frame's end, bits
28 to 31 134 us before it, DSC done and the latch at it, bits 24 to 27 at
the first active line after it, none at half a frame). What its
mixer shows is a QEMU graphic console of its own, composed when the display
asks: from the bottom to the top the background, the V0 and V1 NV12 windows,
the G layer (`fb.ko`'s framebuffer, any of the 24 ARGB orders) and the M
layer (the mouse cursor). `-display gtk` or `vnc`
shows it as the second console (the first is the BT output's), and the
monitor takes it by name:

```
(qemu) screendump /tmp/a1.ppm vde
```

What an A1N does and a driver has to know, all measured on one and modelled:

- While frames run, a write to a layer's or the mixer's register shows after
  the frame's end that finds its group's bit in TOP_SHADOW_SET0/1 set.
  TOP_LAYER_EN, MIXER_ENABLE and the windows' words read back what was
  latched: two changes by read, change and write in one frame lose the first.
- The alpha of G and M is straight and inverted: 0 is opaque, 255 not there.
  0x202bc gives the two values of a one-bit alpha.
- The colour key compares R, G, B and alpha under masks. The reset values are
  a key on black with alpha 0; off is keys of 255 and masks of 0.
- V0 zooms a crop of its canvas (0x2000c) up to the screen with MIXER_ENABLE
  bit 8 and the driver's four-tap tables. Beyond 8 times on an axis the engine stands still: the
  latch never comes, the picture stays, and INTP1 bit 0 (underflow) rises at
  each frame's end. An A1N needs its power switched then; here a reset of the
  machine helps too.
- M's address loses bits 2:0, and a negative position is off the screen.

The output scaler, the BCSH and sharpening stages and the test pattern are
not modelled.

The VDE, DSC, mixer and CSC sit behind CPM CLKGR0 bit 28 (gate_vde), shut
at power-on: while it is set the window reads 0 and takes no write, as on
an A1N. Open, +0x0 reads 0x20210731 and +0x4 0x11111111, and every register
resets to what an A1N reads (1080p sizes in TOP and V0, the read-only status
mirror at +0x800 to +0x84c, the mixer's background 0x00808000, the CSC's
BT.709 matrix, DSC's 2200 by 1125 timing) and keeps the bits it keeps
(V0 +0x80 0xffff0007, DMA +0x04 3, mixer +0x20004 0x17055557 and +0x20024
0xf1ffffff, the matrix 0x3fff3fff). TOP_LAYER_EN keeps nothing until
TOP_MODULE_EN is on. The HDMI status words (+0x400 to +0x414) and the PHY
read 0 with no monitor, and its mask and DDC words reset to the A1N's.
These were measured with the output not started.

The VGA output's DAC (`ingenic-a1-vdac`, 0x10076000) reads 0 and keeps no
write: that is what an A1N shows with the VO running (0x10076200 to
0x100762ff), though `vo.ko` writes there. The rest of the page is assumed
the same.

## Zeratul fast boot

Ingenic's Zeratul SDK (Tassadar for the T32 and T33) boots battery
cameras fast: on a T31, T23, T32, T33 or T41 the SPL loads AE/AWB firmware
into a small RISC-V core, which runs the sensor and the ISP while Linux
loads, and the ISP driver then stops it and takes over its exposure and
white balance.

The core runs in `qemu-system-riscv32` (machine `ingenic-t31-riscv`,
`ingenic-t23-riscv`, `ingenic-t32-riscv` for a T32 or T33,
`ingenic-t40-riscv`, `ingenic-t41-riscv` or `ingenic-a1-riscv`), linked to
the SoC's QEMU over a UNIX socket.
`qemu-bsp.sh -R` starts the two together:

```bash
qemu-bsp.sh -i zeratul.bin -V t31zl -m 64M -R \
    -E "-device image-sensor,model=gc2053,bus=i2c0"
```

or by hand, the SoC's QEMU first:

```bash
qemu-system-mipsel -M ingenic-t31,memory-backend=ddr -m 64M ... \
    -global ingenic-t31.soc-variant=t31zl \
    -object memory-backend-shm,id=ddr,size=64M \
    -chardev socket,id=rv,path=rv.sock,server=on,wait=on \
    -global ingenic-riscv.chardev=rv
qemu-system-riscv32 -M ingenic-t31-riscv,socket=rv.sock -display none
```

The two share DDR, which must be a shared memory backend, and the T31
core's SRAM; everything else the core reaches (the sensor over I2C, GPIO,
the ISP, its timer and mailbox) is the SoC's model, across the socket. The
core's QEMU takes `-gdb` and `-d` as any does (`--riscv-args` passes them
through `qemu-bsp.sh`), and quits when the SoC's does. Stock Zeratul
firmware runs as the SDK's does: a 360 doorbell's (T31, sc4236), a
Wansview A1's and a Cinnado B6's (T23ZN, os02g10), and a eufyCam 3C's
(T41ZN, os08c10). So does a T32ZN image built with the Tassadar 2.0.0
SDK (gc2063) on its 3.10.14 kernel, whose prebuilt sensor objects are
built for it (on 4.4.94 the ISP driver oopses registering the sensor):

```bash
qemu-bsp.sh -i ZRT_PRJ007ZN_GC2063.bin -V t32zn -m 128M -R \
    -E "-device image-sensor,model=gc2063,bus=i2c0"
```

The eufyCam's core first reads the light from a TI OPT3001 it bit-bangs
on I2C1's pads (PC19, PC20), and sets its first exposure from it. Give it
one with `-device opt3001,bus=i2c1,lux=500` (at 0x44; `qom-set` changes
`lux` while it runs); without it the core sees 0 lux.

The Wyze Cam v3 Pro's speaker amplifier, an Awinic AW87559 (ID 0x5a, the
aw87xxx driver's pid_5a class), attaches with
`-device aw87559,bus=i2c3` at 0x58. Its reset pin (`reset-pin`, SoC GPIO
63 = PB31 by default, -1 for none) holds it in reset while low: the address
does not ACK and the registers return to their reset values, until the
driver raises the pin. The registers keep what the driver's profile writes.

Two more I2C parts the stock eufy T40 firmwares look for (both attach with
`-device NAME,bus=i2cN`; `qom-set` moves their readings while they run):
the T86P2's TI TMAG5273 Hall sensor on i2c3 at 0x35 (`tmag5273`: `x`, `y`,
`z` in mT, `temperature` in deg C, `version=2` for the 133/266 mT part; its
tmag5273 driver turns the X-Y angle into degrees) and the T8160's and
T8161's ambient light sensor on i2c2 at 0x53 (`ltr308als`: `lux` or raw
`counts`, which the firmware compares with 300000 and 500000; the firmware
never starts the ALS, so give `active=on` or it reads 0).

The cores run in machine mode and start at +0x80 from where the SoC boots
them (the T23's drops the low byte of the address it is given: a T23N
started at 0x01560080 when given that, and at 0x03ece080 for a vendor
image's 0x03ece000). They are three designs, told apart by the CSRs read on cameras:

| Core | SoCs | ISA | mvendorid, marchid, mimpid |
|---|---|---|---|
| zero-riscy-like | T31 | RV32IMC | 0, 0, 0 (misa reads 0) |
| Victory0 | T32, T33, T23 | RV32IMC | 0x129, 0x9203, 1 (T32); 0, 0, 0 (T23) |
| T41/A1 little core | T40, T41, A1 | RV32IM | 0x4ee, 0x8000000c, 0x010a0202 |

Each is a CPU model of its own (`ingenic-t31`, `ingenic-victory0` and
`ingenic-t23`, `ingenic-t41-little`) whose CSRs read as they do on a
camera: the T31's misa, IDs and counters read 0, its mtvec reads where it
boots, and no CSR traps; Victory0 has U-mode and takes vectored traps
only, at a 256-byte aligned mtvec; the little core's misa reads 0x40000100
(I alone).

- The T31's boots from where 0x1222100c says: its SRAM (0x12210000) from
  power-on, though DDR serves as well. It starts only if bit 0 of
  0x12221004 is set when the SPL releases it (0x12221008 = 0). Its vectors
  are laid out where it boots as PULP's zero-riscy lays them out:
  interrupt id N at +4N. An exception goes to the base, not to
  zero-riscy's +0x84 and +0x88. Its clock is the CPM's CLKGR0 bit 26;
  gated, the core stops and its registers read 0. As on zero-riscy, wfi
  does not wake while interrupts are off (mstatus.MIE clear).
- The T23's boots in DDR, where its SPL copies it (0x12220004 says where),
  and sets its own vectors. Linux's stop is its software interrupt. The
  core's word in 0x0c is the host's interrupt 4, as the T32's. CCSR
  (0x00) keeps bits 0 and 5, reads bit 4 while the core runs and bit 3
  while it sleeps in wfi (a T23N reads 0x39 after writing 0x23, asleep);
  bit 2 (bus idle) stayed clear on a T23N, asleep or not, and so does the
  model's. Its
  block's clock is the CPM's CLKGR0 bit 26, as the T31's: gated, every
  word of the block reads 1 and drops writes (a T23N reads 1 at
  0x12220004, the one word measured), and the model leaves the core
  running. Bit 28, which the vendor loader opens before it releases the
  core, has no measured effect and none here.
- The T32's (and T33's) boots in DDR too, where its SPL copies it
  (0x12220004 says where), while bit 31 of 0x122200f0 holds it. The
  host's word in 0x12220008 is its local interrupt 16, bit 0 of 0x12220030
  its software interrupt; its own word in 0x1222000c is the host's
  interrupt 4. It counts (0x12220010) at its clock, which the CPM's
  RISCVHCDR (0x9c) divides from APLL or MPLL, and reaching 0x12220018
  raises its timer interrupt. 0x12220028 mirrors the SoC's interrupt
  lines (the ISP's 29, the VIC's 30), which 0x12220020 lets through to its
  external interrupt. Its clock is the CPM's CLKGR0 bit 22.
- The T41's runs from DDR at the reset address in 0x12a00004 (0 from
  reset) unless bit 31 of the CCU's 0x12200fe0 holds it: its SPL sets the
  bit, loads it, sets the address and clears the bit. It counts at
  500 MHz and sets its own vectors. A T41 Zeratul image may keep its
  rootfs on a second NOR flash: `-drive file=...,format=raw,if=mtd,index=1`.
- The T40's is the T41's, held from reset (0x12200fe0 reads 0x80000018 on
  a T40XP), its count still until it is released. No T40 firmware runs it
  that we know of, its Zeratul included, but a program loaded and released
  as the T41's SPL does runs as on a T40XP.
- The A1's is the T41's. Its SDK (1.7.0) has no fast boot but a driver and
  a sample (`drivers/misc/sample_riscv_rotate`) that load a program into
  DDR and hand it pictures to rotate through the mailbox; the core's answer
  in 0x12a0000c is the A1's interrupt 2, and the sample's pictures come out
  as the driver expects.

The T32's, T33's and T32Pro's neural engine has a core of the T23's design
(misa 0x40101104, IDs 0), which the vendor's tnpu.ko (Magik's uranus) boots
and hands tasks. `qemu-bsp.sh -N` runs it in a second
`qemu-system-riscv32` (machine `ingenic-tnpu`), beside `-R`'s core or
alone. Its control unit is at 0x12700000: bit 31 of 0xf0 holds it (from
reset), and released it starts at 0x04's address (its window, 0x12608000;
the T32Pro's, 0x150b0000) + 0x80. The host's word in 0x08 is its software
interrupt, its own in 0x0c the SoC's interrupt 0. It counts (0x10) at the
CPM's TNPUCDR (0x98) while bit 5 of 0x00 is set, and bit 3 of 0x00 says
it sleeps. The vendor's boot code and a task of ours run as on a T32LQ.
The tensor engine its tasks drive (the TNNA at 0x12500000, the CVA at
0x12b00000) runs in the core's own QEMU on the T32 and T33, so that a
layer's millions of stores do not each cross the link; the T32Pro's two
cores share the SoC's. The T33's engine is the T32's at half the pixel
width (Ingenic's pixel number bit 3, the T32's 4): 8 pixels a MAC, two
PIXEL_OUT registers, 16 KiB of F-RAM with narrower WFCW entries, as its
vendor library and models program it; the SoC tells a linked core which
it drives. Without `-N` no task completes: a stock app whose
person detection runs on the TNPU, such as a T33L's, waits on it for good,
and one that feeds its watchdog only while its detector answers (the
T33L's `ovfs_core`) has the camera reset.

The firmware converges on the AE and AWB statistics the ISP model
computes from the scene the sensor model renders; Linux's ISP core gets
them too. Both are in linear light, as a T31's and a T41's are: AE's
luma with the scene's gamma undone, AWB's sums raw as well, the white
balance taken back out so that a grey is as an OS04D10 sees daylight, of
only the quads in the drivers' white region, as a T31X, a T40XP and a
T41NQ count them. On a sensor model that follows its exposure (the `light`
option's list) the AE converges as on a camera, over
a few frames, and the drivers' AWB settles near that daylight (4300 to
4600 K on the Wyze Cam 3 and 4, T40 and Tassadar images). The T32's
Tassadar core processes 4 frames before it stops and hands Linux its EV
and AWB gains. The T40's and T41's AWB blocks sort a zone's quads into
luma bands as well. A core sees DDR again at 0x20000000, where its
firmware reaches the SPL's uncached pointers.

Once Linux has stopped it, a core does whatever its firmware does next,
as it would on the camera. The SDK's T31 firmware parks the core in wfi
with interrupts off, which costs nothing. A 360 doorbell's spins in place
and a eufy lock's acks the mailbox every 2 ms for good, so their core's
QEMU keeps a host thread busy for as long as the guest runs. Tassadar's
T32 kernel restarts its core into a second firmware at the top of rmem,
which polls the VIC every 100000 counts of a 900 MHz clock for a stop
command; each poll reads across the socket, so that one loads both QEMUs.
A T31 core reads its timer's count from its own clock rather than across
the socket, so its delays do not load the SoC's QEMU.

The firmware hands the VIC over stopped: it writes 0 and then 4 to
VIC_CTRL, and all ones to the interrupt clear. On the T23 and the T31 a
write of 4 stops the VIC, and the word then reads 0, which the tx-isp
drivers' error handlers wait for before they write 1 again; what a write
of 0 alone does is not measured and is no command here. A T31 frame that
the stop cuts does not end: no more of it reaches the core, which raises
no frame end for it. A vendor kernel requests the VIC's and the core's
interrupts before its handlers can serve them, and span or oopsed there
when the VIC ran on. Which of the firmware's writes ends the frame on a
T31X is not measured; the model ties it to the VIC's stop
(`ingenic-vic-stop-test`).

The T23's loader unpacks the kernel with the LZMA engine inside the IVDC
(0x132f0000), which the model holds to the states a T23N has. It unpacks
with CLKGR1 bits 3 (IVDC) and 0 (VPU) clear, bit 0 of the IVDC's 0x5c set
and the VPU divider (CPM 0x30) at the vendor loader's 0x60000002, MPLL / 3
or 400 MHz. With the divider as U-Boot's clock driver parks it,
0x60000000 or the bare MPLL, a run ends at status 0x7881 with nothing
written (a T23N writes wrong output), the words read 0x00007401 once it
is switched off, and `-d guest_errors` says `ingenic-lzma: started with
the VPU clock above 400 MHz`. The model's own choices, not measured: any
rate above 400 MHz counts as too fast, a shut gate reads 1 and drops
writes as the IVDC around it does, and a start with 0x5c bit 0 clear does
nothing, which is logged too (`ingenic-lzma-t23-test`).

A T32's two engines (0x131f0000, 0x131f8000) run on the TNPU's clock. A
T32LQ writes the right bytes only with TNPUCDR (CPM 0x98) dividing by 2 and
its bit 4 set, the vendor loader's 0x20000011; at other settings 8-byte
words land in their neighbours' places. A kernel module that sets the rate
alone leaves bit 4 as it finds it. The model writes the right bytes and
`-d guest_errors` says so. The window is 32 KiB: a stream packed for a T41
(128 KiB) comes out wrong on both (`ingenic-lzma-irq-test`).

The VPU divider also decides whether a T23's ISP runs. A T23N whose first
frame reaches the ISP core with the divider at the bare MPLL (0x60000000,
1200 MHz) stalls whole: nothing more from the firmware or the MIPS core,
INTC source 30 pending, and only a power cycle brings it back. The model
stalls at a divider above 600 MHz: the first frame to reach the core
raises the VIC's status and stops every CPU until a reset, the linked
RISC-V core's too, and `-d guest_errors` says why:

```
ingenic-isp: a frame reached the T23's core with the VPU divider (CPM 0x30) above 600 MHz: the SoC stalls; only a reset recovers
```

The CLKGR1 gates play no part. Measured on a T23N: at 0x60000000 it
stalls with the IVDC and VPU gates both shut, either one open and both
open under the Zeratul firmware, and with both open under a streaming 7.4
kernel; it runs at 0x60000002 with both gates open (0x5c bit 0 set or
clear), and at 0x40000002 with the VPU gate shut and with both shut. The
600 MHz line is the model's: the vendor Zeratul kernels stream at
0x40000001 (MPLL / 2), and the rates between 600 and 1200 MHz, which no
guest is known to set, are not measured and stall here. A divider no one
has written does not stall. The T31 has no such divider and was not
measured (`ingenic-isp-vpu-test`).

The T21's manual and kernel name a RISC-V clock gate and interrupt, and a
T21N has the T31's timer page at 0x12220000 and its control page at
0x12211000, but no SRAM, and its core never ran there. The T10, T20 and
T30 have none of it.

Without `ingenic-riscv.chardev` the T31's core is not run: once the SPL
releases it, `ingenic-riscv` counts frames into the result block in DDR
with the ISP core's own starting values and answers the driver's stop, so
a Zeratul T31 image still boots to its login (a T23 one boots without the
core's results):

| Property | Default | |
|---|---|---|
| `ingenic-riscv.frame-rate` | 60 | frames a second it counts |
| `ingenic-riscv.night` | off | night mode, as U-Boot's light sensor would set it |
| `ingenic-riscv.result-addr` | 0x03700000 | the result block |

The fast-boot SDKs check words Ingenic computes from the chip ID, and the
model computes them the same way for any `efuse-chipid`:

| Parts | Word | Value | Checked by |
|---|---|---|---|
| T30Z, T31ZL/ZX/ZC, T31A, T23ZN/ZX, T32 and T32 Pro Z and V | 13 | the chip ID's signature | the SPL (non-zero), libimp ("Invalid chip type" otherwise) |
| T40, T41 | 19 | the signature | libimp, the SPL |
| T23DL/DN, T32DL | 12, bits 23:16 | a crc8 of word 0 (on the T23DL and T32DL 0x5a when that is 0) | libimp (and its clock limiter), the T23DL's SPL |
| T33 Z, V and DL | byte 0x213 | 0x80 \| a six-bit key of the ID | libimp, the SPL |

A T30Z, a T31ZX (a Wyze Cam Pan v2) and a T23DL read so, word for word;
word 13 reads 0 on parts sold for other firmware (a T31X, a T23DL).
`-global ingenic-t31.efuse-word13=<n>` sets word 13 on any of these SoCs.
A T23ZN's type word (0x13540238) reads 0x77771111, as on a camera, with
its word 13 non-zero.

A T20Z shows word 13 in its window too (0x13540234; a T20X reads 0 there),
and its stock SPL ("Ver:20180521-Pylon") takes the fast-boot path only when
it is non-zero, any value; at 0 it falls back to U-Boot and a normal kernel.
The model signs the model's chip ID there as on the other Z parts, which is
an assumption: the chip ID is not visible in a T20's window to check it
against. The fast-boot kernel (an od_cam application) oopses unless an
SC2235 answers at 0x30 on a bit-banged I2C bus on pads 12 and 13.

The T41's fast-boot SPLs also compare SUBSOCTYPE2's lower half with their
own part's code and print "error ddr_check" for one they do not know: it
reads 0x1111 on a T41ZL and 0x4444 on a T41ZM. A T41ZG's SPL takes 0x3333
or 0x4444; which one a T41ZG carries is not known, and the model leaves 0.
`-global ingenic-t40.efuse-subsoctype2=<word>` sets the whole word. A T41ZM
image (sc401ai) boots to its login with the default and streams. A T41ZG
image prints "error ddr_check" with the default 0 and boots on regardless;
with 0xcccc3333 and with 0xcccc4444 it prints nothing and boots the same, so
neither value is told from the other here.

Ingenic's T23DL and T41ZM/ZG demo images (ZRT_SOC_*) start no application
and carry no streaming server: rcS has the SDK sample commented out, and
what the T23DL images ship in its place is a client of an imp_sync_server
that is in no image. The SDK's own `sample-Encoder-video` (built from the
release's userland, on its toolchain, for the tag's size and nrvbs) added to
`/system/bin` writes the stream to /tmp; with no network device, `dd` it
to the recovery partition (mtd4) and read it from the flash file. The
T23DL's SPL probes past its 32 MB of DRAM to size it, where the DDR
window reads 0 as on the part (`-m 32M`). Its 2024 images are
built for a gc2063 (named gc2053), its 2025 ones for a gc2053; the first
nrvbs frames of the main stream are the kernel phase's cache and are drawn
at the start exposure.

The T40's Zeratul (SDK 2023-04-10) has no core in its fast boot: the SPL
reads the tag, sets the start EV from the light sensor (SADC, `aux0` and
`aux1`: `-global ingenic-sadc.aux0=<mV>`) and the tag's AE table into the
same result block, and boots the kernel without U-Boot; the kernel's
built-in ISP driver starts the sensor at that EV. Its libimp runs on a
T40N, XP or A (`-global ingenic-t40.soc-variant=t40n`), not a T40NN, and
checks eFuse word 0x13 against a hash of the chip ID, which the model
answers. An image built from the SDK for a gc2063, with the sample
encoder its fast-boot guide adds, records from its first frames:

```bash
qemu-system-mipsel -M ingenic-t40 -m 128M -display none \
    -global ingenic-t40.soc-variant=t40n \
    -drive file=zrt-t40n-gc2063.bin,format=raw,if=none \
    -device image-sensor,model=gc2063,bus=i2c1 \
    -serial null -serial stdio
```

## Wyze Cam Outdoor v2 MCU

A Zeratul battery camera has a part beside the SoC that powers it, of the
board vendor's choosing (an STM32, an ATBM6441 or ATBM6431, an XR871...).
The Wyze Cam Outdoor v2's is an STM32L0 that runs the SoC's own power,
the Wi-Fi's, the PIR's and a red LED, an RTC with two daily alarms, a
watchdog, and the button, charger and PIR inputs, all read and set over
I2C at 0x11 by Ingenic's `zrt_cam_daemon` and the board's `od_cam`.
`-device wyze-wco2-mcu` models Wyze's firmware 02.01.09 and answers as it does: only after a rising edge on its
wake pin (SoC GPIO 53) and for the one command that edge starts, with a
CRC-8 after each 8-byte status and data.

On the Wyze Cam Outdoor v2 the MCU is on a bit-banged bus, SDA 54 and SCL
51, next to the fuel gauge's (SDA 57, SCL 58):

```bash
qemu-bsp.sh -i wco2.bin -V t31zx -m 128M -R \
    -E "-device image-sensor,model=gc2063,bus=i2c0 \
        -device bcm43438,bus=msc1,netdev=w0,reg-on-pin=-1 \
        -netdev user,id=w0 \
        -device ingenic-gpio-i2c,id=i2c-gpio1,sda=57,scl=58 \
        -device cw2015,bus=i2c-gpio1,voltage-mv=3900 \
        -device ingenic-gpio-i2c,id=i2c-gpio2,sda=54,scl=51 \
        -device wyze-wco2-mcu,bus=i2c-gpio2,id=mcu"
```

| Property | Default | |
|---|---|---|
| `wake-pin` | 53 | SoC GPIO the wake edge comes from |
| `int-pin` | 10 | SoC GPIO the 10 ms interrupt pulse goes to |
| `wifi-pin` | -1 | SoC GPIO for the Wi-Fi power, when no `bcm43438` is there |
| `version` | `02.01.09` | what `0xc001` returns, up to 8 characters |
| `quit-on-power-off` | off | quit when the MCU cuts the SoC's power |
| `wdt-scale` | 1 | stretches the MCU's watchdog by this factor |

The Wi-Fi power is wired to the `bcm43438`'s `reg-on` when there is one.
The outputs read back with `qom-get` as `out-wifi`, `out-pir`,
`out-red-led`, `out-int`, `out-master` and `out-charge-led`.

The inputs change at run time with `qom-set`, and set the event flags the
firmware does: `button` (two presses are a second event), `pir`,
`pir-b`, `pir-adc` (the sample, 12 bits, 2048 at start), `wifi-wake`,
`battery-alert`, `usb-power`, `charge-stat` and `power-switch` (on at
start). The RTC starts at the host's time and runs on QEMU's RTC clock,
so `-rtc clock=vm` puts it on virtual time.

The SoC's power is the `out-master` output. When the MCU drops it, as a
camera going to sleep asks it to, the SoC's CPU stops while the board and
the MCU run on, so a PIR or button event or an alarm wakes it. When the MCU raises it again (that wake, its watchdog when the
SoC stops feeding it, a recovery command), the machine is reset, as from
a cold boot; with `quit-on-power-off` the drop quits instead. The stock image's daemons enable the watchdog, so a
guest that stops feeding it reboots.

The watchdog is re-armed each time the SoC gets its power, and the stock
image disables it only once its init scripts run. A host that boots the
SoC slower than the 32 s default period is bitten into a reboot loop, so
give such a host `wdt-scale=10` or more.

### Sleep and wake

The stock app sleeps by itself when it has no task (`go_sleep_immediately`
on the console): it feeds the watchdog, sets the next alarm (`0x4009`),
turns the Wi-Fi off (`0x4004`) and sends `poweroff_master` (`0x0001`).
The MCU drops `out-master`, which stops the SoC's CPUs. Before that the app
powers the PIR (`0x4006`), but only on a paired camera: one with a
`[WIFI];SSID=...` token in the boot environment (`senv;...eenv;`) the SPL
hands the kernel. Raise an input to wake it:

```bash
qom-set /machine/peripheral/mcu button true     # then false
qom-set /machine/peripheral/mcu pir-adc 3500    # outside the PIR window
qom-set /machine/peripheral/mcu pir true        # then false
```

The charger does not wake it: the app disables charge wakeup (`0x401c`)
for its sleep. The machine resets as from a cold boot, and the app prints
the reason it read from the MCU (`wakeupFlag : 0X1` for the button, `0X20`
for the PIR). A PIR wake starts the app's alarm recording; the sensor and
ISP models do not yet deliver it frames, so the app gives up and sleeps
again. `wco2-sleep-e2e.py` runs the cycle on a stock image, paired in a
copy: boot, sleep, wake by the PIR, sleep, wake by the button, checking
the SoC stopped and cold-booted each time:

```bash
contrib/ingenic/wco2-sleep-e2e.py wco2.bin --wdt-scale 10
```

`-trace 'wyze_wco2_mcu*'` logs each command, output change and NAK.

### Wyze Cam Outdoor v1 (WVOD1, a T20Z)

The stock flash boots as it is (the SPL runs from the flash image; a T20
bootrom with `-bios` and `-global ingenic-gpio.in-pc=0xfffffffd` gives the
same boot). Its board is the Outdoor
v2's with an older MCU: the same STM32L0 and the same frames on a
bit-banged bus at address 0x11 (pads 54 and 51), woken by a rising edge
on PC18 (GPIO 82; the v2's is 53), but firmware 01.01.45, whose replies are
8 bytes with no CRC-8, so `crc=off`. The Wi-Fi is a BCM43438 on MSC1 (the
`cywdhd` driver and `fw_bcm43438a1.bin`), its power switched by the MCU and
its out-of-band interrupt on PC17: the driver prints `host_oob_irq: 156`,
an IRQ number, which is GPIO 81 on a T20 (the first GPIO IRQ is 75). The fuel
gauge is a CW2015 on pads 79 (SDA) and 77 (SCL), the sensor an SC2235 on
pads 12 (SDA) and 13 (SCL), and the card detect is the reference board's
PB27. A card goes in as for any machine; the ssid and psk below are made up
(the camera's own are in the flash's tag partition, where its boot
environment carries them):

```bash
qemu-system-mipsel -M ingenic-t20 -m 128M -display none \
    -global ingenic-t31.soc-variant=t20z \
    -drive file=wvod1-flash.bin,format=raw,if=none \
    -drive file=card.img,format=raw,if=sd \
    -serial null -serial stdio \
    -device ingenic-gpio-i2c,id=i2c-gpio0,sda=12,scl=13 \
    -device image-sensor,model=sc2235,bus=i2c-gpio0 \
    -device ingenic-gpio-i2c,id=i2c-gpio1,sda=79,scl=77 \
    -device cw2015,id=gauge,bus=i2c-gpio1,voltage-mv=3900 \
    -device ingenic-gpio-i2c,id=i2c-gpio2,sda=54,scl=51 \
    -rtc clock=vm \
    -device wyze-wco2-mcu,id=mcu,bus=i2c-gpio2,wake-pin=82,version=01.01.45,crc=off,rtc-start=946684800 \
    -device bcm43438,bus=msc1,netdev=w0,reg-on-pin=-1,host-wake-pin=81,ssid=<ssid>,psk=<psk> \
    -netdev user,id=w0,net=192.168.200.0/24,host=192.168.200.1
```

The console is UART1. `rtc-start` is where the camera's own clock reads at
power-on (the year 2000): the app sets the MCU's alarms by it, and an MCU on
the host's time would take them for the next midnight. The stock scripts check the MCU's version against the
`mcu.ver` in its system partition and flash the MCU through its boot loader
when they differ (a reboot loop): `version=01.01.45` is what it holds. With
the card in, the app mounts it and writes its event thumbnails. What is
modelled and how to drive it from the monitor:

| What | Pad or part | Monitor |
|---|---|---|
| button (the app's, the MCU's KEY0) | MCU PA15 | `qom-set /machine/peripheral/mcu button true`, then `false` |
| button (the shell scripts', low = pressed) | PC12 (GPIO 76) | `qom-set /machine/soc/gpio in-pc 0xffffefff` |
| PIR | MCU, analog (`pir-adc`, 12 bits) and digital | `qom-set /machine/peripheral/mcu pir-adc 3500`, `pir true` |
| battery | CW2015 | `qom-set /machine/peripheral/gauge voltage-mv 3600`, MCU `battery-alert`, `usb-power`, `charge-stat` |
| light (CdS), the app's day/night | SADC channel 0, a low reading is dark | `qom-set /machine/soc/sadc aux0 20`: at or under 26 the app turns the IR LED (PB17) on and pulses the IR cut on PC8, from 28 up it pulses PC9 and leaves the LED off |
| status LEDs | PB8 blinking, PB9 solid then off during boot | `xp /1xw 0x10010100`, bits 8 and 9 |
| Wi-Fi power, red LED, PIR power | MCU outputs | `qom-get /machine/peripheral/mcu out-wifi` (`out-red-led`, `out-pir`) |

The stock app joins its Wi-Fi network with the dongle's own supplicant
(`sup_wpa`, a key in a `wsec_pmk_t`, then the SSID), which the BCM43438 model
answers: the camera associates, the handshake runs in the model, and the
camera takes its static address. The `ssid` and `psk` of the device are the
network the camera was paired to, in the boot environment the SPL hands the
kernel (the `[DUAL]` section of the tag partition), so a run with a flash
of someone's camera needs those two, which the flash itself holds: read
them from it for your own, never publish them.

Then the camera looks for its base station at 192.168.200.1 and, without
its software, sleeps ("zlink connect timeout") and is woken by the MCU's
alarm in under a minute: a run is a series of short boots.
[wvod1-station/](wvod1-station/README.md) runs the station's own programs
beside it, in a namespace with no route out, from the two flash dumps to a
motion clip.

## Timing

Guest time follows the host clock and the CPU clock comes from the CPM,
so U-Boot and Linux delays last as long as on the boards. Code runs at
QEMU's own speed, measured against T21, T31 and T41 silicon: integer code
1.5-3x faster than the chip, FPU code 2-5x slower, code that misses the
guest TLB 7-25x slower (each refill is an exception). QEMU goes on using up
to 1024 entries that the guest's TLB replaced, so only code that goes through
more than about 8 MiB takes those refills; `-global mips-cpu.tlb-shadow=off`
has them all taken.

The `ips` plugin caps the instruction rate (it only slows QEMU down):

```bash
qemu-system-mipsel ... -plugin plugins/libips.so,ips=1030m
```

Instructions per CPU clock measured on the silicon:

| Code                     | XBurst1 (T21, T31) | XBurst2 (T41) |
|--------------------------|--------------------|---------------|
| ALU loop                 | 0.90               | 1.31          |
| qsort                    | 0.74               | 0.71          |
| unaligned copy           | 0.52-0.57          | 0.68          |
| dependent floating point | 0.27               | 0.66          |

For typical integer code, `ips` = 0.74 x the CPU clock: T31X (1392 MHz)
1030m, T41NQ (1400 MHz) 1000m, T20X or T21N (about 860 MHz) 640m.

The two cores of the T40, T41 and A1 see each other's memory accesses in
program order, as on the silicon; fencing the host for that costs those
SoCs about 10 % of their speed.

## Watchdog

Each part's TCU watchdog resets the machine as its silicon does, as a
T20X, T21N, T23N, T30X, T31X, T32LQ, T40N, T41NQ and a T33L were measured
to. It counts what TCSR selects: RTC_EN at EXCLK/512 (OPCR's ERCS left 0),
PCLK or EXTAL (the T32 and T33 have no EXTAL input), or with none selected
it stands; TSR's WDTS stops it. A T20, T21, T23, T30, T31, T40 or T41
counts on with TCER clear, which then only holds the reset back; a T32's
and T33's count stands. A T21, T23, T30, T31 or T40 resets only as its
count reaches TDR, so a TDR written below the count waits for the 16-bit
counter to wrap round to it. A T32, T33 or T41 resets at its next count
with TDR at or below it, which on a T33 a clear (TCSR bit 10) written
straight after prevents and on a T32 or T41 does not: their clear lands
at the next count. A T41's WDTS holds the count only until TDR is written:
the count then runs on from where it stood, a clear written while it was
held is dropped, and TCNT reads the held count until TSCR; without a TDR
write it stays held, and such a clear lands as TSCR lets the clock run.
The vendor kernel's restart depends on that: it stops the watchdog, then
writes a clear, TDR 0x100 and TCER without letting WDTS go, and a T41NQ is
reset 0x100 counts after the last feed. The T32's and T33's TCNT takes no
write: their vendor kernels feed them through TCSR bit 10.

The TCU's channels count RTC_EN at the same EXCLK/512. RSR (CPM 0x08)
reads 0x1 after power-on; a watchdog reset adds 0x2 and keeps the rest,
and both stay until software writes them clear, as a T20X, T31X and T40N
read it.

A reset is QEMU's watchdog action: `-action watchdog=none`, `debug` or
`pause` keeps the machine running instead and logs the bite, for a guest
whose feeding falls behind where QEMU runs its code slower than the chip.

## Cache coherency checker

The XBurst L1 caches are write-back and do not snoop DMA, so a missing
cache flush or invalidate works in QEMU and fails on a board. The
`coherency` plugin follows every L1 line and reports where the guest
relies on coherence the silicon lacks:

```bash
qemu-system-mipsel ... -plugin plugins/libcoherency.so,ram=128M,l1=32K \
    -d plugin -D coherency.log
```

`ram` is the guest RAM size, `l1` the size of each L1: 16K on the T21 and
T23, 32K on the others. A report marked `latent` concerns a line that an
LRU model of the cache had already evicted, so the board most likely got
away with it. The report kinds are described at the top of
`contrib/plugins/coherency.c`. Boots take about 2.5x longer.

## L2 cache and the AI engine's SRAM (T40, T41, A1)

The T40, T41 and A1 share one on-chip SRAM between the L2 cache and the
AI engine: CCU MSCR bits 12:10 give the L2 its share (1 = 128 KiB, 2 =
256 KiB, 3 = 512 KiB, 4 = 1 MiB) and the NNA's ORAM is the rest, from
0x12600000 plus that share. Each MSCR write moves the ORAM window and
every core's Config2 (the L2 geometry Linux and U-Boot read), as on a
T40XP, T41NQ and A1N, whose bootroms leave MSCR at 0x00000c00, 0x02000800
and 0x02000c10. The SRAM is 1 MiB on the T40 and A1, and 512 KiB on the
T41, which shows it twice in its window. The NNDMA addresses it by offset,
the L2's share included: AI code built for a 128 KiB L2 that writes there
on a T40 left at 512 KiB corrupts the cache on silicon, and the model logs
a guest error.

The engine's QSUM command hands back its 8 output pixels in the order
registers 0x48 and 0x49 give: nibble k names the pixel that place k takes,
0x3210 and 0x7654 from reset. Venus 0.1.2.5 writes 0x5410 and 0x7632 for a
layer with 8-bit outputs and no table. Checked against silicon with that
order and the reset one: a ReLU6 YOLOv5n gives a T41NQ's three heads byte
for byte, Ingenic's personvehiclepetDet finds the T41NQ's objects and the
T40's yolov5s gives a T40XP's outputs. Not checked on a part: any other
order, bit 3 of a nibble, and whether the order also holds for the sums
NNDRD 0x00 to 0x0f read. `ingenic-nna-test` reads marker pixels back in
both orders.

## A1 media blocks

The A1's AIP at 0x13090000 is the T41's (`ingenic-aip`): the same T, F
and P units at +0x000, +0x200 and +0x300 with the registers of the SDK's
`aip-driver`, interrupts 40, 39 and 38 of the INTC (IRQ_AIP0 to
IRQ_AIP2), and the SDK's `sample_aip` runs on it. With the `a1` property
it reads as an A1N does: each unit's TIMEOUT (+0x0c) resets to 0xffffffff,
T's +0x10 to 0x00020002, T's CFG does not keep bit 10, a T step with no job
loaded leaves CTRL 0x9 and IQR 0x8, and F's TIMEOUT counts down 0xd4 cycles
over a job (only the 2x2 NV12 case is measured). Its IPU at 0x13080000
is not the T-series' `ingenic-ipu`; see below.

Its JPEG engine at 0x13200000 is a HELIX, the T23's (`ingenic-a1-helix`; JPGC
+0x20 reads 0, +0x60 0x00110800, GLBC keeps all 32 bits, the EFE's +0x0c and
+0x18 to +0x30 read 0x13200000; the SCH words and JPGC +0x04 to +0x1c hold
junk on an A1N at power-on and read 0 here): the
vendor kernel's `soc_vpu` helix driver (scheduler at 0x84, units SCH,
VDMA, EFE, SDE, JPGC at their T-series offsets), interrupt 33 of the INTC,
reset through CPM SRBC0 bit 22 (the stop request, bit 21, is acknowledged
at once in bit 20). libimp's `IMP_VENC` JPEG channels run on it.

## The A1's IPU

The A1's 2D engine at 0x13080000 (INTC source 46) is the one the vendor
`ipu.ko` and libimp's TDE drive, and it is not the T-series IPU. The
driver hands it a chain of descriptors in RAM at +0x14 and starts it with
+0x10; a descriptor is a header (the TDE operation, the length, the next
descriptor or 0xffffffff, two scaler tables) and register writes in
(count << 16 | register) groups that fill the BK, FG, MK and OT surface
registers from 0x1040, and a write of 1 to 0x1010 runs the job. The chain's
end sets STATUS bit 0 and raises the interrupt; +0x24 and +0x1018 clear
the status bits, and a job the model does not run sets bit 2 of +0x1014.
A job takes the longer of 1.67 ns a pixel out and 1.11 ns a pixel in, of
virtual time. Surfaces are in bytes of stride; a negative FG stride goes up
from the address given, the last row's (libimp's overturn), OT bit 28 turns
each row round (mirror), OT bit 26 copies the bytes as they are, a constant
FG (bit 25, the colour in INFO3) fills, and the CLIP box keeps what it holds
or all but that. +0x5c counts the descriptors a chain has done. A chain that
loops never ends, as on the part, until +0x40; a job with a size over 4096
fails. libimp's copy, fill, resize, mirror, overturn and NV12 to ARGB jobs
give the CRCs measured on an A1N, and so does its blend (source over).

Scaling and conversion work on 8-bit A, R, G, B pixels (the chroma of the
NV12 types repeated over each block): the packed types 0 to 7 (RGB888,
RGB565, RGB555, RGB444, ARGB8888, ARGB8565, ARGB1555, ARGB4444) in the
channel orders 0 (ARGB), 5 (ABGR), 8 (RGBA) and 13 (BGRA), and NV12, NV21,
NV16 and NV61. The scaler is two passes of the 513-phase, eight-tap
tables libimp builds with a Lanczos curve (14-bit signed taps summing to
2048), first vertical with the descriptor's first table, then horizontal with
its second, each rounded to 8 bits. Output n lies at step * n, with no half
pixel, the step being (source << 14) / destination; the phases above 256 are
those below turned round. The alpha of a conversion is FG's by INFO2 bits 9:8
(0 none, 1 the pixel's, 0 for a type that has none). The colour conversion is
the 3 x 3 matrix at +0x10d4 (14-bit, 10 fraction bits) on the three
channels, libimp's default BT.709 full range included.

The blend (OSD at +0x1108: the command and the two factor modes of the
TDE's blend options) takes FG over BK per channel with the factors of
the command (Porter-Duff on premultiplied colours: source over is FG + BK *
(1 - FG's alpha), in 256ths with 255 for all, measured) or the two modes, the
alpha a surface's pixel alpha or, with INFO2 bits 9:8 of 2, the global alpha
in INFO2 bits 7:0. Writing 1 to +0x1020, which every descriptor does first,
puts the job registers back to their reset values: a clip box or a
conversion does not outlive its job.

The registers read what an A1N reads: the version 0x20210708 at +0x0 and
+0x1000, +0x80 0x00140120, +0x2c (the status mask) 3 at reset, and 640 by
480 (0x028001e0) in each surface's SIZE, with the kept bits measured on it
(+0x1050 0xc2ffffff, +0x10c8 0x80000001, +0x10d0 0xffff0003, +0x10d4
0x3fff3fff, +0x1108 0x80000fff, +0x1110 0x01011111, +0x1114 0x001fffff).
+0x40 puts the register file back to its reset values too and clears the
interrupt mask at +0x101c, but keeps +0x14 and +0x2c (measured on an A1N);
+0x1024 clears nothing. While CPM CLKGR0 bit 29 (gate_ipu, set at power-on)
is set every register reads 0 and takes no write, as an A1N's does under
U-Boot (measured). The status mask resets to 3, so a driver unmasks the interrupt
(vendor `ipu.ko` writes 0). IPUMCDR (CPM 0xbc) reads 0 at reset and stores
what the kernel's clock driver writes.

## Writes the T-series MAC misses

The DWC MAC of the T10 to T41 (0x134b0000) moves a write to its
configuration register (+0x0) into its transmit and receive clocks. The
databook asks for four of those clocks between two writes to one register,
160 ns at 100 Mbit/s and 1.6 us at 10. Ingenic's 4.4 driver changes the
register 14 times in a row when the interface comes up. On a T41LQ 43 of
500 such starts left the interface dead although every register read right.
The registers of 56 dead starts, those and others:

| dead starts | the MAC without | seen as |
|---|---|---|
| 43 of 56 | TE and RE | DMA status 0x00260404 for good, the first frame's descriptor still owned |
| 13 of 56 | RE | frames go out, the receive cursor stays at the ring's base |

Writing the value the register already read brought 11 of 11 back, and a
driver that writes it once had 0 dead of 200. A T40XP and a T31X had none
in 100. RE was missing in all 56, so once a write is missed the rest of the
run is missed too. The four clocks are no sharp limit: each start begins at
10 Mbit/s with writes closer than 1.6 us, and nine in ten work.

A guest's writes come 0.3 to 1 us apart. Four clocks as a rule would never
bite at 100 Mbit/s and would kill every start at 10, so by default no write
is missed. `-global ingenic-gmac.mac-sync-ns=5000` turns it on for writes
that close, with a chance of `mac-sync-loss` in 1000 (default 1000) for
each write to begin a loss, drawn from `mac-sync-seed`. That the frame
filter (+0x4) behaves alike is assumed; no other register does it here.
A MAC that missed only the speed bit would stay at 10 Mbit/s on a 100 Mbit/s
link; on the board that may be some of the 13, while here frames still pass.

## The Ethernet PHY as a chip of its own

The GMAC model carries the PHY on its MDIO bus (address 0). Its state is a
chip's: by default a SoC reset restores it, a pad of the SoC can hold it in
reset, and it can be the one that gives the MAC its clock. Nothing here
changes a guest that boots, reboots and brings its link up again today; each
switch below is for testing a driver against a board wired otherwise.

| property (`-global ingenic-gmac.`) | default | meaning |
|---|---|---|
| `phy` | on | a PHY answers at MDIO address 0; off: no PHY, reads give all ones and SWR never finishes |
| `phy-id` | `0x00000128` | registers 2 and 3; `0x001cc816` selects the RTL8201F model below |
| `phy-keep` | off | the PHY keeps its registers across a SoC reset (a board with no reset line from the SoC); off: a SoC reset restores them |
| `phy-reset-pad` | none | the SoC's GPIO pad (port * 32 + bit, PB28 is 60) that drives the PHY's reset line; T31 and T40 family SoCs only; an error if it names no pad; the pad must serve nothing else |
| `phy-reset-level` | 0 | the level on that pad that holds the PHY in reset (0: active low). Going to it resets the PHY; while held the PHY answers MDIO with all ones and ignores writes |
| `phy-clock` | off | the PHY gives the MAC's clock: a software reset (DMA bus mode SWR) written while the PHY is powered down (BMCR bit 11) or held in reset resets the MAC and leaves SWR set until the PHY is back; off: it completes at once |

A PHY in power-down (BMCR bit 11) or held in reset drops the link (BMSR bit
2) and the MAC receives nothing, as on both bench boards.

Measured on the bench (12-27, thingino images, no flash written):

| | T31X, Vanhua Z55I | T41LQ, Vanhua T55A |
|---|---|---|
| PHY ID at address 0 | `0x00000128` (not identified) | `0x2000a140`, a DP83825I |
| BMCR bit 11 set, then SWR | stays set, `0x00020101`; clears at once with the PHY up | clears at once, `0x00020100` |
| so the PHY gives the MAC's clock | yes: `phy-clock=on` | no |
| BMCR at ifdown (Linux 3.10 / 7.4) | `0x0000`, no power-down | stays `0x3100`, no power-down |
| PHY registers after `reboot -f`, read at U-Boot's prompt | defaults (BMCR `0x1000`, ANAR `0x11e1`; had been `0x1800`, `0x1da1`) | defaults (BMCR `0x3100`, ANAR `0x01e1`; had been `0x3900`, `0x0da1`) |
| also after U-Boot's `reset` | defaults | not run |
| a reset GPIO in the kernel | none (`CONFIG_JZGPIO_PHY_RESET` unset in thingino's 3.10) | none (no reset-gpios in the devicetree) |

So on both boards a restart brings the PHY back to its defaults, which is
the default here. It is not known whether the PHY's reset line is the SoC's
reset or U-Boot pulses a pad: the ISVP devicetree of the lab's U-Boot tree
names PB28 (active low) for the T31, and PB28 is a GPIO output driven high on
the Z55I, but pulling it low from Linux for a few milliseconds did not change a
PHY register there, so it is not shown to be the PHY's reset on that board.
In thingino's profiles the T41 Ethernet boards' devicetrees (4.4) carry the
`ingenic,rst-gpio` line commented out, with the MAC giving the PHY a 50 MHz
clock; only the `qemu_*` test profiles name a reset pad (PB26 on the T32 and
T33, PC7 on the T40). The T31 3.10 builds have no reset pad either. A PHY that
survives a restart, or a driver that leaves it powered down, is
not on the bench: `phy-keep` and `phy-clock` model them for the driver
tests. A board a driver powers the PHY down on, where the PHY gives the
clock and keeps its state, would lose its link after a reboot that way (SWR
left set while the PHY is down); none of the thingino profiles measured does.

### PHY IDs

| ID | chip | model |
|---|---|---|
| `0x001cc816` | Realtek RTL8201F/FL/FN (also the T21's own PHY and the EZVIZ CS-MY3's) | paged, below |
| `0x2000a140` | TI DP83825I (a T41LQ, measured) | its registers store what is written; none of its own |
| `0x00000128` | what the Z55I's PHY reads; the model's default | stores what is written |
| `0x02430c54` | IC Plus IP101A/G (the ISVP boards' PHY, by the ID Linux's driver lists) | stores what is written |

SR8201F and other Realtek-compatible parts: no public datasheet with an ID
was found, so none is listed.

### RTL8201F

Selected by `phy-id=0x001cc816`, from the public datasheet rev 1.4. Register
31 selects a page (bits 7:0); registers 16 to 31 are per page, 0 to 15 are
common. Page 0 and the pages the datasheet gives have their reset values; the
other pages store what is written and read 0 at first (the EZVIZ's kernel
writes page 1 register 17, "MDI amplitude").

| page, register | content | reset |
|---|---|---|
| 0:0 BMCR | a write of bit 15 resets it, the page 4 and 7 registers below too | `0x3100` |
| 0:1 BMSR, 0:2, 0:3, 0:5, 0:6 | read only | ID `0x001c`, `0xc816` |
| 0:4 ANAR | bits 15, 13, 11, 10 and 8 to 5 are writable, 4:0 read 00001 | `0x01e1` |
| 0:24 PSMR | power saving, stored | `0x8000` |
| 0:28 | fibre mode, auto MDIX, stored | `0x0006` |
| 0:30 | interrupt flags: link change (bit 11) is set when the link changes, read clears | 0 |
| 4:16 | EEE capability enable, stored | `0x3300` |
| 7:16 RMSR | RMII mode setting (bit 3 RMII, 12 clock direction, offsets), stored | `0x0ff2` |
| 7:17 | customised LEDs, stored | 0 |
| 7:18 | EEE LEDs, stored | 0 |
| 7:19 | interrupt masks, WoL enable (bit 10), LED select, stored | `0x0030` |
| 7:20, 7:24 | MII TX isolate, spread spectrum, stored | 0 |

Registers are storage only: the LEDs, the interrupt pin, WoL and the RMII
timing do nothing. The Wake-on-LAN register map is in a separate Realtek
application note, so none of it is modelled. The T21's own PHY keeps its
vendor register 0x18 power bit on page 0.

## The A1 as a network and SMP guest

The A1's XGMAC (0x130b0000, dwxgmac2) takes a received frame only while
the driver has the receive DMA running (RXST at 0x3108 and the MAC's RE at
0x0004, as `dwxgmac2_dma_start_rx()` sets them). stmmac stops it, frees the
ring and allocates a new one whenever it resets the adapter; a frame
written into the old ring lands in memory the guest has reused.

The transmit DMA is gated the same way (TXST at 0x3104) and restarts at the
head of the ring whenever the driver writes the ring's address (0x3114).
The model used to keep its position across that. U-Boot leaves the position
in its own ring, so Linux's first frames were read from there and never
sent: the queue timed out ("NETDEV WATCHDOG", "Reset adapter") every 12 s,
and each reset freed the ring and allocated another. The next kick of the
tail pointer then read the freed ring as descriptors: a kernel pointer in
its last word has bit 31 set, which counted as an owned descriptor, and
clearing OWN wrote the pointer back without bit 31. That is the oops seen
in about one stock NVR boot in eight, always right after "Reset adapter" (a
task's stack pointer 0x8aff2000 read as 0x0aff2000, a page-table page's
address, an rb-tree node), with `-accel tcg,thread=single` as well as
multi-threaded.

With the fix, 48 stock-image and 48 stress-image boots (a fork/thread/COW
loop) of 900 s each, half of them single-threaded and half multi-threaded,
on two aarch64 hosts with user networking, ended with no oops and no "Reset
adapter". The control with the old model (12 single-threaded stress boots
on one host, no networking) ended in 2 oopses and 10 watchdog reboots, with
1 to 60 "Reset adapter" lines each.

With `-accel tcg,thread=single` the stress image's app dies of its own
watchdog ("hand ... purpose_id=0x9000 Is Dead", `dog_reboot`) about 12
minutes after power-on, in 24 of 24 boots, and the stock image in 1 of 24.
The multi-threaded default had none in 24 stress and 24 stock boots. The
cause is not found; the VC8000D is the same in both modes.

In the same runs a `usb-mouse` on the first USB bus was not enumerated by
the guest after U-Boot had used the port, so no pointer reaches the GUI;
the cause is not found.

## Sample firmwares

The Thingino project publishes firmware images for each supported camera
model: <https://github.com/themactep/thingino-firmware>

## SigmaStar Infinity6C

`qemu-system-aarch64` has the SigmaStar Infinity6C machines, one per part:

| Machine | Part | DRAM (in the package) | Package |
|---|---|---|---|
| `ssc377` | SSC377 | 64 MiB | QFN88 |
| `ssc377d` | SSC377D | 128 MiB | QFN88 |
| `ssc377de` | SSC377DE | 128 MiB | QFN128 |
| `ssc377qe` | SSC377QE | 256 MiB | QFN128 |
| `ssc378de` | SSC378DE | 128 MiB | QFN128 |
| `ssc378qe` | SSC378QE | 256 MiB | QFN128 |

Each is one Cortex-A35 (r1p0) that runs AArch32 only, as the part does,
with no crypto extension and CRC32 present. Around it: a GICv3 behind
SigmaStar's own interrupt controller, the RIU register window at
0x1f000000, the PM timers and watchdog, three UARTs (UART0, the first
`-serial`, is the console), the FSP with its flash (`-drive if=mtd`: a
SPI NOR, or a SPI NAND when the image starts with a NAND SNI), the BDMA,
the EMAC and its PHY (the first `-nic`), the SD host (`-drive if=sd`),
the USB host, the RTC, the crypto engine (its RSA only in a build with
GMP), three I2C masters, the MIU MMU, the command queues, the video input
(VIF, ISP, scaler) fed by the image sensor model, the H.264, H.265 and
JPEG encoders, and the audio codec's capture DMA. The IPU computes the
networks that the vendor's compilers S1.0.1 and S1.0.9 made
([The neural networks](#the-neural-networks)). `-m` takes a power of two
from 1 to 256 MiB in place of the part's own size. The map and the state
of each block are in
[devices/sigmastar/](devices/sigmastar/index.md); the header of
`hw/arm/sigmastar-i6c.c` has the map with the RIU banks.

### Booting a Thingino image

From a flash image, through the whole boot chain:

```sh
cp camera-flash.bin flash.bin       # a copy: QEMU writes to it
qemu-system-aarch64 -M ssc377d -nographic \
    -drive if=mtd,format=raw,file=flash.bin \
    -nic user,hostfwd=tcp:127.0.0.1:8080-:80
```

With a flash drive and neither `-kernel` nor `-bios`, the machine does
what the boot ROM does: it reads the boot straps (SPI NOR), copies the
IPL from the flash into the IMI SRAM and starts it in Monitor mode. The
IPL, IPL_CUST and U-Boot then run from the image as on the part, so the
image has to hold them where a camera's flash does. Only a SPI NOR boots
this way: with a SPI NAND the machine says that booting from it is not
modelled, and the NAND serves a kernel started with `-kernel`. `-bios`
loads a raw image into the IMI and starts it the same way; it does not go
with `-kernel`.

With `-kernel`, the kernel starts directly, in Secure SVC as the vendor
boot chain leaves it, after the Secure set-up the IPL would make; the
flash image then needs only the partitions the kernel mounts. A vendor
kernel takes its built-in command line and device tree (QEMU passes
ATAGs: no `-append` or `-dtb`). Thingino's `uImage` holds an XZ stream
under the `lzma` type, which QEMU's uImage loader does not unpack, so
wrap the kernel again uncompressed, with the same load address and
entry:

```sh
dumpimage -l uImage                  # Load Address and Entry Point
tail -c +65 uImage | xz -dq > Image
mkimage -A arm -O linux -T kernel -C none -a <load> -e <entry> \
    -n thingino -d Image uImage.raw
qemu-system-aarch64 -M ssc377d -nographic -kernel uImage.raw \
    -drive if=mtd,format=raw,file=flash.bin -nic user
```

A kernel of the mainline port boots with its device tree:
`-kernel zImage -dtb sstar-infinity6c-ssc377d.dtb`.

More of the board: `-drive if=sd,format=raw,file=sd.img` puts a card in
the SD slot; `-device image-sensor,model=gc4653,bus=i2c1` puts a sensor on
the second I2C master, for the video input to run (another `model=` for
another camera), and with `info=on` the picture names the part, the mode
and the exposure it was taken at (see
[Text over the picture](#text-over-the-picture));
`-global sstar-bach.mic=tone:1000` gives the microphone a test tone, as
for the Ingenic codec (see [Audio](#audio)).

The sensors of the Infinity6C cameras Thingino runs, by the camera's
module, each with its board's machine; the frame rate follows the frame
length the SigmaStar driver writes, at its line rate:

| Camera | Machine | `model=` | Mode the driver runs |
|---|---|---|---|
| Uvision MCF46D | `ssc377d` | `gc4653` | 2560x1440, 2 lanes |
| Uvision MCL12D2 | `ssc377d` | `imx335` | 2592x1944, 2 lanes, 123750 lines/s |
| Uvision MCA85 | `ssc378de` | `gc8613a` (the GC8613 driver) | 3840x2160, 4 lanes, 67500 lines/s |
| Uvision N803 | `ssc378qe` | `imx415` | 3840x2160, 4 lanes, 67500 lines/s |
| TP-Link Tapo C120 | `ssc377` | `sc438hai` | 2688x1520, 2 lanes, 48000 lines/s |

The gc8613a's SigmaStar mode (0x0114 = 0x03 at a line length of 800) is
looked up for the Infinity6C alone, so the Ingenic drivers' 4-lane mode,
which writes the same 0x0114, keeps its own rate.

No overlay is drawn. A guest sets up its on-screen regions (raptor's
timestamp, say) without an error, and the pictures come without them. The
privacy cover is not drawn either: with it turned on, the guest reports
privacy as on and the vendor module lists the cover region as attached,
and both streams still show the whole picture. So a test of either has to
look at a camera's picture, not at this machine's or at what the guest
says.

The guest's clock runs 0.4% fast (1.00405 measured over 100 s). QEMU's
generic timer counts whole nanoseconds, so a tick of the 6 MHz counter is
166 ns and not 166.67 (`gt_cntfrq_period_ns()` in `target/arm/cpu.c`). A
stream of 25 frames a second measures 24.90 by the guest's own timestamps.

The scaler writes no picture over 8192 pixels a side; its interrupts come
all the same. An encoder channel cascaded from another codes the picture
that one was given, as its command names it, and gets none if there is
none. A saved machine goes on where it was: the encoders finish the
picture in progress before the save, the video input, the command queues
and the audio capture run on after the load, and every H.264 or H.265
channel starts again with an IDR picture. A saved state that would take a
device outside its buffers is refused.

A stop (`stop`, a save, leaving QEMU) waits for the picture in progress
too, and the monitor answers after that. It is short at a camera's sizes,
but a picture too big for its buffer is coded again, up to four times, at
a coarser quantizer. Noise all over, as H.264 into a buffer of 100 bytes,
held a stop for 2 to 3 s at 3840x2160 and for about 20 s at 8192x8192.
H.265 took a third of that on one host core (two threads), and less on more.

### The neural networks

The IPU reads a network from the command stream the vendor's driver
points it at, and computes it on the host's CPU, beside the machine.
Known are the operators a detector has: 3x3 and 1x1 convolutions,
depthwise 3x3, the addition of a second input, max pool, resize to twice
the size, concatenation and transpose, on an NV12 picture.

Five detectors gave a camera's output bytes, on four pictures each,
3,591,000 values. Three share one command stream of 87 layers and have
other weights, 3,118,500 values. The fourth, 157,500 values, has depthwise
convolutions and uses the engine's scratch memory. These are of the vendor's
compiler S1.0.1; the fifth, 315,000 values, is of S1.0.9, which adds in
three steps. One of the first three also ran on one picture with two
records of its page table exchanged, 259,875 values: this shows that a
record is taken at its command in the stream, and not when a page is first
needed. No other network, no other version of the compiler and no other
vendor's camera was compared.

These outputs leave open how the last step of an addition rounds a half, as
none comes up; whether the hardware looks at the number in a record's
command, as they always were in order; and what ten other bits of that
command say. The model refuses numbers out of order, and ignores the bits.

A job that can not be computed, one of a third compiler version among
them, ends like any other, with its done interrupt, and leaves its
outputs as they were: a guest then reads whatever the memory held.
`-d unimp` says so, once a network, with the reason, and
`-trace 'sstar_ipu_*'` shows every job and the time it took. A stream
that takes too long to read, or asks for too much memory or arithmetic,
is refused too: the longest that passes takes a second or so. So is one in
which a layer reads what no layer before it wrote, or not all of a tensor,
and one with a packet that no known stream has, or with another value in a
field that is the same in all of them, or that follows from others. A few
such rules are not checked, and fields that vary there and are not
understood are ignored; the head of `hw/misc/sstar-ipu-net.c` lists both.
So a network altered by hand, which no compiler wrote, can run and give
wrong values.

A camera computes a layer tile by tile, the model computes it whole. So it
checks that the tiles say the same as the whole: each has the input, the
padding and the place in the engine's memory that belong to it. About half
of the known layers write over some of their own input. The model reads all
of the input first, which is the same as long as no tile needs what an
earlier one of its layer wrote. A network in which one does is refused, and
so is one with a copy that reads what its layer wrote; no known network has
either.

A job takes 43 ms of the guest's time; cameras took 23 to 44 ms, by model
and unit. It takes longer if the host does: about 65 ms a picture for a
detector of either on one performance core of an i9-14900K. The driver gives
up after 3 s. `-global sstar-ipu.delay-us=N` sets the 43 ms. When a guest
sees the end of a job depends on the host's load, so with `-icount` two runs
may differ there, and record/replay may not follow a guest that uses the
IPU. With `-icount shift=N,sleep=off` the virtual clock does not wait for the
host, so the driver's 3 s are over before the network is computed, every
time.

### Its qtests

`tests/qtest/sigmastar-i6c-*-test.c` check the machine's registers and
engines with no firmware. `run-qtests.sh` runs them with the Ingenic ones
(see [Building and testing](#building-and-testing)). In a build with
libavcodec (`--enable-ingenic-vdec-avcodec`) the encoder's test also
decodes its H.264 and H.265 pictures and compares them with their sources.
One alone:

```sh
QTEST_QEMU_BINARY=build/qemu-system-aarch64 \
    build/tests/qtest/sigmastar-i6c-regs-test --tap -k
```
