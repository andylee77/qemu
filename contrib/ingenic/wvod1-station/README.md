# WVOD1 and its base station, from two flash dumps to an mp4

This guide runs a Wyze Cam Outdoor v1 (WVOD1, a T20Z) in QEMU next to the
programs of its own base station, which run under `qemu-user`, on one
Linux machine with no route to anything else. A motion event on the
camera ends as a 1920x1080 H.264 and A-law clip that the station writes
to its storage, as it does with the real pair. It shows that the model
of the camera (its MCU, Wi-Fi chip, fuel gauge, light sensor, sensor and
SD card; see "Wyze Cam Outdoor v1" in [../README.md](../README.md)) is
complete enough for the vendor's firmware to run its whole job, not
only to boot.

One script does it all, `wvod1-station.py`, with five steps: `prepare`,
`station`, `camera`, `trigger` and `cleanup`. Nothing of the vendor's is in
this tree: you bring the two flash dumps, and everything made from them
stays in one directory of yours.

## What you need

From your own devices:

- **The camera's flash**: a full 16 MiB dump of its SPI NOR (a GD25Q128),
  read with a programmer. The script uses everything but the last 512 KiB,
  the `config` partition (0xF80000 to the end), which is never read: the
  copy has it erased, so the camera starts as if new. The part with the
  boot environment (the `tag` partition, 0x40000, 64 KiB) holds the
  camera's Wi-Fi network, addresses, MAC and licence string; the copy's are
  overwritten with made-up ones (see Safety). The stock firmware of the
  dump this was written with reports version 4.17.4.450.
- **The base station's flash**: a full 16 MiB dump of its SPI NOR. The script
  takes two SquashFS parts out of it and nothing else:

  | Part | Offset | Holds |
  |---|---|---|
  | `rootfs` | 0x190000 | the station's Linux root file system |
  | `app` | 0x9E0000 | its programs (`/sbin` and `/lib` of the app) |

  (The dump's partitions, from the boot environment's `mtdparts`: u-boot,
  u-boot-env, uImage, rootfs, driver, app, backupd, backupa, config, para,
  flag, ART. The two `jffs2` partitions `config` and `para`, at 0xF00000
  and up, hold the owner's pairing and Wi-Fi settings and are never
  read. `backupa` is a second copy of `app`.) The app must be version
  4.16.0.155; the script reads `app.ver` and refuses any other.

  To look at the parts yourself:
  `dd if=station.bin of=rootfs.sqsh bs=64k skip=25 count=99` (0x190000 is
  64 KiB block 25) and `unsquashfs -d rootfs rootfs.sqsh`; the `app` part is
  at block 158. `dd` ignores the end of a SquashFS, `unsquashfs` does not
  mind.

You do not need a bootrom: the flash image boots as the chip's SPL loads it
(`-global ingenic-t31.soc-variant=t20z` selects the part), without `-bios`.

On the machine:

- Linux on x86-64 (the only host tried) with root, network namespaces, tun/tap and
  `binfmt_misc` (a plain VM or a machine; most containers lack some of it).
  About 1.5 GB of disk and 1 GB of RAM beyond QEMU's.
- Packages (Debian and Ubuntu names):

  ```bash
  sudo apt-get install -y qemu-user-static iproute2 squashfs-tools dosfstools \
      python3 ffmpeg
  ```

  `qemu-user-static` provides `qemu-mips-static`, which runs the station's
  big endian MIPS programs; the script registers the `binfmt_misc` entry
  itself if the package has not (and removes it again on `cleanup`).
  `ffmpeg` is only for looking at the result.
- A `qemu-system-mipsel` of this tree, built as in "Building and testing" of
  [../README.md](../README.md) (the `mipsel-softmmu` target is enough), or a
  release binary.

## Steps

Every command runs as root, from this directory. `WVOD1_DIR` is where
everything is made; `QEMU` is your `qemu-system-mipsel`:

```bash
export WVOD1_DIR=$HOME/wvod1       # needs about 1.5 GB
export QEMU=/path/to/qemu-system-mipsel
S="sudo -E python3 wvod1-station.py"
```

1. **Prepare** (about a minute):

   ```bash
   $S prepare --camera-dump camera.bin --station-dump station.bin
   ```

   Expect `camera: flash copy`, `station: rootfs and app parts` and
   `prepared in ...`. It makes, in `$WVOD1_DIR`: `camera.bin`, the camera's
   flash copy; `fs/`, the station's root file system with its programs in
   `/usr/nova`, a made-up identity, stand-ins for the hardware tools it
   calls and the patched `iCamera_station`; `sd.img`, a 64 MiB FAT card for
   the camera. It stops with a message if a dump is not what it expects.

2. **Station** (about a minute):

   ```bash
   $S station
   ```

   It creates the network namespace `wvod1` (no route out: see Safety),
   starts the station's programs in it and waits for their UDP ports.
   Expect `station up in namespace wvod1` and a list that holds UDP 9998
   (ZLink, the camera link) and 10000.

3. **Camera**:

   ```bash
   $S camera --qemu $QEMU --seconds 1800
   ```

   QEMU starts in the same namespace, its Wi-Fi chip on the station's
   segment, and stops by itself after the seconds given. The console
   (UART1) is `$WVOD1_DIR/log/camera.u1`. Within a minute it shows the
   camera joining (`zlink end connect station success`); this very first
   boot may already record a clip, as a cold start does, and `fs/tmp/` of
   the station then gets the clip and a picture.

4. **Trigger** a motion event:

   ```bash
   $S trigger pir
   ```

   It waits until the camera is connected, then raises the PIR input of the
   camera's MCU every ten seconds (the level the app reads stays up) until
   a new finished clip appears on the station, up to ten minutes (`--clip-timeout`).
   Expect `clip: .../fs/tmp/WVODB1TESTCAM0001/<number>.mp4`, usually after
   one to five minutes: the app ignores its sensor for a few minutes after
   each boot, and the camera sleeps between its short boots. `trigger
   button` sends the button press the same way; `trigger dark` and `trigger
   light` change what the light sensor reads (the camera then switches its
   infra-red LED and cut filter; look in the console).

5. **Look at the clip**:

   ```bash
   for f in "$WVOD1_DIR"/fs/tmp/WVODB1TESTCAM0001/*.mp4; do
       ffprobe -v error -count_frames -show_entries \
           stream=codec_name,width,height,nb_read_frames \
           -of default=nw=1 "$f"
   done
   ```

   Expect, for each clip, `pcm_alaw` (audio), `h264`, 1920 and 1080 and
   150 to 250 frames. The one the trigger asked for is there, and often the
   one the first boot made. A clip that `ffprobe` calls "moov atom not
   found" was cut short when the camera went to sleep (see Limits), and
   `trigger` does not count it. The picture is the
   model's synthetic one.

6. **Clean up**:

   ```bash
   $S cleanup
   ```

   It stops the processes this tool started (found by the PIDs it
   recorded, never by name), deletes the namespace with its taps and
   removes the `binfmt_misc` entry if it added one, then says what is left.
   Your files stay; `rm -r "$WVOD1_DIR"` removes the copies made from your
   dumps. `$S status` shows at any time what runs, the camera's last console
   lines and the clips.

## What is patched in the station's program

The station's `iCamera_station`, version 4.16.0.155 only. Its start-up
for the Ethernet case does several calls to the vendor's cloud (a
certificate download, device registration, the cloud client and a
peer-to-peer service) and goes on to open its camera ports only when they
succeed; with no cloud they fail, the program never signals the thread that
waits for them, and the camera link on UDP 9998 never opens. `prepare` changes
eight 4-byte instructions in the copy: seven branches that are taken when
one of those calls fails become no-ops, and one conditional branch
becomes unconditional (the "take the good path" case of the camera's
identity check). Each word is compared with the expected one before
anything is written, and the app's `app.ver` must say 4.16.0.155: with any
other version or build the script stops and writes nothing. The other
programs are unmodified. The patched program is in your copy only and
is for this isolated setup: do not use it on a real network.

## Safety

The scripts check, and this is what they enforce:

- The namespace has no route out. It has `lo`, a bridge `br-lan` (the
  station's 192.168.200.1, with the camera's tap), `ath0` and `eth0`
  (bridges with no ports, so the station's own checks see an interface)
  and a blackhole default route. `station` lists its routes, links and
  addresses after making it and `camera` before starting, and they stop
  (`station` undoing what it made) if anything else is there, a default
  route included. Names resolve through a small answerer in the namespace
  that sends every name to 198.51.100.9, an address that belongs to no
  one. The camera's QEMU runs in the same namespace.
- The config partitions of both dumps are not read: the camera's is cut
  off from the copy, the station's two `jffs2` partitions are outside the
  two ranges taken.
- All identities are made up: the camera's Wi-Fi name and passphrase, MAC,
  addresses and licence string are overwritten in the copy of the boot
  environment, the station gets a made-up product identity, and the
  camera is listed as `WVODB1TESTCAM0001` with a MAC the model makes. The
  camera's network section (`[WIFI]` and the `[DUAL]` Wi-Fi name and
  passphrase) is always overwritten; an unexpected layout stops the script.
- `cleanup` removes only what `station` and `camera` recorded.

## Troubleshooting

- `prepare` says "no squashfs at 0x...": the dump is not from this
  hardware, is not a full 16 MiB read, or is byte swapped.
- `station` fails with "exited": read `$WVOD1_DIR/log/<name>.log`. Missing
  `qemu-mips-static` or a kernel without `binfmt_misc` is the usual cause
  (a program then fails with "syntax error" in its log).
- `station` waits and ends with "did not come up": the programs started
  but not `iCamera_station`; its log says which step it stopped at.
- The camera joins but `trigger` times out: look at `camera.u1`. Each
  boot is short, and the camera sleeps (see Limits); `trigger` sends the
  event after the join line, and a send into the camera's sleep gives one
  boot to wake, so wait the full time before repeating.
- A name exists already: `--ns NAME` picks another namespace name.
- A run that was killed leaves `state.json`: run `cleanup` before the next
  `prepare` or `station`.

## Limits

- The camera is a battery camera: after each clip the stock firmware sleeps
  ("alarm record stop"), cuts its power through the MCU and the MCU's alarm
  or a motion event wakes it, a full boot of about 10 to 20 seconds. It
  does not stay awake for minutes: that takes a live-view request from the
  vendor's app, through the vendor's cloud, which is not there.
- A clip is sometimes cut short: when the camera's short awake window ends
  while the station still receives, the mp4 has no index and `ffprobe`
  cannot read it. `trigger` waits for a finished one.
- The station's cloud upload of the clip fails (no cloud), and that is
  logged and does not matter. Nothing is shown to an app.
- The station's programs run under `qemu-user`, much slower than on its
  chip; the first start takes a minute. The picture of the camera is
  synthetic.
- Tested with the app version above, one camera, on an x86-64 Linux host.
