#!/usr/bin/env python3
"""
Run a Wyze Cam Outdoor v1 (WVOD1, a T20Z) next to its base station's own
programs, with no network route to anything else, and get a motion clip.

    wvod1-station.py --dir DIR prepare --camera-dump FILE --station-dump FILE
    wvod1-station.py --dir DIR station
    wvod1-station.py --dir DIR camera --qemu qemu-system-mipsel
    wvod1-station.py --dir DIR trigger pir
    wvod1-station.py --dir DIR status
    wvod1-station.py --dir DIR cleanup

prepare   makes the camera's flash copy (its network section overwritten, its
          config partition left out) and the station's root file system out
          of the two partitions of the station's dump that hold its programs
station   creates a network namespace with no route out and starts the
          station's programs in it under qemu-user
camera    starts the camera in the same namespace
trigger   gives the camera a motion event (or a button press, or darkness)
          and waits for the clip to appear on the station
cleanup   removes the namespace, the taps and the processes this tool started

Everything runs as root. README.md has the details.

Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>

SPDX-License-Identifier: GPL-2.0-or-later
"""

import argparse
import hashlib
import json
import os
import random
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

# The camera's flash layout (its boot environment's mtdparts) and where the
# 16 MiB dump's parts are
CAM_SIZE = 16 << 20
CAM_TAG = (0x40000, 0x10000)
CAM_CONFIG = (0xF80000, 0x80000)
CAM_SYSTEM_SQUASHFS = 0xCD0000

# The station's (mtdparts of its boot environment): rootfs, app. Its config
# partitions (0xF00000 and up) are never read.
STN_SIZE = 16 << 20
STN_ROOTFS = (0x190000, 0x630000)
STN_APP = (0x9E0000, 0x180000)
STN_APP_VERSION = b"AppVer=4.16.0.155"

# The one version of the station program the patch is made for: virtual
# address, the word expected there, the word it becomes. Seven branches
# taken when a call to the vendor's cloud fails become no-ops, one
# conditional branch becomes unconditional.
ICA_PATCH = [
    (0x440EDC, 0x14400030, 0x00000000),
    (0x440EF4, 0x0440003F, 0x00000000),
    (0x440F14, 0x04400041, 0x00000000),
    (0x440F24, 0x0440002A, 0x00000000),
    (0x440F34, 0x1040003E, 0x1000003E),
    (0x441074, 0x0440003D, 0x00000000),
    (0x44108C, 0x0440002E, 0x00000000),
    (0x44109C, 0x0440003D, 0x00000000),
]
ICA_LOAD = 0x400000

# Made up: the network the camera is told it is on, and the camera's identity
SSID = "Base_0123456789abcdef01234567"
PSK = "fedcba9876543210fedcba98"
CAM_IP = "192.168.200.109"
# the camera's MAC in its flash copy; on the wire the Wi-Fi model puts QEMU's
# default NIC address, which is what the station's camera list has to hold
TAG_MAC = "02:57:56:4f:44:01"
CAM_MAC = "52:54:00:12:34:56"
CAM_SN = "WVODB1TESTCAM0001"
STN_IP = "192.168.200.1"
ETH_IP = "10.99.0.2"
TAG_VALUES = {
    "CHANNEL": "6", "DNS0": STN_IP, "IPSERVER": "0.0.0.0",
    "IPMASK": "255.255.255.0", "GATEWAY": STN_IP, "MAC": TAG_MAC,
    "IP": CAM_IP,
}
TAG_FIT = ("SSID", "PASSWD")      # cut or padded to the length they have
TAG_LICENSE = "license_info"      # replaced by hex of the same length
NS_LINKS = {"lo", "ath0", "br-lan", "eth0", "tap0"}

STATE = "state.json"


def die(msg):
    sys.exit("wvod1-station: " + msg)


def run(*cmd, check=True, **kw):
    return subprocess.run(cmd, check=check, text=True, **kw)


def out(*cmd):
    return subprocess.run(cmd, text=True, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, check=False).stdout


class Work:
    """The one directory everything lives in"""

    def __init__(self, path):
        if not path:
            die("give --dir DIR (or set WVOD1_DIR)")
        self.d = os.path.abspath(path)

    def p(self, *a):
        return os.path.join(self.d, *a)

    @property
    def fs(self):
        return self.p("fs")

    def load(self):
        try:
            with open(self.p(STATE)) as f:
                return json.load(f)
        except FileNotFoundError:
            return None

    def save(self, st):
        tmp = self.p(STATE + ".new")
        with open(tmp, "w") as f:
            json.dump(st, f, indent=1)
        os.replace(tmp, self.p(STATE))


def need_root():
    if os.geteuid() != 0:
        die("run as root (sudo): it makes a network namespace and device "
            "nodes")


def need_tools(*names):
    miss = [n for n in names if not shutil.which(n)]
    if miss:
        die("missing: %s (see Packages in README.md)" % " ".join(miss))


# ---------------------------------------------------------------- prepare

def read_part(f, off, maxlen, what):
    """One squashfs part of a dump: its superblock says how long it is"""
    f.seek(off)
    sb = f.read(96)
    if sb[:4] != b"hsqs":
        die("%s: no squashfs at 0x%X: not the dump this guide is for" %
            (what, off))
    n = struct.unpack("<Q", sb[40:48])[0]
    if n > maxlen:
        die("%s: squashfs at 0x%X is longer than its partition" % (what, off))
    f.seek(off)
    return f.read(n)


def make_camera_flash(src, dst):
    if os.path.getsize(src) != CAM_SIZE:
        die("%s is not a 16 MiB flash dump" % src)
    with open(src, "rb") as f:
        f.seek(CAM_SYSTEM_SQUASHFS)
        if f.read(4) != b"hsqs":
            die("camera dump: no system squashfs at 0x%X" %
                CAM_SYSTEM_SQUASHFS)
        # everything below the config partition; the config partition itself
        # is not read
        f.seek(0)
        d = bytearray(f.read(CAM_CONFIG[0]))
    d += b"\xff" * CAM_CONFIG[1]
    tag = bytes(d[CAM_TAG[0]:CAM_TAG[0] + CAM_TAG[1]])
    for sec in (b"[WIFI]", b"[USER]", b"[DUAL]"):
        if sec not in tag:
            die("camera dump: tag partition has no %s section" % sec.decode())
    seen = set()
    lic = hashlib.sha512(b"wvod1-station").hexdigest().encode()

    def fix(m):
        k, v = m.group(1).decode(), m.group(2)
        if k in TAG_FIT:
            new = (SSID if k == "SSID" else PSK).encode()
            new = new.ljust(len(v), b"0")[:len(v)]
        elif k == TAG_LICENSE:
            new = lic[:len(v)].ljust(len(v), b"0")
        else:
            new = TAG_VALUES[k].encode()
            if len(new) != len(v):
                die("camera dump: tag value %s has an unexpected length" % k)
        seen.add(k)
        return m.group(1) + b"=" + new + b";"

    keys = "|".join(list(TAG_VALUES) + list(TAG_FIT) + [TAG_LICENSE])
    new = re.sub(rb"\b(%s)=([^;\x00]*);" % keys.encode(), fix, tag)
    miss = set(TAG_VALUES) | {TAG_LICENSE} | set(TAG_FIT)
    if miss - seen:
        die("camera dump: tag has no " + " ".join(sorted(miss - seen)))
    d[CAM_TAG[0]:CAM_TAG[0] + CAM_TAG[1]] = new
    with open(dst, "wb") as f:
        f.write(d)


def host_ip_bundle(dest):
    """The host's ip(8) and the libraries it needs: qemu-user's own netlink
    is partial, so the station's `ip` is this one"""
    ip = shutil.which("ip")
    os.makedirs(dest, exist_ok=True)
    shutil.copy(ip, os.path.join(dest, "ip"))
    ld = None
    for line in out("ldd", ip).splitlines():
        m = re.search(r"(/\S+)", line.split("=>")[-1])
        if not m or not os.path.exists(m.group(1)):
            continue
        real = os.path.realpath(m.group(1))
        name = os.path.basename(m.group(1))
        shutil.copy(real, os.path.join(dest, name))
        if "ld-linux" in name or "ld-" in name and name.endswith(".so.2"):
            ld = name
    if not ld:
        die("could not find the loader of %s" % ip)
    return ld


def prepare_rootfs(w, rootfs_sq, app_sq):
    fs, app = w.fs, w.p("app")
    for d in (fs, app):
        if os.path.exists(d):
            shutil.rmtree(d)
    run("unsquashfs", "-n", "-d", fs, rootfs_sq, stdout=subprocess.DEVNULL)
    run("unsquashfs", "-n", "-d", app, app_sq, stdout=subprocess.DEVNULL)
    ver = os.path.join(app, "sbin", "app.ver")
    try:
        ok = STN_APP_VERSION in open(ver, "rb").read()
    except OSError:
        ok = False
    if not ok:
        die("the station's app is not %s: only that version is supported" %
            STN_APP_VERSION.decode().split("=")[1])
    nova = os.path.join(fs, "usr", "nova")
    for d in ("usr/nova", "proc", "dev", "tmp", "config", "host",
              "product_config", "etc/config/hl"):
        os.makedirs(os.path.join(fs, d), exist_ok=True)
    for d in ("sbin", "lib"):
        shutil.copytree(os.path.join(app, d), os.path.join(nova, d),
                        symlinks=True)
    shutil.rmtree(app)

    # a made-up product identity (MAC and a 184 character key) for the two
    # places the station reads it
    rnd = random.Random(1)
    key = "".join(rnd.choice("0123456789ABCDEF") for _ in range(184))
    ident = "[xiaomi]\nNETRELATED_MAC=02a1b2c3d401\nNETRELATED_IP=%s\n" % key
    for p in ("etc/config/hl/.parameters", "product_config/.product_config"):
        with open(os.path.join(fs, p), "w") as f:
            f.write(ident)
    for p in ("config/station.conf", "config/station.conf.bak"):
        with open(os.path.join(fs, p), "w") as f:
            json.dump({"CamerasMap": [{
                "DEV": {"CAM_IP": CAM_IP, "CAM_MAC": CAM_MAC},
                "SN": CAM_SN}]}, f)
    # the GPIO files it reads
    for n in (0, 1, 2, 3, 11, 12):
        g = os.path.join(fs, "sys/class/gpio/gpio%d" % n)
        os.makedirs(g, exist_ok=True)
        open(os.path.join(g, "value"), "w").write("0\n")
        open(os.path.join(g, "direction"), "w").write("in\n")
    open(os.path.join(fs, "sys/class/gpio/export"), "w").close()
    # resolv.conf is a link into /tmp in the dump: a file naming the
    # namespace's own DNS answerer
    rc = os.path.join(fs, "etc/resolv.conf")
    if os.path.lexists(rc):
        os.remove(rc)
    open(rc, "w").write("nameserver %s\n" % ETH_IP)

    # stand-ins for the hardware tools
    ld = host_ip_bundle(os.path.join(fs, "host"))
    sb = os.path.join(fs, "sbin")
    stubs = {
        "ip": '#!/bin/sh\nexec /host/%s --library-path /host /host/ip "$@"\n'
              % ld,
        "ifconfig": '#!/bin/sh\ncase "$*" in *"ath0 down"*) exit 0;; esac\n'
                    'exec /bin/busybox ifconfig "$@"\n',
        "iwpriv": "#!/bin/sh\nexit 0\n",
        "iwconfig": "#!/bin/sh\nexit 0\n",
        "wlanconfig":
            "#!/bin/sh\n"
            'echo "ADDR AID CHAN TXRATE RXRATE RSSI IDLE TXSEQ RXSEQ CAPS '
            'ACAPS ERP STATE MAXRATE(DOT11) HTCAPS ASSOCTIME IEs MODE '
            'PSMODE"\n'
            'echo "%s 1 11 72M 72M 60 0 0 0 EPs 0 0 3 0 0 00:00:10 RSN '
            'IEEE80211_MODE_11NG_HT20 0"\n' % CAM_MAC,
    }
    for n, body in stubs.items():
        p = os.path.join(sb, n)
        if os.path.lexists(p):
            os.remove(p)
        with open(p, "w") as f:
            f.write(body)
        os.chmod(p, 0o755)

    patch_station_program(os.path.join(nova, "sbin", "iCamera_station"))


def patch_station_program(path):
    with open(path, "rb") as f:
        d = bytearray(f.read())
    for va, old, new in ICA_PATCH:
        o = va - ICA_LOAD
        if d[:4] != b"\x7fELF" or o + 4 > len(d):
            die("iCamera_station is not the program this patch is for")
        cur = struct.unpack(">I", d[o:o + 4])[0]
        if cur != old:
            die("iCamera_station: 0x%X holds %08x, not %08x: not the "
                "supported version, nothing patched" % (va, cur, old))
    for va, old, new in ICA_PATCH:
        o = va - ICA_LOAD
        d[o:o + 4] = struct.pack(">I", new)
    with open(path, "wb") as f:
        f.write(d)


def cmd_prepare(a, w):
    need_root()
    need_tools("unsquashfs", "mkfs.vfat", "ip", "ldd")
    if w.load():
        die("a run is active in %s: run cleanup first" % w.d)
    os.makedirs(w.d, exist_ok=True)
    os.makedirs(w.p("log"), exist_ok=True)
    print("camera: flash copy")
    make_camera_flash(a.camera_dump, w.p("camera.bin"))
    print("station: rootfs and app parts")
    if os.path.getsize(a.station_dump) != STN_SIZE:
        die("%s is not a 16 MiB flash dump" % a.station_dump)
    with open(a.station_dump, "rb") as f:
        parts = {n: read_part(f, *r, n) for n, r in
                 (("rootfs", STN_ROOTFS), ("app", STN_APP))}
    for n, b in parts.items():
        with open(w.p(n + ".squashfs"), "wb") as f:
            f.write(b)
    prepare_rootfs(w, w.p("rootfs.squashfs"), w.p("app.squashfs"))
    for n in parts:
        os.remove(w.p(n + ".squashfs"))
    sd = w.p("sd.img")
    with open(sd, "wb") as f:
        f.truncate(64 << 20)
    run("mkfs.vfat", sd, stdout=subprocess.DEVNULL)
    print("prepared in", w.d)


# ---------------------------------------------------------------- state

def proc_start(pid):
    try:
        with open("/proc/%d/stat" % pid) as f:
            return f.read().rsplit(")", 1)[1].split()[19]
    except (OSError, IndexError):
        return None


def spawn(w, st, name, argv, **kw):
    log = open(w.p("log", name + ".log"), "ab")
    p = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=log,
                         stderr=subprocess.STDOUT, start_new_session=True,
                         **kw)
    st["pids"].append({"name": name, "pid": p.pid,
                       "start": proc_start(p.pid)})
    w.save(st)
    return p


def alive(ent):
    return proc_start(ent["pid"]) == ent["start"]


def ns_pids(ns):
    return [int(x) for x in out("ip", "netns", "pids", ns).split()
            if x.isdigit()]


def ns_exists(ns):
    return ns in out("ip", "netns", "list").split() or \
        any(line.split()[:1] == [ns] for line in
            out("ip", "netns", "list").splitlines())


def check_isolated(ns):
    """No way out of the namespace: no default route that leads anywhere,
    no link or address but the ones this tool made"""
    problems = []
    for fam in ("-4", "-6"):
        for line in out("ip", "-n", ns, fam, "route", "show",
                        "table", "all").splitlines():
            f = line.split()
            if not f or f[0] in ("local", "broadcast", "multicast"):
                continue
            if f[0] in ("blackhole", "unreachable", "prohibit"):
                continue
            if "via" in f or f[0] == "default":
                problems.append("route: " + line.strip())
    for line in out("ip", "-n", ns, "-br", "link").splitlines():
        if line.split()[0].split("@")[0] not in NS_LINKS:
            problems.append("link: " + line.strip())
    for line in out("ip", "-n", ns, "-4", "-br", "addr").splitlines():
        f = line.split()
        for ad in f[2:]:
            net = ad.split("/")[0]
            if not (net.startswith("127.") or net == STN_IP or
                    net == ETH_IP):
                problems.append("address: " + line.strip())
    if problems:
        die("namespace %s is not isolated, refusing to go on:\n  %s" %
            (ns, "\n  ".join(problems)))


# ---------------------------------------------------------------- station

def make_namespace(ns):
    ip = ["ip", "-n", ns]
    run("ip", "netns", "add", ns)
    for c in (
        ["link", "set", "lo", "up"],
        ["link", "add", "ath0", "type", "bridge"],
        ["link", "add", "br-lan", "type", "bridge"],
        ["link", "add", "eth0", "type", "bridge"],
        ["tuntap", "add", "dev", "tap0", "mode", "tap"],
        ["link", "set", "tap0", "master", "br-lan"],
        ["addr", "add", STN_IP + "/24", "dev", "br-lan"],
        ["addr", "add", STN_IP + "/32", "dev", "ath0"],
        ["addr", "add", ETH_IP + "/24", "dev", "eth0"],
        ["link", "set", "ath0", "up"], ["link", "set", "br-lan", "up"],
        ["link", "set", "eth0", "up"], ["link", "set", "tap0", "up"],
        ["route", "add", "blackhole", "default"],
    ):
        run(*ip, *c)
    # without IPv6 in the kernel there is nothing to block
    run(*ip, "-6", "route", "add", "blackhole", "default", check=False,
        stderr=subprocess.DEVNULL)


def binfmt_mips(st):
    """Big endian MIPS programs run through binfmt_misc"""
    need_tools("qemu-mips-static")
    base = "/proc/sys/fs/binfmt_misc"
    if not os.path.exists(base + "/register"):
        run("mount", "-t", "binfmt_misc", "none", base)
        st["binfmt_mounted"] = True
    for n in os.listdir(base):
        if n.startswith("qemu-mips") and not n.startswith("qemu-mipsel") \
                and not n.startswith("qemu-mipsn32"):
            return
    magic = (r"\x7fELF\x01\x02\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00"
             r"\x00\x02\x00\x08")
    # bytes 7 to 15 (ABI and its version, padding) are not compared: the
    # station's assis has ABI version 1
    mask = (r"\xff\xff\xff\xff\xff\xff\xff\x00\x00\x00\x00\x00\x00\x00"
            r"\x00\x00\xfe\xff\xff\xff")
    with open(base + "/register", "w") as f:
        f.write(":wvod1-mips:M::%s:%s:%s:F" %
                (magic, mask, shutil.which("qemu-mips-static")))
    st["binfmt"] = "wvod1-mips"


def chroot_cmd(w, ns, *argv):
    env = "LD_LIBRARY_PATH=/usr/nova/lib:/lib:/usr/lib"
    path = "PATH=/usr/nova/sbin:/sbin:/bin:/usr/sbin:/usr/bin"
    sh = ('fs="$1"; shift; mount --bind /proc "$fs/proc" && '
          'mount --bind /dev "$fs/dev" && exec env %s %s chroot "$fs" "$@"'
          % (env, path))
    return ["ip", "netns", "exec", ns, "sh", "-c", sh, "sh", w.fs, *argv]


def ports_up(ns):
    return out("ip", "netns", "exec", ns, "ss", "-lnu")


def cmd_station(a, w):
    need_root()
    need_tools("ip", "ss", "python3")
    if not os.path.isdir(w.fs):
        die("not prepared: run prepare first")
    if w.load():
        die("already started in %s: run cleanup first" % w.d)
    if ns_exists(a.ns):
        die("a network namespace named %s exists and is not from this "
            "directory's run: pick another with --ns" % a.ns)
    st = {"ns": a.ns, "pids": [], "dir": w.d}
    w.save(st)
    try:
        make_namespace(a.ns)
        check_isolated(a.ns)
        binfmt_mips(st)
        w.save(st)
        spawn(w, st, "helper",
              ["ip", "netns", "exec", a.ns, sys.executable,
               os.path.abspath(__file__), "--dir", w.d, "_helper"])
        daemon = ["/usr/nova/sbin/zrt_sta_daemon",
                  "--conf_path=/config/station.conf",
                  "--lan_ip_prefix=192.168.200"]
        spawn(w, st, "zrt_sta_daemon", chroot_cmd(w, a.ns, *daemon))
        spawn(w, st, "system_call_daemon",
              chroot_cmd(w, a.ns, "/usr/nova/sbin/system_call_daemon"))
        time.sleep(2)
        spawn(w, st, "assis", chroot_cmd(w, a.ns, "/usr/nova/sbin/assis"))
        spawn(w, st, "iCamera_station",
              chroot_cmd(w, a.ns, "/usr/nova/sbin/iCamera_station"))
        deadline = time.time() + a.timeout
        while time.time() < deadline:
            up = ports_up(a.ns)
            if ":9998" in up and ":10000" in up:
                break
            for e in st["pids"]:
                if not alive(e):
                    die("%s exited, see %s" %
                        (e["name"], w.p("log", e["name"] + ".log")))
            time.sleep(3)
        else:
            die("station: UDP 9998 and 10000 did not come up in %d s, see "
                "%s" % (a.timeout, w.p("log")))
        check_isolated(a.ns)
    except BaseException:
        print("station did not start; cleaning up", file=sys.stderr)
        do_cleanup(w, quiet=True)
        raise
    print("station up in namespace %s; sockets:" % a.ns)
    print(ports_up(a.ns))


# ---------------------------------------------------------------- helper

def helper(w):
    """Inside the namespace: a DNS answerer that sends every name to an
    address of the documentation range (nothing is there), and the answers
    the camera expects on TCP 11111 and 9109"""
    log = open(w.p("log", "helper-net.log"), "a", buffering=1)

    def say(*x):
        log.write(time.strftime("%H:%M:%S ") + " ".join(map(str, x)) + "\n")

    def dns():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind((ETH_IP, 53))
        while True:
            d, addr = s.recvfrom(512)
            if len(d) < 12:
                continue
            i = 12
            while i < len(d) and d[i]:
                i += d[i] + 1
            q = d[12:i + 5]
            qtype = struct.unpack(">H", d[i + 1:i + 3])[0]
            say("dns", d[12:i].decode(errors="replace"), qtype)
            hdr = d[:2] + b"\x81\x80\x00\x01" + \
                (b"\x00\x01" if qtype == 1 else b"\x00\x00") + b"\0" * 4
            ans = b"\xc0\x0c\x00\x01\x00\x01\x00\x00\x00\x3c\x00\x04" + \
                socket.inet_aton("198.51.100.9") if qtype == 1 else b""
            s.sendto(hdr + q + ans, addr)

    def serve(port):
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("0.0.0.0", port))
        s.listen(5)
        while True:
            c, addr = s.accept()
            say("tcp", port, "from", addr[0])
            threading.Thread(target=conn, args=(c, port),
                             daemon=True).start()

    def conn(c, port):
        c.settimeout(10)
        try:
            while True:
                d = c.recv(4096)
                if not d:
                    break
                say("tcp", port, "rx", len(d))
                if port == 11111:
                    ssid = json.loads(d.decode()).get(
                        "associate_wifi_report", "")
                    c.send(json.dumps({"associate_wifi_confirm": ssid,
                                       "wifi_reassociate": 0}).encode())
        except (OSError, ValueError) as e:
            say("end", port, e)

    for fn, args in ((dns, ()), (serve, (11111,)), (serve, (9109,))):
        threading.Thread(target=fn, args=args, daemon=True).start()
    while True:
        time.sleep(3600)


# ---------------------------------------------------------------- camera

def cmd_camera(a, w):
    need_root()
    st = w.load()
    if not st or not any(e["name"] == "iCamera_station" and alive(e)
                         for e in st["pids"]):
        die("the station is not running: run station first")
    qemu = shutil.which(a.qemu) if a.qemu else None
    if not qemu:
        die("give --qemu PATH, a qemu-system-mipsel of this tree")
    if "ingenic-t20" not in out(qemu, "-machine", "help"):
        die("%s has no ingenic-t20 machine: not a build of this tree" % qemu)
    check_isolated(st["ns"])
    if any(e["name"] == "camera" and alive(e) for e in st["pids"]):
        die("the camera is already running")
    mon = w.p("camera.mon")
    if os.path.exists(mon):
        os.remove(mon)
    flash = w.p("camera-run.bin")
    shutil.copy(w.p("camera.bin"), flash)
    u1 = w.p("log", "camera.u1")
    open(u1, "w").close()
    argv = [
        "ip", "netns", "exec", st["ns"], "timeout", str(a.seconds), qemu,
        "-M", "ingenic-t20", "-m", "128M", "-display", "none",
        "-monitor", "unix:%s,server=on,wait=off" % mon, "-rtc", "clock=vm",
        "-global", "ingenic-t31.soc-variant=t20z",
        "-drive", "file=%s,format=raw,if=none" % flash,
        "-drive", "file=%s,format=raw,if=sd" % w.p("sd.img"),
        "-serial", "null", "-serial", "file:" + u1,
        "-device", "ingenic-gpio-i2c,id=i2c-gpio0,sda=12,scl=13",
        "-device", "image-sensor,model=sc2235,bus=i2c-gpio0",
        "-device", "ingenic-gpio-i2c,id=i2c-gpio1,sda=79,scl=77",
        "-device", "cw2015,id=gauge,bus=i2c-gpio1,voltage-mv=3900",
        "-device", "ingenic-gpio-i2c,id=i2c-gpio2,sda=54,scl=51",
        "-device", "wyze-wco2-mcu,bus=i2c-gpio2,id=mcu,wake-pin=82,"
                   "version=01.01.45,crc=off,rtc-start=946684800",
        "-device", "bcm43438,bus=msc1,netdev=w0,reg-on-pin=-1,"
                   "host-wake-pin=81,ssid=%s,psk=%s" % (SSID, PSK),
        "-netdev", "tap,id=w0,ifname=tap0,script=,downscript=",
    ]
    spawn(w, st, "camera", argv)
    print("camera started for up to %d s; console %s, monitor %s" %
          (a.seconds, u1, mon))


# ---------------------------------------------------------------- trigger

class Monitor:
    def __init__(self, path):
        self.s = socket.socket(socket.AF_UNIX)
        for _ in range(100):
            try:
                self.s.connect(path)
                break
            except OSError:
                time.sleep(0.1)
        else:
            die("no monitor at %s: is the camera running?" % path)
        self.s.settimeout(1)
        self.rd()

    def rd(self):
        d = b""
        try:
            while True:
                x = self.s.recv(65536)
                if not x:
                    break
                d += x
        except OSError:
            pass
        return d.decode(errors="replace")

    def cmd(self, c):
        self.s.send((c + "\n").encode())
        time.sleep(0.3)
        return self.rd()


def console(w):
    try:
        with open(w.p("log", "camera.u1"), errors="replace") as f:
            return f.read()
    except OSError:
        return ""


def clips(w):
    """The clips the station finished: its mp4 writer puts the index (moov)
    in at the end, a clip cut short by the camera's sleep has none"""
    base = os.path.join(w.fs, "tmp", CAM_SN)
    done = []
    try:
        names = sorted(n for n in os.listdir(base) if n.endswith(".mp4"))
    except OSError:
        return done
    for n in names:
        p = os.path.join(base, n)
        try:
            with open(p, "rb") as f:
                if b"moov" in f.read():
                    done.append(p)
        except OSError:
            pass
    return done


def cmd_trigger(a, w):
    st = w.load()
    if not st or not any(e["name"] == "camera" and alive(e)
                         for e in st["pids"]):
        die("the camera is not running: run camera first")
    t0 = time.time()
    if not a.no_wait_join:
        print("waiting for the camera to join the station ...")
        while "zlink end connect station success" not in console(w):
            if time.time() - t0 > a.join_timeout:
                die("the camera did not reach the station in %d s, see %s" %
                    (a.join_timeout, w.p("log", "camera.u1")))
            time.sleep(2)
    m = Monitor(w.p("camera.mon"))
    mcu = "/machine/peripheral/mcu"
    before = set(clips(w))
    if a.what in ("pir", "button"):
        # A sleeping camera is woken by the MCU's digital PIR line, a camera
        # that is up reads the analog level (2048 at rest) against its
        # thresholds, and it ignores the sensor for a few minutes after a
        # boot: hold the level up and raise the line every few seconds until
        # a clip comes.
        pir = a.what == "pir"
        t0 = time.time()
        print("sending %s events until a clip appears (up to %d s) ..." %
              (a.what, a.clip_timeout))
        if pir:
            m.cmd("qom-set %s pir-adc 3500" % mcu)
        try:
            while time.time() - t0 < a.clip_timeout:
                m.cmd("qom-set %s %s true" % (mcu, a.what))
                time.sleep(1)
                m.cmd("qom-set %s %s false" % (mcu, a.what))
                for _ in range(a.period // 2):
                    new = [c for c in clips(w) if c not in before]
                    if new:
                        print("clip:", *new)
                        return
                    time.sleep(2)
        finally:
            if pir:
                m.cmd("qom-set %s pir-adc 2048" % mcu)
        die("no clip after %d s: see %s and %s" %
            (a.clip_timeout, w.p("log", "camera.u1"), w.p("log")))
    if a.what == "dark":
        m.cmd("qom-set /machine/soc/sadc aux0 0")
    else:
        m.cmd("qom-set /machine/soc/sadc aux0 200")
    print("sent", a.what)


# ---------------------------------------------------------------- status

def cmd_status(a, w):
    st = w.load()
    if not st:
        print("nothing running from", w.d)
        return
    ns = st["ns"]
    print("namespace %s: %s" % (ns, "present" if ns_exists(ns) else "gone"))
    for e in st["pids"]:
        print("  %-20s pid %-7d %s" % (e["name"], e["pid"],
                                       "running" if alive(e) else "ended"))
    if ns_exists(ns):
        print(ports_up(ns).rstrip())
    c = console(w).splitlines()
    print("camera console, last lines:")
    print("\n".join("  " + x for x in c[-8:]))
    print("clips:", *(clips(w) or ["none"]))


# ---------------------------------------------------------------- cleanup

def kill_pid(pid, start):
    if proc_start(pid) != start:
        return
    for sig, wait in ((signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        try:
            os.killpg(pid, sig)
        except OSError:
            try:
                os.kill(pid, sig)
            except OSError:
                return
        t0 = time.time()
        while time.time() - t0 < wait:
            if proc_start(pid) != start:
                return
            time.sleep(0.2)


def do_cleanup(w, quiet=False):
    st = w.load()
    if not st:
        if not quiet:
            print("nothing to clean up in", w.d)
        return
    ns = st["ns"]
    for e in reversed(st["pids"]):
        kill_pid(e["pid"], e["start"])
    if ns_exists(ns):
        # whatever still runs in this namespace was started in it by us
        for pid in ns_pids(ns):
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.kill(pid, sig)
                except OSError:
                    break
                time.sleep(0.5)
        run("ip", "netns", "del", ns, check=False)
    if st.get("binfmt"):
        try:
            with open("/proc/sys/fs/binfmt_misc/" + st["binfmt"], "w") as f:
                f.write("-1")
        except OSError:
            pass
    if st.get("binfmt_mounted"):
        run("umount", "/proc/sys/fs/binfmt_misc", check=False)
    os.remove(w.p(STATE))
    if not quiet:
        left = ns_exists(ns) or any(alive(e) for e in st["pids"])
        print("cleanup: namespace %s %s, processes %s" %
              (ns, "STILL THERE" if ns_exists(ns) else "removed",
               "STILL RUNNING" if left else "none left"))
        print("the files in %s stay: delete the directory when done" % w.d)


def cmd_cleanup(a, w):
    need_root()
    do_cleanup(w)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--dir", default=os.environ.get("WVOD1_DIR"),
                    help="work directory (default $WVOD1_DIR)")
    ap.add_argument("--ns", default="wvod1", help="namespace name")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("prepare")
    p.add_argument("--camera-dump", required=True)
    p.add_argument("--station-dump", required=True)
    p = sub.add_parser("station")
    p.add_argument("--timeout", type=int, default=240)
    p = sub.add_parser("camera")
    p.add_argument("--qemu", default="qemu-system-mipsel")
    p.add_argument("--seconds", type=int, default=1800)
    p = sub.add_parser("trigger")
    p.add_argument("what", choices=("pir", "button", "dark", "light"))
    p.add_argument("--join-timeout", type=int, default=300)
    p.add_argument("--clip-timeout", type=int, default=600)
    p.add_argument("--period", type=int, default=10,
                   help="seconds between events")
    p.add_argument("--no-wait-join", action="store_true")
    sub.add_parser("status")
    sub.add_parser("cleanup")
    sub.add_parser("_helper")
    a = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)
    w = Work(a.dir)
    {"prepare": cmd_prepare, "station": cmd_station, "camera": cmd_camera,
     "trigger": cmd_trigger, "status": cmd_status, "cleanup": cmd_cleanup,
     "_helper": lambda a, w: helper(w)}[a.cmd](a, w)


if __name__ == "__main__":
    main()
