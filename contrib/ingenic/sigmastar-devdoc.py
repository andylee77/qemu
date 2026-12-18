#!/usr/bin/env python3
#
# Generate the SigmaStar device pages (contrib/ingenic/devices/sigmastar/)
# from the model itself, as devdoc.py does for the Ingenic machines.
#
# What it reads:
#   - the machine names, parts, DRAM sizes and packages (I6C_PART in
#     hw/arm/sigmastar-i6c.c)
#   - the built qemu-system-aarch64: for each machine, "info mtree -o"
#     (every region on the system bus and the object that owns it) and
#     "info qom-tree /machine" (each owner's QOM type). The machine maps
#     its blocks into the RIU window with memory_region_add_subregion(),
#     not sysbus_mmio_map(), so "info qtree" has no address for them; the
#     memory tree has.
#
# Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
#
# SPDX-License-Identifier: GPL-2.0-or-later

import argparse
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
TREE = os.path.dirname(os.path.dirname(HERE))
OUTDIR = os.path.join(HERE, "devices", "sigmastar")
MACHINE_SRC = "hw/arm/sigmastar-i6c.c"

QEMU_TIMEOUT = 60

STATES = "\n".join([
    "| State | Meaning |",
    "|---|---|",
    "| modelled | a real device model; its own qtest "
    "(`tests/qtest/sigmastar-i6c-*-test.c`) checks it |",
    "| register storage | the RIU window (`sstar-riu`): every register bank "
    "of 0x1f000000-0x1f3fffff holds what is written, with the reset values "
    "and the few behaviours its source lists; a modelled block mapped over "
    "it answers in its place |",
    "| stub | an unimplemented-device: reads 0, drops writes and logs the "
    "access (`-d unimp`) |",
    "| helper region | a plain memory region that no device owns (DRAM, its "
    "aliases, the IMI SRAM, the MIU window), set up in "
    "hw/arm/sigmastar-i6c.c |",
]) + "\n"


def read(path):
    with open(os.path.join(TREE, path), encoding="utf-8") as f:
        return f.read()


def machines():
    """machine name -> (part, DRAM MiB, package), from I6C_PART()"""
    out = {}
    for m in re.finditer(r'^I6C_PART\((\w+),\s*"(\w+)",\s*(\d+),\s*\d+,'
                         r'\s*"(\w+)"\)', read(MACHINE_SRC), re.M):
        out[m.group(1)] = (m.group(2), int(m.group(3)), m.group(4))
    return out


def run_qemu(qemu, machine, tmp):
    """(mtree text, qom-tree text) of one machine

    QMP on stdio with human-monitor-command, never an interactive monitor;
    the guest is never started. The whole process group is killed when the
    deadline passes.
    """
    # a blank kernel image keeps the machine off its flash boot path; it
    # is never run
    kern = os.path.join(tmp, "blank.bin")
    cmd = [qemu, "-M", machine, "-S", "-display", "none", "-nodefaults",
           "-qmp", "stdio", "-kernel", kern]

    def hmp(c):
        return json.dumps({"execute": "human-monitor-command",
                           "arguments": {"command-line": c}})

    inp = "\n".join([json.dumps({"execute": "qmp_capabilities"}),
                     hmp("info mtree -o"), hmp("info qom-tree /machine"),
                     json.dumps({"execute": "quit"})]) + "\n"
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE, text=True,
                         start_new_session=True)
    try:
        out, err = p.communicate(inp, timeout=QEMU_TIMEOUT)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
        p.communicate()
        sys.exit("%s: timed out after %ds" % (machine, QEMU_TIMEOUT))
    finally:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    rets = []
    for line in out.splitlines():
        try:
            j = json.loads(line)
        except ValueError:
            continue
        if isinstance(j.get("return"), str):
            rets.append(j["return"])
    if len(rets) != 2:
        sys.exit("%s: no monitor output: %s" % (machine, err.strip()))
    return rets


def parse_qom(text):
    """QOM path -> type, from "info qom-tree /machine" """
    out = {}
    stack = []
    for line in text.splitlines():
        m = re.match(r"^( *)/(\S+) \(([^)]+)\)$", line)
        if not m:
            continue
        depth = len(m.group(1)) // 2
        del stack[depth:]
        stack.append(m.group(2))
        out["/" + "/".join(stack)] = m.group(3)
    return out


def parse_mtree(text):
    """the system bus's own regions: [(start, end, prio, kind, name, owner)]

    Address spaces that share a root are printed as a run of headers over
    one tree, so the tree is the one under the run that names "memory".
    Only the regions mapped directly in the root container are taken.
    """
    out = []
    in_run = False
    take = False
    for line in text.splitlines():
        if line.startswith("address-space:"):
            if not in_run:
                take = False
            in_run = True
            if line.strip() == "address-space: memory":
                take = True
            continue
        if line.startswith("memory-region:"):
            in_run = False
            take = False
            continue
        in_run = False
        m = re.match(r"^    ([0-9a-f]+)-([0-9a-f]+) \(prio (-?\d+), "
                     r"([\w/-]+)\): (?:alias )?(\S+).*?"
                     r"(?: owner:\{(?:dev|obj) path=([^}]*)\})?$", line)
        if take and m:
            out.append((int(m.group(1), 16), int(m.group(2), 16),
                        int(m.group(3)), m.group(4), m.group(5),
                        m.group(6)))
    return out


def blocks(mtree, qom):
    """rows: dicts with addr, size, name, type, state"""
    rows = []
    for a, b, prio, kind, name, owner in mtree:
        typ = qom.get(owner) if owner else None
        if typ in (None, "memory-region") or owner == "/machine" or \
                kind != "i/o":
            # owned by no device: RAM, ROM, aliases, containers
            if rows and rows[-1]["state"] == "helper region" and \
                    rows[-1]["name"] == name and \
                    rows[-1]["addr"] + rows[-1]["size"] == a:
                rows[-1]["size"] += b - a + 1
                continue
            rows.append({"addr": a, "size": b - a + 1, "name": name,
                         "type": "memory region (%s)" % kind,
                         "state": "helper region"})
            continue
        if typ == "unimplemented-device":
            st = "stub"
        elif typ == "sstar-riu":
            st = "register storage"
        else:
            st = "modelled"
        rows.append({"addr": a, "size": b - a + 1, "name": name,
                     "type": typ, "state": st})
    rows.sort(key=lambda r: (r["addr"], -r["size"], r["name"]))
    # number the instances that share a name, in address order
    byname = {}
    for r in rows:
        byname.setdefault(r["name"], []).append(r)
    for name, rs in byname.items():
        if len(rs) > 1:
            for i, r in enumerate(rs):
                r["name"] = "%s #%d" % (name, i)
    return rows


def hexs(n):
    return "0x%08x" % n


def size_s(n):
    for unit, sh in (("MiB", 20), ("KiB", 10)):
        if n >= 1 << sh and n % (1 << sh) == 0:
            return "%d %s" % (n >> sh, unit)
    return "0x%x" % n


def page(machine, meta, rows):
    """one machine's Markdown page"""
    part, mib, package = meta
    o = ["# %s\n" % machine,
         "<!-- Generated by contrib/ingenic/sigmastar-devdoc.py from the "
         "model: do not edit. -->\n",
         "Memory map of the `%s` machine (%s: Infinity6C, %d MiB of DRAM in "
         "the package, %s) with the default `-m`, as the machine lists it "
         "(`info mtree -o` and `info qom-tree` of the built binary).\n" %
         (machine, part, mib, package),
         "## Blocks\n",
         "| Base | Size | Block | QEMU type | State |",
         "|---|---|---|---|---|"]
    totals = {}
    for r in rows:
        totals[r["state"]] = totals.get(r["state"], 0) + 1
        o.append("| %s | %s | %s | `%s` | %s |" %
                 (hexs(r["addr"]), size_s(r["size"]), r["name"], r["type"],
                  r["state"]))
    o.append("")
    o.append("%d blocks: %s.\n" % (len(rows), ", ".join(
        "%d %s" % (v, k) for k, v in sorted(totals.items()))))
    o.append("A block is listed with the span its region maps. The stub "
             "and the RIU window have the lowest priorities, so any block "
             "inside their span answers in their place. No silicon census "
             "has been taken of this machine.\n")
    return "\n".join(o).rstrip() + "\n"


def index(meta, counts):
    o = ["# SigmaStar device pages: machines\n",
         "<!-- Generated by contrib/ingenic/sigmastar-devdoc.py: do not "
         "edit. -->\n",
         "One page per machine, generated from the model. How to boot them "
         "and run their qtests is in the \"SigmaStar Infinity6C\" section "
         "of [../../README.md](../../README.md#sigmastar-infinity6c).\n",
         "| Machine | Part | DRAM | Package | Blocks |",
         "|---|---|---|---|---|"]
    for m in sorted(meta):
        part, mib, package = meta[m]
        o.append("| [%s](%s.md) | %s | %d MiB | %s | %d |" %
                 (m, m, part, mib, package, counts[m]))
    o.append("")
    o.append("## States\n")
    o.append(STATES)
    return "\n".join(o)


def generate(qemu):
    mach = machines()
    if not mach:
        sys.exit("no I6C_PART machine in " + MACHINE_SRC)
    with tempfile.TemporaryDirectory() as tmp:
        with open(os.path.join(tmp, "blank.bin"), "wb") as f:
            f.write(bytes(4096))
        with ThreadPoolExecutor(max_workers=4) as ex:
            res = list(ex.map(lambda m: (m, run_qemu(qemu, m, tmp)),
                              sorted(mach)))
    out = {}
    counts = {}
    for m, (mt, qt) in res:
        rows = blocks(parse_mtree(mt), parse_qom(qt))
        out[m + ".md"] = page(m, mach[m], rows)
        counts[m] = len(rows)
    out["index.md"] = index(mach, counts)
    return out


def main():
    ap = argparse.ArgumentParser(description="Generate the SigmaStar device "
                                 "pages from the model")
    ap.add_argument("--qemu", default=os.path.join(TREE, "build",
                                                   "qemu-system-aarch64"),
                    help="the built qemu-system-aarch64")
    ap.add_argument("--check", action="store_true",
                    help="write nothing; fail if a page would change")
    args = ap.parse_args()

    pages = generate(args.qemu)
    os.makedirs(OUTDIR, exist_ok=True)
    stale = []
    for name, text in sorted(pages.items()):
        path = os.path.join(OUTDIR, name)
        old = None
        if os.path.exists(path):
            with open(path, encoding="utf-8") as f:
                old = f.read()
        if old != text:
            stale.append(name)
            if not args.check:
                with open(path, "w", encoding="utf-8") as f:
                    f.write(text)
    # a page of a machine that is gone
    for name in sorted(os.listdir(OUTDIR)):
        if name.endswith(".md") and name != "README.md" and \
                name not in pages:
            stale.append(name)
            if not args.check:
                os.remove(os.path.join(OUTDIR, name))
    if args.check and stale:
        sys.exit("contrib/ingenic/devices/sigmastar is out of date (%s): run "
                 "contrib/ingenic/sigmastar-devdoc.py and commit the result" %
                 ", ".join(stale))
    for name in stale:
        print("wrote", name)


if __name__ == "__main__":
    main()
