#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Dump detached macOS S2R wake state, pre-WFI snapshots, and EL2 MMIO ring-buffer traces.

Connects to the Graviton USB proxy after a --s2r-drop-on-wake or
--s2r-drop-after-resume session, automatically locates SPTM_WAKE_MAILBOX,
and decodes:
  - Wake mailbox metadata & exception / drop-timer context
  - Pre-WFI sysreg & PMGR power-state snapshot (if captured)
  - Chronological EL2 MMIO ring-buffer trace across suspend (phase 0) and
    resume (phase 1+), annotated with ADT device names
"""

import argparse
from collections import Counter
import json
import pathlib
import struct
import sys

sys.path.append(str(pathlib.Path(__file__).resolve().parents[1]))

from graviton.proxy import GravitonProxy, UartInterface
from graviton.proxyutils import ProxyUtils, bootstrap_port

WAKE_MAGIC = 0x57414b455f485621       # "WAKE_HV!"
DUMP_MAGIC = 0x53325244554d5021       # "S2RDUMP!"
EXC_MAGIC = 0x45584344554d5021        # "EXCDUMP!"
TRACE_MAGIC = 0x0021435254523253      # "S2RTRC!\0"

MARKER_NAMES = {
    0xdead0001: "AON_PST_COMMIT",
    0xdead0002: "PRIMARY_WAKE_ENTRY",
    0xdead0003: "RESUME_TRACE_STOP",
}

SYSREG_NAMES = [
    (0, "SCTLR_EL12"),
    (1, "CNTP_CTL_EL02"),
    (2, "CNTV_CTL_EL02"),
    (3, "HCR_EL2"),
    (4, "HACR_EL2"),
    (5, "ISR_EL1"),
    (6, "DAIF"),
    (7, "CNTPCT_EL0"),
    (8, "s3_5_c15_c1_6"),
    (9, "s3_5_c15_c6_2"),
    (11, "PMCR0"),
    (12, "MDSCR_EL1"),
    (13, "AMCC_PL0_28000"),
    (14, "AMCC_PL1_28000"),
    (15, "AMCC_PL2_28000"),
    (16, "AMCC_PL3_28000"),
    (17, "CNTP_CTL_EL0"),
    (18, "CNTV_CTL_EL0"),
    (19, "VM_TMR_FIQ_ENA_EL2"),
]


def build_adt_mmio_map(adt):
    """Build (regions, pmgr_ps_map) from ADT reg properties and /arm-io/pmgr devices."""
    regions = []
    pmgr_ps_map = {}

    try:
        pmgr = adt["/arm-io/pmgr"]
        for dev in pmgr.devices:
            if getattr(dev.flags, "no_ps", False):
                continue
            addr = adt.pmgr_dev_get_addr(dev)
            if addr and addr not in pmgr_ps_map:
                pmgr_ps_map[addr] = dev.name
    except Exception:
        pass

    def walk(node, path=""):
        cur = f"{path}/{node.name}" if path else ""
        if hasattr(node, "reg"):
            try:
                for idx in range(len(node.reg)):
                    base, size = node.get_reg(idx)
                    if base and size:
                        label = f"{node.name}[{idx}]" if len(node.reg) > 1 else node.name
                        regions.append((base, base + size, label))
            except Exception:
                pass
        for child in node:
            walk(child, cur)

    try:
        walk(adt)
    except Exception:
        pass
    regions.sort(key=lambda r: (r[0], -(r[1] - r[0])))
    return regions, pmgr_ps_map


def lookup_mmio(regions, addr, pmgr_ps_map=None):
    if pmgr_ps_map and addr in pmgr_ps_map:
        return f"pmgr:{pmgr_ps_map[addr]}"
    lo, hi = 0, len(regions) - 1
    best = None
    while lo <= hi:
        mid = (lo + hi) // 2
        base, end, label = regions[mid]
        if addr < base:
            hi = mid - 1
        elif addr >= end:
            lo = mid + 1
        else:
            best = (base, label)
            break
    if best is None:
        return None
    # Linear check nearby for smaller nested sub-region match
    for base, end, label in regions:
        if base > addr:
            break
        if base <= addr < end:
            best = (base, label)
    return f"{best[1]}+0x{addr - best[0]:x}"


def decode_events(raw, total_count, cap, freq_hz, wake_t):
    """Unpack ring buffer events in chronological order."""
    n = min(total_count, cap)
    if n == 0:
        return []
    start = (total_count % cap) if total_count > cap else 0
    ordered_indices = list(range(start, cap)) + list(range(0, start)) if total_count > cap else list(range(n))

    events = []
    t0 = None
    for idx in ordered_indices:
        cntpct, ipa, val, flags, pc_lo = struct.unpack_from("<3Q2I", raw, idx * 32)
        if cntpct == 0 and ipa == 0 and val == 0 and flags == 0:
            continue
        if t0 is None:
            t0 = cntpct
        write = bool(flags & 1)
        width = 1 << ((flags >> 1) & 7)
        cpu = (flags >> 4) & 0xff
        phase = (flags >> 12) & 0xfff
        kind = (flags >> 24) & 0xf
        ref_t = wake_t if (wake_t and phase >= 1) else t0
        dt_ms = ((cntpct - ref_t) * 1000.0 / freq_hz) if freq_hz else 0.0
        events.append({
            "cntpct": cntpct,
            "dt_ms": dt_ms,
            "phase": phase,
            "cpu": cpu,
            "kind": kind,
            "write": write,
            "width": width,
            "ipa": ipa,
            "val": val,
            "pc_lo": pc_lo,
        })
    return events


def format_event(ev, regions, pmgr_ps_map=None):
    phase = ev["phase"]
    pstr = f"P{phase}"
    tstr = f"{ev['dt_ms']:+10.3f}ms"
    if ev["kind"] == 2:
        name = MARKER_NAMES.get(ev["ipa"], f"MARKER_0x{ev['ipa']:x}")
        return f"{tstr} [{pstr}] cpu{ev['cpu']} === {name} (val=0x{ev['val']:x} pc=..{ev['pc_lo']:08x}) ==="
    if ev["kind"] == 1:
        ascii_bytes = struct.pack("<Q", ev["val"])
        s = "".join(chr(b) if 32 <= b < 127 else "." for b in ascii_bytes)
        return (f"{tstr} [{pstr}] cpu{ev['cpu']} SMC_SHMEM 0x{ev['ipa']:09x} = "
                f"0x{ev['val']:016x} '{s}' (pc=..{ev['pc_lo']:08x})")
    op = "W" if ev["write"] else "R"
    sym = lookup_mmio(regions, ev["ipa"], pmgr_ps_map)
    sym_str = f" ({sym})" if sym else ""
    return (f"{tstr} [{pstr}] cpu{ev['cpu']} {op}{ev['width']:<2d} 0x{ev['ipa']:09x} = "
            f"0x{ev['val']:x}{sym_str} (pc=..{ev['pc_lo']:08x})")


def main():
    parser = argparse.ArgumentParser(
        description="Dump detached macOS S2R wake state and EL2 MMIO ring-buffer trace"
    )
    parser.add_argument("--mailbox", type=lambda s: int(s, 0), default=None,
                        help="Override SPTM_WAKE_MAILBOX physical address (default: auto-detect).")
    parser.add_argument("-o", "--out", type=pathlib.Path, default=None,
                        help="Write full decoded chronological trace to text file.")
    parser.add_argument("--json", type=pathlib.Path, default=None,
                        help="Write structured summary + trace events to JSON file.")
    parser.add_argument("--raw", type=pathlib.Path, default=None,
                        help="Save raw binary ring buffer to file.")
    parser.add_argument("--snapshot-out", type=pathlib.Path, default=None,
                        help="Write pre-WFI sysreg & PMGR PS snapshot to JSON file.")
    parser.add_argument("--print", dest="print_n", type=int, default=60, metavar="N",
                        help="Number of trace events to preview per phase on stdout (default: 60).")
    parser.add_argument("--phase", type=int, default=None,
                        help="Filter printed/exported events to a specific phase (0=suspend, 1+=resume).")
    args = parser.parse_args()

    iface = UartInterface()
    p = GravitonProxy(iface, debug=False)
    bootstrap_port(iface, p)

    mbox = args.mailbox if args.mailbox is not None else p.hv_sptm_get_mailbox()
    print(f"=== SPTM_WAKE_MAILBOX @ 0x{mbox:x} ===")

    hdr = iface.readmem(mbox, 0x100)
    (
        magic, cur_el, wake_cntpct, bootargs, warm_wake, drop_on_wake,
        dump_magic, dump_cntpct, dump_count, mpidr, wake_count,
        drop_after_secs, trace_magic, trace_buf, trace_cap, trace_count,
        trace_phase, trace_wake_t, trace_freq, trace_flags,
    ) = struct.unpack_from("<20Q", hdr, 0)

    print(f"  WAKE_MAGIC      = 0x{magic:016x} ({'WAKE_HV!' if magic == WAKE_MAGIC else 'other'})")
    print(f"  wake_count      = {wake_count}  warm_wake={warm_wake}  drop_on_wake={drop_on_wake}  resume_stop={drop_after_secs}s")
    print(f"  CurrentEL       = EL{cur_el >> 2}  MPIDR=0x{mpidr:x}  CNTPCT=0x{wake_cntpct:x}")

    exc_raw = iface.readmem(mbox + 0x180, 13 * 8)
    exc = struct.unpack("<13Q", exc_raw)
    if exc[0] == EXC_MAGIC:
        reason = exc[1] >> 32
        etype = exc[1] & 0xffffffff
        rtag = struct.pack(">I", reason).decode("ascii", errors="replace")
        print(f"  EXCDUMP         = reason=0x{reason:08x} ('{rtag}') type=0x{etype:x} cpu={exc[2]} t=0x{exc[3]:x}")
        print(f"                    elr=0x{exc[4]:x} esr=0x{exc[5]:x} far=0x{exc[6]:x} spsr=0x{exc[7]:x}")

    snapshot_data = None
    if dump_magic == DUMP_MAGIC:
        sys_raw = iface.readmem(mbox + 0x100, 0x100)
        sys_vals = struct.unpack("<32Q", sys_raw)
        print(f"\n=== Pre-WFI Snapshot (S2RDUMP!, t=0x{dump_cntpct:x}, {dump_count} PMGR regs) ===")
        sys_dict = {}
        for idx, name in SYSREG_NAMES:
            sys_dict[name] = sys_vals[idx]
            print(f"  {name:20s} = 0x{sys_vals[idx]:016x}")
        pmgr_regs = {}
        if dump_count > 0:
            addrs = struct.unpack(f"<{dump_count}Q", iface.readmem(mbox + 0xA008, dump_count * 8))
            vals = struct.unpack(f"<{dump_count}I", iface.readmem(mbox + 0x0200, dump_count * 4))
            active = [(a, v) for a, v in zip(addrs, vals) if (v & 0xf0) != 0]
            print(f"  PMGR PS regs still powered (ACTUAL != 0): {len(active)} / {dump_count}")
            for a, v in active[:20]:
                print(f"    0x{a:09x} = 0x{v:08x}")
            pmgr_regs = {f"0x{a:x}": v for a, v in zip(addrs, vals)}
        snapshot_data = {
            "cntpct": dump_cntpct,
            "sysregs": sys_dict,
            "pmgr_ps": pmgr_regs,
        }
        if args.snapshot_out:
            args.snapshot_out.write_text(json.dumps(snapshot_data, indent=2))
            print(f"  Wrote snapshot to {args.snapshot_out}")

    if trace_magic != TRACE_MAGIC or not trace_buf or not trace_cap:
        print("\nNo EL2 MMIO ring-buffer trace configured in this session.")
        return

    stored = min(trace_count, trace_cap)
    wrapped = trace_count > trace_cap
    freq = trace_freq if trace_freq else 24_000_000
    print(f"\n=== EL2 MMIO Ring-Buffer Trace (S2RTRC!) ===")
    print(f"  buf=0x{trace_buf:x}  cap={trace_cap}  total={trace_count}  stored={stored}  wrapped={wrapped}")
    print(f"  phase={trace_phase}  freq={freq} Hz  wake_t=0x{trace_wake_t:x}  flags=0x{trace_flags:x}")

    if stored == 0:
        print("  (0 events recorded)")
        return

    read_entries = trace_cap if wrapped else stored
    print(f"  Reading {read_entries * 32:,} bytes from DRAM...")
    raw = iface.readmem(trace_buf, read_entries * 32)
    if args.raw:
        args.raw.write_bytes(raw)
        print(f"  Wrote raw ring buffer to {args.raw}")

    u = ProxyUtils(p, heap_size=16 * 1024 * 1024)
    regions, pmgr_ps_map = build_adt_mmio_map(u.adt)
    events = decode_events(raw, trace_count, trace_cap, freq, trace_wake_t)
    if args.phase is not None:
        events = [e for e in events if e["phase"] == args.phase]

    by_phase = Counter(e["phase"] for e in events)
    print(f"  Decoded {len(events)} chronological events by phase: {dict(sorted(by_phase.items()))}")

    blocks = Counter((e["ipa"] & ~0x3fff) for e in events if e["kind"] == 0)
    print("\n  Top 20 accessed 16 KiB MMIO pages:")
    for blk, cnt in blocks.most_common(20):
        sym = lookup_mmio(regions, blk, pmgr_ps_map)
        sym_str = f" ({sym})" if sym else ""
        print(f"    0x{blk:09x}{sym_str}: {cnt}")

    if args.out:
        with args.out.open("w") as f:
            for ev in events:
                f.write(format_event(ev, regions, pmgr_ps_map) + "\n")
        print(f"\n  Wrote {len(events)} decoded lines to {args.out}")

    if args.json:
        out_obj = {
            "mailbox": mbox,
            "wake_count": wake_count,
            "trace_buf": trace_buf,
            "trace_cap": trace_cap,
            "trace_count": trace_count,
            "freq_hz": freq,
            "wake_t": trace_wake_t,
            "snapshot": snapshot_data,
            "events": events,
        }
        args.json.write_text(json.dumps(out_obj, indent=2))
        print(f"  Wrote JSON trace to {args.json}")

    if args.print_n > 0:
        for ph in sorted(by_phase):
            ph_evts = [e for e in events if e["phase"] == ph]
            label = "suspend/boot" if ph == 0 else f"resume #{ph}"
            print(f"\n--- Phase {ph} ({label}): {len(ph_evts)} events (showing first {min(args.print_n, len(ph_evts))}) ---")
            for ev in ph_evts[:args.print_n]:
                print(" ", format_event(ev, regions, pmgr_ps_map))


if __name__ == "__main__":
    main()
