#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""
Offline decoder & analyzer for captures produced by proxyclient/hv/trace_sep.py,
plus read-only Apple Silicon Gigalocker (*.gl) slot inspection.
"""

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from graviton.trace.sep import parse_gigalocker


def hexdump_lines(data, base_offset=0, max_bytes=256):
    shown = data[:max_bytes]
    lines = []
    for off in range(0, len(shown), 16):
        chunk = shown[off : off + 16]
        hex_part = " ".join(f"{b:02x}" for b in chunk).ljust(47)
        asc_part = "".join(chr(b) if 0x20 <= b <= 0x7E else "." for b in chunk)
        lines.append(f"      {base_offset + off:06x}: {hex_part}  |{asc_part}|")
    if len(data) > max_bytes:
        lines.append(f"      ... ({len(data) - max_bytes} more bytes omitted)")
    return lines


def inspect_gigalocker(gl_path, show_json=False):
    raw = Path(gl_path).read_bytes()
    parsed = parse_gigalocker(raw)
    if show_json:
        print(json.dumps(parsed, indent=2))
        return parsed

    print(
        f"Gigalocker {gl_path}: {parsed['file_size']} bytes, "
        f"{parsed['slots_populated']}/{parsed['slots_scanned']} populated slots"
    )
    bad_crc = sum(1 for s in parsed["slots"] if not s["crc32_ok"])
    if bad_crc:
        print(f"  WARNING: {bad_crc} slot(s) failed CRC-32 check!")
    for s in parsed["slots"]:
        crc_flag = "OK" if s["crc32_ok"] else f"BAD(calc={s['crc32_calc']})"
        print(
            f"  slot {s['slot']:3d} @ {s['offset']:#08x}  {s['kind_name']:10s}  uuid={s['uuid']}  "
            f"len={s['length']:5d} ({s['length']:#06x})  gen={s['generation']:4d}  "
            f"crc={s['crc32_stored']} [{crc_flag}]  sha={s['payload_sha256'][:12]}"
        )
    return parsed


def load_events(capture_dir):
    ev_path = Path(capture_dir) / "events.jsonl"
    if not ev_path.exists():
        raise FileNotFoundError(f"No events.jsonl found in {capture_dir}")
    events = []
    with ev_path.open() as fp:
        for line in fp:
            line = line.strip()
            if not line:
                continue
            try:
                events.append(json.loads(line))
            except json.JSONDecodeError:
                # Tolerate truncated trailing line from a live capture
                break
    return events


def print_summary(events, capture_dir):
    print(f"Capture: {capture_dir} ({len(events)} total events)")

    by_src = Counter(e.get("src", "?") for e in events)
    print("Sources:", ", ".join(f"{k}={v}" for k, v in sorted(by_src.items())))

    # Boot SHMEM table (if captured)
    for e in events:
        if e.get("src") == "sep" and e.get("ep") == 0xFE and e.get("ool", {}).get("entries"):
            print(f"\n=== Boot SHMEM Table (ep=0xfe type={e['type']:#04x} iova={e['ool']['iova']}) ===")
            for item in e["ool"]["entries"]:
                err = f" ERR={item['error']}" if "error" in item else ""
                print(
                    f"  {item['tag']} ({item['name']}) off={item['offset']} "
                    f"slot={item['slot_size']} len={item.get('payload_len', 0)} "
                    f"nz={item.get('nonzero_len', 0)} sha={item.get('sha256', '-')}"
                    f" file={item.get('file', '-')}{err}"
                )

    # Endpoint unlock timeline
    print("\n=== Endpoint Discovery & Unlock Timeline ===")
    for e in events:
        if e.get("src") != "sep":
            continue
        dec = e.get("decoded") or {}
        op = dec.get("op")
        if op == "DISCOVER_EP":
            print(f"  {e['t']:8.3f}s  DISCOVER  ep={dec['target_ep']:#04x}  '{dec['target_name']}'")
        elif op == "UNLOCK_NOTIFY":
            print(f"  {e['t']:8.3f}s  xarm UNLOCK -> '{dec['target_name']}'")

    # OOL buffer map
    ool_map = {}
    for e in events:
        if e.get("src") != "sep":
            continue
        dec = e.get("decoded") or {}
        op = dec.get("op")
        if op in ("SET_OOL_IN_SIZE", "SET_OOL_IN_ADDR", "SET_OOL_OUT_SIZE", "SET_OOL_OUT_ADDR"):
            ep = dec["target_ep"]
            entry = ool_map.setdefault(ep, {"name": dec.get("target_name", f"ep{ep:02x}")})
            if op == "SET_OOL_IN_SIZE":
                entry["in_size"] = int(e["data"], 16)
            elif op == "SET_OOL_IN_ADDR":
                entry["in_iova"] = dec["iova"]
            elif op == "SET_OOL_OUT_SIZE":
                entry["out_size"] = int(e["data"], 16)
            elif op == "SET_OOL_OUT_ADDR":
                entry["out_iova"] = dec["iova"]

    if ool_map:
        print("\n=== Registered SEP OOL Buffers ===")
        for ep, info in sorted(ool_map.items()):
            print(
                f"  ep={ep:#04x} ({info['name']:>4s})  "
                f"IN={info.get('in_iova', '-')} ({info.get('in_size', 0):#x})  "
                f"OUT={info.get('out_iova', '-')} ({info.get('out_size', 0):#x})"
            )

    # Endpoint message & OOL counts
    sep_counts = Counter()
    ool_dumps = Counter()
    ool_errs = Counter()
    for e in events:
        if e.get("src") == "sep" and "ep" in e:
            key = (e["ep"], e.get("ep_name", "?"), e["dir"])
            sep_counts[key] += 1
            ool = e.get("ool")
            if ool:
                if "file" in ool:
                    ool_dumps[(e["ep"], e.get("ep_name", "?"), e["dir"])] += 1
                elif "error" in ool:
                    ool_errs[(e["ep"], e.get("ep_name", "?"))] += 1

    print("\n=== SEP Traffic by Endpoint ===")
    for (ep, name, d), cnt in sorted(sep_counts.items()):
        dumps = ool_dumps.get((ep, name, d), 0)
        errs = ool_errs.get((ep, name), 0)
        extra = f"  ool_dumps={dumps}" if dumps else ""
        if errs:
            extra += f"  ool_errors={errs}"
        print(f"  ep={ep:#04x} ({name:>4s}) {d:3s}: {cnt:5d}{extra}")

    # Mesa summary
    mesa_sio = [e for e in events if e.get("src") == "mesa_sio" and "dma" in e and "file" in e["dma"]]
    mesa_gpio = [e for e in events if e.get("src") == "mesa_gpio"]
    mesa_spi = [e for e in events if e.get("src") == "mesa_spi"]
    if mesa_gpio or mesa_spi or mesa_sio:
        print(
            f"\n=== Mesa Sensor Activity ===\n"
            f"  GPIO events={len(mesa_gpio)}, SPI events={len(mesa_spi)}, "
            f"SIO DMA buffer dumps={len(mesa_sio)}"
        )


def print_timeline(events, capture_dir, ep_filter=None, include_mesa=False, hexdump=False, max_bytes=256, gl_uuid_map=None):
    cap = Path(capture_dir)
    for e in events:
        src = e.get("src")
        if src == "sep" and "ep" in e:
            name = e.get("ep_name", "").strip()
            ep = e["ep"]
            if ep_filter:
                if name not in ep_filter and f"{ep:02x}" not in ep_filter and f"0x{ep:02x}" not in ep_filter:
                    continue
            arrow = "->" if e["dir"] == "TX" else "<-"
            dec = e.get("decoded") or {}
            extra = f" {dec}" if dec else ""
            ool = e.get("ool")
            ool_str = ""
            if ool:
                if "file" in ool:
                    span = ool.get("diff_span", [0, ool.get("nonzero_len", 0)])
                    ool_str = f"  OOL[{ool['kind']} {span[0]:#x}..{span[1]:#x} nz={ool['nonzero_len']:#x} {ool['file']}]"
                elif "error" in ool:
                    ool_str = f"  OOL_ERR[{ool['error']}]"
            print(
                f"{e['t']:8.3f}s #{e.get('seq', 0):05d} SEP  {arrow} "
                f"{name:>4s}({ep:02x}) tag={e['tag']:02x} type={e['type']:02x} "
                f"param={e['param']:02x} data={e['data']}{extra}{ool_str}"
            )
            if ool and "file" in ool:
                fpath = cap / ool["file"]
                if fpath.exists():
                    raw = fpath.read_bytes()
                    if gl_uuid_map:
                        for raw_u, slot in gl_uuid_map.items():
                            pos = raw.find(raw_u)
                            if pos != -1:
                                print(
                                    f"      [GL MATCH @+{pos:#x}: slot={slot['slot']} "
                                    f"uuid={slot['uuid']} len={slot['length']}]"
                                )
                    if hexdump:
                        span = ool.get("diff_span")
                        if span and span[1] > span[0]:
                            start, end = span
                            for line in hexdump_lines(raw[start:end], base_offset=start, max_bytes=max_bytes):
                                print(line)
                        else:
                            nz = ool.get("nonzero_len", 0)
                            for line in hexdump_lines(raw[:nz], base_offset=0, max_bytes=max_bytes):
                                print(line)
        elif include_mesa and src in ("mesa_gpio", "mesa_sio"):
            if src == "mesa_gpio":
                print(
                    f"{e['t']:8.3f}s #{e.get('seq', 0):05d} MESA GPIO "
                    f"{e['label']}({e['pin']:#x}) {e['rw']} val={e['val']} mode={e['mode']} data={e['data']}"
                )
            elif src == "mesa_sio":
                dma = e.get("dma") or {}
                finfo = f"  DMA[{dma['size']}B {dma['file']}]" if "file" in dma else ""
                print(
                    f"{e['t']:8.3f}s #{e.get('seq', 0):05d} MESA SIO {e['dir']} "
                    f"ch={e['ch']:#x} tag={e['tag']:02x} type={e['type']:02x} data={e['data']}{finfo}"
                )
                if hexdump and "file" in dma:
                    fpath = cap / dma["file"]
                    if fpath.exists():
                        for line in hexdump_lines(fpath.read_bytes(), max_bytes=max_bytes):
                            print(line)


def main():
    ap = argparse.ArgumentParser(description="Analyze SEP + Gigalocker + Mesa HV traces")
    ap.add_argument("capture_dir", nargs="?", help="Capture directory produced by trace_sep.py")
    ap.add_argument("--ep", help="Comma-separated SEP endpoints to print (e.g. xarm,xars,sbio)")
    ap.add_argument("--mesa", action="store_true", help="Include Mesa GPIO/SIO events in timeline")
    ap.add_argument("--hexdump", action="store_true", help="Hexdump changed OOL / Mesa DMA payloads")
    ap.add_argument("--max-bytes", type=int, default=256, help="Max bytes per hexdump (default: 256)")
    ap.add_argument("--gigalocker", help="Inspect a Gigalocker (*.gl) file and correlate UUIDs")
    ap.add_argument("--json", action="store_true", help="Emit JSON for --gigalocker")
    args = ap.parse_args()

    gl_uuid_map = None
    if args.gigalocker:
        parsed = inspect_gigalocker(args.gigalocker, show_json=args.json)
        gl_uuid_map = {bytes.fromhex(s["uuid_hex"]): s for s in parsed["slots"]}
        if not args.capture_dir:
            return

    if not args.capture_dir:
        ap.error("Provide capture_dir and/or --gigalocker")

    events = load_events(args.capture_dir)
    print_summary(events, args.capture_dir)
    if args.ep or args.mesa or args.hexdump:
        ep_filter = {x.strip() for x in args.ep.split(",") if x.strip()} if args.ep else None
        print("\n=== Filtered Timeline ===")
        print_timeline(
            events,
            args.capture_dir,
            ep_filter=ep_filter,
            include_mesa=args.mesa,
            hexdump=args.hexdump,
            max_bytes=args.max_bytes,
            gl_uuid_map=gl_uuid_map,
        )


if __name__ == "__main__":
    main()
