# SPDX-License-Identifier: GPL-2.0-or-later
"""
Passive SEP (Secure Enclave Processor), xART/Gigalocker, and Touch ID (Mesa)
hypervisor tracers for Graviton.

Design goals:
- Strictly passive and outbox-safe: never performs extra reads of SEP OUTBOX0/1
  and never mutates, delays, drops, or synthesizes any SEP or xART message.
- Traps only mailbox data registers (+0x8800 INBOX, +0x8830 OUTBOX), leaving
  INBOX_CTRL/OUTBOX_CTRL polling untraced to avoid SEP timeouts/panics.
- Portable across Apple Silicon M1-M5 (classic MMIO DART and SPTM-managed DART,
  BootROM-booted SEPOS and iBoot-prebooted macOS 26/27 SEPOS).
- Unified chronological JSONL log + binary dumps of OOL shared memory buffers
  and Mesa SPI/SIO/GPIO activity for clean-room protocol analysis.
"""

import hashlib
import json
import struct
import time
import uuid
import zlib
from pathlib import Path

from ..hv.types import TraceMode
from ..hw.dart import DART
from ..hw.sep import BootRomMsg, BootRomStatus, SEPMessage
from ..hw.spi import SPIRegs
from ..utils import Register64, irange
from . import Tracer
from .gpio import R_PIN


BOOTROM_TX_NAMES = {m.value: m.name for m in BootRomMsg}
BOOTROM_TX_NAMES[16] = "GETRAND"

BOOTROM_RX_NAMES = {s.value: s.name for s in BootRomStatus}
BOOTROM_RX_NAMES[0x74] = "REPLY_GETRAND"

CNTL_TX_NAMES = {
    0x02: "SET_OOL_IN_ADDR",
    0x03: "SET_OOL_OUT_ADDR",
    0x04: "SET_OOL_IN_SIZE",
    0x05: "SET_OOL_OUT_SIZE",
    0x14: "GET_VERSION",
    0x36: "GET_RANDOM",
}

CNTL_RX_NAMES = {
    0x01: "REPLY",
    0x0D: "READY_0D",
    0x10: "EVENT_10",
    0x29: "READY_29",
}

GIGALOCKER_NUM_SLOTS = 170
GIGALOCKER_SLOT_SIZE = 0x9000
GIGALOCKER_MAX_PAYLOAD = 0x8000
GIGALOCKER_HEADER_SIZE = 0x22


def _u32_ascii(val):
    raw = (val & 0xFFFFFFFF).to_bytes(4, "big")
    if all(0x20 <= b <= 0x7E for b in raw):
        return raw.decode("ascii")
    return None


def _trim_trailing_zeros(data):
    end = len(data)
    while end > 0 and data[end - 1] == 0:
        end -= 1
    return end


def _diff_span(prev, curr):
    if prev is None:
        nz = _trim_trailing_zeros(curr)
        return (0, nz) if nz > 0 else (0, 0)
    if prev == curr:
        return None
    n = min(len(prev), len(curr))
    first = 0
    while first < n and prev[first] == curr[first]:
        first += 1
    last = len(curr)
    if len(prev) == len(curr):
        while last > first and prev[last - 1] == curr[last - 1]:
            last -= 1
    return (first, last)


def parse_gigalocker(data):
    """
    Parse an Apple Silicon Gigalocker (*.gl) blob (170 x 0x9000-byte slots).

    Returns a dict with file metadata and a list of decoded non-empty slots.
    Strictly read-only; never modifies any data.
    """
    slots = []
    max_slots = min(GIGALOCKER_NUM_SLOTS, len(data) // GIGALOCKER_SLOT_SIZE)
    for idx in range(max_slots):
        off = idx * GIGALOCKER_SLOT_SIZE
        entry = data[off : off + GIGALOCKER_SLOT_SIZE]
        if len(entry) < GIGALOCKER_HEADER_SIZE:
            break
        flag = entry[0]
        kind = entry[1]
        raw_uuid = entry[2:18]
        length, stored_crc, gen = struct.unpack_from("<IIQ", entry, 0x12)
        if flag == 0 and kind == 0 and raw_uuid == b"\x00" * 16 and length == 0:
            continue
        payload_len = min(length, GIGALOCKER_SLOT_SIZE - GIGALOCKER_HEADER_SIZE)
        payload = entry[GIGALOCKER_HEADER_SIZE : GIGALOCKER_HEADER_SIZE + payload_len]
        calc_crc = zlib.crc32(payload) & 0xFFFFFFFF
        kind_names = {1: "bank0_root", 2: "bank1_root", 3: "bank0_leaf", 4: "bank1_leaf"}
        slots.append(
            {
                "slot": idx,
                "offset": off,
                "flag": flag,
                "kind": kind,
                "kind_name": kind_names.get(kind, f"unk_{kind}"),
                "uuid": str(uuid.UUID(bytes=raw_uuid)),
                "uuid_hex": raw_uuid.hex(),
                "length": length,
                "crc32_stored": f"0x{stored_crc:08x}",
                "crc32_calc": f"0x{calc_crc:08x}",
                "crc32_ok": (calc_crc == stored_crc),
                "generation": gen,
                "payload_sha256": hashlib.sha256(payload).hexdigest(),
            }
        )
    return {
        "file_size": len(data),
        "slot_size": GIGALOCKER_SLOT_SIZE,
        "slots_scanned": max_slots,
        "slots_populated": len(slots),
        "slots": slots,
    }


class _EventSink:
    """Shared thread/tracer-safe JSONL event writer with a single monotonic clock."""

    def __init__(self, out_dir):
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.ool_dir = self.out_dir / "ool"
        self.ool_dir.mkdir(exist_ok=True)
        self.mesa_dir = self.out_dir / "mesa"
        self.mesa_dir.mkdir(exist_ok=True)
        self.t0 = time.monotonic()
        self.seq = 0
        self._fp = (self.out_dir / "events.jsonl").open("a", buffering=1)

    def now(self):
        return round(time.monotonic() - self.t0, 6)

    def next_seq(self):
        self.seq += 1
        return self.seq

    def emit(self, rec):
        self._fp.write(json.dumps(rec) + "\n")

    def close(self):
        if self._fp:
            self._fp.flush()
            self._fp.close()
            self._fp = None


class _DARTReader:
    """
    SPTM- and classic-MMIO-compatible DART IOVA reader with cached physical
    ranges per registered buffer. Never modifies DART hardware state.
    """

    def __init__(self, u, dart_path, stream=0):
        self.u = u
        self.dart_path = dart_path
        self.stream = stream
        self.dart = None
        self.vm_base = 0
        self._range_cache = {}

        try:
            node = u.adt[dart_path]
            for prop in (f"vm-base-{stream}", "vm-base-0"):
                if hasattr(node, prop):
                    val = getattr(node, prop)
                    if isinstance(val, int):
                        self.vm_base = val
                        break
        except Exception:
            pass

    def _ensure_dart(self):
        if self.dart is None:
            self.dart = DART.from_adt(self.u, self.dart_path)
        return self.dart

    def invalidate(self, iova=None):
        if iova is None:
            self._range_cache.clear()
        else:
            self._range_cache.pop(iova, None)
        if self.dart is not None:
            self.dart.invalidate_cache()

    def _translate(self, iova, size):
        dart = self._ensure_dart()
        candidates = [iova]
        if self.vm_base and iova >= self.vm_base:
            candidates.append(iova - self.vm_base)

        last_err = None
        for attempt in range(2):
            if attempt == 1:
                dart.invalidate_cache()
            for cand in candidates:
                try:
                    ranges = dart.iotranslate(self.stream, cand, size)
                    if ranges and all(pa is not None for pa, _ in ranges):
                        return ranges
                except Exception as exc:
                    last_err = exc
        raise RuntimeError(
            f"{self.dart_path} sid={self.stream} unmapped iova={iova:#x} "
            f"size={size:#x} ({last_err})"
        )

    def read(self, iova, size, use_cache=True):
        if size <= 0:
            return b""
        key = (iova, size)
        ranges = self._range_cache.get(key) if use_cache else None
        if ranges is None:
            ranges = self._translate(iova, size)
            if use_cache:
                self._range_cache[key] = ranges
        chunks = [self.u.iface.readmem(pa, length) for pa, length in ranges]
        return b"".join(chunks)


class SEPTracer(Tracer):
    """
    Passive hypervisor tracer for /arm-io/sep mailbox and DART-mapped OOL
    shared memory buffers (including xarm/xars Gigalocker and sbio Touch ID).
    """

    def __init__(
        self,
        hv,
        out_dir=None,
        sink=None,
        mode=TraceMode.SYNC,
        ool_endpoints="all",
        ool_max_bytes=0x20000,
        gigalocker_path=None,
        verbose=1,
    ):
        super().__init__(hv, verbose=verbose)
        self.sep_base, self.sep_size = hv.adt["/arm-io/sep"].get_reg(0)
        assert self.sep_size >= 0x8840, f"Unexpected /arm-io/sep reg[0] size: {self.sep_size:#x}"

        self.inbox0_addr = self.sep_base + 0x8800
        self.inbox1_addr = self.sep_base + 0x8808
        self.outbox0_addr = self.sep_base + 0x8830
        self.outbox1_addr = self.sep_base + 0x8838

        self.mode = mode
        self.ool_max_bytes = ool_max_bytes
        if ool_endpoints is None or ool_endpoints == "none":
            self.ool_filter = set()
            self.ool_all = False
        elif ool_endpoints == "all":
            self.ool_filter = None
            self.ool_all = True
        else:
            self.ool_filter = {ep.strip() for ep in ool_endpoints if ep.strip()}
            self.ool_all = False

        if sink is not None:
            self.sink = sink
        else:
            if out_dir is None:
                out_dir = f"sep-capture-{time.strftime('%Y%m%d-%H%M%S')}"
            self.sink = _EventSink(out_dir)

        self.dart_reader = _DARTReader(hv.u, "/arm-io/dart-sep", stream=0)

        self.ep_names = {
            0xFF: "ROM ",
            0xFE: "SHM ",
            0xFD: "DISC",
        }
        self.ep_disc_info = {}
        # ep -> {"in_size": int, "in_iova": int, "out_size": int, "out_iova": int}
        self.ool_map = {}
        # (ep, "in"|"out") -> last raw bytes snapshot for change detection
        self._ool_prev = {}
        self._ool_pending_tx = {}

        # Optional offline Gigalocker UUID index for correlating xarm/xars payloads
        self.gl_uuid_map = {}
        if gigalocker_path:
            self._load_gigalocker_index(gigalocker_path)

        self.tx_count = 0
        self.rx_count = 0

    def _load_gigalocker_index(self, path):
        raw = Path(path).read_bytes()
        parsed = parse_gigalocker(raw)
        for slot in parsed["slots"]:
            self.gl_uuid_map[bytes.fromhex(slot["uuid_hex"])] = slot
        (self.sink.out_dir / "gigalocker-index.json").write_text(
            json.dumps(parsed, indent=2) + "\n"
        )
        print(
            f"[SEP] Loaded Gigalocker index from {path}: "
            f"{parsed['slots_populated']}/{parsed['slots_scanned']} slots populated",
            flush=True,
        )

    def start(self):
        # Trap ONLY INBOX0/1 writes and OUTBOX0/1 reads.
        # INBOX_CTRL/OUTBOX_CTRL polling stays untraced so macOS never stalls.
        # In SYNC mode, handle_vm_hook_mapped reads OUTBOX0 exactly once and
        # hands that value to macOS + our callback; we NEVER read OUTBOX directly.
        self.hv.add_tracer(
            irange(self.inbox0_addr, 16),
            "SEP_INBOX",
            self.mode,
            read=None,
            write=self._evt_inbox,
        )
        self.hv.add_tracer(
            irange(self.outbox0_addr, 16),
            "SEP_OUTBOX",
            self.mode,
            read=self._evt_outbox,
            write=None,
        )
        self.hv.pt_update()
        self.sink.emit(
            {
                "t": self.sink.now(),
                "src": "sep",
                "event": "tracer_start",
                "mode": self.mode.name,
                "sep_base": hex(self.sep_base),
                "sep_size": hex(self.sep_size),
                "inbox0": hex(self.inbox0_addr),
                "outbox0": hex(self.outbox0_addr),
                "ool_all": self.ool_all,
                "ool_filter": sorted(self.ool_filter) if self.ool_filter is not None else "all",
                "dart_vm_base": hex(self.dart_reader.vm_base),
            }
        )
        print(
            f"[SEP] {self.mode.name} tracer installed: INBOX={self.inbox0_addr:#x} "
            f"OUTBOX={self.outbox0_addr:#x} out={self.sink.out_dir}",
            flush=True,
        )

    def _want_ool(self, ep, ep_name):
        if self.ool_all:
            return True
        if not self.ool_filter:
            return False
        name = ep_name.strip()
        return name in self.ool_filter or f"{ep:02x}" in self.ool_filter or f"0x{ep:02x}" in self.ool_filter

    def _match_gl_uuids(self, data):
        if not self.gl_uuid_map:
            return []
        matches = []
        for raw_u, slot in self.gl_uuid_map.items():
            pos = data.find(raw_u)
            if pos != -1:
                matches.append(
                    {
                        "offset": pos,
                        "slot": slot["slot"],
                        "uuid": slot["uuid"],
                        "gl_length": slot["length"],
                    }
                )
        return matches

    def _capture_ool(self, seq, direction, ep, ep_name, mtype, tag):
        if not self._want_ool(ep, ep_name):
            return None
        info = self.ool_map.get(ep)
        if not info:
            return None

        # On TX (AP -> SEP), AP populated OOL IN; on RX (SEP -> AP), SEP populated OOL OUT.
        buf_kind = "in" if direction == "TX" else "out"
        iova = info.get(f"{buf_kind}_iova")
        size = info.get(f"{buf_kind}_size")
        if not iova or not size:
            return None

        read_size = min(size, self.ool_max_bytes)
        try:
            data = self.dart_reader.read(iova, read_size, use_cache=True)
        except Exception as exc:
            return {"kind": buf_kind, "iova": hex(iova), "size": size, "error": str(exc)}

        key = (ep, buf_kind)
        prev = self._ool_prev.get(key)
        diff = _diff_span(prev, data)
        self._ool_prev[key] = data

        nz_len = _trim_trailing_zeros(data)
        sha = hashlib.sha256(data).hexdigest()

        safe_ep = "".join(c if c.isalnum() else "_" for c in ep_name.strip()) or f"ep{ep:02x}"
        fname = f"{seq:06d}_{direction}_{safe_ep}_t{mtype:02x}_tag{tag:02x}_{buf_kind}.bin"

        # Save raw buffer whenever it changed or is non-empty on first sight.
        saved_file = None
        if diff is not None and (diff[1] > diff[0] or nz_len > 0):
            (self.sink.ool_dir / fname).write_bytes(data)
            saved_file = f"ool/{fname}"

        preview_start, preview_end = diff if diff is not None else (0, min(nz_len, 64))
        preview_bytes = data[preview_start : min(preview_end, preview_start + 64)]

        res = {
            "kind": buf_kind,
            "iova": hex(iova),
            "size": size,
            "nonzero_len": nz_len,
            "sha256": sha[:16],
            "changed": diff is not None,
        }
        if diff is not None:
            res["diff_span"] = [diff[0], diff[1]]
        if saved_file is not None:
            res["file"] = saved_file
        if preview_bytes:
            res["preview_hex"] = preview_bytes.hex()

        if ep_name.strip() in ("xarm", "xars"):
            gl_hits = self._match_gl_uuids(data)
            if gl_hits:
                res["gigalocker_matches"] = gl_hits

        return res

    def _capture_boot_shmem(self, seq, mtype, iova):
        try:
            dir_page = self.dart_reader.read(iova, 0x4000, use_cache=False)
        except Exception as exc:
            return {"iova": hex(iova), "error": str(exc)}
        fname = f"{seq:06d}_TX_SHM_t{mtype:02x}.bin"
        (self.sink.ool_dir / fname).write_bytes(dir_page)

        entries = []
        for off in range(0, 0x4000, 16):
            raw_tag = dir_page[off : off + 4]
            if raw_tag == b"llun" or raw_tag == b"\x00\x00\x00\x00":
                break
            slot_size, slot_off, unk = struct.unpack_from("<III", dir_page, off + 4)
            tag_str = raw_tag.decode("ascii", errors="replace")
            rev_str = raw_tag[::-1].decode("ascii", errors="replace")
            item = {
                "tag": tag_str,
                "name": rev_str,
                "offset": hex(slot_off),
                "slot_size": hex(slot_size),
                "unk": hex(unk),
            }
            if 0 < slot_size <= 0x100000 and slot_off >= 0x4000:
                try:
                    blob = self.dart_reader.read(iova + slot_off, slot_size, use_cache=False)
                    payload_len = struct.unpack_from("<I", blob, 0)[0] if len(blob) >= 4 else 0
                    safe_tag = "".join(c if c.isalnum() else "_" for c in tag_str)
                    efname = f"{seq:06d}_TX_SHM_{safe_tag}.bin"
                    (self.sink.ool_dir / efname).write_bytes(blob)
                    nz = _trim_trailing_zeros(blob)
                    item["payload_len"] = payload_len
                    item["nonzero_len"] = nz
                    item["sha256"] = hashlib.sha256(blob).hexdigest()[:16]
                    item["file"] = f"ool/{efname}"
                    if nz > 0:
                        item["preview_hex"] = blob[: min(nz, 64)].hex()
                except Exception as exc:
                    item["error"] = str(exc)
            entries.append(item)

        return {
            "kind": "shm",
            "iova": hex(iova),
            "size": len(dir_page),
            "nonzero_len": _trim_trailing_zeros(dir_page),
            "file": f"ool/{fname}",
            "entries": entries,
        }

    def _handle_sep_msg(self, direction, raw, evt):
        seq = self.sink.next_seq()
        msg = SEPMessage(raw)
        ep = int(msg.EP)
        tag = int(msg.TAG)
        mtype = int(msg.TYPE)
        param = int(msg.PARAM)
        data = int(msg.DATA)
        ascii_data = _u32_ascii(data)

        extra = ""
        decoded = {}
        ool_info = None

        if ep == 0xFD and direction == "RX":
            if mtype == 0:
                ep_str = ascii_data if ascii_data is not None else f"{data:08x}"
                self.ep_names[param] = ep_str
                decoded = {"op": "DISCOVER_EP", "target_ep": param, "target_name": ep_str.strip()}
                extra = f" -> DISCOVER ep={param:#04x} ({ep_str!r})"
            elif mtype == 1:
                self.ep_disc_info[param] = data
                decoded = {"op": "DISCOVER_CAPS", "target_ep": param, "caps": f"0x{data:08x}"}
                extra = f" -> CAPS ep={param:#04x} ({self.ep_names.get(param, '?').strip()})={data:#010x}"
        elif ep == 0xFF:
            table = BOOTROM_TX_NAMES if direction == "TX" else BOOTROM_RX_NAMES
            if mtype in table:
                decoded = {"op": table[mtype]}
                extra = f" ({table[mtype]})"
        elif ep == 0xFE and direction == "TX":
            iova = data << 12
            op = "SET_SHMEM" if mtype == BootRomMsg.SET_SHMEM else f"SHM_OP_{mtype:02x}"
            decoded = {"op": op, "iova": hex(iova)}
            extra = f" ({op} iova={iova:#x})"
            if data != 0 and self.ool_all:
                self.dart_reader.invalidate()
                ool_info = self._capture_boot_shmem(seq, mtype, iova)
        elif ep == 0x00:
            if direction == "TX":
                op = CNTL_TX_NAMES.get(mtype)
                if op:
                    decoded["op"] = op
                    target_name = self.ep_names.get(param, f"ep{param:02x}").strip()
                    if mtype in (0x02, 0x03, 0x04, 0x05):
                        entry = self.ool_map.setdefault(param, {})
                        decoded["target_ep"] = param
                        decoded["target_name"] = target_name
                        if mtype == 0x04:
                            entry["in_size"] = data
                            extra = f" (OOL_IN_SIZE {target_name}={data:#x})"
                        elif mtype == 0x02:
                            iova = data << 12
                            entry["in_iova"] = iova
                            self.dart_reader.invalidate(iova)
                            self._ool_prev.pop((param, "in"), None)
                            decoded["iova"] = hex(iova)
                            extra = f" (OOL_IN_ADDR {target_name}={iova:#x})"
                        elif mtype == 0x05:
                            entry["out_size"] = data
                            extra = f" (OOL_OUT_SIZE {target_name}={data:#x})"
                        elif mtype == 0x03:
                            iova = data << 12
                            entry["out_iova"] = iova
                            self.dart_reader.invalidate(iova)
                            self._ool_prev.pop((param, "out"), None)
                            decoded["iova"] = hex(iova)
                            extra = f" (OOL_OUT_ADDR {target_name}={iova:#x})"
                    else:
                        extra = f" ({op})"
            else:
                op = CNTL_RX_NAMES.get(mtype)
                if op:
                    decoded["op"] = op
        else:
            ep_name_cur = self.ep_names.get(ep, f"ep{ep:02x}")
            # xarm type=0x1d carries a 4CC unlock tag across (DATA[23:0], PARAM)
            if ep_name_cur.strip() == "xarm" and direction == "RX" and mtype == 0x1D:
                unlock_raw = ((data & 0xFFFFFF) << 8) | param
                unlock_str = _u32_ascii(unlock_raw)
                if unlock_str is not None:
                    decoded = {"op": "UNLOCK_NOTIFY", "target_name": unlock_str.strip()}
                    extra = f" (UNLOCK '{unlock_str}')"
            ool_info = self._capture_ool(seq, direction, ep, ep_name_cur, mtype, tag)
            if ool_info and ool_info.get("file"):
                span = ool_info.get("diff_span", [0, 0])
                extra += f" [ool:{ool_info['kind']} {span[0]:#x}..{span[1]:#x} -> {ool_info['file']}]"
                if "gigalocker_matches" in ool_info:
                    slots = [f"slot{m['slot']}({m['uuid'][:8]})" for m in ool_info["gigalocker_matches"]]
                    extra += f" GL={','.join(slots)}"
            elif ool_info and "error" in ool_info:
                extra += f" [ool_err:{ool_info['error']}]"

        ep_name = self.ep_names.get(ep, f"ep{ep:02x}")
        dt = self.sink.now()

        rec = {
            "seq": seq,
            "t": dt,
            "src": "sep",
            "dir": direction,
            "addr": hex(evt.addr),
            "raw": f"0x{raw:016x}",
            "ep": ep,
            "ep_name": ep_name.strip(),
            "tag": tag,
            "type": mtype,
            "param": param,
            "data": f"0x{data:08x}",
        }
        if ascii_data is not None and data != 0:
            rec["data_ascii"] = ascii_data
        if decoded:
            rec["decoded"] = decoded
        if ool_info is not None:
            rec["ool"] = ool_info

        self.sink.emit(rec)

        if self.verbose >= 1:
            # Skip noisy cntl RNG replies at verbose=1 unless verbose >= 2
            if self.verbose == 1 and ep == 0x00 and mtype in (0x36, 0x01):
                return
            arrow = "->" if direction == "TX" else "<-"
            print(
                f"[SEP {dt:8.3f}s #{seq:05d}] {arrow} {ep_name:>4s}({ep:02x}) "
                f"tag={tag:02x} type={mtype:02x} param={param:02x} "
                f"data={data:08x}{extra}",
                flush=True,
            )

    def _evt_inbox(self, evt):
        if evt.addr == self.inbox0_addr:
            self.tx_count += 1
            self._handle_sep_msg("TX", evt.data, evt)
        elif evt.addr == self.inbox1_addr and evt.data != 0:
            self.sink.emit(
                {
                    "seq": self.sink.next_seq(),
                    "t": self.sink.now(),
                    "src": "sep",
                    "dir": "TX1",
                    "addr": hex(evt.addr),
                    "raw": f"0x{evt.data:016x}",
                }
            )

    def _evt_outbox(self, evt):
        if evt.addr == self.outbox0_addr:
            self.rx_count += 1
            self._handle_sep_msg("RX", evt.data, evt)
        elif evt.addr == self.outbox1_addr and evt.data != 0:
            self.sink.emit(
                {
                    "seq": self.sink.next_seq(),
                    "t": self.sink.now(),
                    "src": "sep",
                    "dir": "RX1",
                    "addr": hex(evt.addr),
                    "raw": f"0x{evt.data:016x}",
                }
            )


class _SIOMessage(Register64):
    EP = 7, 0
    TAG = 13, 8
    TYPE = 23, 16
    PARAM = 31, 24
    DATA = 63, 32


class MesaSensorTracer(Tracer):
    """
    SoC-portable (M1-M5) passive tracer for the Touch ID (biosensor,mesa)
    sensor path: dynamically discovers GPIO power/IRQ pins, SPI controller,
    and SIO DMA TX/RX channels from the ADT and logs all events onto the
    same EventSink timeline as SEPTracer.
    """

    SIO_EP = 0x20
    SIO_MSG_SETUP = 0x03
    SIO_MSG_ISSUE = 0x06
    SIO_MSG_REPORT = 0x68
    SIO_DESC_BASE_OFF = 0x38
    SIO_DESC_SIZE = 48

    def __init__(
        self,
        hv,
        sink,
        trace_gpio=True,
        trace_spi=True,
        trace_sio=True,
        sio_mode=TraceMode.SYNC,
        verbose=1,
    ):
        super().__init__(hv, verbose=verbose)
        self.sink = sink
        self.trace_gpio = trace_gpio
        self.trace_spi = trace_spi
        self.trace_sio = trace_sio
        self.sio_mode = sio_mode

        self.mesa_node = None
        self.spi_node = None
        self.phandle_map = {}
        self.gpio_watches = {}  # addr -> (node_name, pin, label)
        self.spi_base = None
        self.spi_size = None
        self.spi_reg_names = {}
        self.sio_channels = set()
        self.sio_base = None
        self.sio_dart = None
        self.sio_shmem_iova = None
        self.sio_pending_slots = {}  # (ch, tag) -> (iova, size)

        self._discover_from_adt()

    def _discover_from_adt(self):
        for node in self.hv.adt.walk_tree():
            ph = getattr(node, "AAPL,phandle", None)
            if ph is not None:
                self.phandle_map[ph] = node
            try:
                if node.compatible[0] == "biosensor,mesa":
                    self.mesa_node = node
                    self.spi_node = node._parent
            except (AttributeError, IndexError):
                pass

        if self.mesa_node is None or self.spi_node is None:
            return

        self.spi_base, self.spi_size = self.spi_node.get_reg(0)
        for off, (name, _) in SPIRegs._addrmap.items():
            if isinstance(off, int):
                self.spi_reg_names[off] = name

        # Discover Mesa IRQ GPIO pin from interrupt-parent + interrupts
        irq_parent = getattr(self.mesa_node, "interrupt-parent", None)
        irqs = getattr(self.mesa_node, "interrupts", None)
        if irq_parent in self.phandle_map and irqs:
            gnode = self.phandle_map[irq_parent]
            try:
                gbase, _ = gnode.get_reg(0)
                pin = int(irqs[0])
                self.gpio_watches[gbase + pin * 4] = (gnode.name, pin, "mesa_irq")
            except Exception:
                pass

        # Discover Mesa power GPIO pin from function-mesa_pwr
        pwr_fn = self.mesa_node._properties.get("function-mesa_pwr")
        if pwr_fn is None:
            pwr_fn = getattr(self.mesa_node, "function-mesa_pwr", None)
        self.mesa_pwr_info = None
        if pwr_fn is not None and hasattr(pwr_fn, "phandle") and hasattr(pwr_fn, "args"):
            gnode = self.phandle_map.get(pwr_fn.phandle)
            self.mesa_pwr_info = {
                "target": gnode.name if gnode is not None else pwr_fn.phandle,
                "func": getattr(pwr_fn, "name", None),
                "args": [hex(int(a)) for a in pwr_fn.args],
            }
            if gnode is not None and getattr(pwr_fn, "name", None) == "GPIO" and len(pwr_fn.args) >= 1:
                try:
                    gbase, _ = gnode.get_reg(0)
                    pin = int(pwr_fn.args[0])
                    self.gpio_watches[gbase + pin * 4] = (gnode.name, pin, "mesa_pwr")
                except Exception:
                    pass

        # Discover SPI2 SIO DMA TX/RX channel numbers from spi_node.dma-channels
        dma_ch = getattr(self.spi_node, "dma-channels", None)
        if isinstance(dma_ch, (bytes, bytearray)) and len(dma_ch) >= 36:
            tx_ch = struct.unpack_from("<I", dma_ch, 0)[0]
            rx_ch = struct.unpack_from("<I", dma_ch, 32)[0]
            if tx_ch != 0 or rx_ch != 0:
                self.sio_channels = {tx_ch, rx_ch}

        try:
            self.sio_base, _ = self.hv.adt["/arm-io/sio"].get_reg(0)
            self.sio_dart = _DARTReader(self.hv.u, "/arm-io/dart-sio", stream=0)
        except Exception:
            self.sio_base = None

    @property
    def present(self):
        return self.mesa_node is not None

    def start(self):
        if not self.present:
            print("[MESA] No biosensor,mesa node in ADT; skipping Mesa tracer", flush=True)
            return

        if self.trace_gpio:
            for addr, (gname, pin, label) in self.gpio_watches.items():
                self.hv.add_tracer(
                    irange(addr, 4),
                    f"MESA_GPIO_{label}",
                    TraceMode.ASYNC,
                    read=self._evt_gpio,
                    write=self._evt_gpio,
                )

        if self.trace_spi and self.spi_base is not None:
            # Trace SPI control/status/TX/RX/DMA registers asynchronously
            self.hv.add_tracer(
                irange(self.spi_base, 0x200),
                "MESA_SPI",
                TraceMode.ASYNC,
                read=self._evt_spi,
                write=self._evt_spi,
            )

        if self.trace_sio and self.sio_base is not None and self.sio_channels:
            self.sio_in0 = self.sio_base + 0x8800
            self.sio_in1 = self.sio_base + 0x8808
            self.sio_out0 = self.sio_base + 0x8830
            self.sio_out1 = self.sio_base + 0x8838
            self._last_sio_in0 = 0
            self._last_sio_out0 = 0
            self.hv.add_tracer(
                irange(self.sio_in0, 16),
                "MESA_SIO_INBOX",
                self.sio_mode,
                read=None,
                write=self._evt_sio_in,
            )
            self.hv.add_tracer(
                irange(self.sio_out0, 16),
                "MESA_SIO_OUTBOX",
                self.sio_mode,
                read=self._evt_sio_out,
                write=None,
            )

        self.hv.pt_update()
        pins_desc = {label: f"{g}:{pin:#x}" for (g, pin, label) in self.gpio_watches.values()}
        ch_desc = sorted(hex(c) for c in self.sio_channels)
        self.sink.emit(
            {
                "t": self.sink.now(),
                "src": "mesa",
                "event": "tracer_start",
                "spi_node": self.spi_node.name,
                "spi_base": hex(self.spi_base) if self.spi_base else None,
                "gpio_pins": pins_desc,
                "mesa_pwr": self.mesa_pwr_info,
                "sio_channels": ch_desc,
                "trace_gpio": self.trace_gpio,
                "trace_spi": self.trace_spi,
                "trace_sio": self.trace_sio and bool(self.sio_channels),
            }
        )
        print(
            f"[MESA] Tracer installed: spi={self.spi_node.name}({self.spi_base:#x}) "
            f"gpio={pins_desc} sio_ch={ch_desc}",
            flush=True,
        )

    def _evt_gpio(self, evt):
        info = self.gpio_watches.get(evt.addr)
        if not info:
            return
        gname, pin, label = info
        reg = R_PIN(evt.data)
        rw = "W" if evt.flags.WRITE else "R"
        dt = self.sink.now()
        seq = self.sink.next_seq()
        self.sink.emit(
            {
                "seq": seq,
                "t": dt,
                "src": "mesa_gpio",
                "rw": rw,
                "gpio": gname,
                "pin": pin,
                "label": label,
                "val": f"0x{evt.data:08x}",
                "mode": int(reg.MODE),
                "data": int(reg.DATA),
            }
        )
        if self.verbose >= 1 and rw == "W":
            print(f"[MESA {dt:8.3f}s #{seq:05d}] GPIO {label}({pin:#x}) {rw} {reg!s}", flush=True)

    def _evt_spi(self, evt):
        off = evt.addr - self.spi_base
        rname = self.spi_reg_names.get(off, f"0x{off:02x}")
        rw = "W" if evt.flags.WRITE else "R"
        # Skip noisy STATUS polling reads unless verbose >= 3
        if rw == "R" and rname in ("STATUS", "FIFOSTAT", "XFSTATUS", "IF_FIFO", "IF_XFER") and self.verbose < 3:
            return
        self.sink.emit(
            {
                "seq": self.sink.next_seq(),
                "t": self.sink.now(),
                "src": "mesa_spi",
                "rw": rw,
                "reg": rname,
                "off": hex(off),
                "val": f"0x{evt.data:08x}",
            }
        )

    def _dump_sio_desc(self, seq, direction, ch, tag, slot_val):
        if self.sio_shmem_iova is None or self.sio_dart is None:
            return None
        slot_idx = slot_val // 4
        desc_addr = self.sio_shmem_iova + self.SIO_DESC_BASE_OFF + slot_idx * self.SIO_DESC_SIZE
        try:
            desc_raw = self.sio_dart.read(desc_addr, self.SIO_DESC_SIZE, use_cache=False)
            _, flag, unk, buf_iova, buf_size, _, _, _ = struct.unpack("<IIQQIIQQ", desc_raw)
        except Exception as exc:
            return {"desc_addr": hex(desc_addr), "error": str(exc)}

        if buf_iova <= 0xFFF or buf_size == 0 or buf_size > 0x100000:
            return {"desc_addr": hex(desc_addr), "buf_iova": hex(buf_iova), "size": buf_size}

        if direction == "TX":
            self.sio_pending_slots[(ch, tag)] = (buf_iova, buf_size)
            # Only dump TX payload on TX (MEM_TO_DEV); RX buffer isn't filled until REPORT
            if (ch & 1) == 1:
                return {"desc_addr": hex(desc_addr), "buf_iova": hex(buf_iova), "size": buf_size, "deferred": True}

        try:
            payload = self.sio_dart.read(buf_iova, buf_size, use_cache=False)
        except Exception as exc:
            return {"buf_iova": hex(buf_iova), "size": buf_size, "error": str(exc)}

        fname = f"{seq:06d}_mesa_sio_{direction}_ch{ch:02x}_tag{tag:02x}_{buf_size}B.bin"
        (self.sink.mesa_dir / fname).write_bytes(payload)
        return {
            "buf_iova": hex(buf_iova),
            "size": buf_size,
            "sha256": hashlib.sha256(payload).hexdigest()[:16],
            "file": f"mesa/{fname}",
            "preview_hex": payload[:64].hex(),
        }

    def _evt_sio_in(self, evt):
        if evt.addr == self.sio_in0:
            self._last_sio_in0 = evt.data
            return
        if evt.addr != self.sio_in1:
            return
        if (evt.data & 0xFF) != self.SIO_EP:
            return
        msg = _SIOMessage(self._last_sio_in0)
        ch = int(msg.EP)
        tag = int(msg.TAG)
        mtype = int(msg.TYPE)
        param = int(msg.PARAM)
        data = int(msg.DATA)

        if ch == 0 and mtype == self.SIO_MSG_SETUP and param == 0x1:
            self.sio_shmem_iova = data << 12
            if self.sio_dart:
                self.sio_dart.invalidate()
            return

        if ch not in self.sio_channels:
            return

        seq = self.sink.next_seq()
        dt = self.sink.now()
        dma = None
        if mtype == self.SIO_MSG_ISSUE:
            dma = self._dump_sio_desc(seq, "TX", ch, tag, data)
        rec = {
            "seq": seq,
            "t": dt,
            "src": "mesa_sio",
            "dir": "TX",
            "ch": ch,
            "tag": tag,
            "type": mtype,
            "param": param,
            "data": f"0x{data:08x}",
        }
        if dma:
            rec["dma"] = dma
        self.sink.emit(rec)
        if self.verbose >= 1 and dma and "file" in dma:
            print(
                f"[MESA {dt:8.3f}s #{seq:05d}] SIO TX ch={ch:#x} size={dma['size']} -> {dma['file']}",
                flush=True,
            )

    def _evt_sio_out(self, evt):
        if evt.addr == self.sio_out0:
            self._last_sio_out0 = evt.data
            return
        if evt.addr != self.sio_out1:
            return
        if (evt.data & 0xFF) != self.SIO_EP:
            return
        msg = _SIOMessage(self._last_sio_out0)
        ch = int(msg.EP)
        tag = int(msg.TAG)
        mtype = int(msg.TYPE)
        param = int(msg.PARAM)
        data = int(msg.DATA)

        if ch not in self.sio_channels:
            return

        seq = self.sink.next_seq()
        dt = self.sink.now()
        dma = None
        if mtype == self.SIO_MSG_REPORT and (ch & 1) == 1:
            pending = self.sio_pending_slots.pop((ch, tag), None)
            if pending is not None and self.sio_dart is not None:
                buf_iova, buf_size = pending
                try:
                    payload = self.sio_dart.read(buf_iova, buf_size, use_cache=False)
                    fname = f"{seq:06d}_mesa_sio_RX_ch{ch:02x}_tag{tag:02x}_{buf_size}B.bin"
                    (self.sink.mesa_dir / fname).write_bytes(payload)
                    dma = {
                        "buf_iova": hex(buf_iova),
                        "size": buf_size,
                        "sha256": hashlib.sha256(payload).hexdigest()[:16],
                        "file": f"mesa/{fname}",
                        "preview_hex": payload[:64].hex(),
                    }
                except Exception as exc:
                    dma = {"buf_iova": hex(buf_iova), "size": buf_size, "error": str(exc)}

        rec = {
            "seq": seq,
            "t": dt,
            "src": "mesa_sio",
            "dir": "RX",
            "ch": ch,
            "tag": tag,
            "type": mtype,
            "param": param,
            "data": f"0x{data:08x}",
        }
        if dma:
            rec["dma"] = dma
        self.sink.emit(rec)
        if self.verbose >= 1 and dma and "file" in dma:
            print(
                f"[MESA {dt:8.3f}s #{seq:05d}] SIO RX ch={ch:#x} size={dma['size']} -> {dma['file']}",
                flush=True,
            )
