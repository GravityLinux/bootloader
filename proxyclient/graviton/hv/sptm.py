# SPDX-License-Identifier: GPL-2.0-or-later
"""
M4+ SPTM / ExclaveOS / XNU guest stack loader and CTRR helpers.

Loads unmodified SPTM, optional TXM, optional ExclaveCore/cL4, and XNU
kernelcache into guest physical memory in iBoot's CTRR-contiguous layout,
installs AMCC CTRR hooks, and seeds virtual ACC CTRR/CTXR shadows.
"""

import ctypes
import io
import secrets
import shutil
import struct
import subprocess
import sys

from ..adt import ADTNode
from ..macho import MachO, MachOLoadCmdType
from ..utils import align, align_up, irange
from .types import TraceMode


def _set_mm_region(hv, name, addr, size):
    mm = hv.adt["chosen"]["memory-map"]
    mm._properties[name] = struct.pack("<2Q", addr, size)
    mm._types.pop(name, None)

def _mm_bounds(hv, name):
    mm = hv.adt["chosen"]["memory-map"]
    raw = mm._properties.get(name)
    if isinstance(raw, bytes) and len(raw) == 16:
        return struct.unpack("<2Q", raw)
    if isinstance(raw, (list, tuple)) and len(raw) == 2:
        return raw[0], raw[1]
    return None

def _seg_range(segs, vmin, names):
    matched = [s for s in segs if s.segname in names]
    if not matched:
        return None
    start = min(s.vmaddr for s in matched) - vmin
    end = max(s.vmaddr + s.vmsize for s in matched) - vmin
    return start, align(end - start)

def _maybe_decompress_lzfse(payload):
    if payload[:4] not in (b"bvx2", b"bvx1", b"bvx-", b"bvxn"):
        return payload

    try:
        import lzfse
        return lzfse.decompress(payload)
    except ImportError:
        pass

    if sys.platform == "darwin":
        lib = ctypes.CDLL("/usr/lib/libcompression.dylib")
        lib.compression_decode_buffer.argtypes = [
            ctypes.c_char_p, ctypes.c_size_t,
            ctypes.c_char_p, ctypes.c_size_t,
            ctypes.c_void_p, ctypes.c_int,
        ]
        lib.compression_decode_buffer.restype = ctypes.c_size_t
        cap = max(len(payload) * 16, 16 * 1024 * 1024)
        dst = ctypes.create_string_buffer(cap)
        n = lib.compression_decode_buffer(dst, cap, payload, len(payload), None, 0x801)
        if n == 0 or n == cap:
            raise RuntimeError(f"LZFSE decompression failed (n={n}, cap={cap})")
        return dst.raw[:n]

    lzfse_bin = shutil.which("lzfse")
    if lzfse_bin:
        res = subprocess.run(
            [lzfse_bin, "-decode"], input=payload, capture_output=True, check=True
        )
        return res.stdout

    raise RuntimeError(
        "LZFSE-compressed payload requires macOS libcompression, the 'pylzfse' "
        "Python package, or the 'lzfse' CLI tool in PATH."
    )

def _load_unpatched_macho_blob(hv, path, label):
    raw = path.read_bytes()
    fourcc, payload = hv._maybe_unwrap_im4p(raw)
    if fourcc:
        print(f"[sptm] Unwrapped {label} ({fourcc}, 0x{len(payload):x} bytes)")
    payload = _maybe_decompress_lzfse(payload)
    macho = MachO(io.BytesIO(payload))
    image = macho.prepare_image(verbose=hv.verbose)
    entry_off = macho.entry - macho.vmin
    segs = [cmd.args for cmd in macho.get_cmds(MachOLoadCmdType.SEGMENT_64)]
    return macho, image, entry_off, segs

def _parse_exclave_bundle(hv, bundle_path):
    raw_bund = bundle_path.read_bytes()
    if raw_bund[8:12] in (b"BUND", b"DNUB"):
        bundle = bytearray(raw_bund)
    else:
        fourcc, payload = hv._maybe_unwrap_im4p(raw_bund)
        if fourcc is None or payload[8:12] not in (b"BUND", b"DNUB"):
            raise RuntimeError("Expected raw BUND or IM4P/IMG4 ExclaveCore bundle")
        print(f"[sptm] Unwrapped ExclaveCore bundle ({fourcc}, 0x{len(payload):x} bytes)")
        bundle = bytearray(payload)

    marker = bundle.find(b"__MACHO__TEXTOFF")
    if marker < 0:
        raise RuntimeError("Could not find Type-4 BUND DER metadata in ExclaveCore bundle")
    der_off = None
    for cand in range(max(0, marker - 0x4000), marker):
        if bundle[cand] == 0x30 and bundle[cand + 1] in (0x82, 0x83):
            n = bundle[cand + 1] & 0x7f
            l = int.from_bytes(bundle[cand + 2:cand + 2 + n], "big")
            if cand + 2 + n + l > marker and cand + 2 + n + l <= len(bundle):
                der_off = cand
                break
    if der_off is None:
        raise RuntimeError("Could not locate DER sequence start in ExclaveCore bundle")

    _, der_body, _ = hv._der_read(bundle, der_off)
    top_kids = hv._der_children(der_body)
    data_offs, le_offs, le_ends = [], [], []
    kern_hdr_off = None
    kernel_name_int = int.from_bytes(b"kernel", "big")

    for _, comp_body in hv._der_children(top_kids[4][1]):
        comp_kids = hv._der_children(comp_body)
        kv = {}
        for _, pair_body in hv._der_children(comp_kids[1][1]):
            pk = hv._der_children(pair_body)
            k = pk[0][1].decode("ascii")
            v = (
                int.from_bytes(pk[1][1], "big")
                if pk[1][0] == 2
                else pk[1][1].decode("ascii", errors="replace")
            )
            kv[k] = v
        if kv.get("__COMPONENTNAME") in ("kernel", kernel_name_int):
            kern_hdr_off = kv.get("__MACHOHEADEROFF")
        if "__MACHO__DATAOFF" in kv:
            data_offs.append(kv["__MACHO__DATAOFF"])
        if "__MACHO__LINKEDITOFF" in kv:
            le_offs.append(kv["__MACHO__LINKEDITOFF"])
            le_ends.append(kv["__MACHO__LINKEDITOFF"] + kv.get("__MACHO__LINKEDITSZ", 0))
        if "__MACHO__PDATAOFF" in kv:
            le_ends.append(kv["__MACHO__PDATAOFF"] + kv.get("__MACHO__PDATASZ", 0))

    rw_off = min(data_offs)
    le_off = min(le_offs)
    ro_off = max(le_ends)
    bund_end = align(len(bundle))
    if len(bundle) < bund_end:
        bundle.extend(b"\x00" * (bund_end - len(bundle)))

    # macOS 26.6+ bundles may omit __MACHOHEADEROFF; scan the RO metadata tail.
    if kern_hdr_off is None:
        for cand in range(ro_off, len(bundle), 4):
            if bundle[cand:cand + 4] != b"\xcf\xfa\xed\xfe":
                continue
            img = MachO(io.BytesIO(bytes(bundle[cand:])))
            if img.entry is not None and img.entry >= 0xffff000000000000:
                kern_hdr_off = cand
                break
    assert kern_hdr_off is not None, "Could not locate cL4 kernel Mach-O header in bundle"

    magic, _, _, _, ncmds, _, _, _ = struct.unpack_from("<8I", bundle, kern_hdr_off)
    assert magic == 0xfeedfacf, f"Bad cL4 kernel Mach-O magic {magic:#x}"
    pos = kern_hdr_off + 32
    cl4_virt = cl4_entry = None
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from("<2I", bundle, pos)
        if cmd == 0x19:
            segname, vmaddr, _ = struct.unpack_from("<16s2Q", bundle, pos + 8)
            if segname.startswith(b"__TEXT\x00"):
                cl4_virt = vmaddr
        elif cmd == 0x05:
            regs = struct.unpack_from("<33Q", bundle, pos + 16)
            cl4_entry = regs[32]
        pos += cmdsize
    assert cl4_virt is not None and cl4_entry is not None

    return bundle, rw_off, le_off, ro_off, bund_end, cl4_virt, cl4_entry

def load_sptm_stack(hv, kernel_stream, sptm_path, txm_path=None, exclave_paths=None, symfile=None):
    """
    Load unmodified XNU + optional TXM + SPTM + optional ExclaveCore in
    iBoot's contiguous CTRR physical layout:
      TXM-(ro,rx,bx) -> TrustCache -> BootKC-(rx,bx,ro,rs) -> CL4-(rx,ro)
      -> DeviceTree -> SPTM-(ro,rx,rm,rw,le) -> BootKC-(rw,le)
      -> CL4-(rw,le,dummypage,catalogs) -> TXM-(rw,le) -> SEPFW -> preoslog -> BootArgs
    """
    hv.xnu_mode = True
    hv.macho = kc_macho = MachO(kernel_stream)
    if "com.apple.kernel" in kc_macho.subfiles:
        kc_macho.add_fileset_symbols("com.apple.kernel")
    if symfile is not None:
        syms = MachO(symfile)
        kc_macho.add_symbols("com.apple.kernel", syms)
    hv._load_macho_symbols()

    print("[sptm] Preparing unpatched XNU kernelcache...")
    kc_image = kc_macho.prepare_image(verbose=hv.verbose)
    kc_segs = [cmd.args for cmd in kc_macho.get_cmds(MachOLoadCmdType.SEGMENT_64)]
    kc_entry_off = kc_macho.entry - kc_macho.vmin

    txm_info = _load_unpatched_macho_blob(hv, txm_path, "TXM") if txm_path else None

    sepfw_start, sepfw_length = hv.u.adt["chosen"]["memory-map"].SEPFW
    tc_start, tc_size = hv.u.adt["chosen"]["memory-map"].TrustCache
    if hasattr(hv.u.adt["chosen"]["memory-map"], "preoslog"):
        preoslog_start, preoslog_size = hv.u.adt["chosen"]["memory-map"].preoslog
    else:
        preoslog_size = 0

    hv.phys_base = phys_base = align_up(hv.u.heap_top, 32 << 20)
    hv.ram_base = phys_base & ~0xffffffff
    hv.ram_size = hv.u.ba.mem_size_actual
    mem_top = hv.u.ba.phys_base + hv.u.ba.mem_size
    mem_size = mem_top - phys_base

    hv.tba.mem_size = mem_size
    hv.tba.phys_base = phys_base
    hv.tba.virt_base = 0xfffffe0010000000 + (phys_base & (32 * 1024 * 1024 - 1))

    print(f"Physical memory: 0x{phys_base:x} .. 0x{mem_top:x}")
    print("Mapping guest physical memory...")
    hv.add_tracer(
        irange(hv.ram_base, hv.u.ba.phys_base - hv.ram_base),
        "RAM-LOW",
        TraceMode.OFF,
    )
    hv.add_tracer(
        irange(phys_base, hv.u.ba.mem_size_actual - phys_base + hv.ram_base),
        "RAM-HIGH",
        TraceMode.OFF,
    )
    hv.unmap_carveouts()

    cursor = phys_base + (16 << 20)

    # 1. TXM immutable CTRR regions (ro, rx, bx) immediately before TrustCache
    txm_rw_blob = b""
    txm_rw_segs = None
    if txm_info is not None:
        txm_macho, txm_image, txm_entry_off, txm_segs = txm_info
        txm_imm_end = 0
        for names in (("__TEXT", "__DATA_CONST"), ("__TEXT_EXEC",), ("__TEXT_BOOT_EXEC",)):
            rng = _seg_range(txm_segs, txm_macho.vmin, names)
            if rng is not None:
                txm_imm_end = max(txm_imm_end, rng[0] + rng[1])

        txm_imm_pa = cursor
        txm_imm_data = txm_image[:txm_imm_end]
        print(f"[sptm] Loading TXM immutable (ro/rx/bx) at PA 0x{txm_imm_pa:x} (size 0x{len(txm_imm_data):x})")
        hv.u.compressed_writemem(txm_imm_pa, txm_imm_data, True)
        hv.p.dc_cvau(txm_imm_pa, align(len(txm_imm_data)))
        hv.p.ic_ivau(txm_imm_pa, align(len(txm_imm_data)))
        for prop, names in (
            ("TXM-ro", ("__TEXT", "__DATA_CONST")),
            ("TXM-rx", ("__TEXT_EXEC",)),
            ("TXM-bx", ("__TEXT_BOOT_EXEC",)),
        ):
            rng = _seg_range(txm_segs, txm_macho.vmin, names)
            if rng is not None:
                off, sz = rng
                _set_mm_region(hv, prop, txm_imm_pa + off, sz)
                print(f"[sptm]   {prop:12s}: 0x{txm_imm_pa + off:x} (size 0x{sz:x})")
        txm_va = txm_imm_pa - phys_base + hv.tba.virt_base
        _set_mm_region(hv, "TXM-virt", txm_va, 0)
        _set_mm_region(hv, "TXM-entry", txm_va + txm_entry_off, 0)
        _set_mm_region(hv, "TXM", txm_imm_pa, align(len(txm_image)))
        _set_mm_region(hv, "TrustedExecutionMonitor", txm_imm_pa, align(len(txm_image)))
        cursor += align(txm_imm_end)
        txm_rw_blob = txm_image[txm_imm_end:]
        txm_rw_segs = (txm_macho, txm_segs, txm_imm_end)

    # 2. TrustCache immediately after TXM-bx
    tc_base = cursor
    tc_alloc = align(tc_size)
    print(f"Copying TrustCache (0x{tc_size:x} bytes) to 0x{tc_base:x}...")
    hv.p.memcpy8(tc_base, tc_start, tc_size)
    cursor += tc_alloc

    # 3. BootKC immutable CTRR segments (rx, bx, ro, rs)
    kc_rx_rng = _seg_range(kc_segs, kc_macho.vmin, ("__TEXT_EXEC",))
    kc_bx_rng = _seg_range(kc_segs, kc_macho.vmin, ("__TEXT_BOOT_EXEC",))
    kc_ro_rng = _seg_range(kc_segs, kc_macho.vmin, ("__TEXT", "__PRELINK_TEXT", "__DATA_CONST"))
    kc_rs_rng = _seg_range(kc_segs, kc_macho.vmin, ("__DATA_SPTM",))
    kc_rw_rng = _seg_range(kc_segs, kc_macho.vmin, ("__PRELINK_INFO", "__DATA"))
    kc_le_rng = _seg_range(kc_segs, kc_macho.vmin, ("__LINKEDIT",))

    def place_kc_chunk(prop, rng):
        nonlocal cursor
        if rng is None:
            _set_mm_region(hv, prop, cursor, 0)
            return cursor
        off, sz = rng
        pa = cursor
        chunk = kc_image[off:off + sz]
        print(f"[sptm]   {prop:12s}: 0x{pa:x} (size 0x{sz:x}, img_off 0x{off:x})")
        hv.u.compressed_writemem(pa, chunk, True)
        hv.p.dc_cvau(pa, sz)
        hv.p.ic_ivau(pa, sz)
        _set_mm_region(hv, prop, pa, sz)
        cursor += sz
        return pa

    print(f"Loading kernel image CTRR segments (rx/bx/ro/rs) starting at 0x{cursor:x}...")
    kc_rx_pa = place_kc_chunk("BootKC-rx", kc_rx_rng)
    kc_bx_pa = place_kc_chunk("BootKC-bx", kc_bx_rng)
    kc_ro_pa = place_kc_chunk("BootKC-ro", kc_ro_rng)
    place_kc_chunk("BootKC-rs", kc_rs_rng)

    # 4. CL4 immutable CTRR segments (CL4-rx, CL4-ro) immediately after BootKC-rs
    cl4_deferred = None
    if exclave_paths is not None:
        bundle_path, trustcache_path, catalog_path = exclave_paths
        bundle, rw_off, le_off, ro_off, bund_end, cl4_virt, cl4_entry = (
            _parse_exclave_bundle(hv, bundle_path)
        )

        cl4_rx_pa = cursor
        cl4_rx_sz = rw_off
        print(f"[sptm]   {'CL4-rx':12s}: 0x{cl4_rx_pa:x} (size 0x{cl4_rx_sz:x})")
        hv.u.compressed_writemem(cl4_rx_pa, bytes(bundle[0:rw_off]), True)
        hv.p.dc_cvau(cl4_rx_pa, cl4_rx_sz)
        hv.p.ic_ivau(cl4_rx_pa, cl4_rx_sz)
        _set_mm_region(hv, "CL4-rx", cl4_rx_pa, cl4_rx_sz)
        cursor += cl4_rx_sz

        cl4_ro_pa = cursor
        cl4_ro_sz = bund_end - ro_off
        print(f"[sptm]   {'CL4-ro':12s}: 0x{cl4_ro_pa:x} (size 0x{cl4_ro_sz:x})")
        hv.u.compressed_writemem(cl4_ro_pa, bytes(bundle[ro_off:bund_end]), True)
        hv.p.dc_cvau(cl4_ro_pa, cl4_ro_sz)
        _set_mm_region(hv, "CL4-ro", cl4_ro_pa, cl4_ro_sz)
        cursor += cl4_ro_sz

        _set_mm_region(hv, "CL4-entry", cl4_entry, 0)
        _set_mm_region(hv, "CL4-virt", cl4_virt, 0)
        cl4_deferred = (bundle, cl4_rx_pa, rw_off, le_off, trustcache_path, catalog_path)

    # 5. DeviceTree immediately after CL4-ro
    hv.adt_base = cursor
    hv.adt_alloc_size = align(hv.u.ba.devtree_size) + 0x4000
    print(f"[sptm]   {'DeviceTree':12s}: 0x{hv.adt_base:x} (size 0x{hv.adt_alloc_size:x})")
    cursor += hv.adt_alloc_size

    sptm_entry_pa = None
    # 6. SPTM immediately after DeviceTree in contiguous Mach-O layout
    if sptm_path is not None:
        sptm_macho, sptm_image, sptm_entry_off, sptm_segs = (
            _load_unpatched_macho_blob(hv, sptm_path, "SPTM")
        )
        sptm_pa = cursor
        sptm_size = align(len(sptm_image))
        sptm_entry_pa = sptm_pa + sptm_entry_off
        sptm_va = sptm_pa - phys_base + hv.tba.virt_base
        print(f"[sptm] Loading SPTM at PA 0x{sptm_pa:x} "
              f"(size=0x{sptm_size:x}, entry_pa=0x{sptm_entry_pa:x})")
        hv.u.compressed_writemem(sptm_pa, sptm_image, True)
        hv.p.dc_cvau(sptm_pa, sptm_size)
        hv.p.ic_ivau(sptm_pa, sptm_size)
        _set_mm_region(hv, "SPTM", sptm_pa, sptm_size)
        _set_mm_region(hv, "SPTM-virt", sptm_va, 0)
        _set_mm_region(hv, "SPTM-entry", sptm_va + sptm_entry_off, 0)
        for prop, names in (
            ("SPTM-ro", ("__TEXT", "__DATA_CONST", "__LATE_CONST")),
            ("SPTM-rx", ("__TEXT_EXEC",)),
            ("SPTM-rw", ("__LAST", "__DATA", "__BOOTDATA")),
            ("SPTM-le", ("__LINKEDIT",)),
        ):
            rng = _seg_range(sptm_segs, sptm_macho.vmin, names)
            if rng is not None:
                off, sz = rng
                _set_mm_region(hv, prop, sptm_pa + off, sz)
                print(f"[sptm]   {prop:12s}: 0x{sptm_pa + off:x} (size 0x{sz:x})")
        sptm_rx_rng = _seg_range(sptm_segs, sptm_macho.vmin, ("__TEXT_EXEC",))
        if sptm_rx_rng is not None:
            sptm_rm_pa = sptm_pa + sptm_rx_rng[0] + sptm_rx_rng[1]
            _set_mm_region(hv, "SPTM-rm", sptm_rm_pa, 0)
            print(f"[sptm]   {'SPTM-rm':12s}: 0x{sptm_rm_pa:x} (size 0x0)")
        cursor += sptm_size

    # 7. BootKC mutable/LINKEDIT segments (rw, le)
    place_kc_chunk("BootKC-rw", kc_rw_rng)
    kc_le_pa = place_kc_chunk("BootKC-le", kc_le_rng)

    hv.guest_base = kc_ro_pa
    hv.entry = sptm_entry_pa
    hv.sptm_mode = True
    kc_va_base = kc_rx_pa - phys_base + hv.tba.virt_base
    _set_mm_region(hv, 
        "BootKC", kc_rx_pa, kc_le_pa + (kc_le_rng[1] if kc_le_rng else 0) - kc_rx_pa
    )
    _set_mm_region(hv, "BootKC-virt", kc_va_base, 0)
    _set_mm_region(hv, "BootKC-entry", kc_va_base + kc_entry_off, 0)

    # 8. CL4 mutable/LINKEDIT/dummypage + exclave catalogs
    if cl4_deferred is not None:
        bundle, cl4_rx_pa, rw_off, le_off, trustcache_path, catalog_path = cl4_deferred
        cursor = _load_exclave_tail(hv, 
            cursor, bundle, cl4_rx_pa, rw_off, le_off, trustcache_path, catalog_path
        )

    # 9. TXM mutable segments (rw, le)
    if txm_rw_segs is not None and len(txm_rw_blob) > 0:
        txm_macho, txm_segs, txm_imm_end = txm_rw_segs
        txm_rw_pa = cursor
        print(f"[sptm] Loading TXM mutable (rw/le) at PA 0x{txm_rw_pa:x} (size 0x{len(txm_rw_blob):x})")
        hv.u.compressed_writemem(txm_rw_pa, txm_rw_blob, True)
        hv.p.dc_cvau(txm_rw_pa, align(len(txm_rw_blob)))
        for prop, names in (("TXM-rw", ("__DATA",)), ("TXM-le", ("__LINKEDIT",))):
            rng = _seg_range(txm_segs, txm_macho.vmin, names)
            if rng is not None:
                off, sz = rng
                pa = txm_rw_pa + (off - txm_imm_end)
                _set_mm_region(hv, prop, pa, sz)
                print(f"[sptm]   {prop:12s}: 0x{pa:x} (size 0x{sz:x})")
        cursor += align(len(txm_rw_blob))

    # 10. SEPFW, preoslog, low memory-map relocations, BootArgs
    sepfw_pa = cursor
    print(f"Copying SEPFW (0x{sepfw_length:x} bytes) to 0x{sepfw_pa:x}...")
    hv.p.memcpy8(sepfw_pa, sepfw_start, sepfw_length)
    cursor += align(sepfw_length)

    preoslog_pa = cursor
    if preoslog_size:
        print(f"Copying preoslog (0x{preoslog_size:x} bytes) to 0x{preoslog_pa:x}...")
        hv.p.memcpy8(preoslog_pa, preoslog_start, preoslog_size)
        cursor += align(preoslog_size)

    # Relocate any remaining /chosen/memory-map regions below phys_base
    # (e.g. RTBuddySeg, SEPPatches, uStuff) so SPTM's frame table covers them.
    mm = hv.adt["chosen"]["memory-map"]
    for k in list(mm._properties.keys()):
        if k in ("SEPFW", "TrustCache", "DeviceTree", "BootArgs", "preoslog", "Kernel-mach_header"):
            continue
        v = mm._properties[k]
        if isinstance(v, (list, tuple)) and len(v) == 2:
            orig_pa, orig_sz = v
            if 0 < orig_pa < phys_base and orig_sz > 0 and orig_pa >= hv.ram_base:
                dst_pa = cursor
                alloc_sz = align(orig_sz)
                print(f"[sptm] Relocating {k} (0x{orig_sz:x} bytes) 0x{orig_pa:x} -> 0x{dst_pa:x}")
                hv.p.memcpy8(dst_pa, orig_pa, orig_sz)
                hv.p.dc_cvau(dst_pa, alloc_sz)
                _set_mm_region(hv, k, dst_pa, orig_sz)
                cursor += alloc_sz

    bootargs_pa = cursor
    bootargs_size = 0x4000
    hv.p.memset8(bootargs_pa, 0, bootargs_size)
    hv.bootargs_off = bootargs_pa - hv.guest_base
    cursor += bootargs_size

    _set_mm_region(hv, "slide", 0, 0)
    mm.SEPFW = (sepfw_pa, sepfw_length)
    mm.TrustCache = (tc_base, tc_alloc)
    mm.DeviceTree = (hv.adt_base, hv.adt_alloc_size)
    mm.BootArgs = (bootargs_pa, bootargs_size)
    if preoslog_size:
        mm.preoslog = (preoslog_pa, preoslog_size)
    if hasattr(mm, "Kernel_mach__header"):
        mm.Kernel_mach__header = (hv.guest_base, 0)

    # Remove __OS_LOG segments just like HV.load_raw
    def remove_oslog(node):
        names = node.segment_names.split(";")
        try:
            idx = names.index("__OS_LOG")
        except ValueError:
            return
        names = names[:idx] + names[idx + 1:]
        node.segment_names = ";".join(names)
        node.segment_ranges = node.segment_ranges[:idx * 32] + node.segment_ranges[32 + idx * 32:]

    for node in hv.adt["/arm-io"]:
        if hasattr(node, "segment_names"):
            remove_oslog(node)
        for nub in node:
            if hasattr(nub, "segment_names"):
                remove_oslog(nub)

    hv.tba.devtree = hv.adt_base - phys_base + hv.tba.virt_base
    hv.tba.devtree_size = hv.adt_alloc_size
    hv.tba.top_of_kernel_data = cursor
    hv.sym_offset = hv.guest_base - phys_base + hv.tba.virt_base - kc_macho.vmin
    hv._write_bootargs()

def _load_exclave_tail(hv, cursor, bundle, cl4_rx_pa, rw_off, le_off, trustcache_path, catalog_path):
    cl4_rw_pa = cursor
    cl4_rw_sz = le_off - rw_off
    print(f"[sptm]   {'CL4-rw':12s}: 0x{cl4_rw_pa:x} (size 0x{cl4_rw_sz:x})")
    hv.u.compressed_writemem(cl4_rw_pa, bytes(bundle[rw_off:le_off]), True)
    hv.p.dc_cvau(cl4_rw_pa, cl4_rw_sz)
    _set_mm_region(hv, "CL4-rw", cl4_rw_pa, cl4_rw_sz)
    cursor += cl4_rw_sz

    cl4_le_pa = cursor
    # cL4 marks [CL4-le .. CL4-le + (bund_end - le_off)] in its frame table,
    # covering both LINKEDIT/PDATA and the trailing bundle metadata/manifest.
    # Keep CL4-ro in CTRR for SPTM region-order checks and also provide the
    # full trailing [le_off:] slice in CL4-le so CL4-dummypage and catalogs
    # never overlap cL4's frame-table reservation.
    cl4_le_sz = len(bundle) - le_off
    print(f"[sptm]   {'CL4-le':12s}: 0x{cl4_le_pa:x} (size 0x{cl4_le_sz:x})")
    hv.u.compressed_writemem(cl4_le_pa, bytes(bundle[le_off:]), True)
    hv.p.dc_cvau(cl4_le_pa, cl4_le_sz)
    _set_mm_region(hv, "CL4-le", cl4_le_pa, cl4_le_sz)
    _set_mm_region(hv, "CL4", cl4_rx_pa, cl4_le_pa + cl4_le_sz - cl4_rx_pa)
    cursor += cl4_le_sz

    dummy_pa = cursor
    hv.p.memset8(dummy_pa, 0, 0x4000)
    _set_mm_region(hv, "CL4-dummypage", dummy_pa, 0x4000)
    cursor += 0x4000

    chosen = hv.adt["chosen"]
    if "cl4-entropy" not in chosen._properties:
        chosen._properties["cl4-entropy"] = secrets.token_bytes(0xc0)
        chosen._types.pop("cl4-entropy", None)
    if "exclaves-enabled" not in hv.adt["product"]._properties:
        hv.adt["product"]._properties["exclaves-enabled"] = struct.pack("<I", 1)
        hv.adt["product"]._types.pop("exclaves-enabled", None)

    try:
        emm = chosen["exclave-memory-map"]
    except KeyError:
        emm = ADTNode(path="/chosen/", parent=chosen)
        emm._properties["name"] = "exclave-memory-map"
        chosen._children.append(emm)

    for child_name, path in (
        ("ExclaveOSIntegrityCatalog", catalog_path),
        ("ExclaveOSTrustCache", trustcache_path),
    ):
        if not path:
            continue
        _, payload = hv._maybe_unwrap_im4p(path.read_bytes())
        pa = cursor
        cursor += align(len(payload))
        print(f"[sptm]   {child_name}: 0x{pa:x} (0x{len(payload):x} bytes)")
        hv.u.compressed_writemem(pa, payload, True)
        child = ADTNode(path="/chosen/exclave-memory-map/", parent=emm)
        child._properties["name"] = child_name
        child._properties["range"] = struct.pack("<2Q", pa, len(payload))
        child._properties["flags"] = struct.pack("<I", 0)
        emm._children.append(child)
        _set_mm_region(hv, child_name, pa, align(len(payload)))

    try:
        emisc = chosen["exclave-misc"]
    except KeyError:
        emisc = ADTNode(path="/chosen/", parent=chosen)
        emisc._properties["name"] = "exclave-misc"
        chosen._children.append(emisc)
    emisc._properties["bootargstring"] = hv.tba.cmdline.encode("ascii") + b"\x00"
    emisc._types.pop("bootargstring", None)

    try:
        hib = chosen["hibernation"]
    except KeyError:
        hib = ADTNode(path="/chosen/", parent=chosen)
        hib._properties["name"] = "hibernation"
        chosen._children.append(hib)
    hib_keys = {
        "key-exclave": 32,
        "key-sptm-ctrr": 48,
        "key-sptm-rw": 48,
        "key-sptm-data": 48,
        "key-sptm": 48,
        "key-xnu-ctrr": 48,
        "key-xnu-rw": 48,
        "key-xnu-data": 48,
        "key-xnu": 48,
        "key-txm": 48,
        "key-cl4": 48,
    }
    for hkey, hsz in hib_keys.items():
        if hkey not in hib._properties:
            hib._properties[hkey] = secrets.token_bytes(hsz)
            hib._types.pop(hkey, None)

    return cursor


def install_amcc_ctrr_hooks(hv):
    """Shadow AMCC CTRR-A/B/C/D MMIO regs across all planes to match guest CTRR."""
    try:
        amcc = hv.adt["chosen"]["lock-regs"]["amcc"]
    except KeyError:
        return

    dram_base = hv.ram_base
    cl4_rx = _mm_bounds(hv, "CL4-rx")
    sptm_rx = _mm_bounds(hv, "SPTM-rx")
    txm_ro = _mm_bounds(hv, "TXM-ro")
    if not (cl4_rx and sptm_rx and txm_ro):
        return

    ctrr_a_lo = (txm_ro[0] - dram_base) >> 14
    ctrr_a_hi = (sptm_rx[0] + sptm_rx[1] - 0x4000 - dram_base) >> 14
    ctrr_c_lo = (cl4_rx[0] - dram_base) >> 14
    ctrr_c_hi = (sptm_rx[0] + sptm_rx[1] - 0x4000 - dram_base) >> 14

    ap_base = amcc.aperture_phys_addr
    plane_count = amcc.plane_count
    plane_stride = amcc.plane_stride
    hv._amcc_ctrr_shadow = {}

    for pl in range(plane_count):
        reg_base = ap_base + pl * plane_stride + 0xaa0
        regs = {
            0x00: ctrr_a_lo, 0x10: ctrr_a_hi, 0x20: 1, 0x30: 1, 0x40: 1,  # CTRR-A
            0x04: ctrr_a_lo, 0x14: ctrr_a_hi, 0x24: 1, 0x34: 1, 0x44: 1,  # CTRR-B
            0x08: ctrr_c_lo, 0x18: ctrr_c_hi, 0x28: 0, 0x38: 0, 0x48: 0,  # CTRR-C (unlocked until post-cL4)
            0x0c: 0,         0x1c: 0,         0x2c: 0, 0x3c: 0, 0x4c: 0,  # CTRR-D
        }
        hv._amcc_ctrr_shadow[pl] = regs

        def mk_amcc_hooks(rdict):
            def rh(base, off, width):
                v = rdict.get(off, 0)
                if width == 64:
                    v |= rdict.get(off + 4, 0) << 32
                return v

            def wh(base, off, data, width):
                if isinstance(data, list):
                    data = data[0]
                rdict[off] = data & 0xffffffff
                if width == 64:
                    rdict[off + 4] = (data >> 32) & 0xffffffff

            return rh, wh

        rh, wh = mk_amcc_hooks(regs)
        hv.map_hook(reg_base, 0x50, read=rh, write=wh)
        hv.add_tracer(irange(reg_base, 0x50), f"AMCC_CTRR_P{pl}", TraceMode.RESERVED)
    print(f"[sptm] Hooked AMCC CTRR across {plane_count} planes @ 0x{ap_base:x} "
          f"(CTRR-A=[0x{ctrr_a_lo:x}..0x{ctrr_a_hi:x}], CTRR-C=[0x{ctrr_c_lo:x}..0x{ctrr_c_hi:x}])")

def seed_ctrr_shadows(hv):
    """Seed virtual ACC CTRR/CTXR and legacy CTRR-A/B shadows to match the guest layout."""
    cl4_rx = _mm_bounds(hv, "CL4-rx")
    sptm_rx = _mm_bounds(hv, "SPTM-rx")
    txm_ro = _mm_bounds(hv, "TXM-ro")
    txm_rx = _mm_bounds(hv, "TXM-rx")
    txm_bx = _mm_bounds(hv, "TXM-bx")
    kc_rx = _mm_bounds(hv, "BootKC-rx")
    kc_bx = _mm_bounds(hv, "BootKC-bx")

    if cl4_rx and sptm_rx:
        ctrr_c_lwr = cl4_rx[0]
        ctrr_c_upr = sptm_rx[0] + sptm_rx[1] - 0x1000
        print(f"[sptm] Seeding ACC-CTRR-C shadow: [0x{ctrr_c_lwr:x}..0x{ctrr_c_upr:x}]")
        hv.p.hv_sptm_seed_ctrr(0, 8, 2, 0x8000000000000001)
        hv.p.hv_sptm_seed_ctrr(0, 6, 6, ctrr_c_lwr)
        hv.p.hv_sptm_seed_ctrr(0, 6, 7, ctrr_c_upr)

    # ACC-CTXR-A/B/C/D config & bounds expected by SPTM cold-boot validation:
    #   A (C4_2/3, C7_2/3, C8_4): SPTM-rx
    #   B (C4_4/5, C7_4/5, C8_5): CL4-rx
    #   C (C4_6/7, C7_6/7, C8_6): TXM-rx..TXM-bx
    #   D (C5_0/1, C8_0/1, C8_7): BootKC-rx..BootKC-bx
    hv.p.hv_sptm_seed_ctrr(0, 8, 4, 0xc000000000aa019a)
    hv.p.hv_sptm_seed_ctrr(0, 8, 5, 0xc0000000009a02aa)
    hv.p.hv_sptm_seed_ctrr(0, 8, 6, 0xc000000000aa026a)
    hv.p.hv_sptm_seed_ctrr(0, 8, 7, 0xc000000000aa02a9)

    if sptm_rx:
        lo, hi = sptm_rx[0], sptm_rx[0] + sptm_rx[1] - 0x1000
        hv.p.hv_sptm_seed_ctrr(0, 4, 2, lo)
        hv.p.hv_sptm_seed_ctrr(0, 4, 3, hi)
        hv.p.hv_sptm_seed_ctrr(0, 7, 2, lo)
        hv.p.hv_sptm_seed_ctrr(0, 7, 3, hi)
    if cl4_rx:
        lo, hi = cl4_rx[0], cl4_rx[0] + cl4_rx[1] - 0x1000
        hv.p.hv_sptm_seed_ctrr(0, 4, 4, lo)
        hv.p.hv_sptm_seed_ctrr(0, 4, 5, hi)
        hv.p.hv_sptm_seed_ctrr(0, 7, 4, lo)
        hv.p.hv_sptm_seed_ctrr(0, 7, 5, hi)
    if txm_rx and txm_bx:
        lo, hi = txm_rx[0], txm_bx[0] + txm_bx[1] - 0x1000
        hv.p.hv_sptm_seed_ctrr(0, 4, 6, lo)
        hv.p.hv_sptm_seed_ctrr(0, 4, 7, hi)
        hv.p.hv_sptm_seed_ctrr(0, 7, 6, lo)
        hv.p.hv_sptm_seed_ctrr(0, 7, 7, hi)
    if kc_rx and kc_bx:
        lo, hi = kc_rx[0], kc_bx[0] + kc_bx[1] - 0x1000
        hv.p.hv_sptm_seed_ctrr(0, 5, 0, lo)
        hv.p.hv_sptm_seed_ctrr(0, 5, 1, hi)
        hv.p.hv_sptm_seed_ctrr(0, 8, 0, lo)
        hv.p.hv_sptm_seed_ctrr(0, 8, 1, hi)

    # Legacy per-core CTRR-A & CTRR-B registers (S3_4_C15_C2_* and S3_4_C15_C11_*)
    if txm_ro and sptm_rx:
        ctrr_a_lwr = txm_ro[0]
        ctrr_a_upr = sptm_rx[0] + sptm_rx[1] - 0x1000
        hv.p.hv_sptm_seed_ctrr(15, 2, 2, 0x8000000000000001)   # CTRR_LOCK_EL1
        hv.p.hv_sptm_seed_ctrr(15, 2, 3, ctrr_a_lwr)           # CTRR_A_LWR_EL1
        hv.p.hv_sptm_seed_ctrr(15, 2, 4, ctrr_a_upr)           # CTRR_A_UPR_EL1
        hv.p.hv_sptm_seed_ctrr(15, 2, 5, 0x8000000000000001)   # CTRR_CTL_EL1
        hv.p.hv_sptm_seed_ctrr(15, 11, 0, ctrr_a_lwr)          # CTRR_A_LWR_EL2
        hv.p.hv_sptm_seed_ctrr(15, 11, 1, ctrr_a_upr)          # CTRR_A_UPR_EL2
        hv.p.hv_sptm_seed_ctrr(15, 11, 2, ctrr_a_lwr)          # CTRR_B_LWR_EL2
        hv.p.hv_sptm_seed_ctrr(15, 11, 3, ctrr_a_upr)          # CTRR_B_UPR_EL2
        hv.p.hv_sptm_seed_ctrr(15, 11, 4, 0x8000000000000001)  # CTRR_CTL_EL2
        hv.p.hv_sptm_seed_ctrr(15, 11, 5, 0x8000000000000001)  # CTRR_LOCK_EL2


def setup_detached_sptm(hv):
    """Install pure-C EL2 Stage-2 hooks for proxy-free detached S2R execution."""
    dram_base = hv.ram_base
    cl4_rx = _mm_bounds(hv, "CL4-rx")
    sptm_rx = _mm_bounds(hv, "SPTM-rx")
    txm_ro = _mm_bounds(hv, "TXM-ro")
    kc_rx = _mm_bounds(hv, "BootKC-rx")

    # Derive CTRR-A / CTRR-C page frame bounds cleanly even when TXM or ExclaveCore is omitted
    a_start = txm_ro[0] if txm_ro else (kc_rx[0] if kc_rx else (sptm_rx[0] if sptm_rx else dram_base))
    a_end = (sptm_rx[0] + sptm_rx[1] - 0x4000) if sptm_rx else a_start
    c_start = cl4_rx[0] if cl4_rx else a_start
    c_end = a_end

    ctrr_a_lo = (a_start - dram_base) >> 14
    ctrr_a_hi = (a_end - dram_base) >> 14
    ctrr_c_lo = (c_start - dram_base) >> 14
    ctrr_c_hi = (c_end - dram_base) >> 14

    drop_n = int(hv.drop_on_wake) if hv.drop_on_wake else 0
    flags = drop_n & 0xff
    mbox = hv.p.hv_sptm_setup_detached(
        ctrr_a_lo, ctrr_a_hi, ctrr_c_lo, ctrr_c_hi, hv.entry & ~0xfff, flags
    )
    hv.wake_mailbox = mbox
    print(f"[sptm] Detached S2R hooks installed (mailbox=0x{mbox:x}, drop_on_wake={drop_n})")

    if drop_n > 0 and mbox:
        # Stage ADT PMGR PS register addresses at mailbox + 0xA000 for pre-WFI snapshots
        try:
            pmgr = hv.adt["/arm-io/pmgr"]
            addrs = []
            for dev in pmgr.devices:
                if getattr(dev.flags, "no_ps", False):
                    continue
                addr = hv.adt.pmgr_dev_get_addr(dev)
                if addr and addr not in addrs:
                    addrs.append(addr)
            addrs = addrs[:2048]
            blob = struct.pack("<Q", len(addrs)) + struct.pack(f"<{len(addrs)}Q", *addrs)
            hv.iface.writemem(mbox + 0xA000, blob)
            print(f"[sptm] Staged {len(addrs)} PMGR PS registers for pre-WFI snapshot")
        except Exception as exc:
            print(f"[sptm] Warning: failed to stage PMGR snapshot list: {exc}")

    # Optional EL2 MMIO ring-buffer tracer
    trace_ranges = list(hv.s2r_trace_ranges)
    smc_mbox_send1 = 0
    smc_shmem_pa = 0
    if hv.s2r_trace_smc:
        try:
            smc = hv.adt["/arm-io/smc"]
            asc_base, asc_size = smc.get_reg(0)
            mbox_base = asc_base + (0x8000 if asc_size >= 0xc000 else 0)
            smc_mbox_send1 = mbox_base + 0x800
            trace_ranges.append((mbox_base, 0x4000, True))
            print(f"[sptm] SMC S2R tracing: mailbox=0x{mbox_base:x}, doorbell=0x{smc_mbox_send1:x}")
        except Exception as exc:
            print(f"[sptm] Warning: failed to resolve /arm-io/smc for tracing: {exc}")

    if trace_ranges:
        buf_mb = max(1, min(int(hv.s2r_trace_buf_mb), 64))
        buf_bytes = buf_mb * 1024 * 1024
        cap = buf_bytes // 32
        buf_pa = hv.u.memalign(0x4000, buf_bytes)
        tflags = 1 if hv.s2r_trace_on_wake else 0
        stop_secs = int(hv.resume_trace_secs) if drop_n >= 2 else 0
        hv.p.hv_sptm_trace_setup(
            buf_pa, cap, stop_secs, tflags, smc_mbox_send1, smc_shmem_pa
        )
        for ipa, size, write_only in trace_ranges:
            hv.p.hv_sptm_trace_add_range(ipa, size, 1 if write_only else 0)
        print(f"[sptm] S2R EL2 tracer armed: buf=0x{buf_pa:x} ({cap} events, "
              f"{len(trace_ranges)} ranges, on_wake_only={hv.s2r_trace_on_wake}, "
              f"resume_stop={stop_secs}s)")
        print("[sptm] After wake-drop, run: python3 proxyclient/tools/dump_s2r_trace.py")

    return mbox


