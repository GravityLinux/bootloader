# SPDX-License-Identifier: GPL-2.0-or-later
"""
All-in-one passive hypervisor tracer for Apple SEP, xART/Gigalocker, and
Touch ID (biosensor,mesa) on Apple Silicon (M1-M5).

Usage:
    python proxyclient/tools/run_guest.py -m proxyclient/hv/trace_sep.py ...

Environment variables (all optional; defaults capture everything):
    SEP_TRACE_DIR            Output directory (default: sep-capture-<timestamp>)
    SEP_TRACE_MODE           "sync" (default, race-free OOL dumps) or "async"
    SEP_TRACE_OOL            "all" (default), "none", or comma-separated EPs
                             (e.g. "xarm,xars,sbio,scrd,sks,stac")
    SEP_TRACE_OOL_MAX        Max bytes per OOL dump (default: 0x20000)
    SEP_TRACE_GIGALOCKER     Optional path to a read-only Gigalocker (*.gl) dump
                             for offline UUID/slot correlation on xarm/xars
    SEP_TRACE_MESA           "1" (default) or "0" to disable Mesa sensor tracing
    SEP_TRACE_MESA_SPI       "1" (default) or "0" for SPI register tracing
    SEP_TRACE_MESA_SIO       "1" (default) or "0" for SIO DMA buffer dumps
    SEP_TRACE_VERBOSE        "0", "1" (default), or "2" (include cntl RNG spam)

Safety:
    This tracer is strictly passive. It never reads SEP OUTBOX directly (the
    hypervisor performs a single read on behalf of macOS), never mutates or
    drops SEP/xART messages, and never initializes NVMe before guest boot.
"""

import os
import time

from graviton.hv import TraceMode
from graviton.trace.sep import MesaSensorTracer, SEPTracer, _EventSink

SEPTracer = SEPTracer._reloadcls()
MesaSensorTracer = MesaSensorTracer._reloadcls()


def _env_bool(name, default=True):
    val = os.environ.get(name)
    if val is None:
        return default
    return val.strip().lower() not in ("0", "false", "no", "off", "")


_out_dir = os.environ.get("SEP_TRACE_DIR") or f"sep-capture-{time.strftime('%Y%m%d-%H%M%S')}"
_mode_str = os.environ.get("SEP_TRACE_MODE", "sync").strip().lower()
_mode = TraceMode.ASYNC if _mode_str == "async" else TraceMode.SYNC

_ool_env = os.environ.get("SEP_TRACE_OOL", "all").strip()
if _ool_env.lower() in ("all", "*"):
    _ool_eps = "all"
elif _ool_env.lower() in ("none", "0", "off", ""):
    _ool_eps = "none"
else:
    _ool_eps = [x.strip() for x in _ool_env.split(",") if x.strip()]

_ool_max = int(os.environ.get("SEP_TRACE_OOL_MAX", "0x20000"), 0)
_gl_path = os.environ.get("SEP_TRACE_GIGALOCKER") or None
_verbose = int(os.environ.get("SEP_TRACE_VERBOSE", "1"), 0)

sep_sink = _EventSink(_out_dir)

sep_tracer = SEPTracer(
    hv,
    sink=sep_sink,
    mode=_mode,
    ool_endpoints=_ool_eps,
    ool_max_bytes=_ool_max,
    gigalocker_path=_gl_path,
    verbose=_verbose,
)
sep_tracer.start()

mesa_tracer = None
if _env_bool("SEP_TRACE_MESA", True):
    mesa_tracer = MesaSensorTracer(
        hv,
        sink=sep_sink,
        trace_gpio=True,
        trace_spi=_env_bool("SEP_TRACE_MESA_SPI", True),
        trace_sio=_env_bool("SEP_TRACE_MESA_SIO", True),
        sio_mode=_mode,
        verbose=_verbose,
    )
    mesa_tracer.start()

print(
    f"[SEP] Unified capture active -> {_out_dir}/events.jsonl "
    f"(inspect with: proxyclient/tools/decode_sep_trace.py {_out_dir})",
    flush=True,
)
