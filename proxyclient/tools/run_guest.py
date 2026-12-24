#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
import argparse
import pathlib
import sys
import traceback

sys.path.append(str(pathlib.Path(__file__).resolve().parents[1]))

from io import BytesIO

def volumespec(s):
    return tuple(s.split(":", 2))

parser = argparse.ArgumentParser(description='Run a Mach-O payload under the hypervisor')
parser.add_argument('-s', '--symbols', type=pathlib.Path)
parser.add_argument('-m', '--script', type=pathlib.Path, action='append', default=[])
parser.add_argument('-c', '--command', action="append", default=[])
parser.add_argument('-S', '--shell', action="store_true")
parser.add_argument('-e', '--hook-exceptions', action="store_true")
parser.add_argument('-d', '--debug-xnu', action="store_true")
parser.add_argument('-l', '--logfile', type=pathlib.Path)
parser.add_argument('--verbose', action='store_true',
                    help='Show detailed launch progress, including individual '
                         'MMIO, ADT, page-table, and Mach-O segment entries.')
parser.add_argument('-C', '--cpus', default=None)
parser.add_argument('--strip-node', action="append", default=[], metavar='SUBSTR',
                    help='Remove every ADT node whose name contains SUBSTR.')
parser.add_argument('-r', '--raw', action="store_true")
parser.add_argument('-E', '--entry-point', action="store", type=int, help="Entry point for the raw image", default=0x800)
parser.add_argument('-a', '--append-payload', type=pathlib.Path, action="append", default=[])
parser.add_argument('--sptm', type=pathlib.Path, default=None,
                    help='SPTM Mach-O / IM4P / IMG4 image (required for Mach-O payloads on M4+).')
parser.add_argument('--txm', type=pathlib.Path, default=None,
                    help='Optional TXM Mach-O / IM4P / IMG4 image.')
parser.add_argument('--exclave-bundle', type=pathlib.Path, default=None,
                    help='ExclaveCore bundle (raw BUND or IM4P/IMG4).')
parser.add_argument('--exclave-trustcache', type=pathlib.Path, default=None,
                    help='ExclaveOS trust cache payload (raw or IM4P/IMG4).')
parser.add_argument('--exclave-integrity-catalog', type=pathlib.Path, default=None,
                    help='ExclaveOS integrity catalog payload (raw or IM4P/IMG4).')
parser.add_argument('--trace-domains', action='store_true',
                    help='Log vGL2 <-> vGL1 <-> vEL2 domain transitions on M4+.')
parser.add_argument('--detached', action='store_true',
                    help='Run M4+ SPTM guest detached (relinquish USB proxy and handle '
                         'S2R suspend/resume autonomously in EL2).')
parser.add_argument('--s2r-drop-on-wake', action='store_true',
                    help='With --detached, capture a pre-WFI PMGR/sysreg snapshot and drop '
                         'back to the Graviton USB proxy on S2R wake.')
parser.add_argument('-v', '--volume', type=volumespec, action='append',
                    help='Attach a 9P virtio device for file export to the guest. The argument is a host path to the '
                         'exported tree, joined by colon (\':\') with a tag under which the tree will be advertised '
                         'on the guest side.')
parser.add_argument('payload', type=pathlib.Path)
parser.add_argument('boot_args', default=[], nargs="*")
args = parser.parse_args()

if args.raw and args.sptm is not None:
    parser.error("--sptm cannot be used with --raw")

if any((args.exclave_bundle, args.exclave_trustcache, args.exclave_integrity_catalog)) and not all(
        (args.exclave_bundle, args.exclave_trustcache, args.exclave_integrity_catalog)):
    parser.error("--exclave-bundle, --exclave-trustcache and --exclave-integrity-catalog must be used together")

if args.s2r_drop_on_wake and not args.detached:
    args.detached = True

if args.detached and args.raw:
    parser.error("--detached requires Mach-O SPTM mode (not --raw)")

from graviton.proxy import *
from graviton.proxyutils import *
from graviton.utils import *
from graviton.shell import run_shell
from graviton.sysreg import *
from graviton.hv import HV
from graviton.hv.virtio import Virtio9PTransport
from graviton.hw.pmu import PMU

iface = UartInterface()
p = GravitonProxy(iface, debug=False)
bootstrap_port(iface, p)
u = ProxyUtils(p, heap_size=128 * 1024 * 1024)

if not args.raw and u.cpu_features.m4_locked_sysregs and args.sptm is None:
    parser.error("--sptm is required to boot a Mach-O kernel on M4+ SoCs")

# Setup counter redirect / AHCR_EL2 as expected by macOS for macho payloads
if not args.raw:
    chip_id = u.adt["/chosen"].chip_id
    if chip_id in (0x6030, 0x6031, 0x6032, 0x6034, 0x8122):
        u.msr(AGTCNTRDIR_EL1, 3)
        u.msr(AGTCNTRDIR_EL12, 3)

hv = HV(iface, p, u, verbose=args.verbose)

hv.hook_exceptions = args.hook_exceptions
hv.trace_domains = args.trace_domains
hv.detached = args.detached
hv.drop_on_wake = args.s2r_drop_on_wake

hv.init()

if args.cpus:
    avail = [i.name for i in hv.adt["/cpus"]]
    want = set(f"cpu{i}" for i in args.cpus)
    for cpu in avail:
        if cpu in want:
            continue
        try:
            del hv.adt[f"/cpus/{cpu}"]
            print(f"Disabled {cpu}")
        except KeyError:
            continue

if args.strip_node:
    def strip_nodes(node, path=""):
        for child in list(node):
            child_path = f"{path}/{child.name}"
            if any(pat.lower() in child.name.lower() for pat in args.strip_node):
                print(f"Removing ADT node {child_path}")
                del node[child.name]
            else:
                strip_nodes(child, child_path)

    strip_nodes(hv.adt)

if args.debug_xnu:
    hv.adt["chosen"].debug_enabled = 1

# Strip exclave nodes when running M4+ macOS without an ExclaveCore bundle.
if not args.raw and (u.cpu_features.m4_locked_sysregs or args.sptm is not None) and not args.exclave_bundle:
    for name in ("/arm-io/exdisplaypipe", "/arm-io/exdisplaypipe-s-proxy",
                 "/arm-io/dcp-exclave-ioreporting", "/arm-io/dcp-exclave-mailbox"):
        try:
            del hv.adt[name]
        except KeyError:
            pass
    try:
        nub = hv.adt["/arm-io/dcp/iop-dcp-nub"]
        if getattr(nub, "routes", None) is not None:
            del nub.routes
    except KeyError:
        pass

if args.volume:
    for path, tag in args.volume:
        hv.attach_virtio(Virtio9PTransport(root=path, tag=tag))

if args.logfile:
    hv.set_logfile(args.logfile.open("w"))

if len(args.boot_args) > 0:
    boot_args = " ".join(args.boot_args)
    hv.set_bootargs(boot_args)

symfile = None
if args.symbols:
    symfile = args.symbols.open("rb")

payload = args.payload.open("rb")

if args.append_payload:
    concat = BytesIO()
    concat.write(payload.read())
    for part in args.append_payload:
        concat.write(part.open("rb").read())
    concat.seek(0)
    payload = concat

if args.raw:
    hv.load_raw(payload.read(), args.entry_point)
else:
    exclave_paths = (
        (args.exclave_bundle, args.exclave_trustcache, args.exclave_integrity_catalog)
        if args.exclave_bundle else None
    )
    hv.load_macho(
        payload,
        symfile=symfile,
        sptm=args.sptm,
        txm=args.txm,
        exclave=exclave_paths,
    )

PMU(u).reset_panic_counter()

for i in args.script:
    try:
        hv.run_script(i)
    except:
        traceback.print_exc()
        args.shell = True

for i in args.command:
    try:
        hv.run_code(i)
    except:
        traceback.print_exc()
        args.shell = True

if args.shell:
    run_shell(hv.shell_locals, "Entering hypervisor shell. Type ^D to start the guest.")

hv.start()

if args.detached:
    sys.exit(0)

run_shell(hv.shell_locals, "Hypervisor exited. Entering shell.")

p.smp_stop_secondaries(True)
if not hv.sptm_mode:
    p.sleep(True)
