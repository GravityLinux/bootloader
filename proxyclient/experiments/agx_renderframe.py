#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later

import sys, pathlib, time
sys.path.append(str(pathlib.Path(__file__).resolve().parents[1]))

import atexit, sys

from graviton.setup import *
from graviton.constructutils import Ver
from graviton.utils import *

Ver.set_version(u)

from graviton.agx import AGX
from graviton.agx.render import *

from graviton import asm

p.pmgr_adt_power_enable("/arm-io/gfx-asc")
p.pmgr_adt_power_enable("/arm-io/sgx")

agx = AGX(u)
mon = RegMonitor(u, ascii=True, bufsize=0x8000000)
agx.mon = mon

sgx = agx.sgx_dev

try:
    agx.start()
    agx.uat.dump(0)

    print("==========================================")
    print("## After init")
    print("==========================================")
    mon.poll()
    agx.poll_objects()

    ctx = GPUContext(agx)
    ctx.bind(63)

    f = GPUFrame(ctx, sys.argv[1], track=False)

    r = GPURenderer(ctx, 16, bm_slot=0, queue=1)
    print("==========================================")
    print("## Submitting")
    print("==========================================")

    w = r.submit(f.cmdbuf)

    print("==========================================")
    print("## Submitted")
    print("==========================================")

    print("==========================================")
    print("## Run")
    print("==========================================")

    r.run()

    while not r.ev_3d.fired:
        agx.asc.work()
        agx.poll_channels()

    agx.poll_objects()
    mon.poll()
    r.wait()

    time.sleep(3)

finally:
    #agx.poll_objects()
    p.reboot()
