#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
import sys, pathlib
sys.path.append(str(pathlib.Path(__file__).resolve().parents[1]))

from graviton.setup import *
from graviton.shell import run_shell
from graviton.fw.smc import SMCClient

smc_addr = u.adt["arm-io/smc"].get_reg(0)[0]
smc = SMCClient(u, smc_addr, None)
smc.verbose = 3

smc.start()
smc.start_ep(0x20)

run_shell(globals(), msg="Have fun!")

smc.stop()
