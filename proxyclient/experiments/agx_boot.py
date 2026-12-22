#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later

import sys, pathlib
sys.path.append(str(pathlib.Path(__file__).resolve().parents[1]))

from graviton.setup import *
from graviton.constructutils import Ver
from graviton.utils import *

Ver.set_version(u)

from graviton.shell import run_shell

from graviton.fw.agx import Agx

p.pmgr_adt_power_enable("/arm-io/gfx-asc")
p.pmgr_adt_power_enable("/arm-io/sgx")

agx = Agx(u)
agx.verbose = 10

#agx.uat.dump(0)

agx.build_initdata()

run_shell(globals(), msg="Have fun!")
