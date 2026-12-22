#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
import sys, pathlib
sys.path.append(str(pathlib.Path(__file__).resolve().parents[1]))

import struct

from graviton.setup import *
from graviton import asm
from graviton.hw.dart import DART

if len(sys.argv) > 1:
    dart_name = sys.argv[1]
else:
    dart_name = "dart-disp0"

dart = DART.from_adt(u, "arm-io/" + dart_name)
dart.dump_all()
dart.dart.regs.dump_regs()
