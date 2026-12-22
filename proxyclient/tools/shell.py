#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
import sys, pathlib
sys.path.append(str(pathlib.Path(__file__).resolve().parents[1]))

from graviton.setup import *
from graviton.shell import run_shell

run_shell(globals(), msg="Have fun!")
