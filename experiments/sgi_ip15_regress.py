#!/usr/bin/env python3
#
#  sgi_ip15_regress.py: the IP15 regression test; sgi_regress.py with
#  --machine ip15 (see "Regression test" in IP15.md).
#
#  usage: python sgi_ip15_regress.py GXEMUL.EXE DISK.IMG [options]
#

import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sgi_regress

if __name__ == "__main__":
	sys.exit(sgi_regress.main(["--machine", "ip15"] + sys.argv[1:]))
