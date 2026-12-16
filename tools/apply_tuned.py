"""Merge tuned values into the defaults of controller/params.py.

    python tools/apply_tuned.py config/tuned_walk.json config/tuned_stand.json
    python tools/export_firmware.py      # then regenerate the firmware headers

Each json may hold {"params": {...}, "base": {...}}; base values are applied first.
Values are written with 4-5 significant digits; angles stay in radians (the
`D(x)` helper is replaced by the plain number with a degree comment).
"""
from __future__ import annotations

import json
import math
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PATH = os.path.join(ROOT, "controller", "params.py")


def main(files):
    vals = {}
    for f in files:
        d = json.load(open(f))
        vals.update(d.get("base", {}))
        vals.update(d.get("params", {}))
    src = open(PATH).read()
    for k, v in vals.items():
        pat = re.compile(rf"^(\s+{k}: float = )([^#\n]+?)(\s*#.*)?$", re.M)
        m = pat.search(src)
        if not m:
            print("skip (not in Params):", k)
            continue
        old = m.group(2).strip()
        if old.startswith("D("):
            new = f"D({math.degrees(v):.3f})"
        else:
            new = f"{v:.5g}"
        comment = m.group(3) or ""
        src = src[:m.start()] + m.group(1) + new + (" " + comment.strip() if comment else "") + src[m.end():]
        print(f"{k:20s} {old:>14s} -> {new}")
    open(PATH, "w", newline="\n").write(src)


if __name__ == "__main__":
    main(sys.argv[1:])
