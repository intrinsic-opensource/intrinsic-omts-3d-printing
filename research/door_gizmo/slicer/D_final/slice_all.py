# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Slice every printed part of design D with PrusaSlicer 2.8.1 (CLI).

Run:  python3 -I slice_all.py            (from anywhere)
Needs: coreone_petg_structural_0.20_flat_2.9.7.ini (make_ini.py).
Writes gcode/<part>.gcode, 3mf/<part>.3mf, check_support/<part>.gcode
(support_material_auto=1, threshold 40 deg from horizontal) and
slice_stats.json. Analysis: analyze.py.
"""

import json
import os
import re
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
PS = os.path.expanduser("~/.local/opt/prusaslicer/squashfs-root/AppRun")
INI = os.path.join(HERE, "coreone_petg_structural_0.20_flat_2.9.7.ini")
SRC = os.path.join(HERE, "..", "..", "cad", "D_final", "out", "print")

COMMON = [
  "--support-material=0",
  "--seam-position=rear",
  "--binary-gcode=0",
  "--perimeter-generator=arachne",
  "--temperature=250",
  "--first-layer-temperature=250",
]
LOAD = [
  "--perimeters=4",
  "--fill-pattern=gyroid",
  "--fill-density=30%",
  "--top-solid-layers=6",
  "--bottom-solid-layers=5",
]
SOLID = [
  "--perimeters=4",
  "--fill-pattern=rectilinear",
  "--fill-density=100%",
  "--top-solid-layers=6",
  "--bottom-solid-layers=5",
]
COUPON = ["--perimeters=3", "--fill-pattern=gyroid", "--fill-density=20%"]
PARTS = {
  "D1_mount": LOAD[:0]
  + [
    "--perimeters=5",
    "--fill-pattern=gyroid",
    "--fill-density=30%",
    "--top-solid-layers=6",
    "--bottom-solid-layers=5",
    "--brim-width=5",
  ],
  # D1 with 100 % everywhere: upper bound for the modifier version
  "D1_mount@100pct": [
    "--perimeters=5",
    "--fill-pattern=rectilinear",
    "--fill-density=100%",
    "--top-solid-layers=6",
    "--bottom-solid-layers=5",
    "--brim-width=5",
  ],
  "D2_retainer": SOLID,
  # D3 is 241 mm along the file Y; the bed is 220 in Y: turn it -90 deg
  # about Z (same face down) so 241 runs along X (250); -90 (not +90) puts
  # the "rear" seam on the spine -x face, not on the seat pads (x -325).
  "D3_head_frame": LOAD + ["--rotate=-90"],
  "D3_head_frame@3p15": [
    "--perimeters=3",
    "--fill-pattern=gyroid",
    "--fill-density=15%",
    "--rotate=-90",
  ],
  "D4_bar": LOAD,
  "D5_footpad": SOLID,
  "coupon_ribm0.10": COUPON,
  "coupon_ribp0.00": COUPON,
  "coupon_ribp0.15": COUPON,
  "coupon_ribp0.30": COUPON,
}


def stats(path):
  s = {}
  for line in open(path, errors="replace"):
    if not line.startswith("; "):
      continue
    m = re.match(
      r"; (filament used \[(mm|cm3|g)\]|estimated printing time "
      r"\(normal mode\)|estimated first layer printing time "
      r"\(normal mode\)) = (.*)",
      line,
    )
    if m:
      s[m.group(1)] = m.group(3).strip()
  return s


def run(part, args, out, extra=()):
  stl = os.path.join(SRC, part.split("@")[0] + "_print.stl")
  cmd = (
    [PS, "--load", INI]
    + COMMON
    + list(args)
    + list(extra)
    + ["--export-gcode", "--output", out, stl]
  )
  r = subprocess.run(cmd, capture_output=True, text=True)
  if r.returncode:
    raise SystemExit(part + "\n" + r.stdout[-2000:] + r.stderr[-2000:])
  warn = [
    ln
    for ln in (r.stdout + r.stderr).splitlines()
    if "warn" in ln.lower() or "error" in ln.lower()
  ]
  return cmd, warn


def main():
  for d in ("gcode", "3mf", "check_support"):
    os.makedirs(os.path.join(HERE, d), exist_ok=True)
  res = {}
  for part, args in PARTS.items():
    tag = part.replace("@", "_")
    g = os.path.join(HERE, "gcode", tag + ".gcode")
    cmd, warn = run(part, args, g)
    gs = os.path.join(HERE, "check_support", tag + ".gcode")
    run(
      part,
      args,
      gs,
      [
        "--support-material=1",
        "--support-material-auto=1",
        "--support-material-threshold=40",
      ],
    )
    t3 = os.path.join(HERE, "3mf", tag + ".3mf")
    stl = os.path.join(SRC, part.split("@")[0] + "_print.stl")
    r3 = subprocess.run(
      [PS, "--load", INI]
      + COMMON
      + list(args)
      + ["--export-3mf", "--output", t3, stl],
      capture_output=True,
      text=True,
    )
    res[tag] = {
      "args": args,
      "stats": stats(g),
      "with_auto_support": stats(gs),
      "3mf_ok": r3.returncode == 0 and os.path.exists(t3),
      "warnings": warn,
    }
    print(
      tag,
      res[tag]["stats"],
      "support:",
      res[tag]["with_auto_support"].get("filament used [g]"),
    )
  json.dump(res, open(os.path.join(HERE, "slice_stats.json"), "w"), indent=1)


if __name__ == "__main__":
  main()
