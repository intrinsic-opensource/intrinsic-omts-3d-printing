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
"""Final slicing of design G (E rev 5 + marker plate) and its tests.

PrusaSlicer 2.8.1 CLI with the flattened 2.9.7 profiles "Prusa CORE One 0.4
nozzle" / "0.20mm STRUCTURAL @COREONE 0.4" / "Prusament PETG @COREONE"
(../D_final/coreone_petg_structural_0.20_flat_2.9.7.ini). Orientation and
settings chosen in design_E.md section 6 (orient/orient_study.json).

Run:  ../../safe_run.sh python3 -I slice_E.py
Writes gcode/*.gcode and 3mf/*.3mf (parts and one-plate), test/*.gcode and
test/*.3mf, slice_stats.json and test/slice_stats_test.json.
"""

import json
import os
import re
import shutil
import subprocess
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
PS = os.path.expanduser("~/.local/opt/prusaslicer/squashfs-root/AppRun")
INI = os.path.join(
  HERE, "..", "D_final", "coreone_petg_structural_0.20_flat_2.9.7.ini"
)
SRC = os.path.join(HERE, "..", "..", "cad", "E_final", "out", "print")
TSRC = os.path.join(SRC, "test")
COMMON = [
  "--support-material=0",
  "--seam-position=rear",
  "--binary-gcode=0",
  "--perimeter-generator=arachne",
  "--temperature=250",
  "--first-layer-temperature=250",
  "--top-solid-layers=6",
  "--bottom-solid-layers=5",
  "--fill-pattern=gyroid",
]
# rev 4: the whole gizmo is ONE print (mount + bar in place). No brim: a
# brim would weld the bar's ends (1.8 mm from the arms) to the frame.
ONE = [
  "--perimeters=4",
  "--fill-density=15%",
  "--brim-width=0",
  "--skirts=0",
  "--center=125,110",
]
TEST1 = ["--perimeters=4", "--fill-density=10%", "--brim-width=3"]
TEST2 = ["--perimeters=4", "--fill-density=10%", "--brim-width=0"]
JOBS = {
  # name: (stl files, extra settings, out dir)   G = E rev 5 + marker plate
  "G_onepiece": (["G_onepiece_print"], ONE, ""),
  "G_onepiece_hinge_I_gap_0.30": (
    ["variants/G_onepiece_print_hinge_I_gap_0.30"],
    ONE,
    "",
  ),
  "G_onepiece_hinge_III_gap_0.50": (
    ["variants/G_onepiece_print_hinge_III_gap_0.50"],
    ONE,
    "",
  ),
  "G_onepiece_snap_0.10": (["variants/G_onepiece_print_snap_0.10"], ONE, ""),
  "G_onepiece_snap_0.30": (["variants/G_onepiece_print_snap_0.30"], ONE, ""),
  "G_TA1_door_end_coupon_nominal": (
    ["test/T1_door_end_coupon_nominal"],
    TEST1,
    "test",
  ),
  "G_TA2_strip_gauge": (["test/T1_strip_gauge"], TEST1, "test"),
  "G_TA3_door_end_coupon_low": (["test/T1_door_end_coupon_low"], TEST1, "test"),
  "G_TA4_door_end_coupon_high": (
    ["test/T1_door_end_coupon_high"],
    TEST1,
    "test",
  ),
  "G_TB_core_hinge_I_II_III": (
    [
      "test/T2_core_hinge_I_gap_0.30",
      "test/T2_core_hinge_II_gap_0.40",
      "test/T2_core_hinge_III_gap_0.50",
    ],
    TEST2,
    "test",
  ),
}


def stats(path):
  s = {}
  for line in open(path, errors="replace"):
    m = re.match(
      r"; (filament used \[(mm|cm3|g)\]|estimated printing time "
      r"\(normal mode\)) = (.*)",
      line,
    )
    if m:
      s[m.group(1)] = m.group(3).strip()
  return s


def run(files, args, action, out):
  merge = ["--merge"] if len(files) > 1 else []
  cmd = (
    [PS, "--load", INI]
    + COMMON
    + args
    + merge
    + [action, "--output", out]
    + [os.path.join(SRC, f + ".stl") for f in files]
  )
  r = subprocess.run(cmd, capture_output=True, text=True)
  if r.returncode:
    raise SystemExit(out + r.stdout[-1500:] + r.stderr[-1500:])
  for line in (r.stdout + r.stderr).splitlines():
    if any(
      w in line.lower() for w in ("outside", "warning", "error", "exceed")
    ):
      print("  slicer says:", line.strip()[:200], flush=True)


res, tres = {}, {}
for d in ("gcode", "3mf", "test"):
  os.makedirs(os.path.join(HERE, d), exist_ok=True)
for name, (files, args, sub) in JOBS.items():
  gdir = os.path.join(HERE, sub or "gcode")
  mdir = os.path.join(HERE, sub or "3mf")
  g = os.path.join(gdir, name + ".gcode")
  m = os.path.join(mdir, name + ".3mf")
  run(files, args, "--export-gcode", g)
  run(files, args, "--export-3mf", m)
  # the CLI's 3MF has no print settings: add the full resolved config as
  # Metadata/Slic3r_PE.config so PrusaSlicer opens it with these settings
  cfg = os.path.join(mdir, name + ".ini")
  r = subprocess.run(
    [PS, "--load", INI] + COMMON + args + ["--save", cfg],
    capture_output=True,
    text=True,
  )
  if r.returncode == 0 and os.path.exists(cfg):
    with zipfile.ZipFile(m, "a") as z:
      z.write(cfg, "Metadata/Slic3r_PE.config")
  row = {"files": files, "settings": COMMON + args, "stats": stats(g)}
  (tres if sub else res)[name] = row
  dst = (
    os.path.join(SRC, sub)
    if sub
    else (
      os.path.join(SRC, "variants")
      if ("gap" in name or "snap" in name)
      else SRC
    )
  )
  shutil.copy(m, os.path.join(dst, name + ".3mf"))
  print(name, row["stats"], flush=True)
json.dump(res, open(os.path.join(HERE, "slice_stats.json"), "w"), indent=1)
json.dump(
  tres, open(os.path.join(HERE, "test", "slice_stats_test.json"), "w"), indent=1
)
shutil.copy(
  os.path.join(HERE, "test", "slice_stats_test.json"),
  os.path.join(TSRC, "slice_stats_test.json"),
)
