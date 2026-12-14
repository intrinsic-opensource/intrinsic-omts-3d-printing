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
"""Orientation study of design E's parts with the PrusaSlicer CLI.

Run:  cd research/door_gizmo/slicer/E_final &&
      ../../safe_run.sh python3 -I orient_study.py
Reads ../../cad/E_final/out/{E1_mount,E2_bar,E3_sleeve}.stl (door_link
frame), turns each part into candidate print orientations, writes
orient/<part>__<orientation>.stl and slices each with supports off and with
auto supports (grid and organic, PrusaSlicer's own threshold). Per case:
support mass = mass with supports - mass without; overhang area > 45 deg;
a load/layer note. Writes orient/orient_study.json.
"""

import json
import math
import os
import re
import struct
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "..", "cad", "E_final", "out")
ODIR = os.path.join(HERE, "orient")
PS = os.path.expanduser("~/.local/opt/prusaslicer/squashfs-root/AppRun")
INI = os.path.join(
  HERE, "..", "D_final", "coreone_petg_structural_0.20_flat_2.9.7.ini"
)
COMMON = [
  "--seam-position=rear",
  "--binary-gcode=0",
  "--perimeter-generator=arachne",
  "--temperature=250",
  "--first-layer-temperature=250",
  "--top-solid-layers=6",
  "--bottom-solid-layers=5",
  "--perimeters=4",
  "--fill-pattern=gyroid",
  "--fill-density=25%",
  "--brim-width=3",
]
S = math.sqrt(0.5)
# rows of the rotation: print X, Y, Z as functions of door (x, y, z)
ORIENT = {
  # rev 4: the whole gizmo (mount + bar printed in place) as one print
  "E_onepiece": {
    "front_face_down": ((1, 0, 0), (0, 0, 1), (0, -1, 0)),
    "standing_on_bottom_end": ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    "standing_on_cap": ((1, 0, 0), (0, -1, 0), (0, 0, -1)),
  },
}
FILES = {"E_onepiece": ["E1_mount", "E2_bar"]}
# does the print's layer plane contain the bending-stress direction?
#   E1 arms: stress along door x; E1 tongues: along u = (S, S, 0)
DIRS = {
  "E_onepiece": {
    "arm roots (x)": (1, 0, 0),
    "tongues (u)": (S, S, 0),
    "hinge pins and bar (z)": (0, 0, 1),
  },
  "E1_mount": {"arm roots (x)": (1, 0, 0), "tongues (u)": (S, S, 0)},
  "E2_bar": {"bar bending (z)": (0, 0, 1)},
  "E3_sleeve": {"sleeve (z)": (0, 0, 1)},
}


def read_stl(path):
  data = open(path, "rb").read()
  (n,) = struct.unpack("<I", data[80:84])
  return [
    struct.unpack("<12fH", data[84 + 50 * i : 134 + 50 * i])[3:12]
    for i in range(n)
  ]


def write_stl(path, tris):
  with open(path, "wb") as f:
    f.write(b"orient_study".ljust(80, b" "))
    f.write(struct.pack("<I", len(tris)))
    for t in tris:
      a, b, c = t[0:3], t[3:6], t[6:9]
      u = [b[k] - a[k] for k in range(3)]
      w = [c[k] - a[k] for k in range(3)]
      nn = (
        u[1] * w[2] - u[2] * w[1],
        u[2] * w[0] - u[0] * w[2],
        u[0] * w[1] - u[1] * w[0],
      )
      ln = math.sqrt(sum(x * x for x in nn)) or 1.0
      f.write(struct.pack("<12fH", *(x / ln for x in nn), *t, 0))


def orient(tris, rows):
  out = []
  for t in tris:
    q = []
    for i in range(3):
      p = t[3 * i : 3 * i + 3]
      q += [sum(r[k] * p[k] for k in range(3)) for r in rows]
    out.append(q)
  mins = [min(t[k + 3 * i] for t in out for i in range(3)) for k in range(3)]
  maxs = [max(t[k + 3 * i] for t in out for i in range(3)) for k in range(3)]
  off = [-mins[0] + 10, -mins[1] + 10, -mins[2]]
  out = [[t[j] + off[j % 3] for j in range(9)] for t in out]
  return out, [maxs[k] - mins[k] for k in range(3)]


def overhang(tris):
  a45 = 0.0
  for t in tris:
    a, b, c = t[0:3], t[3:6], t[6:9]
    u = [b[k] - a[k] for k in range(3)]
    w = [c[k] - a[k] for k in range(3)]
    nn = (
      u[1] * w[2] - u[2] * w[1],
      u[2] * w[0] - u[0] * w[2],
      u[0] * w[1] - u[1] * w[0],
    )
    ln = math.sqrt(sum(x * x for x in nn))
    if ln < 1e-12 or max(a[2], b[2], c[2]) < 0.05:
      continue
    nz = nn[2] / ln
    if nz < -math.sin(math.radians(45.5)):
      a45 += ln / 2
  return a45


def stats(path):
  s = {}
  for line in open(path, errors="replace"):
    m = re.match(
      r"; (filament used \[g\]|estimated printing time "
      r"\(normal mode\)) = (.*)",
      line,
    )
    if m:
      s[m.group(1)] = m.group(2).strip()
  return s


def slice_(stl, extra, out):
  cmd = (
    [PS, "--load", INI]
    + COMMON
    + extra
    + ["--export-gcode", "--output", out, stl]
  )
  r = subprocess.run(cmd, capture_output=True, text=True)
  if r.returncode:
    return {"error": (r.stdout + r.stderr)[-300:]}
  return stats(out)


def hours(t):
  h = re.search(r"(\d+)h", t or "")
  m = re.search(r"(\d+)m", t or "")
  d = re.search(r"(\d+)d", t or "")
  return round(
    (int(d.group(1)) * 24 if d else 0)
    + (int(h.group(1)) if h else 0)
    + (int(m.group(1)) / 60 if m else 0),
    2,
  )


def main():
  os.makedirs(ODIR, exist_ok=True)
  res = {}
  for part, cases in ORIENT.items():
    tris = []
    for f in FILES.get(part, [part]):
      tris += read_stl(os.path.join(SRC, f + ".stl"))
    for name, rows in cases.items():
      o, size = orient(tris, rows)
      stl = os.path.join(ODIR, "%s__%s.stl" % (part, name))
      write_stl(stl, o)
      fits = size[0] <= 250 and size[1] <= 220 and size[2] <= 270
      layer = {}
      for lab, d in DIRS[part].items():
        zc = abs(sum(rows[2][k] * d[k] for k in range(3)))
        layer[lab] = (
          "in the layers"
          if zc < 0.05
          else "across the layers"
          if zc > 0.95
          else "%.0f deg to the layers" % math.degrees(math.asin(zc))
        )
      row = {
        "size_mm": [round(v, 1) for v in size],
        "fits_bed": fits,
        "overhang_gt45_mm2": round(overhang(o), 1),
        "layers": layer,
      }
      if fits:
        g0 = os.path.join(ODIR, "%s__%s__off.gcode" % (part, name))
        row["no_support"] = slice_(stl, ["--support-material=0"], g0)
        for style in ("grid", "organic"):
          g1 = os.path.join(ODIR, "%s__%s__%s.gcode" % (part, name, style))
          row[style] = slice_(
            stl,
            [
              "--support-material=1",
              "--support-material-auto=1",
              "--support-material-threshold=0",
              "--support-material-style=" + style,
            ],
            g1,
          )
        m0 = float(row["no_support"].get("filament used [g]", "nan"))
        for style in ("grid", "organic"):
          m1 = float(row[style].get("filament used [g]", "nan"))
          row[style + "_support_g"] = round(m1 - m0, 2)
        row["time_h_no_support"] = hours(
          row["no_support"].get("estimated printing time (normal mode)")
        )
      res["%s / %s" % (part, name)] = row
      print(
        part,
        name,
        json.dumps(
          {
            k: row.get(k)
            for k in (
              "size_mm",
              "overhang_gt45_mm2",
              "grid_support_g",
              "organic_support_g",
              "time_h_no_support",
              "layers",
            )
          }
        ),
        flush=True,
      )
  for f in os.listdir(ODIR):
    if f.endswith(".gcode"):
      os.remove(os.path.join(ODIR, f))
  json.dump(
    res, open(os.path.join(ODIR, "orient_study_rev5.json"), "w"), indent=1
  )


if __name__ == "__main__":
  main()
