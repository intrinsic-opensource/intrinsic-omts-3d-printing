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
"""Write PrusaSlicer project 3MFs (geometry + full config + modifiers).

Run:  python3 -I make_3mf.py   (after make_ini.py; uses slice_all.PARTS)
The 2.8.1 CLI's --export-3mf stores the geometry only (no
Metadata/Slic3r_PE.config), so the GUI would open it with its own presets.
This script writes 3mf/<part>.3mf with:
  * the effective config (flat ini + the part's overrides, via --save),
  * for D1_mount: three 100 % infill modifier boxes (nut pocket, seat
    block, jack bosses), as design_D.md section 4 asks,
then slices each project again with the CLI (gcode_3mf/<part>.gcode) to
check that 2.8.1 reads it back (and that the D1 modifiers take effect).
"""

import json
import math
import os
import subprocess
import sys
import zipfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analyze  # noqa: E402
import slice_all as S  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))

# D1 modifier boxes, door_link mm (x0, x1, y0, y1, z0, z1); print = door +
# (352, -5, -58) (build_D.py: D1 is printed as modelled, moved to z = 0)
D1_MODS = {
  "nut_pocket_100pct": (-352.0, -337.0, 5.0, 19.0, 123.0, 140.0),
  "seat_block_100pct": (-325.5, -314.0, 5.5, 48.5, 74.0, 218.0),
  "jack_boss_lo_100pct": (-265.0, -245.5, 9.0, 26.0, 59.0, 95.0),
  "jack_boss_hi_100pct": (-265.0, -245.5, 9.0, 26.0, 187.0, 223.0),
}
D1_OFF = (352.0, -5.0, -58.0)
MOD_CFG = {"fill_density": "100%", "fill_pattern": "rectilinear"}


def box_mesh(b):
  x0, x1, y0, y1, z0, z1 = b
  v = np.array(
    [[x, y, z] for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)], float
  )
  f = [
    (0, 2, 1),
    (1, 2, 3),
    (4, 5, 6),
    (5, 7, 6),
    (0, 1, 4),
    (1, 5, 4),
    (2, 6, 3),
    (3, 6, 7),
    (0, 4, 2),
    (2, 4, 6),
    (1, 3, 5),
    (3, 7, 5),
  ]
  return v, np.array(f)


def stl_mesh(path):
  t = analyze.read_stl(path).reshape(-1, 3)
  key = np.round(t, 5)
  uniq, inv = np.unique(key, axis=0, return_inverse=True)
  return uniq, inv.reshape(-1, 3)


def rotz(v, deg):
  a = math.radians(deg)
  r = np.array(
    [[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]
  )
  return v @ r.T


def write_3mf(path, name, volumes, cfg_text, center=(125.0, 110.0)):
  """volumes: list of (vname, verts, faces, is_modifier, settings)."""
  allv = np.vstack([v for _, v, _, _, _ in volumes])
  lo, hi = allv.min(axis=0), allv.max(axis=0)
  main = volumes[0][1]
  mlo, mhi = main.min(axis=0), main.max(axis=0)
  # object origin at the main part's footprint centre, z = 0 on the bed
  org = np.array([(mlo[0] + mhi[0]) / 2, (mlo[1] + mhi[1]) / 2, mlo[2]])
  del lo, hi
  vx, tri, conf = [], [], []
  base = 0
  for vname, v, f, is_mod, sets in volumes:
    vv = v - org
    vx.append(vv)
    first = len(tri) and sum(len(x) for x in tri)
    tri.append(f + base)
    last = first + len(f) - 1
    base += len(v)
    meta = [
      ("name", vname),
      ("volume_type", "ParameterModifier" if is_mod else "ModelPart"),
      ("matrix", "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"),
    ]
    if is_mod:
      meta.append(("modifier", "1"))
    meta += list(sets.items())
    conf.append(
      '  <volume firstid="%d" lastid="%d">\n' % (first, last)
      + "".join(
        '   <metadata type="volume" key="%s" value="%s"/>\n' % kv for kv in meta
      )
      + "  </volume>\n"
    )
  V = np.vstack(vx)
  T = np.vstack(tri)
  model = [
    '<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" '
    'xml:lang="en-US" xmlns="http://schemas.microsoft.com/'
    '3dmanufacturing/core/2015/02" xmlns:slic3rpe="http://schemas.'
    'slic3r.org/3mf/2017/06">\n <metadata name="slic3rpe:Version3mf">'
    '1</metadata>\n <metadata name="Title">%s</metadata>\n'
    ' <resources>\n  <object id="1" type="model">\n   <mesh>\n'
    "    <vertices>\n" % name
  ]
  model += ['     <vertex x="%.6f" y="%.6f" z="%.6f"/>\n' % tuple(p) for p in V]
  model.append("    </vertices>\n    <triangles>\n")
  model += ['     <triangle v1="%d" v2="%d" v3="%d"/>\n' % tuple(t) for t in T]
  model.append(
    "    </triangles>\n   </mesh>\n  </object>\n </resources>\n"
    ' <build>\n  <item objectid="1" transform="1 0 0 0 1 0 0 0 1 '
    '%.4f %.4f %.4f" printable="1"/>\n </build>\n</model>\n'
    % (center[0], center[1], 0.0)
  )
  mcfg = (
    (
      '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n <object id="1"'
      ' instances_count="1">\n  <metadata type="object" key="name" '
      'value="%s"/>\n' % name
    )
    + "".join(conf)
    + " </object>\n</config>\n"
  )
  ct = (
    '<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.'
    'openxmlformats.org/package/2006/content-types">\n <Default Extension='
    '"rels" ContentType="application/vnd.openxmlformats-package.'
    'relationships+xml"/>\n <Default Extension="model" ContentType='
    '"application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n</Types>'
    "\n"
  )
  rels = (
    '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http:'
    '//schemas.openxmlformats.org/package/2006/relationships">\n '
    '<Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://'
    'schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n'
    "</Relationships>\n"
  )
  with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
    z.writestr("[Content_Types].xml", ct)
    z.writestr("_rels/.rels", rels)
    z.writestr("3D/3dmodel.model", "".join(model))
    z.writestr("Metadata/Slic3r_PE_model.config", mcfg)
    z.writestr("Metadata/Slic3r_PE.config", cfg_text)


def effective_cfg(args, tag):
  out = os.path.join(HERE, "ini", tag + ".ini")
  os.makedirs(os.path.dirname(out), exist_ok=True)
  stl = os.path.join(S.SRC, "D5_footpad_print.stl")
  a = [x for x in args if not x.startswith("--rotate")]
  subprocess.run(
    [S.PS, "--load", S.INI] + S.COMMON + a + ["--save", out, stl],
    capture_output=True,
    check=True,
  )
  # 3MF stores the config in G-code comment form: "; key = value"
  lines = [
    ln
    for ln in open(out).read().splitlines()
    if ln.strip() and not ln.startswith("#")
  ]
  return "".join("; " + ln + "\n" for ln in lines)


def main():
  os.makedirs(os.path.join(HERE, "3mf"), exist_ok=True)
  os.makedirs(os.path.join(HERE, "gcode_3mf"), exist_ok=True)
  res = {}
  for part, args in S.PARTS.items():
    tag = part.replace("@", "_")
    base = part.split("@")[0]
    v, f = stl_mesh(os.path.join(S.SRC, base + "_print.stl"))
    rot = [float(a.split("=")[1]) for a in args if a.startswith("--rotate")]
    vols = [(base, v, f, False, {})]
    if base == "D1_mount" and "100pct" not in part:
      for mn, b in D1_MODS.items():
        bb = (
          b[0] + D1_OFF[0],
          b[1] + D1_OFF[0],
          b[2] + D1_OFF[1],
          b[3] + D1_OFF[1],
          b[4] + D1_OFF[2],
          b[5] + D1_OFF[2],
        )
        mv, mf = box_mesh(bb)
        vols.append((mn, mv, mf, True, MOD_CFG))
    if rot:
      vols = [(n, rotz(vv, rot[0]), ff, m, s) for n, vv, ff, m, s in vols]
    cfg = effective_cfg(args, tag)
    p3 = os.path.join(HERE, "3mf", tag + ".3mf")
    write_3mf(p3, base, vols, cfg)
    g = os.path.join(HERE, "gcode_3mf", tag + ".gcode")
    r = subprocess.run(
      [S.PS, "--export-gcode", "--output", g, p3],
      capture_output=True,
      text=True,
    )
    res[tag] = {
      "ok": r.returncode == 0,
      "stats": S.stats(g)
      if r.returncode == 0
      else r.stdout[-500:] + r.stderr[-500:],
    }
    print(tag, res[tag])
  json.dump(
    res, open(os.path.join(HERE, "slice_3mf_stats.json"), "w"), indent=1
  )


if __name__ == "__main__":
  main()
