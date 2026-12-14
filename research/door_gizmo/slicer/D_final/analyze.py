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
"""Mesh and G-code checks for the sliced parts of design D.

Run:  python3 -I analyze.py   (after slice_all.py). Writes analysis.json.

Mesh (print-orientation STL, as in cad/D_final/out/print):
  * overhang: downward facets whose surface is less than 40 deg from the
    horizontal, i.e. the overhang is more than 50 deg from vertical
    (normal n_z < -cos(40 deg) = -0.766), excluding facets on the bed
    (z < 0.05). Flat down-facing facets (n_z < -0.999) are listed apart:
    they are bridges (or unsupported ceilings).
  * clusters: facets grouped by connectivity-free binning (5 mm cells).
  * first-layer contact area: facets with n_z < -0.999 at z < 0.05.
G-code (slice_all.py output):
  * support material: extrusion length and z/xy extent per ;TYPE:Support.
  * thin walls: perimeter moves with ;WIDTH < 0.40 (Arachne narrows the beads
    where a wall is thinner than 2 x 0.45), and regions printed with one
    bead only are not separable this way; reported as length and z range.
  * bridges: ;TYPE:Bridge infill extent.
  * seam: start point of every external perimeter (first move after the
    ;TYPE:External perimeter tag), summarised per part.
"""

import collections
import json
import math
import os
import re
import struct

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "..", "cad", "D_final", "out", "print")


def read_stl(p):
  data = open(p, "rb").read()
  if data[:5] == b"solid" and b"facet" in data[:300]:
    v = [
      list(map(float, ln.split()[1:4]))
      for ln in data.decode().splitlines()
      if ln.strip().startswith("vertex")
    ]
    return np.array(v).reshape(-1, 3, 3)
  n = struct.unpack("<I", data[80:84])[0]
  a = np.frombuffer(
    data[84 : 84 + n * 50],
    dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
  )
  return a["v"].astype(float)


def mesh_checks(p):
  t = read_stl(p)
  e1, e2 = t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
  cr = np.cross(e1, e2)
  ar = np.linalg.norm(cr, axis=1) / 2
  nz = cr[:, 2] / np.maximum(np.linalg.norm(cr, axis=1), 1e-12)
  c = t.mean(axis=1)
  zmin = t[:, :, 2].min(axis=1)
  bed = (nz < -0.999) & (t[:, :, 2].max(axis=1) < 0.05)
  lim = -math.cos(math.radians(40))
  over = (nz < lim) & ~bed
  flat = over & (nz < -0.999)
  slope = over & ~flat

  def clusters(mask):
    cells = collections.defaultdict(lambda: [0.0, [], []])
    for i in np.nonzero(mask)[0]:
      k = tuple((c[i] // 5).astype(int))
      cells[k][0] += ar[i]
      cells[k][1].append(c[i])
      cells[k][2].append(nz[i])
    # merge cells into groups by neighbourhood
    keys = set(cells)
    groups = []
    while keys:
      k = keys.pop()
      st, g = [k], [k]
      while st:
        a = st.pop()
        for d in [
          (i, j, l) for i in (-1, 0, 1) for j in (-1, 0, 1) for l in (-1, 0, 1)
        ]:
          b = (a[0] + d[0], a[1] + d[1], a[2] + d[2])
          if b in keys:
            keys.remove(b)
            st.append(b)
            g.append(b)
      pts = np.array([q for kk in g for q in cells[kk][1]])
      nzs = np.array([q for kk in g for q in cells[kk][2]])
      area = sum(cells[kk][0] for kk in g)
      if area < 0.5:
        continue
      groups.append(
        {
          "area_mm2": round(area, 1),
          "x": [round(pts[:, 0].min(), 1), round(pts[:, 0].max(), 1)],
          "y": [round(pts[:, 1].min(), 1), round(pts[:, 1].max(), 1)],
          "z": [round(pts[:, 2].min(), 1), round(pts[:, 2].max(), 1)],
          "max_angle_from_vertical_deg": round(
            math.degrees(math.asin(max(-1.0, min(1.0, -nzs.min())))), 0
          ),
        }
      )
    return sorted(groups, key=lambda g: -g["area_mm2"])

  bb = [t[..., i].min() for i in range(3)] + [t[..., i].max() for i in range(3)]
  return {
    "bbox_mm": [
      round(bb[3] - bb[0], 2),
      round(bb[4] - bb[1], 2),
      round(bb[5] - bb[2], 2),
    ],
    "first_layer_contact_mm2": round(ar[bed].sum(), 1),
    "overhang_gt50_from_vertical_mm2": round(ar[slope].sum(), 1),
    "flat_ceilings_bridges_mm2": round(ar[flat].sum(), 1),
    "overhang_groups": clusters(slope)[:12],
    "ceiling_groups": clusters(flat)[:12],
  }


MOVE = re.compile(r"^G1 (?=.*X(-?[\d.]+))(?=.*Y(-?[\d.]+)).*E([\d.]+)")


def gcode_checks(p):
  typ, z, w = None, 0.0, 0.45
  x = y = None
  sup = {"len": 0.0, "z": [1e9, -1e9], "x": [1e9, -1e9], "y": [1e9, -1e9]}
  bridge = collections.defaultdict(float)
  thin = collections.defaultdict(float)
  thin_xy = collections.defaultdict(list)
  seam = []
  want_seam = False
  wmin = 9.0
  for ln in open(p, errors="replace"):
    if ln.startswith(";TYPE:"):
      typ = ln[6:].strip()
      want_seam = typ == "External perimeter"
      continue
    if ln.startswith(";Z:"):
      z = float(ln[3:])
      continue
    if ln.startswith(";WIDTH:"):
      w = float(ln[7:])
      continue
    if ln.startswith("G1") or ln.startswith("G0"):
      mx = re.search(r"X(-?[\d.]+)", ln)
      my = re.search(r"Y(-?[\d.]+)", ln)
      me = re.search(r"E(-?[\d.]+)", ln)
      nx = float(mx.group(1)) if mx else x
      ny = float(my.group(1)) if my else y
      if me and float(me.group(1)) > 0 and x is not None and nx is not None:
        d = math.hypot(nx - x, ny - y)
        if want_seam:
          seam.append((x, y, z))
          want_seam = False
        if typ == "Support material" or typ == "Support material interface":
          sup["len"] += d
          sup["z"] = [min(sup["z"][0], z), max(sup["z"][1], z)]
          sup["x"] = [min(sup["x"][0], nx), max(sup["x"][1], nx)]
          sup["y"] = [min(sup["y"][0], ny), max(sup["y"][1], ny)]
        elif typ == "Bridge infill":
          bridge[round(z, 2)] += d
        elif typ in ("Perimeter", "External perimeter") and z > 0.25:
          wmin = min(wmin, w)
          if w < 0.40:
            thin[round(z, 1)] += d
            thin_xy[round(z, 1)].append((nx, ny))
      x, y = nx, ny
  thin_z = sorted(thin)
  # cluster thin-wall z values into ranges
  rngs = []
  for zz in thin_z:
    if rngs and zz - rngs[-1][1] <= 1.0:
      rngs[-1][1] = zz
      rngs[-1][2] += thin[zz]
    else:
      rngs.append([zz, zz, thin[zz]])
  out = {"support_len_mm": round(sup["len"], 0)}
  if sup["len"] > 0:
    out["support_extent_bed_xyz"] = {
      k: [round(a, 1) for a in sup[k]] for k in ("x", "y", "z")
    }
  bz = sorted(bridge)
  out["bridge_layers_z"] = [bz[0], bz[-1], len(bz)] if bz else []
  out["bridge_len_mm"] = round(sum(bridge.values()), 0)
  out["perimeter_min_width_mm"] = wmin
  out["thin_bead_lt0.40_ranges_z_from_to_len"] = [
    [a, b, round(c, 0)] for a, b, c in rngs if c > 5
  ][:15]
  out["thin_bead_total_len_mm"] = round(sum(thin.values()), 0)
  if seam:
    s = np.array(seam)
    out["seam_points"] = len(seam)
    out["seam_x_pct_5_50_95"] = [
      round(v, 1) for v in np.percentile(s[:, 0], [5, 50, 95])
    ]
    out["seam_y_pct_5_50_95"] = [
      round(v, 1) for v in np.percentile(s[:, 1], [5, 50, 95])
    ]
  return out


def main():
  res = {}
  for f in sorted(os.listdir(os.path.join(HERE, "gcode"))):
    tag = f[:-6]
    part = tag.split("_100pct")[0].split("_3p15")[0]
    r = {
      "mesh": mesh_checks(os.path.join(SRC, part + "_print.stl")),
      "gcode": gcode_checks(os.path.join(HERE, "gcode", f)),
      "gcode_auto_support": {
        k: v
        for k, v in gcode_checks(os.path.join(HERE, "check_support", f)).items()
        if k.startswith("support")
      },
    }
    res[tag] = r
    print(
      tag,
      json.dumps(
        {
          "mesh": {
            k: v for k, v in r["mesh"].items() if not k.endswith("groups")
          },
          "g": r["gcode"],
          "sup": r["gcode_auto_support"],
        }
      ),
    )
  json.dump(res, open(os.path.join(HERE, "analysis.json"), "w"), indent=1)


if __name__ == "__main__":
  main()
