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
"""Overhang check of the print-oriented parts (out/print/*_print.stl).

Run:  python3 -I research/door_gizmo/cad/E_final/overhang_E.py
For every downward-facing facet not on the bed, its overhang angle from the
vertical (0 = wall, 90 = flat ceiling). Areas are binned: <= 45 deg prints
without support, 45..75 deg is Prusa's marginal range, > 75 deg needs a
bridge or support. Writes out/overhang_E.json.
"""

import json
import math
import pathlib
import struct

HERE = pathlib.Path(__file__).resolve().parent
PRINT = HERE / "out" / "print"
BINS = (45.5, 55.0, 65.0, 75.0, 90.01)  # 45.5: exact 45 deg faces


def facets(path):
  data = path.read_bytes()
  (n,) = struct.unpack("<I", data[80:84])
  for i in range(n):
    rec = struct.unpack("<12fH", data[84 + 50 * i : 134 + 50 * i])
    yield rec[3:6], rec[6:9], rec[9:12]


def main():
  res = {}
  for p in sorted(PRINT.glob("*_print.stl")):
    area = {b: 0.0 for b in BINS}
    worst = []
    for a, b, c in facets(p):
      u = [b[k] - a[k] for k in range(3)]
      w = [c[k] - a[k] for k in range(3)]
      nrm = (
        u[1] * w[2] - u[2] * w[1],
        u[2] * w[0] - u[0] * w[2],
        u[0] * w[1] - u[1] * w[0],
      )
      ln = math.sqrt(sum(x * x for x in nrm))
      if ln < 1e-12:
        continue
      nz = nrm[2] / ln
      if nz >= -1e-6 or max(a[2], b[2], c[2]) < 0.05:  # up / on the bed
        continue
      ang = math.degrees(math.asin(min(1.0, -nz)))
      for edge in BINS:
        if ang <= edge:
          area[edge] += ln / 2
          break
      if ang > 46.0:
        worst.append(
          (
            round(ang, 1),
            round(ln / 2, 3),
            [round(sum(v[k] for v in (a, b, c)) / 3, 1) for k in range(3)],
          )
        )
    worst.sort(key=lambda t: -t[1])
    res[p.stem] = {
      "area_mm2_by_overhang_deg": {
        "<=45": round(area[45.5], 1),
        "45-55": round(area[55.0], 1),
        "55-65": round(area[65.0], 1),
        "65-75": round(area[75.0], 1),
        ">75": round(area[90.01], 1),
      },
      "largest_facets_over_46deg [deg, mm2, centre]": worst[:12],
    }
  print(json.dumps(res, indent=1))
  (HERE / "out" / "overhang_E.json").write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
  main()
