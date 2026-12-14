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
"""Every STEP body within 150 mm of the gizmo region beside the free edge.

Run: freecad.cmd research/door_gizmo/cad/scripts/04_neighbours.py
Region (door_link, mm, door closed): x -460..-356, y 5..38, z 100..250
(the simulated gizmo's arms, corners and turning bar). Also reports the
printer's outer envelope on the free-edge side. Writes
cad/work/neighbours.json.
"""

import json
import os

import FreeCAD
import Part

V = FreeCAD.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.join(os.path.dirname(HERE), "work")
TO_DL = FreeCAD.Placement(
  V(-174, -205, -214), FreeCAD.Rotation(V(0, 0, 1), 180)
)
REGION = (-460.0, 5.0, 100.0, -356.0, 38.0, 250.0)
R = 150.0

box = Part.makeBox(
  REGION[3] - REGION[0],
  REGION[4] - REGION[1],
  REGION[5] - REGION[2],
  V(REGION[0], REGION[1], REGION[2]),
)
big = FreeCAD.BoundBox(*REGION)
big.enlarge(R)

doc = FreeCAD.openDocument(os.path.join(WORK, "core_one.FCStd"))
res = []
env = {"xmin_any_body": None}
for o in doc.Objects:
  if o.TypeId != "Part::Feature" or o.Shape.isNull():
    continue
  sh = o.Shape.copy()
  sh.Placement = TO_DL.multiply(o.getGlobalPlacement())
  bb = sh.BoundBox
  if env["xmin_any_body"] is None or bb.XMin < env["xmin_any_body"][0]:
    env["xmin_any_body"] = [round(bb.XMin, 2), o.Label]
  if not big.intersect(bb):
    continue
  try:
    d, pairs, _ = sh.distToShape(box)
  except Exception as e:  # noqa: BLE001
    print("dist failed", o.Label, e)
    continue
  if d > R:
    continue
  parents = [p.Label for p in o.InList if p.TypeId == "App::Part"]
  p = pairs[0][0]
  res.append(
    {
      "label": o.Label,
      "object": o.Name,
      "parent": parents,
      "min_dist_mm": round(d, 2),
      "closest_point_dl": [round(p.x, 1), round(p.y, 1), round(p.z, 1)],
      "bbox_dl": [
        round(v, 1)
        for v in (bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax)
      ],
    }
  )
res.sort(key=lambda r: r["min_dist_mm"])
for r in res:
  print(
    "%7.2f  %-45s %-30s %s"
    % (
      r["min_dist_mm"],
      r["label"][:45],
      (r["parent"] or [""])[0][:30],
      r["closest_point_dl"],
    )
  )
json.dump(
  {"region_dl_mm": REGION, "radius_mm": R, "bodies": res, "envelope": env},
  open(os.path.join(WORK, "neighbours.json"), "w"),
  indent=1,
)
print("envelope", env)
