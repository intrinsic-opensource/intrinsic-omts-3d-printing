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
"""Dimensioned plan sections of the free edge, from the STEP B-rep.

Run: freecad.cmd research/door_gizmo/cad/scripts/06_plan_sections.py
Writes cad/reference/plan_section_z{0,100,115,182.8}.png (door_link, mm,
door closed, seen from above: x to the right is towards the hinge).
Numbers printed on the figures are measured from the sections or from
03_measure.py; the dashed red outline (z 115) is the simulated gizmo
from models/printer/3d_printer.sdf, for comparison.
"""

import math
import os

import FreeCAD
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Polygon, Rectangle  # noqa: E402
from matplotlib.path import Path as MplPath  # noqa: E402

V = FreeCAD.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
WORK = os.path.join(CAD, "work")
REF = os.path.join(CAD, "reference")
TO_DL = FreeCAD.Placement(
  V(-174, -205, -214), FreeCAD.Rotation(V(0, 0, 1), 180)
)
WIN = (-394.0, -36.0, -322.0, 32.0)  # xmin, ymin, xmax, ymax

COLORS = {
  "pane": "#9fd3f0",
  "strip": "#5a5f66",
  "pad": "#f39c12",
  "seal": "#222222",
  "magnet_holder": "#4caf50",
  "frame": "#d9c7a3",
  "side": "#bdbdbd",
  "screw": "#8e44ad",
  "other": "#eeeeee",
  "plexi": "#cfe8f7",
}


def group_of(label, chain):
  top = chain[-2] if len(chain) >= 2 else ""
  if label == "plexi dvere":
    return "pane"
  if label.startswith("Madlo"):
    return "strip"
  if "Těsnění" in label:
    return "seal"
  if "Držák magnetu" in label:
    return "magnet_holder"
  if "Bočnice" in label:
    return "side"
  if "plexi" in label.lower():
    return "plexi"
  if any(k in label for k in ("ISO", "DIN", "Component0", "matice")):
    return "screw"
  if (
    top.startswith("Box assembly")
    or top.startswith("Display bar")
    or label.startswith("SOLID015")
    or label.startswith("SOLID016")
  ):
    return "frame"
  return None  # motion parts: not drawn


def chain_of(o):
  chain = []
  cur = o
  while True:
    par = [p for p in cur.InList if p.TypeId == "App::Part"]
    if not par:
      return chain
    cur = par[0]
    chain.append(cur.Label)


doc = FreeCAD.openDocument(os.path.join(WORK, "core_one.FCStd"))
bodies = []
for o in doc.Objects:
  if o.TypeId != "Part::Feature" or o.Shape.isNull() or not o.Shape.Solids:
    continue
  g = group_of(o.Label, chain_of(o))
  if g is None:
    continue
  sh = o.Shape.copy()
  sh.Placement = TO_DL.multiply(o.getGlobalPlacement())
  bb = sh.BoundBox
  if (
    bb.XMax < WIN[0] - 5
    or bb.XMin > WIN[2] + 5
    or bb.YMax < WIN[1] - 5
    or bb.YMin > WIN[3] + 5
  ):
    continue
  if g == "strip":
    sol = sorted(sh.Solids, key=lambda s: -s.Volume)
    bodies.append(("strip", o.Label, sol[0]))
    for p in sol[1:]:
      bodies.append(("pad", "adhesive pad", p))
  else:
    bodies.append((g, o.Label, sh))


def polys(shape, z):
  return [
    [(p.x, p.y) for p in w.discretize(Distance=0.2)]
    for w in shape.slice(V(0, 0, 1), z)
  ]


def dim(ax, p, q, text, off=(0, 0), color="k", fs=7, ha="center"):
  ax.annotate(
    "",
    xy=q,
    xytext=p,
    arrowprops=dict(
      arrowstyle="<->", color=color, lw=0.7, shrinkA=0, shrinkB=0
    ),
  )
  mx, my = 0.5 * (p[0] + q[0]) + off[0], 0.5 * (p[1] + q[1]) + off[1]
  ax.text(
    mx,
    my,
    text,
    fontsize=fs,
    color=color,
    ha=ha,
    va="center",
    bbox=dict(fc="white", ec="none", alpha=0.8, pad=0.5),
  )


def note(ax, xy, xytext, text, color="k", fs=7):
  ax.annotate(
    text,
    xy=xy,
    xytext=xytext,
    fontsize=fs,
    color=color,
    arrowprops=dict(arrowstyle="-", color=color, lw=0.5),
    bbox=dict(fc="white", ec="none", alpha=0.85, pad=0.5),
  )


def plot(z, extra=None, fname=None, title_extra=""):
  fig, ax = plt.subplots(figsize=(13, 12.5))
  drawn = set()
  for g, label, sh in bodies:
    bb = sh.BoundBox
    if not (bb.ZMin - 1e-6 <= z <= bb.ZMax + 1e-6):
      continue
    loops = [p for p in polys(sh, z) if len(p) >= 3]
    paths = [MplPath(p) for p in loops]
    for i, pts in enumerate(loops):
      # A loop inside another loop of the same body is a hole: fill white.
      hole = any(
        j != i and paths[j].contains_point(pts[0]) for j in range(len(loops))
      )
      ax.add_patch(
        Polygon(
          pts,
          closed=True,
          fc="white" if hole else COLORS[g],
          ec="k",
          lw=0.4,
          zorder=3 if hole else 2,
          label=None if (g in drawn or hole) else g,
        )
      )
      if not hole:
        drawn.add(g)
  # Fixed annotations: strip and pane (measured from STEP, 03_measure.py).
  c = (-353.603, 4.0)
  ax.add_patch(Circle(c, 0.25, color="r", zorder=5))
  note(
    ax,
    c,
    (-372, 13),
    "bend centre (-353.60, 4.00)\ninner R2.0 / outer R3.0\nsheet t = 1.0",
    fs=7,
  )
  note(ax, (-356.603, 4.0), (-392, 6), "strip outermost x = -356.60", fs=7)
  dim(ax, (-347.0, 2.0), (-347.0, 5.0), "pane 3.0", off=(-3.2, 0))
  dim(
    ax,
    (-334.0, 5.0),
    (-334.0, 23.445),
    "18.45 proud of\npane outer face",
    off=(5.5, 0),
  )
  ax.plot([-337.0, -332.0], [23.445, 23.445], "k-", lw=0.4)
  ax.plot([-337.0, -332.0], [5.0, 5.0], "k-", lw=0.4)
  note(
    ax,
    (-346.4, 15.2),
    (-330.5, 27.0),
    "outer flange 45 deg to pane, 24.5 long,\ntip x -337.69..-338.40, y 22.74..23.45",
    fs=7,
  )
  ax.plot([-355.018, -346.4], [5.414, 5.414], "k:", lw=0.4)
  arc = [
    (
      -355.018 + 7 * math.cos(math.radians(a)),
      5.414 + 7 * math.sin(math.radians(a)),
    )
    for a in range(0, 46, 3)
  ]
  ax.plot([p[0] for p in arc], [p[1] for p in arc], "k-", lw=0.4)
  ax.text(-347.6, 6.0, "45\u00b0", fontsize=6)
  if extra:
    extra(ax)
  ax.set_xlim(WIN[0], WIN[2])
  ax.set_ylim(WIN[1], WIN[3])
  ax.set_aspect("equal")
  ax.grid(True, lw=0.2, alpha=0.5)
  ax.set_xlabel(
    "door_link x [mm]  (free edge on the left, hinge to the right at x=0)"
  )
  ax.set_ylabel("door_link y [mm]  (out of the pane, towards the user)")
  ax.set_title(
    "Plan section z = %.2f mm (door_link), door closed, seen from above%s\n"
    "measured from ~/Downloads/core_one_assembly.step (original Core One)"
    % (z, title_extra),
    fontsize=10,
  )
  ax.legend(loc="lower right", fontsize=7)
  fig.tight_layout()
  fig.savefig(os.path.join(REF, fname), dpi=130)
  plt.close(fig)
  print("wrote", fname)


def frame_notes(ax):
  dim(
    ax,
    (-353.603, -3.2),
    (-340.232, -3.2),
    "inner leg 13.37 (y 1.0..2.0)",
    off=(0, -1.4),
  )
  ax.plot([-340.232, -340.232], [-3.6, 1.0], "k:", lw=0.4)
  ax.plot([-353.603, -353.603], [-3.6, 1.0], "k:", lw=0.4)
  dim(ax, (-337.751, 2.0), (-337.751, 1.7), "", fs=6)
  note(
    ax,
    (-334.7, 0.7),
    (-331.5, -7.5),
    "door seal 6 x 2 (y -0.3..1.7)\ngap to pane inner face 0.30",
    fs=7,
  )
  note(
    ax,
    (-345.0, -0.8),
    (-352.0, -14.0),
    "front-right frame profile, sheet 1.0,\nfront face y = -0.30 (leg gap 1.30)",
    fs=7,
  )
  note(
    ax,
    (-359.69, 2.18),
    (-391.0, 0.0),
    "profile ridge y 2.18 at x -359.7\n(2.18 mm from strip bend)",
    fs=7,
  )
  note(ax, (-371.0, -10.0), (-392.5, -6.0), "45 deg corner chamfer", fs=7)
  note(
    ax,
    (-379.0, -30.0),
    (-392.5, -33.0),
    "printer side: profile flange x -378..-379,\nside panel/plexi x -379..-381 (recessed);\noutermost x -381.5 at the chamfer bend",
    fs=7,
  )


def sim_gizmo(ax):
  ax.add_patch(
    Rectangle(
      (-358.0, 3.5),
      16.0,
      18.5,
      fill=False,
      ec="r",
      ls="--",
      lw=1.0,
      zorder=6,
      label="sim mount (3d_printer.sdf)",
    )
  )
  ax.add_patch(
    Rectangle(
      (-394.0, 10.0),
      50.0,
      12.0,
      fill=False,
      ec="r",
      ls=":",
      lw=1.0,
      zorder=6,
      label="sim arm R6 at y 16 (to x -454)",
    )
  )
  note(
    ax,
    (-350.0, 12.75),
    (-326.5, 13.5),
    "sim mount x -358..-342, y 3.5..22\noverlaps pane and strip",
    color="r",
    fs=7,
  )


def magnet_notes(ax):
  note(
    ax,
    (-352.17, -2.6),
    (-391.0, -16.0),
    "magnet slot 6.4 x 2.4 (x -355.37..-348.97,\ny -3.80..-1.40), open at top;\nmagnet not modelled (20x6x2 assumed)",
    fs=7,
  )
  note(
    ax,
    (-343.8, 0.6),
    (-332.0, -13.0),
    "holder screw head y max 1.35;\nstrip notch (leg cut to x -347.23)",
    fs=7,
  )
  note(
    ax,
    (-350.0, 0.5),
    (-330.0, -24.0),
    "holder face y 0.50 (0.50 air gap to strip leg)",
    fs=7,
  )


plot(0.0, frame_notes, "plan_section_z0.png")
plot(100.0, frame_notes, "plan_section_z100.png")
plot(
  115.0,
  lambda ax: (frame_notes(ax), sim_gizmo(ax)),
  "plan_section_z115_sim_gizmo.png",
  " (sim gizmo's lower arm level)",
)
plot(
  182.78, magnet_notes, "plan_section_z182.8_magnet.png", " (top magnet holder)"
)
