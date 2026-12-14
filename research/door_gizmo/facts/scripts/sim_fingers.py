import json

import numpy as np


def rpy(r, p, y):
  cr, sr, cp, sp, cy, sy = (
    np.cos(r),
    np.sin(r),
    np.cos(p),
    np.sin(p),
    np.cos(y),
    np.sin(y),
  )
  Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
  Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
  Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
  return Rz @ Ry @ Rx


d = json.load(
  open(
    "/home/berti/gits/intrinsic-omts/models/rebot_b601_rs_gripper/finger_collision_boxes.json"
  )
)
for name, (r, p, y, off) in {
  "gripper_left": (1.5708, -1.5708, 0, (-0.041939, -7.3385e-05, 0)),
  "gripper_right": (-1.5708, -1.5708, 0, (-0.041939, 7.3385e-05, 0)),
}.items():
  R = rpy(r, p, y)
  t = np.array(off)
  for q in (0.0, 0.05):
    pts = []
    for b in d[name]:
      c = np.array(b["pose"][:3])
      s = np.array(b["size"]) / 2
      c = c + np.array([0, 0, q])
      for sx in (-1, 1):
        for sy_ in (-1, 1):
          for sz in (-1, 1):
            pts.append(R @ (c + s * np.array([sx, sy_, sz])) + t)
    pts = np.array(pts) * 1000
    print(
      name, "q=%.3f" % q, "min", pts.min(0).round(1), "max", pts.max(0).round(1)
    )
print(
  "---- per box, left finger at q=0, gripper_end frame (mm): x range, y range, z range"
)
R = rpy(1.5708, -1.5708, 0)
t = np.array((-0.041939, -7.3385e-05, 0))
for i, b in enumerate(d["gripper_left"]):
  c = np.array(b["pose"][:3])
  s = np.array(b["size"]) / 2
  pts = [
    R @ (c + s * np.array([a, bb, cc])) + t
    for a in (-1, 1)
    for bb in (-1, 1)
    for cc in (-1, 1)
  ]
  pts = np.array(pts) * 1000
  print(i, pts.min(0).round(1), pts.max(0).round(1))
