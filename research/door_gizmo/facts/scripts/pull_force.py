"""Static estimate of the pull force the reBot B601-RS can apply at the door
handle bar without a joint exceeding a torque limit.  Kinematics and masses from
Seeed's RS URDF.  Estimate only: no friction, no dynamics, gravity of the arm
and the gripper included, gripper fingers closed."""

import math
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, "/home/berti/gits/intrinsic-omts")
from src.core import door


def rpy_mat(r, p, y):
  cr, sr, cp, sp, cy, sy = map(
    float,
    (
      math.cos(r),
      math.sin(r),
      math.cos(p),
      math.sin(p),
      math.cos(y),
      math.sin(y),
    ),
  )
  Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
  Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
  Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
  return Rz @ Ry @ Rx


def vec(s):
  return np.array([float(x) for x in s.split()])


root = ET.parse(sys.argv[1]).getroot()
links = {}
for l in root.findall("link"):
  i = l.find("inertial")
  if i is not None:
    links[l.get("name")] = (
      float(i.find("mass").get("value")),
      vec(i.find("origin").get("xyz")),
    )
joints = {}
for j in root.findall("joint"):
  o = j.find("origin")
  ax = j.find("axis")
  lim = j.find("limit")
  joints[j.get("name")] = dict(
    type=j.get("type"),
    parent=j.find("parent").get("link"),
    child=j.find("child").get("link"),
    xyz=vec(o.get("xyz")),
    R=rpy_mat(*vec(o.get("rpy"))),
    axis=vec(ax.get("xyz")) if ax is not None else None,
    lo=float(lim.get("lower")) if lim is not None and lim.get("lower") else 0,
    hi=float(lim.get("upper")) if lim is not None and lim.get("upper") else 0,
  )
# chain
chain = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
tail = [j for j, d in joints.items() if d["type"] == "fixed"]
print("fixed joints:", tail, file=sys.stderr)
for n in chain:
  print(
    n,
    joints[n]["parent"],
    "->",
    joints[n]["child"],
    joints[n]["axis"],
    file=sys.stderr,
  )


def fk(q):
  T = np.eye(4)
  frames = []  # per joint: (axis_world, origin_world)
  link_T = {joints[chain[0]]["parent"]: np.eye(4)}
  axes = []
  origs = []
  for n, qi in zip(chain, q):
    d = joints[n]
    T0 = np.eye(4)
    T0[:3, :3] = d["R"]
    T0[:3, 3] = d["xyz"]
    T = T @ T0
    a = d["axis"] / np.linalg.norm(d["axis"])
    axes.append(T[:3, :3] @ a)
    origs.append(T[:3, 3].copy())
    Tq = np.eye(4)
    Tq[:3, :3] = rot_axis(a, qi)
    T = T @ Tq
    link_T[d["child"]] = T.copy()
  # fixed tail: gripper_end etc. attach to link6 chain
  changed = True
  while changed:
    changed = False
    for n in tail:
      d = joints[n]
      if d["parent"] in link_T and d["child"] not in link_T:
        T0 = np.eye(4)
        T0[:3, :3] = d["R"]
        T0[:3, 3] = d["xyz"]
        link_T[d["child"]] = link_T[d["parent"]] @ T0
        changed = True
  # prismatic fingers at 0
  for n, d in joints.items():
    if (
      d["type"] == "prismatic"
      and d["parent"] in link_T
      and d["child"] not in link_T
    ):
      T0 = np.eye(4)
      T0[:3, :3] = d["R"]
      T0[:3, 3] = d["xyz"]
      link_T[d["child"]] = link_T[d["parent"]] @ T0
  return link_T, np.array(axes), np.array(origs)


def rot_axis(a, th):
  K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
  return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


TOOL = (
  "gripper_end"
  if "gripper_end" in {d["child"] for d in joints.values()}
  else "link6"
)
FLANGE_TO_TCP = 0.166  # m along the flange z (the attachment: gripper origin at flange +0.16621)


def tcp(q):
  link_T, axes, origs = fk(q)
  T6 = link_T["link6"]
  z6 = T6[:3, 2]
  return T6[:3, 3] + FLANGE_TO_TCP * z6, z6, link_T, axes, origs


def jac(q):
  p, z6, link_T, axes, origs = tcp(q)
  J = np.zeros((3, 6))
  for i in range(6):
    J[:, i] = np.cross(axes[i], p - origs[i])
  return J


def gravity_torque(q):
  link_T, axes, origs = fk(q)
  tau = np.zeros(6)
  for name, (m, com) in links.items():
    if name not in link_T:
      continue
    T = link_T[name]
    pc = T[:3, :3] @ com + T[:3, 3]
    # which joints are upstream of this link
    for i, jn in enumerate(chain):
      # link is downstream of joint i if its chain contains the child of joint i
      if downstream(name, jn):
        tau[i] += -m * 9.81 * 1.0 * np.cross(axes[i], pc - origs[i])[2] * -1
  return tau


def downstream(link, jn):
  # walk up parents
  cur = link
  while True:
    ps = [d for d in joints.values() if d["child"] == cur]
    if not ps:
      return False
    d = ps[0]
    if d is joints[jn]:
      return True
    cur = d["parent"]


def ik(target, z_dir, q0):
  q = q0.copy()
  lo = np.array([joints[n]["lo"] for n in chain])
  hi = np.array([joints[n]["hi"] for n in chain])

  def f(q):
    p, z6, *_ = tcp(q)
    return np.concatenate([p, 0.15 * z6])

  goal = np.concatenate([target, 0.15 * z_dir])
  for it in range(300):
    y = f(q)
    err = goal - y
    if np.linalg.norm(err[:3]) < 2e-4 and np.linalg.norm(err[3:]) < 0.15 * 2e-3:
      return q, True
    J = np.zeros((6, 6))
    h = 1e-6
    for i in range(6):
      qq = q.copy()
      qq[i] += h
      J[:, i] = (f(qq) - y) / h
    dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err)
    q = np.minimum(np.maximum(q + 0.7 * dq, lo), hi)
  return q, False


# door geometry -> root frame
PRINTER_XY = (0.80, -0.0064)


def printer_to_root(p):
  return np.array([-p[1] + PRINTER_XY[0], p[0] + PRINTER_XY[1], p[2]])


TQ_RATED = np.array([11, 11, 11, 5, 5, 5.0])
TQ_PEAK = np.array([36, 36, 36, 14, 14, 14.0])
TQ_SPEC = np.array([23, 23, 23, 9, 9, 9.0])
if __name__ == "__main__":
  results = []
  q_seed = np.array([0.0, 0.6, 1.2, 0.0, 0.0, 0.0])
  # RS URDF joint sign: lower/upper in URDF -> use as is
  print("theta  hand(x,y,z) radius  ok  F_peak  F_rated  limiting(joint) [N]")
  for theta in (0, 20, 40, 60, 90, 120, 135):
    kp = np.array(door.knob_in_printer(theta))
    kp2 = np.array(door.knob_in_printer(theta + 0.1))
    tgt = printer_to_root(kp)
    tgt2 = printer_to_root(kp2)
    tang = tgt2 - tgt
    tang /= np.linalg.norm(tang)
    radial = np.array([tgt[0], tgt[1], 0])
    radial /= np.linalg.norm(radial)
    best = None
    rng = np.random.default_rng(1)
    lo_ = np.array([joints[n]["lo"] for n in chain])
    hi_ = np.array([joints[n]["hi"] for n in chain])
    sols = []
    for k in range(60):
      seed = rng.uniform(lo_, hi_)
      seed[0] = math.atan2(tgt[1], tgt[0]) + rng.uniform(-0.2, 0.2)
      q, ok = ik(tgt, radial, seed)
      if ok:
        sols.append(q)
    best = None
    bestF = -1
    for q_ in sols:
      JJ = jac(q_)
      gg = gravity_torque(q_)
      jt_ = JJ.T @ tang
      s_ = np.inf
      for i in range(6):
        if abs(jt_[i]) < 1e-9:
          continue
        lo2, hi2 = sorted(
          [(-TQ_SPEC[i] - gg[i]) / jt_[i], (TQ_SPEC[i] - gg[i]) / jt_[i]]
        )
        s_ = min(s_, hi2)
      if s_ > bestF:
        bestF = s_
        best = q_
    if best is None:
      print(
        f"{theta:5d}  {np.round(tgt, 3)}  r={np.hypot(tgt[0], tgt[1]):.3f}  IK failed"
      )
      continue
    q = best
    J = jac(q)
    g = gravity_torque(q)
    row = []
    for TQ in (TQ_PEAK, TQ_SPEC, TQ_RATED):
      jt = J.T @ tang  # torque per N along the tangent
      s_max = np.inf
      lim = -1
      for i in range(6):
        if abs(jt[i]) < 1e-9:
          continue
        for sgn in (+1, -1):
          s = (sgn * TQ[i] - g[i]) / (sgn * jt[i]) if True else 0
        # force F along +tang: |g + F jt| <= TQ  -> F in [(-TQ-g)/jt, (TQ-g)/jt]
        lo, hi = sorted([(-TQ[i] - g[i]) / jt[i], (TQ[i] - g[i]) / jt[i]])
        # we want the max in the direction +F (pull along tang) and the sign: also report the opposite
        if hi < s_max:
          s_max = hi
          lim = i + 1
      row.append((s_max, lim))
    # the force can be in either sense; compute the pull direction = +tang (increasing theta)
    print(
      f"{theta:5d}  r={np.hypot(tgt[0], tgt[1]):.3f}  peak {row[0][0]:6.1f} N (J{row[0][1]})  spec {row[1][0]:6.1f} N (J{row[1][1]})  rated {row[2][0]:6.1f} N (J{row[2][1]})  gJ1-3={np.round(g[:3], 1)}"
    )
