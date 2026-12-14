# Copyright 2026 Intrinsic Innovation LLC
# Licensed under the Apache License, Version 2.0.
"""Small helpers for the design-D FEM: gmsh meshing, CalculiX decks, results.

Plain python3 + numpy (run with `python3 -I`). Tools:
  ccx  : /snap/freecad/current/usr/bin/ccx (CalculiX 2.21) with the snap libs
  gmsh : /snap/freecad/current/usr/bin/gmsh 4.13.1; the current snap revision
         lacks the OCC 7.8 libs gmsh links against, so LD_LIBRARY_PATH also
         points at the older revision 2741's /usr/lib (see ENV below).
Units: mm, N, MPa.
"""

import os
import subprocess

import numpy as np

SNAP = "/snap/freecad/current"
OLD = "/snap/freecad/2741"
LIBS = [
  SNAP + "/usr/lib/x86_64-linux-gnu",
  SNAP + "/usr/lib/x86_64-linux-gnu/blas",
  SNAP + "/usr/lib/x86_64-linux-gnu/lapack",
  SNAP + "/lib/x86_64-linux-gnu",
  "/snap/kf6-core24/current/usr/lib/x86_64-linux-gnu",
  OLD + "/usr/lib",
  OLD + "/usr/lib/x86_64-linux-gnu",
]
ENV = dict(os.environ)
ENV["LD_LIBRARY_PATH"] = ":".join(LIBS)
ENV["OMP_NUM_THREADS"] = os.environ.get("OMP_NUM_THREADS", "4")
ENV["CCX_NPROC_EQUATION_SOLVER"] = os.environ.get("D_CCX_NPROC_EQ", "1")
# every heavy subprocess runs in a memory-capped cgroup (safe_run.sh)
SAFE = os.path.abspath(
  os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "safe_run.sh")
)
ENV["MEM"] = os.environ.get("MEM", "11G")
ENV["MEMHIGH"] = os.environ.get("MEMHIGH", "10G")
ENV.setdefault("CPUS", "600")
CCX = SNAP + "/usr/bin/ccx"
GMSH = SNAP + "/usr/bin/gmsh"


# ------------------------------------------------------------------ meshing
def gmsh_mesh(step, out_msh, hmax, fields=(), hmin=0.2, order=2, log=None):
  """Tet mesh of a STEP solid. fields: list of (xmin,xmax,ymin,ymax,zmin,zmax,h)
  boxes with a finer size inside. Writes MSH 2.2 ASCII."""
  geo = out_msh[:-4] + ".geo"
  L = [
    'SetFactory("OpenCASCADE");',
    'Merge "%s";' % os.path.abspath(step),
    "Mesh.CharacteristicLengthMax = %g;" % hmax,
    "Mesh.CharacteristicLengthMin = %g;" % hmin,
    "Mesh.ElementOrder = %d;" % order,
    "Mesh.SecondOrderLinear = 1;",
    "Mesh.HighOrderOptimize = 0;",
    "Mesh.Algorithm = 6;",
    "Mesh.Algorithm3D = 1;",
    "Mesh.Optimize = 1;",
    "Mesh.MshFileVersion = 2.2;",
    "Mesh.CharacteristicLengthFromCurvature = 1;",
    "Mesh.MinimumElementsPerTwoPi = 12;",
  ]
  fids = []
  for i, f in enumerate(fields, start=1):
    x0, x1, y0, y1, z0, z1, h = f
    L += [
      "Field[%d] = Box;" % i,
      "Field[%d].VIn = %g;" % (i, h),
      "Field[%d].VOut = %g;" % (i, hmax),
      "Field[%d].XMin = %g; Field[%d].XMax = %g;" % (i, x0, i, x1),
      "Field[%d].YMin = %g; Field[%d].YMax = %g;" % (i, y0, i, y1),
      "Field[%d].ZMin = %g; Field[%d].ZMax = %g;" % (i, z0, i, z1),
      "Field[%d].Thickness = %g;" % (i, 3 * h),
    ]
    fids.append(i)
  if fids:
    n = len(fids) + 1
    L += [
      "Field[%d] = Min;" % n,
      "Field[%d].FieldsList = {%s};" % (n, ",".join(map(str, fids))),
      "Background Field = %d;" % n,
      "Mesh.CharacteristicLengthExtendFromBoundary = 0;",
    ]
  open(geo, "w").write("\n".join(L) + "\n")
  r = subprocess.run(
    [SAFE, GMSH, geo, "-3", "-nt", "6", "-o", out_msh],
    env=ENV,
    capture_output=True,
    text=True,
  )
  if log:
    open(log, "w").write(r.stdout + r.stderr)
  if r.returncode != 0 or not os.path.exists(out_msh):
    raise RuntimeError("gmsh failed: " + r.stderr[-2000:])
  return out_msh


def read_msh_tet10(path):
  """Returns nodes (N,3) with ids (N,), tets (M,10) as node ids in CalculiX
  C3D10 order (checked geometrically)."""
  f = open(path)
  ids, xyz, tets = [], [], []
  line = f.readline()
  while line:
    if line.startswith("$Nodes"):
      n = int(f.readline())
      for _ in range(n):
        p = f.readline().split()
        ids.append(int(p[0]))
        xyz.append([float(p[1]), float(p[2]), float(p[3])])
    elif line.startswith("$Elements"):
      n = int(f.readline())
      for _ in range(n):
        p = f.readline().split()
        if p[1] == "11":
          nt = int(p[2])
          tets.append([int(v) for v in p[3 + nt :]])
    line = f.readline()
  ids = np.array(ids)
  xyz = np.array(xyz)
  tets = np.array(tets)
  # map to positions
  pos = np.zeros(ids.max() + 1, dtype=int)
  pos[ids] = np.arange(len(ids))
  P = xyz[pos[tets]]
  # CalculiX C3D10: mid nodes 5:(1,2) 6:(2,3) 7:(3,1) 8:(1,4) 9:(2,4) 10:(3,4)
  pairs = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]
  for k, (a, b) in enumerate(pairs):
    m = 0.5 * (P[:, a] + P[:, b])
    bad = np.linalg.norm(P[:, 4 + k] - m, axis=1) > 1e-6
    if bad.any():
      # try to find the matching mid node among 4..9 and permute
      for e in np.where(bad)[0]:
        for j in range(4, 10):
          if np.linalg.norm(P[e, j] - m[e]) < 1e-6:
            tets[e, 4 + k], tets[e, j] = tets[e, j], tets[e, 4 + k]
            P[e, [4 + k, j]] = P[e, [j, 4 + k]]
            break
  # orientation: positive volume
  v = np.einsum(
    "ij,ij->i",
    np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]),
    P[:, 3] - P[:, 0],
  )
  neg = v < 0
  if neg.any():
    t = tets[neg].copy()
    # swap vertices 1<->2 and the mid nodes accordingly
    t2 = t.copy()
    t2[:, 1], t2[:, 2] = t[:, 2], t[:, 1]
    t2[:, 4], t2[:, 6] = t[:, 6], t[:, 4]  # (1,2)->(1,3)... see pairs
    t2[:, 5] = t[:, 5]
    t2[:, 8], t2[:, 9] = t[:, 9], t[:, 8]
    tets[neg] = t2
  return ids, xyz, tets


# ccx C3D10 faces (1-based node positions): S1 1-2-3, S2 1-4-2, S3 2-4-3, S4 3-4-1
TET_FACES = [(0, 1, 2), (0, 3, 1), (1, 3, 2), (2, 3, 0)]


def boundary_faces(tets):
  """(elem_index, face_no 1..4) of the outer faces."""
  from collections import Counter

  keys = []
  for f, (a, b, c) in enumerate(TET_FACES):
    k = np.sort(tets[:, [a, b, c]], axis=1)
    keys.append(k)
  allk = np.vstack(keys)
  cnt = Counter(map(tuple, allk))
  out = []
  m = len(tets)
  for f in range(4):
    for e in range(m):
      if cnt[tuple(keys[f][e])] == 1:
        out.append((e, f + 1))
  return out


def face_geom(face_list, tets, xyz_of):
  """centroid and outward unit normal for each (e, f)."""
  cs, ns = [], []
  for e, f in face_list:
    a, b, c = TET_FACES[f - 1]
    p = xyz_of(tets[e, [a, b, c]])
    q = xyz_of(tets[e])
    n = np.cross(p[1] - p[0], p[2] - p[0])
    cen = p.mean(axis=0)
    # outward: away from the element centroid
    if np.dot(n, cen - q[:4].mean(axis=0)) < 0:
      n = -n
    cs.append(cen)
    ns.append(n / np.linalg.norm(n))
  return np.array(cs), np.array(ns)


# --------------------------------------------------------------- inp writing
def fmt_nodes(ids, xyz):
  return "\n".join(
    "%d,%.6f,%.6f,%.6f" % (i, x, y, z) for i, (x, y, z) in zip(ids, xyz)
  )


def fmt_elems(eids, conn):
  out = []
  for e, c in zip(eids, conn):
    c = list(c)
    if len(c) > 15:
      out.append(
        "%d,%s,\n%s"
        % (e, ",".join(map(str, c[:15])), ",".join(map(str, c[15:])))
      )
    else:
      out.append("%d,%s" % (e, ",".join(map(str, c))))
  return "\n".join(out)


def fmt_set(ids, per=16):
  ids = list(ids)
  return "\n".join(
    ",".join(map(str, ids[i : i + per])) for i in range(0, len(ids), per)
  )


def run_ccx(job_dir, job):
  r = subprocess.run(
    [SAFE, CCX, "-i", job], cwd=job_dir, env=ENV, capture_output=True, text=True
  )
  open(os.path.join(job_dir, job + ".log"), "w").write(r.stdout + r.stderr)
  ok = ("Job finished" in r.stdout) and r.returncode == 0
  if not ok:
    raise RuntimeError("ccx failed in %s: %s" % (job_dir, r.stdout[-3000:]))
  return r.stdout


# ------------------------------------------------------------- frd parsing
def read_frd(path):
  """Returns list of steps: {name: {node: values}} per result block, with the
  block's step/time from the 100CL header."""
  steps = []
  cur = None
  name = None
  data = None
  with open(path) as f:
    for line in f:
      if line.startswith("    1PSTEP"):
        continue
      if line[2:7] == "100CL":
        p = line.split()
        stepno = int(p[-1]) if len(p) > 5 else None
        cur = {"_hdr": line.strip()}
        continue
      if line.startswith(" -4"):
        name = line.split()[1]
        data = {}
        continue
      if line.startswith(" -5"):
        continue
      if line.startswith(" -1") and data is not None:
        nid = int(line[3:13])
        s = line[13:]
        vals = [
          float(s[i : i + 12])
          for i in range(0, len(s.rstrip("\n")), 12)
          if s[i : i + 12].strip()
        ]
        data[nid] = vals
        continue
      if line.startswith(" -3") and data is not None and cur is not None:
        cur[name] = data
        if name in ("DISP",) or "DISP" not in cur:
          pass
        if not steps or steps[-1] is not cur:
          steps.append(cur)
        data = None
  return steps


def group_frd(steps):
  """ccx writes one 100CL block per result type; merge consecutive blocks with
  the same step/increment header time into one dict per time point."""
  out = []
  last_key = None
  for s in steps:
    h = s["_hdr"].split()
    key = h[2] if len(h) > 2 else None  # time value
    if out and key == last_key and not (set(s) - {"_hdr"}) & set(out[-1]):
      out[-1].update({k: v for k, v in s.items() if k != "_hdr"})
    else:
      out.append(dict(s))
    last_key = key
  return out


def arr(block, ids, ncomp):
  a = np.full((len(ids), ncomp), np.nan)
  for i, n in enumerate(ids):
    v = block.get(int(n))
    if v is not None:
      a[i, : len(v[:ncomp])] = v[:ncomp]
  return a


def vm(S):
  sx, sy, sz, txy, tyz, tzx = S.T
  return np.sqrt(
    0.5 * ((sx - sy) ** 2 + (sy - sz) ** 2 + (sz - sx) ** 2)
    + 3 * (txy**2 + tyz**2 + tzx**2)
  )


def principal(S):
  sx, sy, sz, txy, tyz, tzx = S.T
  T = np.zeros((len(S), 3, 3))
  T[:, 0, 0], T[:, 1, 1], T[:, 2, 2] = sx, sy, sz
  T[:, 0, 1] = T[:, 1, 0] = txy
  T[:, 1, 2] = T[:, 2, 1] = tyz
  T[:, 0, 2] = T[:, 2, 0] = tzx
  return np.linalg.eigvalsh(T)  # ascending: min, mid, max


def read_dat_rf(path):
  """Parse *NODE PRINT RF blocks of a .dat: list of (title, {node: (fx,fy,fz)})."""
  out = []
  cur = None
  for line in open(path):
    if "forces (fx,fy,fz)" in line:
      cur = {}
      out.append((line.strip(), cur))
      continue
    p = line.split()
    if cur is not None and len(p) == 4:
      try:
        cur[int(p[0])] = tuple(float(v) for v in p[1:])
      except ValueError:
        cur = None
    elif cur is not None and p and not p[0].isdigit():
      cur = None
  return out


# ---------------------------------------------------------- loads on faces
FACE_MIDS = {1: (4, 5, 6), 2: (7, 8, 4), 3: (8, 9, 5), 4: (9, 7, 6)}


def face_nodes(tets, faces):
  """all 6 node ids of each (e, f) face."""
  out = []
  for e, f in faces:
    a, b, c = TET_FACES[f - 1]
    out.append(list(tets[e, [a, b, c]]) + list(tets[e, list(FACE_MIDS[f])]))
  return np.array(out)


def consistent_loads(tets, faces, areas, tract):
  """Nodal forces of a uniform traction vector field on tet10 faces.
  tract: (nf,3) traction per face (force/area). Quadratic triangle: corner
  nodes 0, mid nodes A/3."""
  F = {}
  for (e, f), A, t in zip(faces, areas, tract):
    for n in tets[e, list(FACE_MIDS[f])]:
      F[n] = F.get(n, 0) + t * A / 3.0
  return F


def face_areas(faces, tets, xyz_of):
  A = []
  for e, f in faces:
    a, b, c = TET_FACES[f - 1]
    p = xyz_of(tets[e, [a, b, c]])
    A.append(0.5 * np.linalg.norm(np.cross(p[1] - p[0], p[2] - p[0])))
  return np.array(A)


def write_cloads(F, scale=1.0):
  L = []
  for n, v in F.items():
    for d in range(3):
      if abs(v[d]) > 1e-12:
        L.append("%d,%d,%.6e" % (n, d + 1, v[d] * scale))
  return "\n".join(L)


class Mesh:
  """tet10 mesh with lookup helpers."""

  def __init__(self, msh):
    self.ids, self.xyz, self.tets = read_msh_tet10(msh)
    self.pos = np.zeros(self.ids.max() + 1, dtype=int)
    self.pos[self.ids] = np.arange(len(self.ids))
    self.bf = boundary_faces(self.tets)
    self.fc, self.fn = face_geom(self.bf, self.tets, self.X)
    self.fa = face_areas(self.bf, self.tets, self.X)

  def X(self, nid):
    return self.xyz[self.pos[np.asarray(nid)]]

  def faces_where(self, mask):
    idx = np.where(mask)[0]
    return [self.bf[i] for i in idx], self.fa[idx], self.fc[idx], self.fn[idx]

  def nodes_of_faces(self, faces):
    return np.unique(face_nodes(self.tets, faces))
