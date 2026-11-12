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

"""Triangle-mesh helpers for the research tools: STL reading and writing, and
decimation by vertex clustering (no dependency beyond numpy)."""

import re
import struct
from pathlib import Path

import numpy as np


def read_stl(path: Path) -> np.ndarray:
  """Triangles (n, 3, 3) of a binary or ASCII STL."""
  data = path.read_bytes()
  if len(data) >= 84:
    n = struct.unpack("<I", data[80:84])[0]
    if len(data) == 84 + 50 * n:
      raw = np.frombuffer(
        data[84:],
        np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
      )
      return raw["v"].astype(float)
  text = data.decode("ascii", errors="replace")
  v = re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", text)
  if not v or len(v) % 3:
    raise SystemExit(f"{path} is not a binary or ASCII STL")
  return np.array(v, float).reshape(-1, 3, 3)


def write_stl(tri: np.ndarray) -> bytes:
  n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
  norm = np.linalg.norm(n, axis=1, keepdims=True)
  n = np.divide(n, norm, out=np.zeros_like(n), where=norm > 0)
  out = bytearray(80) + struct.pack("<I", len(tri))
  for i in range(len(tri)):
    out += struct.pack("<12fH", *n[i], *tri[i].ravel(), 0)
  return bytes(out)


def cluster_vertices(tri: np.ndarray, cell: float) -> np.ndarray:
  """Merges the vertices that fall in the same cubic cell of side `cell`, at
  their mean, and drops the triangles that collapse. The cheapest decimation
  there is, with no dependency; it keeps the mesh closed but not its fine
  detail."""
  points = tri.reshape(-1, 3)
  keys = np.floor((points - points.min(0)) / cell).astype(np.int64)
  _, inverse = np.unique(keys, axis=0, return_inverse=True)
  inverse = inverse.reshape(-1)
  count = inverse.max() + 1
  sums = np.zeros((count, 3))
  for axis in range(3):
    sums[:, axis] = np.bincount(inverse, points[:, axis], count)
  merged = sums / np.bincount(inverse, minlength=count)[:, None]
  faces = inverse.reshape(-1, 3)
  keep = (
    (faces[:, 0] != faces[:, 1])
    & (faces[:, 1] != faces[:, 2])
    & (faces[:, 0] != faces[:, 2])
  )
  return merged[faces[keep]]


def decimate(tri: np.ndarray, target: int) -> np.ndarray:
  """Vertex clustering with the largest cell that keeps at least `target`
  triangles (bisection on the cell size)."""
  extent = (tri.reshape(-1, 3).max(0) - tri.reshape(-1, 3).min(0)).max()
  lo, hi = extent * 1e-5, extent / 2
  best = tri
  for _ in range(14):
    mid = (lo + hi) / 2
    out = cluster_vertices(tri, mid)
    if len(out) >= target:
      best, lo = out, mid
    else:
      hi = mid
  return best
