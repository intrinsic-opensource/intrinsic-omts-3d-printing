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
quadric decimation (fast-simplification, installed separately)."""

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


def decimate(tri: np.ndarray, target: int) -> np.ndarray:
  """Quadric edge collapse of a closed mesh down to `target` triangles, with
  fast-simplification, which is not one of the solution's Python dependencies:
  install it separately (research/tools/README.md). The result of a closed,
  manifold mesh is closed and manifold (vertex clustering was not)."""
  import fast_simplification  # noqa: PLC0415

  points = tri.reshape(-1, 3)
  # Weld the STL's repeated vertices; they are bit-identical, so no rounding
  # (which would merge distinct vertices of a fine mesh).
  _, first, inverse = np.unique(
    points, axis=0, return_index=True, return_inverse=True
  )
  faces = inverse.reshape(-1, 3).astype(np.int32)
  vertices = points[first].astype(np.float32)
  vertices, faces = fast_simplification.simplify(
    vertices, faces, target_count=target, agg=7
  )
  return vertices[faces].astype(float)
