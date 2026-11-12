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

"""Decimates an STL to about N triangles by quadric edge collapse, keeping its
units and position, and writes a binary STL.

  PYTHONPATH=$HOME/.local/share/omts-simplify \
    bazel run //research/tools:decimate_stl -- --stl in.stl --triangles 10000 \
    --out out.stl

Needs fast-simplification on PYTHONPATH (research/tools/README.md).
"""

import argparse
from pathlib import Path

from research.tools.mesh_tools import decimate, read_stl, write_stl


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
  parser.add_argument("--stl", type=Path, required=True)
  parser.add_argument("--triangles", type=int, required=True)
  parser.add_argument("--out", type=Path, required=True)
  args = parser.parse_args()
  tri = read_stl(args.stl)
  out = decimate(tri, args.triangles) if len(tri) > args.triangles else tri
  args.out.write_bytes(write_stl(out))
  print(f"{args.stl.name}: {len(tri)} -> {len(out)} triangles, {args.out}")


if __name__ == "__main__":
  main()
