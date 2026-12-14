# Copyright 2026 Intrinsic Innovation LLC
# Licensed under the Apache License, Version 2.0.
"""Minimal CalculiX .frd (ASCII) reader for nodal result blocks."""

import numpy as np


def read_frd_fast(path, keep=None, last_increment_only=True):
  """List of result sets, one per output time point (step end), each a dict
  name -> (node ids (n,), values (n, k)). A new set starts when a block name
  repeats. keep: optional set of block names to keep (others skipped)."""
  sets = []
  cur = {}
  name = None
  nid, rows = [], []
  hdr = None
  with open(path) as f:
    for line in f:
      c = line[:3]
      if c == " -1" and name is not None:
        nid.append(int(line[3:13]))
        rows.append(line[13:].rstrip("\n"))
      elif c == " -4":
        name = line.split()[1]
        if keep is not None and name not in keep:
          name = None
        nid, rows = [], []
      elif c == " -3" and name is not None:
        w = 12
        ncomp = max(len(r) for r in rows) // w
        vals = np.array(
          [
            [
              float(r[i * w : (i + 1) * w])
              if r[i * w : (i + 1) * w].strip()
              else np.nan
              for i in range(ncomp)
            ]
            for r in rows
          ]
        )
        if name in cur:
          sets.append(cur)
          cur = {}
        cur[name] = (np.array(nid), vals)
        cur["_hdr"] = hdr
        name = None
      elif line[2:7] == "100CL":
        hdr = line.strip()
  if cur:
    sets.append(cur)
  return sets
