"""Flatten the 2.9.7 Core One PETG profiles into one ini for PrusaSlicer 2.8.1.
Run: python3 -I make_ini.py  (needs PrusaResearch_2.9.7.ini from
git -C ~/gits/PrusaSlicer show version_2.9.7:resources/profiles/PrusaResearch.ini)"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "facts", "scripts"))
sys.argv = ["x", os.path.join(HERE, "PrusaResearch_2.9.7.ini")]
import resolve_ini as R  # parses the file on import

out = {}
for kind, name in (
  ("printer", "Prusa CORE One 0.4 nozzle"),
  ("print", "0.20mm STRUCTURAL @COREONE 0.4"),
  ("filament", "Prusament PETG @COREONE"),
):
  r = R.resolve(name, kind)
  assert r, name
  for k, v in r.items():
    if k in (
      "inherits",
      "compatible_printers_condition",
      "compatible_prints_condition",
      "compatible_printers",
      "compatible_prints",
      "renamed_from",
    ):
      continue
    out[k] = v
out["binary_gcode"] = "0"
open(
  os.path.join(HERE, "coreone_petg_structural_0.20_flat_2.9.7.ini"), "w"
).write("".join(f"{k} = {v}\n" for k, v in out.items()))
print(len(out), "keys")
