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

"""Slices an STL to binary G-code with PrusaSlicer, headless (step 5g).

To give the mock printer a real print job from a mesh: the printer service
builds its model from the G-code, so the G-code of a figurine tests that path on
something that is not a fixture.

PrusaSlicer's command line cannot resolve a vendor preset (they inherit from
each other), so the presets are flattened from the vendor bundle into plain
config files first. The default presets are a Prusa Core One, a 0.4 mm nozzle,
0.2 mm layers (BALANCED) and Prusament PLA, as the warrior job in
`tools/printer/README.md`, binary G-code (`.bgcode`) as a real Core One gets.

  bazel run //research/tools:slice_part -- --stl part.stl --out /tmp/slice

The slicer is found as a user Flatpak (`com.prusa3d.PrusaSlicer`); for another
install give `--slicer` and `--bundle` (`PrusaResearch.ini`).
"""

import argparse
import re
import subprocess
import tempfile
from pathlib import Path

FLATPAK = "com.prusa3d.PrusaSlicer"
# The keys a flattened preset must not carry into --load: they select presets.
_DROP = (
  "compatible_printers",
  "compatible_printers_condition",
  "compatible_prints",
  "compatible_prints_condition",
  "renamed_from",
  "alias",
  "filament_settings_id",
)


def parse_bundle(text: str) -> dict[str, dict[str, str]]:
  """The sections of a vendor bundle (`[kind:name]`) as key/value mappings."""
  sections: dict[str, dict[str, str]] = {}
  current = None
  for line in text.splitlines():
    header = re.match(r"^\[(.+?)\]\s*$", line)
    if header:
      current = sections.setdefault(header.group(1), {})
    elif (
      current is not None and "=" in line and not line.lstrip().startswith("#")
    ):
      key, value = line.split("=", 1)
      current[key.strip()] = value.strip()
  return sections


def flatten(
  sections: dict[str, dict[str, str]], key: str, _seen: tuple[str, ...] = ()
) -> dict[str, str]:
  """A preset with its `inherits` chain resolved: parents first (a list is
  separated by `;`), later parents and then its own keys overriding."""
  if key in _seen:
    raise ValueError(f"inheritance cycle at {key}")
  if key not in sections:
    raise KeyError(f"no preset {key!r} in the bundle")
  own = sections[key]
  kind = key.split(":", 1)[0]
  merged: dict[str, str] = {}
  for parent in (
    p.strip() for p in own.get("inherits", "").strip('"').split(";")
  ):
    if parent:
      merged.update(flatten(sections, f"{kind}:{parent}", _seen + (key,)))
  merged.update({k: v for k, v in own.items() if k != "inherits"})
  for dropped in _DROP:
    merged.pop(dropped, None)
  return merged


def flatpak_bundle() -> Path:
  location = subprocess.run(
    ["flatpak", "info", "--show-location", FLATPAK],
    capture_output=True,
    text=True,
    check=True,
  ).stdout.strip()
  return Path(location) / "files/share/PrusaSlicer/profiles/PrusaResearch.ini"


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--stl", type=Path, required=True)
  parser.add_argument("--out", type=Path, default=None)
  parser.add_argument("--printer", default="Prusa CORE One 0.4 nozzle")
  parser.add_argument(
    "--print", dest="print_preset", default="0.20mm BALANCED @COREONE 0.4"
  )
  parser.add_argument("--filament", default="Prusament PLA @COREONE")
  parser.add_argument("--center", default="125,110", help="x,y on the bed (mm)")
  parser.add_argument(
    "--bundle", type=Path, default=None, help="PrusaResearch.ini"
  )
  parser.add_argument(
    "--slicer",
    default=None,
    help="the slicer command, e.g. prusa-slicer; default: the Flatpak",
  )
  args = parser.parse_args()

  stl = args.stl.resolve()
  out = (args.out or Path(tempfile.mkdtemp(prefix="slice_"))).resolve()
  out.mkdir(parents=True, exist_ok=True)
  bundle = args.bundle or flatpak_bundle()
  sections = parse_bundle(bundle.read_text())
  configs = []
  for key, name in (
    (f"printer:{args.printer}", "printer.ini"),
    (f"print:{args.print_preset}", "print.ini"),
    (f"filament:{args.filament}", "filament.ini"),
  ):
    settings = flatten(sections, key)
    path = out / name
    path.write_text("".join(f"{k} = {v}\n" for k, v in settings.items()))
    configs.append(path)
    print(f"{name}: {len(settings)} settings from [{key}]")

  gcode = out / f"{stl.stem}.bgcode"
  if args.slicer:
    command = args.slicer.split()
  else:
    # The sandbox sees only what it is given.
    command = [
      "flatpak",
      "run",
      f"--filesystem={out}",
      f"--filesystem={stl.parent}",
      "--command=prusa-slicer",
      FLATPAK,
    ]
  for config in configs:
    command += ["--load", str(config)]
  command += [
    "--export-gcode",
    "--center",
    args.center,
    "-o",
    str(gcode),
    str(stl),
  ]
  subprocess.run(command, check=True, timeout=900)
  print(f"{gcode}: {gcode.stat().st_size} bytes")


if __name__ == "__main__":
  main()
