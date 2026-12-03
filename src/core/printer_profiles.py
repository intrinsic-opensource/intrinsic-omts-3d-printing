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

"""The printers registered with `tools/printer/setup_printer` (no secrets).

A profile is a JSON file in the printers folder (default
~/.config/omts/printers). The solution reads the same folder when it is built
and adds one PrusaLink service instance per profile; this module reads only
what a behavior tree needs to address a printer: its name, the name of its
service instance, and its door marker id. Never the login.
"""

import dataclasses
import json
import os
import pathlib

DEFAULT_PRINTERS_DIR = "~/.config/omts/printers"
PRINTERS_DIR_ENV = "OMTS_PRINTERS_DIR"


class PrinterProfileError(ValueError):
  """A profile that cannot be used, or two that clash."""


@dataclasses.dataclass(frozen=True)
class PrinterRef:
  """One registered printer, as a tree addresses it.

  Attributes:
      name: The name given to setup_printer.
      instance: The PrusaLink service instance that talks to it.
      marker_id: The ArUco id of the marker on its door; unique per printer.
  """

  name: str
  instance: str
  marker_id: int


def printers_dir(folder: str | os.PathLike | None = None) -> pathlib.Path:
  """`folder`, else $OMTS_PRINTERS_DIR, else the default folder."""
  chosen = folder or os.environ.get(PRINTERS_DIR_ENV) or DEFAULT_PRINTERS_DIR
  return pathlib.Path(chosen).expanduser()


def _ref(path: pathlib.Path) -> PrinterRef:
  try:
    doc = json.loads(path.read_text())
    name = doc["name"]
    marker_id = doc["marker"]["id"]
    # Profiles from the first version of setup_printer have no instance key.
    instance = doc.get("instance") or "printer_" + name.lower().replace(
      "-", "_"
    )
  except (OSError, KeyError, TypeError, AttributeError, ValueError) as exc:
    raise PrinterProfileError(
      f"{path}: not a usable profile ({exc!r})"
    ) from exc
  if not (
    isinstance(name, str)
    and name
    and isinstance(instance, str)
    and instance
    and isinstance(marker_id, int)
    and not isinstance(marker_id, bool)
    and marker_id >= 0
  ):
    raise PrinterProfileError(f"{path}: name, instance or marker id is invalid")
  return PrinterRef(name=name, instance=instance, marker_id=marker_id)


def load_printer_refs(
  folder: str | os.PathLike | None = None,
) -> list[PrinterRef]:
  """The registered printers, in file-name order; [] if the folder is absent.

  Raises:
      PrinterProfileError: a file is not a usable profile, or two printers
        share an instance name or a marker id.
  """
  path = printers_dir(folder)
  if not path.is_dir():
    return []
  refs = [_ref(file) for file in sorted(path.glob("*.json"))]
  seen_instances: dict[str, str] = {}
  seen_markers: dict[int, str] = {}
  for ref in refs:
    for table, key, what in (
      (seen_instances, ref.instance, "instance name"),
      (seen_markers, ref.marker_id, "marker id"),
    ):
      if key in table:
        raise PrinterProfileError(
          f"printers {table[key]!r} and {ref.name!r} have the same {what}"
          f" ({key}); run setup_printer again for one of them"
        )
      table[key] = ref.name
  return refs
