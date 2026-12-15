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

"""Reads the root BUILD file as text, for tests of how the cells are wired.

The BUILD is not evaluated: the helpers find the string attributes of its
`intrinsic_asset_instance` calls and the `_TEST_PARTS` dict, which is enough to
know which world objects the solutions create and from which assets.
"""

import pathlib
import re

ROOT_BUILD = pathlib.Path("BUILD")


def read() -> str:
  return ROOT_BUILD.read_text(encoding="utf-8")


def _strings(block: str) -> dict[str, str]:
  return dict(re.findall(r'^\s+(\w+) = "([^"]*)",?$', block, re.M))


def parts_by_package() -> dict[str, str]:
  """_TEST_PARTS: part name -> the package of its scene object."""
  body = re.search(r"_TEST_PARTS = \{(.*?)\n\}", read(), re.S).group(1)
  return dict(re.findall(r'"(\w+)": "([^"]+)"', body))


def instances() -> list[dict[str, str]]:
  """The `intrinsic_asset_instance` calls with literal strings.

  Each has `name`, `asset` and `instance_name` (the world object's name;
  `name` when the call has none). The instances made in a loop over
  _TEST_PARTS are added, as `ai.intrinsic.<part>`; instances whose asset is a
  `select` have no `asset`.
  """
  found = []
  for block in re.findall(
    r"^intrinsic_asset_instance\(\n(.*?)\n\)", read(), re.S | re.M
  ):
    attrs = _strings(block)
    if "name" not in attrs:
      continue
    attrs.setdefault("instance_name", attrs["name"])
    found.append(attrs)
  for part in parts_by_package():
    found.append(
      {"name": part, "asset": "ai.intrinsic." + part, "instance_name": part}
    )
  return found


def instance_names() -> set[str]:
  return {i["instance_name"] for i in instances()}


def block(call: str, name: str) -> str:
  """The text of the BUILD call `call(name = "<name>", ...)`."""
  match = re.search(
    rf'^{call}\(\n    name = "{name}",\n(.*?)\n\)', read(), re.S | re.M
  )
  if match is None:
    raise KeyError(f"{call} {name} not found in the root BUILD")
  return match.group(1)
