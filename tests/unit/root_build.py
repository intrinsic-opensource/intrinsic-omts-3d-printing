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

"""Reads the root BUILD file, for tests of how the cells are wired.

The BUILD is Starlark, whose syntax is a subset of Python's, so it is parsed
with `ast` rather than matched as text: the results do not depend on how the
file is formatted (wrapped lists, attribute order, comments). It is not
evaluated by Bazel. `solution_list` evaluates one attribute of a call for a
given set of matching `select` conditions, which is enough to know which world
objects and world updates a solution has for a given set of flags.
"""

import ast
import functools
import pathlib
from typing import Any

ROOT_BUILD = pathlib.Path("BUILD")

_DEFAULT = "//conditions:default"


def read() -> str:
  return ROOT_BUILD.read_text(encoding="utf-8")


@functools.cache
def _tree() -> ast.Module:
  return ast.parse(read(), filename=str(ROOT_BUILD))


@functools.cache
def _constants() -> dict[str, Any]:
  """Top-level assignments of literals (`_TEST_PARTS = {...}`)."""
  found = {}
  for node in _tree().body:
    if (
      isinstance(node, ast.Assign)
      and len(node.targets) == 1
      and isinstance(node.targets[0], ast.Name)
    ):
      try:
        found[node.targets[0].id] = ast.literal_eval(node.value)
      except ValueError:
        pass
  return found


# Symbols the BUILD loads from a .bzl whose value this reader cannot know:
# PRINTERS comes from @printer_profiles, generated from a folder on the
# machine that builds. A select branch that uses one of these evaluates to
# nothing; any other expression the reader cannot evaluate is an error, so a
# new construct in the BUILD fails the tests instead of silently reading as
# an empty list.
_UNRESOLVABLE = frozenset({"PRINTERS"})


class _Unknown(Exception):
  """An expression this reader cannot evaluate (a loaded symbol, a call).
  `symbol` is the name, when it is a bare name that is not in scope."""

  def __init__(self, text: str, symbol: str | None = None):
    super().__init__(text)
    self.symbol = symbol


def _eval(node: ast.AST, scope: dict[str, Any], active: frozenset[str]):
  """Evaluates a Starlark expression of the BUILD.

  `select({...})` takes the branch whose condition is in `active`, else the
  default branch, else raises KeyError (as Bazel fails analysis).
  """
  if isinstance(node, ast.Constant):
    return node.value
  if isinstance(node, ast.List | ast.Tuple):
    return [_eval(e, scope, active) for e in node.elts]
  if isinstance(node, ast.Dict):
    return {
      _eval(k, scope, active): _eval(v, scope, active)
      for k, v in zip(node.keys, node.values, strict=True)
    }
  if isinstance(node, ast.Name):
    if node.id in scope:
      return scope[node.id]
    raise _Unknown(node.id, symbol=node.id)
  if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
    return _eval(node.left, scope, active) + _eval(node.right, scope, active)
  if isinstance(node, ast.BoolOp) and isinstance(node.op, ast.Or):
    value = None
    for operand in node.values:
      value = _eval(operand, scope, active)
      if value:
        return value
    return value
  if isinstance(node, ast.Subscript):
    return _eval(node.value, scope, active)[_eval(node.slice, scope, active)]
  if isinstance(node, ast.Call):
    if (
      isinstance(node.func, ast.Attribute)
      and node.func.attr == "items"
      and not node.args
    ):
      return list(_eval(node.func.value, scope, active).items())
    if isinstance(node.func, ast.Name) and node.func.id == "select":
      return _select(node, scope, active)
    raise _Unknown(ast.unparse(node))
  if isinstance(node, ast.ListComp) and len(node.generators) == 1:
    gen = node.generators[0]
    out = []
    for item in _eval(gen.iter, scope, active):
      inner = dict(scope)
      _bind(gen.target, item, inner)
      if all(_eval(c, inner, active) for c in gen.ifs):
        out.append(_eval(node.elt, inner, active))
    return out
  raise _Unknown(ast.unparse(node))


def _bind(target: ast.AST, value: Any, scope: dict[str, Any]) -> None:
  if isinstance(target, ast.Name):
    scope[target.id] = value
  elif isinstance(target, ast.Tuple):
    for t, v in zip(target.elts, value, strict=True):
      _bind(t, v, scope)
  else:
    raise _Unknown(ast.unparse(target))


def _select(node: ast.Call, scope, active):
  branches = node.args[0]
  keys = [_eval(k, scope, active) for k in branches.keys]
  matching = [i for i, k in enumerate(keys) if k in active]
  if len(matching) > 1:
    raise ValueError(f"several select branches match: {keys}")
  if not matching:
    if _DEFAULT not in keys:
      raise KeyError(f"no select branch matches {sorted(active)}: {keys}")
    matching = [keys.index(_DEFAULT)]
  try:
    return _eval(branches.values[matching[0]], scope, active)
  except _Unknown as error:
    # A branch that uses a loaded symbol (PRINTERS): unknown, so empty.
    if error.symbol in _UNRESOLVABLE:
      return []
    raise


def _select_keys(node: ast.AST) -> set[str]:
  """The condition labels of every `select` under `node`."""
  keys = set()
  for sub in ast.walk(node):
    if (
      isinstance(sub, ast.Call)
      and isinstance(sub.func, ast.Name)
      and sub.func.id == "select"
    ):
      keys.update(_eval(k, {}, frozenset()) for k in sub.args[0].keys)
  return keys


def _check_conditions(solution: str, active) -> None:
  """Raises ValueError for a condition of `active` that no `select` of
  `intrinsic_solution(name = solution)` has as a key: a mistyped label would
  otherwise read as the default branch everywhere."""
  if isinstance(active, str):
    raise TypeError(f"conditions must be a set of labels, not {active!r}")
  unknown = set(active) - _select_keys(_find("intrinsic_solution", solution))
  if unknown:
    raise ValueError(
      f"conditions not used by any select of {solution}: {sorted(unknown)}"
    )


def _calls(func: str):
  """The top-level calls `func(...)`, including those in a list comprehension
  over a BUILD constant, with their comprehension scopes."""
  for node in _tree().body:
    if not isinstance(node, ast.Expr):
      continue
    value = node.value
    if (
      isinstance(value, ast.Call)
      and isinstance(value.func, ast.Name)
      and value.func.id == func
    ):
      yield value, {}
    elif (
      isinstance(value, ast.ListComp)
      and isinstance(value.elt, ast.Call)
      and isinstance(value.elt.func, ast.Name)
      and value.elt.func.id == func
      and len(value.generators) == 1
    ):
      gen = value.generators[0]
      try:
        items = _eval(gen.iter, _constants(), frozenset())
      except _Unknown:
        continue
      for item in items:
        scope = {}
        _bind(gen.target, item, scope)
        yield value.elt, scope


def _kwargs(call: ast.Call) -> dict[str, ast.AST]:
  return {k.arg: k.value for k in call.keywords if k.arg}


def _find(call: str, name: str) -> ast.Call:
  for node, scope in _calls(call):
    kwargs = _kwargs(node)
    if "name" not in kwargs:
      continue
    try:
      if _eval(kwargs["name"], {**_constants(), **scope}, frozenset()) == name:
        return node
    except _Unknown:
      continue
  raise KeyError(f"{call} {name} not found in the root BUILD")


def parts_by_package() -> dict[str, str]:
  """_TEST_PARTS: part name -> the package of its scene object."""
  return dict(_constants()["_TEST_PARTS"])


def instances() -> list[dict[str, str]]:
  """The `intrinsic_asset_instance` calls, with their string attributes.

  Each has `name`, `asset` (unless it is a `select`) and `instance_name` (the
  world object's name; `name` when the call has none). The instances made in a
  loop over _TEST_PARTS are included.
  """
  found = []
  for node, scope in _calls("intrinsic_asset_instance"):
    attrs = {}
    for key, value in _kwargs(node).items():
      try:
        evaluated = _eval(value, {**_constants(), **scope}, frozenset())
      except (_Unknown, KeyError):
        continue
      if isinstance(evaluated, str):
        attrs[key] = evaluated
    if "name" not in attrs:
      continue
    attrs.setdefault("instance_name", attrs["name"])
    found.append(attrs)
  return found


def instance_names() -> set[str]:
  """The world object names of every instance of the BUILD, in any solution.
  Prefer `solution_instance_names`, which is scoped to one solution."""
  return {i["instance_name"] for i in instances()}


def block(call: str, name: str) -> str:
  """The source text of the BUILD call `call(name = "<name>", ...)`."""
  return ast.get_source_segment(read(), _find(call, name))


def solution_list(
  solution: str, attr: str, active: set[str] | frozenset[str] = frozenset()
) -> list[str]:
  """The list attribute `attr` of `intrinsic_solution(name = solution)`, with
  the `select` branches of the conditions in `active` (labels as written in
  the BUILD, e.g. ":with_test_parts", "//models/printer:layout_cube40") and
  the default branch of every other select. A branch that uses a loaded
  symbol evaluates to nothing. A condition that no select of the solution
  has as a key raises ValueError (a typo would otherwise pass unnoticed)."""
  _check_conditions(solution, active)
  node = _kwargs(_find("intrinsic_solution", solution))[attr]
  return _eval(node, dict(_constants()), frozenset(active))


def select_branches(call: str, name: str, attr: str) -> dict[str, Any]:
  """The branches of the `select` that is the value of `attr` of
  `call(name = "<name>", ...)`: condition -> value."""
  node = _kwargs(_find(call, name))[attr]
  if not (
    isinstance(node, ast.Call)
    and isinstance(node.func, ast.Name)
    and node.func.id == "select"
  ):
    raise ValueError(f"{call} {name}: {attr} is not a select")
  return _eval(node.args[0], dict(_constants()), frozenset())


def solution_instance_names(
  solution: str, active: set[str] | frozenset[str] = frozenset()
) -> set[str]:
  """The world object names of the instances `solution` lists for the
  conditions in `active` (see `solution_list`). Only instances of the root
  package (":name") are resolved; others are left out."""
  by_name = {i["name"]: i["instance_name"] for i in instances()}
  names = set()
  for label in solution_list(solution, "instances", active):
    if label.startswith(":"):
      names.add(by_name[label[1:]])
  return names


def selects_with_no_match_error(constant: str) -> list[list[str]]:
  """The condition keys of every `select(..., no_match_error = <constant>)`
  in the BUILD."""
  found = []
  for node in ast.walk(_tree()):
    if not (
      isinstance(node, ast.Call)
      and isinstance(node.func, ast.Name)
      and node.func.id == "select"
    ):
      continue
    error = _kwargs(node).get("no_match_error")
    if isinstance(error, ast.Name) and error.id == constant:
      found.append(
        [_eval(k, dict(_constants()), frozenset()) for k in node.args[0].keys]
      )
  return found


def solution_select_branches(solution: str, attr: str) -> dict[str, list]:
  """Every `select` branch of the attribute `attr` of `intrinsic_solution(name
  = solution)`: condition -> the concatenated values of its branches. A branch
  that uses a loaded symbol is left out."""
  node = _kwargs(_find("intrinsic_solution", solution))[attr]
  branches: dict[str, list] = {}
  for sub in ast.walk(node):
    if not (
      isinstance(sub, ast.Call)
      and isinstance(sub.func, ast.Name)
      and sub.func.id == "select"
    ):
      continue
    for key, value in zip(sub.args[0].keys, sub.args[0].values, strict=True):
      try:
        evaluated = _eval(value, dict(_constants()), frozenset())
      except _Unknown as error:
        if error.symbol in _UNRESOLVABLE:
          continue
        raise
      branches.setdefault(_eval(key, {}, frozenset()), []).extend(evaluated)
  return branches
