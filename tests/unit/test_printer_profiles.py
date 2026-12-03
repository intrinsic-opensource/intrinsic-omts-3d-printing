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

"""Tests for src/core/printer_profiles.py."""

import json
import os
import pathlib
import tempfile
from unittest import mock

from absl.testing import absltest

from src.core import printer_profiles as pp


def _write(folder: pathlib.Path, name: str, **overrides) -> pathlib.Path:
  doc = {
    "version": 2,
    "name": name,
    "instance": "printer_" + name.lower().replace("-", "_"),
    "printer": {"url": "http://h", "username": "u", "password": "SECRET"},
    "marker": {"id": 1},
  }
  doc.update(overrides)
  path = folder / f"{name}.json"
  path.write_text(json.dumps(doc))
  return path


class LoadPrinterRefsTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.tmp = pathlib.Path(tempfile.mkdtemp())
    self.addCleanup(lambda: __import__("shutil").rmtree(self.tmp))

  def test_reads_name_instance_and_marker_in_file_order(self):
    _write(self.tmp, "b", marker={"id": 2})
    _write(self.tmp, "a", marker={"id": 1})
    self.assertEqual(
      pp.load_printer_refs(self.tmp),
      [pp.PrinterRef("a", "printer_a", 1), pp.PrinterRef("b", "printer_b", 2)],
    )

  def test_never_carries_the_login(self):
    _write(self.tmp, "a")
    (ref,) = pp.load_printer_refs(self.tmp)
    self.assertNotIn("SECRET", repr(ref))

  def test_a_missing_or_empty_folder_is_no_printers(self):
    self.assertEqual(pp.load_printer_refs(self.tmp / "nope"), [])
    self.assertEqual(pp.load_printer_refs(self.tmp), [])

  def test_a_profile_without_an_instance_gets_the_derived_one(self):
    _write(self.tmp, "Old-One", instance="")
    self.assertEqual(
      pp.load_printer_refs(self.tmp)[0].instance, "printer_old_one"
    )

  def test_a_broken_file_names_itself(self):
    (self.tmp / "bad.json").write_text("{}")
    with self.assertRaisesRegex(pp.PrinterProfileError, "bad.json"):
      pp.load_printer_refs(self.tmp)

  def test_a_bool_or_negative_marker_is_refused(self):
    for marker_id in (True, -1, "1", None):
      _write(self.tmp, "a", marker={"id": marker_id})
      with self.assertRaises(pp.PrinterProfileError, msg=repr(marker_id)):
        pp.load_printer_refs(self.tmp)

  def test_two_printers_cannot_share_a_marker_or_an_instance(self):
    _write(self.tmp, "a", marker={"id": 3})
    _write(self.tmp, "b", marker={"id": 3})
    with self.assertRaisesRegex(pp.PrinterProfileError, "same marker id"):
      pp.load_printer_refs(self.tmp)
    _write(self.tmp, "b", marker={"id": 4}, instance="printer_a")
    with self.assertRaisesRegex(pp.PrinterProfileError, "same instance name"):
      pp.load_printer_refs(self.tmp)

  def test_the_folder_comes_from_the_argument_then_the_environment(self):
    other = pathlib.Path(tempfile.mkdtemp())
    self.addCleanup(lambda: __import__("shutil").rmtree(other))
    _write(other, "env")
    _write(self.tmp, "arg")
    with mock.patch.dict(os.environ, {pp.PRINTERS_DIR_ENV: str(other)}):
      self.assertEqual(pp.load_printer_refs()[0].name, "env")
      self.assertEqual(pp.load_printer_refs(self.tmp)[0].name, "arg")


if __name__ == "__main__":
  absltest.main()
