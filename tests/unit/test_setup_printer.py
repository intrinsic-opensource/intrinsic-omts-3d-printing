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

"""Tests for tools/printer/setup_printer.py (no printer, no network)."""

import json
import os
import pathlib
import re
import shlex
import stat
import tempfile
from unittest import mock

from absl.testing import absltest

from services.prusalink import client as prusalink_client
from tools.printer import setup_printer as sp

MM = 72.0 / 25.4


def _args(**overrides):
  base = dict(
    profile_dir="",
    name="lab",
    url="192.168.1.50",
    username="maker",
    password="pw",
    password_env=None,
    marker_id=None,
    marker_mm=74.0,
    paper="a4",
    out_dir="",
    address="localhost:17080",
    skip_check=False,
    force=False,
  )
  base.update(overrides)
  return type("Args", (), base)()


def _profile(**overrides):
  base = dict(
    name="lab",
    instance="printer_lab",
    url="http://192.168.1.50",
    username="maker",
    password="pw",
    marker_id=1,
    nominal_mm=74.0,
    measured_mm=None,
    created="2026-01-01T00:00:00+00:00",
  )
  base.update(overrides)
  return sp.Profile(**base)


class UrlAndNameTest(absltest.TestCase):
  def test_accepted_forms(self):
    for text, want in (
      ("192.168.1.50", "http://192.168.1.50"),
      (" 192.168.1.50:8080 ", "http://192.168.1.50:8080"),
      ("http://printer.local/", "http://printer.local"),
      ("https://printer.local:8443", "https://printer.local:8443"),
      ("[fe80::1]:80", "http://[fe80::1]:80"),
    ):
      self.assertEqual(sp.normalize_url(text), want, text)

  def test_rejected_forms(self):
    for text in (
      "",
      "ftp://host",
      "http://user:pw@host",
      "http://host/path",
      "http://host?x=1",
      "http://host:0",
      "http://host:99999",
      "http://",
    ):
      with self.assertRaises(sp.SetupError, msg=text):
        sp.normalize_url(text)

  def test_names(self):
    self.assertEqual(sp.validate_name("core-one_2"), "core-one_2")
    self.assertEqual(sp.validate_name("TEsting-1"), "TEsting-1")
    self.assertEqual(sp.validate_name("  my  printer 2 "), "my_printer_2")
    for bad in ("", "../x", "-a", "x" * 33, "TEstING Prnter 0-1!$", "é"):
      with self.assertRaises(sp.SetupError, msg=bad):
        sp.validate_name(bad)

  def test_marker_limits(self):
    sp.validate_marker(1, 50.0)
    sp.validate_marker(1, 90.0)
    for marker_id, size in ((-1, 74), (50, 74), (1, 10), (1, 90.5), (1, 500)):
      with self.assertRaises(sp.SetupError):
        sp.validate_marker(marker_id, size)

  def test_the_default_marker_fits_the_handle_plate(self):
    # Design G's 100 mm plate: the 74 mm marker's label (quiet zone 0.17 of
    # the side on each edge) is 99.2 mm; an 80 mm one's (107.2) is too big.
    self.assertEqual(sp.DEFAULT_MARKER_MM, 74.0)
    label = sp.DEFAULT_MARKER_MM * (1 + 2 * sp.QUIET)
    self.assertAlmostEqual(label, 99.16)
    self.assertLessEqual(label, sp.PLATE_MM)
    self.assertGreater(80.0 * (1 + 2 * sp.QUIET), sp.PLATE_MM)
    self.assertBetween(sp.PLATE_FIT_MM, 74.0, 75.0)


class DeployCommandTest(absltest.TestCase):
  def test_default_folder_needs_no_argument(self):
    self.assertEqual(
      sp.deploy_command(),
      "bazel run //:rebot_solution -c opt -- --address=localhost:17080",
    )

  def test_custom_folder_is_passed_as_repo_env_and_quoted(self):
    with tempfile.TemporaryDirectory() as tmp:
      folder = pathlib.Path(tmp) / "my printers"
      parts = shlex.split(sp.deploy_command(str(folder), "10.0.0.2:17080"))
      self.assertIn(f"--repo_env=OMTS_PRINTERS_DIR={folder.resolve()}", parts)
      self.assertEqual(parts[-1], "--address=10.0.0.2:17080")

  def test_nothing_secret_is_in_it(self):
    self.assertNotIn("password", sp.deploy_command("/x"))


class InstanceNameTest(absltest.TestCase):
  def test_derived_names(self):
    self.assertEqual(sp.instance_name("Lab-1"), "printer_lab_1")
    self.assertEqual(sp.instance_name("a_b"), "printer_a_b")

  def test_every_valid_name_gives_a_valid_instance(self):
    sp.instance_name("x" * 32)


class UniquenessTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.tmp = pathlib.Path(tempfile.mkdtemp())
    self.addCleanup(lambda: __import__("shutil").rmtree(self.tmp))

  def _save(self, name, marker_id):
    sp.save_profile(
      self.tmp,
      _profile(name=name, instance=sp.instance_name(name), marker_id=marker_id),
    )

  def test_picks_the_lowest_free_marker(self):
    self.assertEqual(sp.check_unique(self.tmp, "a", None, "printer_a"), 1)
    self._save("a", 1)
    self._save("b", 3)
    self.assertEqual(sp.check_unique(self.tmp, "c", None, "printer_c"), 2)

  def test_refuses_a_used_marker_and_names_the_owner(self):
    self._save("a", 4)
    with self.assertRaisesRegex(sp.SetupError, "used by printer 'a'"):
      sp.check_unique(self.tmp, "b", 4, "printer_b")

  def test_a_printer_may_keep_its_own_marker_when_set_up_again(self):
    self._save("a", 4)
    self.assertEqual(sp.check_unique(self.tmp, "a", 4, "printer_a"), 4)
    self.assertEqual(sp.check_unique(self.tmp, "a", None, "printer_a"), 1)

  def test_refuses_two_names_with_the_same_instance(self):
    self._save("a-b", 1)
    with self.assertRaisesRegex(sp.SetupError, "instance name"):
      sp.check_unique(self.tmp, "a_b", None, "printer_a_b")

  def test_list_skips_and_reports_a_broken_file(self):
    self._save("a", 1)
    (self.tmp / "bad.json").write_text("{}")
    found, problems = sp.list_profiles(self.tmp)
    self.assertEqual([p.name for p in found], ["a"])
    self.assertEqual(len(problems), 1)


class ProfileTest(absltest.TestCase):
  def test_round_trip_and_mode(self):
    with tempfile.TemporaryDirectory() as tmp:
      path = sp.save_profile(pathlib.Path(tmp) / "sub", _profile())
      self.assertEqual(stat.S_IMODE(os.stat(path).st_mode), 0o600)
      self.assertEqual(sp.load_profile(path.parent, "lab"), _profile())

  def test_a_stale_temp_file_never_leaks_the_password(self):
    with tempfile.TemporaryDirectory() as tmp:
      d = pathlib.Path(tmp)
      stale = d / "lab.json.tmp"
      stale.write_text("old")
      os.chmod(stale, 0o644)
      path = sp.save_profile(d, _profile())
      self.assertEqual(stat.S_IMODE(os.stat(path).st_mode), 0o600)
      self.assertFalse(stale.exists())
      self.assertEqual(sp.load_profile(d, "lab").password, "pw")

  def test_an_old_profile_without_an_instance_gets_one(self):
    with tempfile.TemporaryDirectory() as tmp:
      d = pathlib.Path(tmp)
      path = sp.save_profile(d, _profile(name="Old-One", instance="x"))
      doc = json.loads(path.read_text())
      del doc["instance"]
      doc["version"] = 1
      path.write_text(json.dumps(doc))
      (d / "Old-One.json").write_text(json.dumps(doc))
      self.assertEqual(
        sp.load_profile(d, "Old-One").instance, "printer_old_one"
      )

  def test_missing_and_broken(self):
    with tempfile.TemporaryDirectory() as tmp:
      d = pathlib.Path(tmp)
      with self.assertRaises(sp.SetupError):
        sp.load_profile(d, "nope")
      (d / "bad.json").write_text("{}")
      with self.assertRaises(sp.SetupError):
        sp.load_profile(d, "bad")


class LabelTest(absltest.TestCase):
  def _stream(self, pdf: bytes) -> str:
    return pdf.split(b"stream\n", 1)[1].split(b"\nendstream", 1)[0].decode()

  def test_pdf_structure(self):
    pdf = sp.render_label(_profile())
    self.assertTrue(pdf.startswith(b"%PDF-1.6"))
    self.assertTrue(pdf.rstrip().endswith(b"%%EOF"))
    self.assertIn(b"/PrintScaling /None", pdf)
    xref = int(re.search(rb"startxref\n(\d+)", pdf).group(1))
    self.assertEqual(pdf[xref : xref + 4], b"xref")
    count = int(re.search(rb"xref\n0 (\d+)", pdf).group(1))
    for i in range(1, count):
      off = int(pdf[xref:].split(b"\n")[2 + i][:10])
      self.assertEqual(pdf[off : off + 8], b"%d 0 obj\n" % i, i)

  def test_black_square_and_ruler_have_the_stated_size(self):
    for size in (50.0, 74.0, 80.0):
      for paper in ("a4", "letter"):
        stream = self._stream(sp.render_label(_profile(nominal_mm=size), paper))
        geo = sp.label_geometry(size, paper)
        _, _, w, h = geo["square"]
        self.assertEqual((w, h), (size, size))
        black = re.findall(
          r"^0 g ([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+) re f$", stream, re.M
        )
        # The first filled rectangle is the whole black square.
        self.assertAlmostEqual(float(black[0][2]), size * MM, places=2)
        self.assertAlmostEqual(float(black[0][3]), size * MM, places=2)
        # The cut-guide ticks are short; the scale bar is the 100 mm line.
        lengths = [
          float(x2) - float(x1)
          for x1, x2 in re.findall(
            r"0 G [\d.]+ w ([\d.]+) [\d.]+ m ([\d.]+) [\d.]+ l S", stream
          )
        ]
        self.assertTrue(
          any(abs(v - 100.0 * MM) < 0.01 for v in lengths), (size, paper)
        )

  def test_white_cells_reproduce_the_marker(self):
    for marker_id in (0, 1, 7, 49):
      size = 74.0
      stream = self._stream(
        sp.render_label(_profile(marker_id=marker_id, nominal_mm=size))
      )
      geo = sp.label_geometry(size)
      sx, sy, _, _ = geo["square"]
      page_h = sp.PAPERS_MM["a4"][1]
      whites = re.findall(
        r"^1 g ([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+) re f$", stream, re.M
      )
      cell = size / 6
      grid = [[True] * 6 for _ in range(6)]
      for x, y, w, _h in whites:
        self.assertAlmostEqual(float(w), cell * MM, places=2)
        col = round((float(x) / MM - sx) / cell)
        row = round((page_h - float(y) / MM - cell - sy) / cell)
        grid[row][col] = False
      self.assertEqual(grid, sp.marker_cells(marker_id), marker_id)

  def test_text_is_escaped(self):
    self.assertEqual(sp._pdf_text("a(b)\\é"), "a\\(b\\)\\\\?")

  def test_the_label_carries_the_full_command(self):
    pdf = sp.render_label(_profile(name="lab"))
    self.assertIn(
      b"bazel run //tools/printer:setup_printer -- measure --name lab", pdf
    )

  def test_bad_paper(self):
    with self.assertRaises(sp.SetupError):
      sp.render_label(_profile(), "a0")


class CheckLoginTest(absltest.TestCase):
  def test_ok(self):
    fake = mock.Mock()
    fake.request.return_value = {"printer": {"state": "IDLE"}}
    with mock.patch.object(
      prusalink_client, "PrusaLinkClient", return_value=fake
    ):
      self.assertEqual(sp.check_login("http://h", "u", "p"), "IDLE")

  def test_rejected_login(self):
    fake = mock.Mock()
    fake.request.side_effect = prusalink_client.ServiceError(
      502, "upstream_authentication", "PrusaLink rejected credentials"
    )
    with mock.patch.object(
      prusalink_client, "PrusaLinkClient", return_value=fake
    ):
      with self.assertRaisesRegex(sp.SetupError, "rejected credentials"):
        sp.check_login("http://h", "u", "p")

  def test_bad_values(self):
    with self.assertRaises(sp.SetupError):
      sp.check_login("http://h", "", "p")


class RunSetupTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.tmp = pathlib.Path(tempfile.mkdtemp())
    self.addCleanup(lambda: __import__("shutil").rmtree(self.tmp))
    self.lines = []

  def _run(self, **overrides):
    args = _args(
      profile_dir=str(self.tmp / "profiles"),
      out_dir=str(self.tmp / "out"),
      **overrides,
    )
    return sp.run_setup(args, out=self.lines.append)

  def test_a_marker_too_big_for_the_plate_is_noted(self):
    with mock.patch.object(sp, "check_login", return_value="IDLE"):
      self.assertEqual(self._run(marker_mm=80.0), 0)
    said = "\n".join(self.lines)
    self.assertIn("107.2 mm: it does not fit the handle's 100 mm", said)

  def test_writes_profile_and_label_and_prints_the_deploy_command(self):
    with mock.patch.object(sp, "check_login", return_value="IDLE"):
      self.assertEqual(self._run(), 0)
    self.assertTrue(
      (self.tmp / "out/lab.label.pdf").read_bytes().startswith(b"%PDF")
    )
    self.assertFalse((self.tmp / "out/lab.deploy.sh").exists())
    profile = sp.load_profile(self.tmp / "profiles", "lab")
    self.assertEqual(profile.url, "http://192.168.1.50")
    self.assertEqual((profile.instance, profile.marker_id), ("printer_lab", 1))
    self.assertIsNone(profile.measured_mm)
    self.assertEqual(profile.nominal_mm, 74.0)
    said = "\n".join(self.lines)
    self.assertIn("handle's plate", said)
    self.assertNotIn("does not fit", said)
    self.assertIn("--repo_env=OMTS_PRINTERS_DIR=", said)
    self.assertNotIn("password=", said)
    self.assertNotIn("--//:printer_", said)

  def test_a_second_printer_gets_the_next_marker(self):
    with mock.patch.object(sp, "check_login", return_value="IDLE"):
      self._run()
      self._run(name="second", url="10.0.0.9")
      with self.assertRaisesRegex(sp.SetupError, "used by printer 'lab'"):
        self._run(name="third", marker_id=1)
    self.assertEqual(
      sp.load_profile(self.tmp / "profiles", "second").marker_id, 2
    )

  def test_failed_login_saves_nothing(self):
    with mock.patch.object(
      sp, "check_login", side_effect=sp.SetupError("Cannot reach PrusaLink")
    ):
      with self.assertRaises(sp.SetupError):
        self._run(url="10.0.0.9")
    self.assertFalse((self.tmp / "profiles/lab.json").exists())
    self.assertFalse((self.tmp / "out").exists())

  def test_skip_check(self):
    with mock.patch.object(sp, "check_login") as check:
      self.assertEqual(self._run(skip_check=True), 0)
      check.assert_not_called()

  def test_existing_profile_needs_force(self):
    with mock.patch.object(sp, "check_login", return_value="IDLE"):
      self._run()
      with self.assertRaises(sp.SetupError):
        self._run()
      self.assertEqual(self._run(force=True), 0)

  def test_prompts_fill_missing_values(self):
    answers = iter(["My Lab", "192.168.1.50", "", "n"])
    args = _args(
      profile_dir=str(self.tmp / "profiles"),
      out_dir=str(self.tmp / "out"),
      name=None,
      url=None,
      username=None,
      password=None,
    )
    with mock.patch.object(sp, "check_login", return_value="IDLE"):
      sp.run_setup(
        args,
        input_fn=lambda _prompt: next(answers),
        getpass_fn=lambda _prompt: "typed-pw",
        out=self.lines.append,
      )
    profile = sp.load_profile(self.tmp / "profiles", "My_Lab")
    self.assertEqual(
      (profile.username, profile.password), ("maker", "typed-pw")
    )
    said = "\n".join(self.lines)
    # The user is told the rules and an example before being asked.
    self.assertIn("Spaces are replaced", said)
    self.assertIn("'My_Lab'", said)
    self.assertIn("192.168.1.50:8080", said)
    self.assertIn("not shown while you type", said)
    self.assertIn(
      "bazel run //tools/printer:setup_printer -- measure --name My_Lab",
      said,
    )

  def _finish_now(self, *answers):
    values = iter(answers)
    args = _args(
      profile_dir=str(self.tmp / "profiles"), out_dir=str(self.tmp / "out")
    )
    with mock.patch.object(sp, "check_login", return_value="IDLE"):
      sp.run_setup(
        args,
        input_fn=lambda _prompt: next(values),
        out=self.lines.append,
      )
    return sp.load_profile(self.tmp / "profiles", "lab")

  def test_finish_now_records_the_measurement(self):
    profile = self._finish_now("y", "73.9")
    self.assertEqual(profile.measured_mm, 73.9)
    self.assertIn("door.marker_size_m: 0.0739", "\n".join(self.lines))

  def test_finish_now_asks_again_on_a_bad_value(self):
    profile = self._finish_now("y", "abc", "500", "73.8")
    self.assertEqual(profile.measured_mm, 73.8)
    said = "\n".join(self.lines)
    self.assertIn("'abc' is not a number", said)
    self.assertIn("measure the black square", said)

  def test_finish_later_prints_the_full_command(self):
    profile = self._finish_now("n")
    self.assertIsNone(profile.measured_mm)
    self.assertIn(
      "bazel run //tools/printer:setup_printer -- measure --name lab",
      "\n".join(self.lines),
    )


class MeasureCommandTest(absltest.TestCase):
  def test_default_and_custom_profile_dir(self):
    self.assertEqual(
      sp.measure_command("a b"),
      "bazel run //tools/printer:setup_printer -- measure --name 'a b'"
      " --measured_mm <value>",
    )
    self.assertTrue(
      sp.measure_command("lab", "/x y").endswith("--profile_dir '/x y'")
    )


class MeasureTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.tmp = pathlib.Path(tempfile.mkdtemp())
    self.addCleanup(lambda: __import__("shutil").rmtree(self.tmp))
    sp.save_profile(self.tmp, _profile())
    self.lines = []

  def _measure(self, value):
    args = type(
      "A", (), dict(profile_dir=str(self.tmp), name="lab", measured_mm=value)
    )()
    return sp.run_measure(args, out=self.lines.append)

  def test_records_and_prints_the_config_line(self):
    self._measure(73.9)
    self.assertEqual(sp.load_profile(self.tmp, "lab").measured_mm, 73.9)
    said = "\n".join(self.lines)
    self.assertIn("door.marker_size_m: 0.0739", said)
    self.assertIn("at 0.074", said)
    self.assertIn("REAL printer", said)
    self.assertIn("test_open_door_behavior", said)
    self.assertNotIn("WARNING", said)

  def test_warns_when_the_print_is_off(self):
    self._measure(71.5)
    self.assertIn("WARNING", "\n".join(self.lines))

  def test_rejects_a_wrong_thing_measured(self):
    # The whole label (99.2 mm) instead of the black square.
    with self.assertRaises(sp.SetupError):
      self._measure(99.2)
    self.assertIsNone(sp.load_profile(self.tmp, "lab").measured_mm)


if __name__ == "__main__":
  absltest.main()
