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
    marker_id=1,
    marker_mm=80.0,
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
    url="http://192.168.1.50",
    username="maker",
    password="pw",
    marker_id=1,
    nominal_mm=80.0,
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
    for marker_id, size in ((-1, 80), (50, 80), (1, 10), (1, 90.5), (1, 500)):
      with self.assertRaises(sp.SetupError):
        sp.validate_marker(marker_id, size)


class DeployCommandTest(absltest.TestCase):
  def test_quotes_hostile_values(self):
    profile = _profile(password="a b'c$(x);d")
    parts = shlex.split(sp.deploy_command(profile))
    self.assertIn("--//:printer_password=a b'c$(x);d", parts)
    self.assertIn("--//:printer_url=http://192.168.1.50", parts)
    self.assertEqual(parts[:3], ["bazel", "run", "//:rebot_solution"])
    self.assertEqual(parts[-1], "--address=localhost:17080")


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
    for size in (50.0, 80.0):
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
      size = 80.0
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

  def test_writes_profile_label_and_deploy(self):
    with mock.patch.object(sp, "check_login", return_value="IDLE"):
      self.assertEqual(self._run(), 0)
    self.assertTrue(
      (self.tmp / "out/lab.label.pdf").read_bytes().startswith(b"%PDF")
    )
    deploy = self.tmp / "out/lab.deploy.sh"
    self.assertEqual(stat.S_IMODE(os.stat(deploy).st_mode), 0o700)
    self.assertIn("--//:printer_url=http://192.168.1.50", deploy.read_text())
    profile = sp.load_profile(self.tmp / "profiles", "lab")
    self.assertEqual(profile.url, "http://192.168.1.50")
    self.assertIsNone(profile.measured_mm)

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
    profile = self._finish_now("y", "79.6")
    self.assertEqual(profile.measured_mm, 79.6)
    self.assertIn("door.marker_size_m: 0.0796", "\n".join(self.lines))

  def test_finish_now_asks_again_on_a_bad_value(self):
    profile = self._finish_now("y", "abc", "500", "79.9")
    self.assertEqual(profile.measured_mm, 79.9)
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
    self._measure(79.6)
    self.assertEqual(sp.load_profile(self.tmp, "lab").measured_mm, 79.6)
    said = "\n".join(self.lines)
    self.assertIn("door.marker_size_m: 0.0796", said)
    self.assertIn("REAL printer", said)
    self.assertIn("test_open_door_behavior", said)
    self.assertNotIn("WARNING", said)

  def test_warns_when_the_print_is_off(self):
    self._measure(76.0)
    self.assertIn("WARNING", "\n".join(self.lines))

  def test_rejects_a_wrong_thing_measured(self):
    with self.assertRaises(sp.SetupError):
      self._measure(107.2)
    self.assertIsNone(sp.load_profile(self.tmp, "lab").measured_mm)


if __name__ == "__main__":
  absltest.main()
