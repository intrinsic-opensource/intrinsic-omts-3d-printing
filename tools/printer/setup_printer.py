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

"""Registers a printer: its login, a unique door marker, a printable label.

Asks for the three values the PrusaLink service needs (address, username,
password), checks them against the printer, and saves a profile in the printers
folder (`--profile_dir`, default ~/.config/omts/printers). It also writes the
door marker as a print-ready PDF (exact size, 100 mm scale bar, cut guides) and
prints the deploy command.

  bazel run //tools/printer:setup_printer
  bazel run //tools/printer:setup_printer -- list
  bazel run //tools/printer:setup_printer -- measure --name printer \\
      --measured_mm=73.9
  bazel run //tools/printer:setup_printer -- remove --name printer

Each printer gets its own marker id: the lowest one not yet used by another
profile in the folder, or the one you pass with --marker_id (an id another
printer already has is refused). The solution reads the whole folder when it is
built (bazel/printer_profiles.bzl) and adds one PrusaLink service instance per
profile, named `printer_<name>`, so deploy again after adding, changing or
removing a printer:

  bazel run //:rebot_solution -c opt [--repo_env=OMTS_PRINTERS_DIR=<folder>] \\
      -- --address=localhost:17080

The label goes on the door handle's marker plate (design G,
research/door_gizmo/reviews/design_G.md G.4): the 100 mm plate fixes the
marker at 74 mm (default --marker_mm; the label with its white quiet zone is
99.2 mm). The plate is the template: cut the label on its outer edge and
stick it aligned to the plate's edges. Only check the printed black square
with calipers (74.0 +- 0.3 mm) and record it with `measure`: the measured
value is the one that belongs in `door.marker_size_m` of a REAL cell's config
(the simulation config stays 0.074, as test_open_door_behavior checks).

A profile is a plain JSON file (mode 0600) with the password as typed: the
solution's config carries it too, as the old `--//:printer_password` flag did.
Real-printer behavior is unverified: only the mock printer has been tried.
"""

import argparse
import dataclasses
import datetime
import getpass
import json
import math
import os
import pathlib
import re
import shlex
import sys
import urllib.parse

import cv2

from services.prusalink import client as prusalink_client

DICTIONARY_NAME = "DICT_4X4_50"
FIRST_MARKER_ID = 1
# Same as src/core/door.py MARKER_SIZE_M (the sim model and the app config):
# the handle's 100 mm marker plate (design G) holds a 74 mm marker's 99.2 mm
# label. The range caps the marker's side (not the label's); a marker above
# PLATE_FIT_MM gets a warning that its label does not fit the plate.
DEFAULT_MARKER_MM = 74.0
MIN_MARKER_MM = 20.0
MAX_MARKER_MM = 90.0
PLATE_MM = 100.0
# White margin around the black square, as a fraction of its side. The same
# 0.17 as models/printer_markers/make_markers.py, so the label matches the sim.
QUIET = 0.17
# The largest marker whose label fits the plate (74.6 mm).
PLATE_FIT_MM = PLATE_MM / (1 + 2 * QUIET)
DEFAULT_USERNAME = "maker"
DEFAULT_PROFILE_DIR = "~/.config/omts/printers"
RULER_MM = 100.0
PAPERS_MM = {"a4": (210.0, 297.0), "letter": (215.9, 279.4)}
_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,31}$")
_INSTANCE = re.compile(r"^[a-z][a-z0-9_]{0,47}$")
NAME_RULES = (
  "letters, digits, '_' and '-' only (up to 32, starting with a letter or"
  " digit). Spaces are replaced by '_'."
)
ADDRESS_HELP = (
  "  192.168.1.50           the usual case: the IP the printer's screen shows\n"
  "  192.168.1.50:8080      only if its web page uses a port other than 80\n"
  "  http://printer.local   its host name instead of the IP, if it has one"
)
MEASURE_BASE = "bazel run //tools/printer:setup_printer -- measure"
# Reject a measurement this far from the nominal side: wrong thing measured.
MEASURE_TOLERANCE = 0.10
# Warn (re-print) when the print is off by more than this fraction.
SCALE_WARN = 0.02


class SetupError(Exception):
  """A problem the user can fix; printed without a traceback."""


@dataclasses.dataclass
class Profile:
  name: str
  instance: str
  url: str
  username: str
  password: str
  marker_id: int
  nominal_mm: float
  measured_mm: float | None
  created: str


def validate_name(name: str) -> str:
  """The name with spaces turned into '_', or SetupError if still not valid."""
  name = re.sub(r"\s+", "_", name.strip())
  if not _NAME.match(name):
    raise SetupError(f"name {name!r}: use {NAME_RULES}")
  return name


def measure_command(name: str, profile_dir: str = DEFAULT_PROFILE_DIR) -> str:
  """The command that records the measured size (runs from anywhere)."""
  command = f"{MEASURE_BASE} --name {shlex.quote(name)} --measured_mm <value>"
  if profile_dir != DEFAULT_PROFILE_DIR:
    command += f" --profile_dir {shlex.quote(profile_dir)}"
  return command


def normalize_url(text: str) -> str:
  """`host`, `host:port` or `http(s)://host[:port]` as an HTTP origin."""
  text = text.strip()
  if not text:
    raise SetupError("the printer address is empty")
  if "://" not in text:
    text = "http://" + text
  try:
    parts = urllib.parse.urlsplit(text)
    port = parts.port  # raises ValueError on a bad port
  except ValueError as exc:
    raise SetupError(f"printer address {text!r}: {exc}") from exc
  if parts.scheme not in ("http", "https") or not parts.hostname:
    raise SetupError(f"printer address {text!r}: need http(s)://host[:port]")
  if parts.username is not None or parts.password is not None:
    raise SetupError("printer address: put the login in its own fields")
  if parts.path not in ("", "/") or parts.query or parts.fragment:
    raise SetupError("printer address: host and port only, no path")
  if port == 0:
    raise SetupError("printer address: port 0 is not valid")
  host = parts.hostname
  if ":" in host:  # IPv6 literal
    host = f"[{host}]"
  return f"{parts.scheme}://{host}" + (f":{port}" if port else "")


def instance_name(name: str) -> str:
  """The service instance this printer gets in the solution."""
  instance = "printer_" + name.lower().replace("-", "_")
  if not _INSTANCE.match(instance):
    raise SetupError(f"name {name!r} gives an invalid instance {instance!r}")
  return instance


def validate_marker(marker_id: int, size_mm: float) -> None:
  if not 0 <= marker_id < 50:
    raise SetupError(f"marker id {marker_id}: {DICTIONARY_NAME} has 0..49")
  if not MIN_MARKER_MM <= size_mm <= MAX_MARKER_MM:
    raise SetupError(
      f"marker size {size_mm} mm: use {MIN_MARKER_MM:g}..{MAX_MARKER_MM:g} mm"
    )


def check_login(url: str, username: str, password: str, timeout: float = 5.0):
  """The printer's state string if the login works; SetupError if not."""
  try:
    api = prusalink_client.PrusaLinkClient(
      url, username, password, timeout=timeout
    )
    data = api.request("GET", "/api/v1/status")
  except prusalink_client.ServiceError as exc:
    raise SetupError(f"{exc} ({exc.code})") from exc
  except ValueError as exc:
    raise SetupError(str(exc)) from exc
  printer = (data or {}).get("printer")
  return printer.get("state", "unknown") if isinstance(printer, dict) else None


def deploy_command(
  profile_dir: str = DEFAULT_PROFILE_DIR, address: str = "localhost:17080"
) -> str:
  """The command that deploys the solution with every registered printer."""
  parts = ["bazel", "run", "//:rebot_solution", "-c", "opt"]
  if profile_dir != DEFAULT_PROFILE_DIR:
    folder = str(pathlib.Path(profile_dir).expanduser().resolve())
    parts.append(f"--repo_env=OMTS_PRINTERS_DIR={folder}")
  parts += ["--", f"--address={address}"]
  return " ".join(shlex.quote(p) for p in parts)


def list_profiles(
  profile_dir: pathlib.Path, skip_name: str | None = None
) -> tuple[list[Profile], list[str]]:
  """(the readable profiles, a line for each file that is not one)."""
  found, problems = [], []
  for path in (
    sorted(profile_dir.glob("*.json")) if profile_dir.is_dir() else []
  ):
    if skip_name is not None and path.stem == skip_name:
      continue
    try:
      found.append(load_profile(profile_dir, path.stem))
    except SetupError as exc:
      problems.append(str(exc))
  return found, problems


def check_unique(
  profile_dir: pathlib.Path, name: str, marker_id: int | None, instance: str
) -> int:
  """The marker id to use for `name`; SetupError if it would clash.

  `marker_id` None picks the lowest id not used by another printer.
  """
  others, _ = list_profiles(profile_dir, skip_name=name)
  for other in others:
    if other.instance == instance:
      raise SetupError(
        f"{other.name!r} already has the instance name {instance!r}: use a"
        " different name"
      )
  used = {other.marker_id: other.name for other in others}
  if marker_id is None:
    marker_id = FIRST_MARKER_ID
    while marker_id in used:
      marker_id += 1
    return marker_id
  if marker_id in used:
    raise SetupError(
      f"marker id {marker_id} is already used by printer {used[marker_id]!r}:"
      " every printer needs its own marker (leave --marker_id out to pick one)"
    )
  return marker_id


def _write_private(path: pathlib.Path, text: str, mode: int) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  tmp = path.with_name(path.name + ".tmp")
  # A leftover temp file keeps its old permissions when reopened (the mode of
  # os.open only applies to a file it creates), so remove it and create a new
  # one that must not exist (O_EXCL), with the exact mode before any write.
  tmp.unlink(missing_ok=True)
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, mode)
  try:
    os.fchmod(fd, mode)
    with os.fdopen(fd, "w") as f:
      f.write(text)
    os.replace(tmp, path)
  except BaseException:
    tmp.unlink(missing_ok=True)
    raise


def profile_path(profile_dir: pathlib.Path, name: str) -> pathlib.Path:
  return profile_dir / f"{validate_name(name)}.json"


def save_profile(profile_dir: pathlib.Path, profile: Profile) -> pathlib.Path:
  path = profile_path(profile_dir, profile.name)
  doc = {
    "version": 2,
    "name": profile.name,
    "instance": profile.instance,
    "printer": {
      "url": profile.url,
      "username": profile.username,
      "password": profile.password,
    },
    "marker": {
      "dictionary": DICTIONARY_NAME,
      "id": profile.marker_id,
      "nominal_mm": profile.nominal_mm,
      "measured_mm": profile.measured_mm,
    },
    "created": profile.created,
  }
  _write_private(path, json.dumps(doc, indent=2) + "\n", 0o600)
  return path


def load_profile(profile_dir: pathlib.Path, name: str) -> Profile:
  path = profile_path(profile_dir, name)
  try:
    doc = json.loads(path.read_text())
    return Profile(
      name=doc["name"],
      instance=doc.get("instance") or instance_name(doc["name"]),
      url=doc["printer"]["url"],
      username=doc["printer"]["username"],
      password=doc["printer"]["password"],
      marker_id=int(doc["marker"]["id"]),
      nominal_mm=float(doc["marker"]["nominal_mm"]),
      measured_mm=doc["marker"]["measured_mm"],
      created=doc["created"],
    )
  except FileNotFoundError as exc:
    raise SetupError(f"no profile {name!r} in {path.parent}") from exc
  except (KeyError, TypeError, ValueError) as exc:
    raise SetupError(f"{path} is not a valid profile: {exc!r}") from exc


# ---------------------------------------------------------------- the label


def marker_cells(marker_id: int) -> list[list[bool]]:
  """The 6x6 grid of the marker, True = black (border included)."""
  grid = cv2.aruco.generateImageMarker(
    cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), marker_id, 6
  )
  return [[int(v) == 0 for v in row] for row in grid]


def _pdf_text(text: str) -> str:
  text = text.encode("ascii", "replace").decode("ascii")
  return text.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")


class _Canvas:
  """Draws in millimetres from the top-left corner of the page."""

  def __init__(self, width_mm: float, height_mm: float):
    self.w = width_mm
    self.h = height_mm
    self.ops: list[str] = []

  @staticmethod
  def _pt(mm: float) -> float:
    return mm * 72.0 / 25.4

  def fill_rect(self, x: float, y: float, w: float, h: float, grey=0.0):
    p = self._pt
    self.ops.append(
      f"{grey:g} g {p(x):.3f} {p(self.h - y - h):.3f} {p(w):.3f} {p(h):.3f} re f"
    )

  def line(self, x1, y1, x2, y2, width_mm=0.2):
    p = self._pt
    self.ops.append(
      f"0 G {p(width_mm):.3f} w {p(x1):.3f} {p(self.h - y1):.3f} m"
      f" {p(x2):.3f} {p(self.h - y2):.3f} l S"
    )

  def text(self, x, y, size_pt, text, bold=False, center=False):
    # Helvetica averages about 0.5 em per character; enough to centre a caption.
    if center:
      x -= len(text) * size_pt * 0.5 * 25.4 / 72.0 / 2
    font = "F2" if bold else "F1"
    self.ops.append(
      f"0 g BT /{font} {size_pt:g} Tf {self._pt(x):.3f}"
      f" {self._pt(self.h - y):.3f} Td ({_pdf_text(text)}) Tj ET"
    )

  def pdf(self) -> bytes:
    stream = "\n".join(self.ops).encode("ascii")
    box = f"[0 0 {self._pt(self.w):.3f} {self._pt(self.h):.3f}]"
    objs = [
      b"<< /Type /Catalog /Pages 2 0 R"
      b" /ViewerPreferences << /PrintScaling /None >> >>",
      b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
      (
        f"<< /Type /Page /Parent 2 0 R /MediaBox {box} /Contents 4 0 R"
        " /Resources << /Font << /F1 5 0 R /F2 6 0 R >> >> >>"
      ).encode(),
      b"<< /Length %d >>\nstream\n" % len(stream) + stream + b"\nendstream",
      b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica"
      b" /Encoding /WinAnsiEncoding >>",
      b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold"
      b" /Encoding /WinAnsiEncoding >>",
    ]
    out = bytearray(b"%PDF-1.6\n")
    offsets = []
    for i, body in enumerate(objs, start=1):
      offsets.append(len(out))
      out += b"%d 0 obj\n" % i + body + b"\nendobj\n"
    xref = len(out)
    out += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objs) + 1)
    for off in offsets:
      out += b"%010d 00000 n \n" % off
    out += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (
      len(objs) + 1,
      xref,
    )
    return bytes(out)


def label_geometry(
  size_mm: float, paper: str = "a4"
) -> dict[str, tuple[float, float, float, float]]:
  """Where the black square and the ruler sit on the page, in mm from top-left.

  (x, y, width, height) each. Exposed so the tests (and a ruler check) can use
  the same numbers as the drawing.
  """
  width, _ = PAPERS_MM[paper]
  quiet = size_mm * QUIET
  top = 36.0
  square = (width / 2 - size_mm / 2, top + quiet, size_mm, size_mm)
  ruler_y = top + size_mm * (1 + 2 * QUIET) + 18.0
  ruler = ((width - RULER_MM) / 2, ruler_y, RULER_MM, 0.0)
  return {"square": square, "ruler": ruler}


def render_label(profile: Profile, paper: str = "a4") -> bytes:
  if paper not in PAPERS_MM:
    raise SetupError(f"paper {paper!r}: use one of {sorted(PAPERS_MM)}")
  size = profile.nominal_mm
  validate_marker(profile.marker_id, size)
  width, height = PAPERS_MM[paper]
  geo = label_geometry(size, paper)
  sx, sy, _, _ = geo["square"]
  rx, ry, _, _ = geo["ruler"]
  quiet = size * QUIET
  cv = _Canvas(width, height)

  cv.text(15, 16, 15, f"OMTS door marker - printer '{profile.name}'", bold=True)
  cv.text(
    15,
    23,
    10,
    f"ArUco {DICTIONARY_NAME}, id {profile.marker_id}."
    f" Black square: {size:g} mm on a side.",
  )
  cv.text(15, 29, 9, "PRINT AT 100% / ACTUAL SIZE. Do not 'fit to page'.")

  # One black square, then the white cells over it: no hairline seams between
  # black cells in a viewer.
  cell = size / 6.0
  cv.fill_rect(sx, sy, size, size, 0.0)
  for r, row in enumerate(marker_cells(profile.marker_id)):
    for c, black in enumerate(row):
      if not black:
        cv.fill_rect(sx + c * cell, sy + r * cell, cell, cell, 1.0)

  # Cut guide: corner ticks outside the quiet zone.
  x0, y0 = sx - quiet, sy - quiet
  x1, y1 = sx + size + quiet, sy + size + quiet
  tick = 5.0
  for x, y, dx, dy in (
    (x0, y0, -1, -1),
    (x1, y0, 1, -1),
    (x0, y1, -1, 1),
    (x1, y1, 1, 1),
  ):
    cv.line(x, y + dy * 1.0, x, y + dy * (1.0 + tick))
    cv.line(x + dx * 1.0, y, x + dx * (1.0 + tick), y)

  # 100 mm scale bar with 10 mm ticks.
  cv.line(rx, ry, rx + RULER_MM, ry, 0.3)
  for i in range(11):
    x = rx + i * RULER_MM / 10.0
    length = 4.0 if i % 5 == 0 else 2.5
    cv.line(x, ry, x, ry + length, 0.3)
    cv.text(x, ry + 8.0, 7, str(i * 10), center=True)
  cv.text(
    width / 2,
    ry + 14.0,
    8,
    f"This bar is exactly {RULER_MM:g} mm. Measure it with a ruler.",
    center=True,
  )

  lines = [
    "1. Print this page at 100% (Actual size, no scaling).",
    f"2. Measure the bar above. If it is not {RULER_MM:g} mm (+-0.5), fix the"
    " print scale and print again.",
    f"3. Check the black square ({size:g} mm nominal) with calipers.",
    "4. Record it, from the repository root:",
    "     " + measure_command(profile.name),
    f"5. Cut on the guides ({size * (1 + 2 * QUIET):.1f} mm square, keep the"
    " white margin). Stick it on the handle's marker plate, aligned to its",
    "   edges (the plate is the template), flat, no bubbles. Matte, no gloss.",
  ]
  y = ry + 26.0
  for line in lines:
    # The command line can be long (a 32-character name): shrink it to fit.
    cv.text(15, y, 9 if len(line) < 80 else 7.5, line)
    y += 6.0
  cv.text(15, y + 6.0, 10, "Measured black square side: ________ mm")
  return cv.pdf()


# ------------------------------------------------------------------- the CLI


def _out_dir(arg: str | None) -> pathlib.Path:
  # `bazel run` starts in the runfiles tree; BUILD_WORKING_DIRECTORY is where
  # the user typed the command.
  base = arg or os.environ.get("BUILD_WORKING_DIRECTORY") or os.getcwd()
  return pathlib.Path(base).expanduser()


def _ask(prompt: str, default: str | None, input_fn) -> str:
  suffix = f" [{default}]" if default else ""
  value = input_fn(f"{prompt}{suffix}: ").strip()
  return value or (default or "")


def _yes(prompt: str, input_fn) -> bool:
  return input_fn(f"{prompt} [y/N]: ").strip().lower() in ("y", "yes")


def run_setup(args, input_fn=input, getpass_fn=getpass.getpass, out=print):
  interactive = sys.stdin.isatty() or input_fn is not input
  profile_dir = pathlib.Path(args.profile_dir).expanduser()

  def need(value, label, default=None, secret=False, hint=None):
    if value:
      return value
    if not interactive:
      if default:
        return default
      raise SetupError(f"{label} is required (no terminal to ask)")
    if hint:
      out(hint)
    if secret:
      return getpass_fn(f"{label}: ")
    return _ask(label, default, input_fn)

  raw_name = need(
    args.name,
    "Name for this printer",
    "printer",
    hint=f"\nThe name is used in file names: {NAME_RULES}",
  )
  name = validate_name(raw_name)
  if name != raw_name.strip():
    out(f"  spaces replaced: the name is {name!r}")
  url = normalize_url(
    need(
      args.url,
      "Printer address",
      hint="\nThe printer's address on your network. Use one of:\n"
      + ADDRESS_HELP,
    )
  )
  username = need(
    args.username,
    "PrusaLink username",
    DEFAULT_USERNAME,
    hint="\nSettings > Network > PrusaLink on the printer shows the login.",
  )
  password = args.password or os.environ.get(args.password_env or "", "")
  password = password or need(
    None,
    "PrusaLink password",
    secret=True,
    hint="\nThe password is on the printer: Settings > Network > PrusaLink."
    "\nIt is not shown while you type it.",
  )
  if not username or not password:
    raise SetupError("username and password are required")
  instance = instance_name(name)
  marker_id = check_unique(profile_dir, name, args.marker_id, instance)
  if args.marker_id is None:
    out(f"  marker id {marker_id} (the lowest one not used by another printer)")
  size = args.marker_mm
  validate_marker(marker_id, size)
  if size > PLATE_FIT_MM:
    out(
      f"  note: a {size:g} mm marker's label is {size * (1 + 2 * QUIET):.1f}"
      f" mm: it does not fit the handle's {PLATE_MM:g} mm marker plate"
      f" (design G takes {DEFAULT_MARKER_MM:g} mm)"
    )

  path = profile_path(profile_dir, name)
  if path.exists() and not args.force:
    if not interactive or not _yes(f"{path} exists. Overwrite?", input_fn):
      raise SetupError(f"{path} exists (use --force to overwrite)")

  if args.skip_check:
    out("login check skipped")
  else:
    out(f"checking {url} as {username!r} ...")
    try:
      state = check_login(url, username, password)
    except SetupError as exc:
      out(f"login check failed: {exc}")
      if not interactive or not _yes("Save anyway?", input_fn):
        raise SetupError(
          "not saved. Fix the address or login, or use --skip_check"
        ) from exc
    else:
      out(f"login works (printer state: {state})")

  profile = Profile(
    name=name,
    instance=instance,
    url=url,
    username=username,
    password=password,
    marker_id=marker_id,
    nominal_mm=size,
    measured_mm=None,
    created=datetime.datetime.now(datetime.UTC).isoformat(timespec="seconds"),
  )
  saved = save_profile(profile_dir, profile)
  out_dir = _out_dir(args.out_dir)
  out_dir.mkdir(parents=True, exist_ok=True)
  label = out_dir / f"{name}.label.pdf"
  label.write_bytes(render_label(profile, args.paper))
  out("")
  out(f"profile  {saved}   (mode 0600, holds the password)")
  out(
    f"label    {label}   (print at 100%, stick it on the handle's plate,"
    " check the black square with calipers)"
  )
  out(f"marker   id {marker_id}, instance {instance}")
  out("")
  out("Deploy again so the solution picks the printer up:")
  out(f"  {deploy_command(args.profile_dir, args.address)}")
  out("")
  if interactive and _yes(
    "Finish the setup now (you have printed the label and checked its black"
    " square with calipers)?",
    input_fn,
  ):
    for _ in range(3):
      text = input_fn("Measured side of the black square, in mm: ").strip()
      try:
        value = float(text)
      except ValueError:
        out(f"  {text!r} is not a number (for example 73.9)")
        continue
      try:
        return run_measure(_MeasureArgs(args.profile_dir, name, value), out=out)
      except SetupError as exc:
        out(f"  {exc}")
    out("not recorded.")
  out(
    "To finish later, print the label, measure the black square with"
    " calipers, then run:"
  )
  out(f"  {measure_command(name, args.profile_dir)}")
  return 0


@dataclasses.dataclass
class _MeasureArgs:
  profile_dir: str
  name: str
  measured_mm: float


def run_measure(args, out=print):
  profile_dir = pathlib.Path(args.profile_dir).expanduser()
  profile = load_profile(profile_dir, args.name)
  value = args.measured_mm
  if not math.isfinite(value) or value <= 0:
    raise SetupError(f"{value} mm is not a size")
  nominal = profile.nominal_mm
  if abs(value - nominal) > MEASURE_TOLERANCE * nominal:
    raise SetupError(
      f"{value} mm is more than {MEASURE_TOLERANCE:.0%} from the nominal"
      f" {nominal:g} mm: measure the black square, not the page"
    )
  profile.measured_mm = value
  save_profile(profile_dir, profile)
  error = (value - nominal) / nominal
  out(f"recorded {value} mm for {profile.name!r} (nominal {nominal:g} mm)")
  if abs(error) > SCALE_WARN:
    out(
      f"WARNING: the print is {error:+.1%} off. Check the printer's scale"
      " setting and print again if you can."
    )
  out("For a REAL printer, use this as the marker size in your cell's config:")
  out(f"  door.marker_size_m: {value / 1000:.4f}   (metres)")
  out(
    "Nothing reads the profile yet, so this is a manual step. Leave the"
    " committed simulation config (configs/rebot/app_config.yaml) at 0.074:"
    " it must match the sim's marker model (test_open_door_behavior)."
  )
  return 0


def run_list(args, out=print):
  profile_dir = pathlib.Path(args.profile_dir).expanduser()
  profiles, problems = list_profiles(profile_dir)
  if not profiles and not problems:
    out(f"no printers registered in {profile_dir}")
    return 0
  out(f"printers in {profile_dir}:")
  for p in profiles:
    size = f"{p.measured_mm:g} mm" if p.measured_mm else "not measured"
    out(
      f"  {p.name:<20} {p.instance:<24} marker {p.marker_id:<3}"
      f" {size:<13} {p.url}"
    )
  for problem in problems:
    out(f"  UNUSABLE: {problem}")
  return 1 if problems else 0


def run_remove(args, out=print):
  profile_dir = pathlib.Path(args.profile_dir).expanduser()
  path = profile_path(profile_dir, args.name)
  if not path.exists():
    raise SetupError(f"no profile {args.name!r} in {profile_dir}")
  path.unlink()
  out(f"removed {path}")
  out("Deploy again so the solution drops the printer:")
  out(f"  {deploy_command(args.profile_dir)}")
  return 0


def build_parser() -> argparse.ArgumentParser:
  parser = argparse.ArgumentParser(
    description=__doc__.split("\n\n")[0],
    formatter_class=argparse.RawDescriptionHelpFormatter,
  )
  sub = parser.add_subparsers(dest="command", required=True)

  def common(p):
    p.add_argument("--profile_dir", default=DEFAULT_PROFILE_DIR)

  setup = sub.add_parser(
    "setup", help="register a printer: login, marker, label"
  )
  common(setup)
  setup.add_argument("--name", help="printer name (a-z, 0-9, _ -)")
  setup.add_argument("--url", help="printer address: IP, host[:port], or URL")
  setup.add_argument("--username", help=f"default {DEFAULT_USERNAME}")
  setup.add_argument("--password", help="visible in `ps`: prefer the prompt")
  setup.add_argument(
    "--password_env", help="read the password from this env var"
  )
  setup.add_argument(
    "--marker_id",
    type=int,
    help="default: the lowest id no other printer has",
  )
  setup.add_argument("--marker_mm", type=float, default=DEFAULT_MARKER_MM)
  setup.add_argument("--paper", choices=sorted(PAPERS_MM), default="a4")
  setup.add_argument("--out_dir", help="where the label goes")
  setup.add_argument("--address", default="localhost:17080")
  setup.add_argument("--skip_check", action="store_true")
  setup.add_argument("--force", action="store_true")

  listing = sub.add_parser("list", help="show the registered printers")
  common(listing)
  remove = sub.add_parser("remove", help="forget a printer")
  common(remove)
  remove.add_argument("--name", required=True)

  measure = sub.add_parser("measure", help="record the measured marker side")
  common(measure)
  measure.add_argument("--name", required=True)
  measure.add_argument("--measured_mm", type=float, required=True)
  return parser


def main(argv=None) -> int:
  argv = list(sys.argv[1:] if argv is None else argv)
  if not argv or argv[0].startswith("-") and argv[0] not in ("-h", "--help"):
    argv.insert(0, "setup")
  args = build_parser().parse_args(argv)
  try:
    if args.command == "setup":
      return run_setup(args)
    if args.command == "list":
      return run_list(args)
    if args.command == "remove":
      return run_remove(args)
    return run_measure(args)
  except SetupError as exc:
    print(f"error: {exc}", file=sys.stderr)
    return 1
  except (KeyboardInterrupt, EOFError):
    print("\ncancelled", file=sys.stderr)
    return 1


if __name__ == "__main__":
  sys.exit(main())
