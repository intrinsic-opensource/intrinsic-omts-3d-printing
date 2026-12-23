# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Bounded, uncached PrusaLink v1 requests using HTTP Digest authentication."""

import contextlib
import dataclasses
import http.client
import json
import logging
import math
import os
import re
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

from services.prusalink import prusalink_pb2 as pb

MAX_RESPONSE_BYTES = 1024 * 1024
# A sliced job is G-code or bgcode. Sizes in the tens of MB are typical.
MAX_DOWNLOAD_BYTES = 256 * 1024 * 1024
_DOWNLOAD_PATH = re.compile(r"/api/[A-Za-z0-9._~%/+@=,()\[\]-]{1,1000}")


@dataclasses.dataclass(frozen=True)
class JobFile:
  """The file the printer is printing, as `GET /api/v1/job` reports it."""

  job_id: int
  name: str
  download_path: str
  size: int | None
  # The file's modification time on the printer: tells a re-sent file, or a
  # job id reused after a printer reboot, from the job already read.
  m_timestamp: int | None = None


def _local_error(exc: OSError) -> "ServiceError":
  """Our own disk failed (full, read-only, no permission): not the printer."""
  return ServiceError(
    500, "local_storage_error", f"Cannot store the file: {exc}"
  )


class ServiceError(Exception):
  def __init__(self, status: int, code: str, message: str):
    super().__init__(message)
    self.status = status
    self.code = code


class _NoRedirect(urllib.request.HTTPRedirectHandler):
  def redirect_request(self, req, fp, code, msg, headers, newurl):
    raise ServiceError(502, "upstream_redirect", "PrusaLink redirects rejected")


def number(value: object, name: str) -> float:
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    raise ServiceError(502, "invalid_telemetry", f"Invalid {name}")
  try:
    result = float(value)
  except OverflowError:
    raise ServiceError(502, "invalid_telemetry", f"Invalid {name}")
  if not math.isfinite(result):
    raise ServiceError(502, "invalid_telemetry", f"Invalid {name}")
  return result


def integer(value: object, name: str) -> int:
  if (
    isinstance(value, bool)
    or not isinstance(value, int)
    or not 0 <= value <= 2**63 - 1
  ):
    raise ServiceError(502, "invalid_telemetry", f"Invalid {name}")
  return value


def state(value: object) -> int:
  if not isinstance(value, str) or value not in pb.PrinterState.keys()[1:]:
    raise ServiceError(502, "invalid_telemetry", "Invalid printer state")
  return pb.PrinterState.Value(value)


DEFAULT_UNLOAD_BED_MAX_C = 30.0
# The one-move job LowerBed sends. Its name marks it as ours: the job watcher
# does not pull it, and the job memory does not take it for a print.
BED_MOVE_FILE = "omts_lower_bed.gcode"
# PrusaLink's axis_z is the nozzle-to-bed distance. A CORE One prints up to
# 270 mm (firmware Z_MAX_POS 275). The firmware skips its Z soft-endstop clamp
# when Z is not homed (after a bare M84), so the service caps the target.
MAX_BED_Z_MM = 270.0
BED_TOLERANCE_MM = 0.5
DEFAULT_BED_MOVE_TIMEOUT_S = 120.0
# The move job must start within this; a printer waiting for someone to
# confirm on its screen never does.
BED_MOVE_START_S = 20.0
# The bed counts as standing still after this long at one axis_z: a job's
# end (FINISHED) comes before the firmware's park move.
BED_SETTLE_S = 2.0
BED_MOVE_FEED_MM_MIN = 600
# States a print ends in: a real printer no longer lists its job (Buddy
# firmware lists one only while PRINTING, PAUSED or ATTENTION).
_ENDED = (pb.FINISHED, pb.STOPPED, pb.ERROR)
# Errors worth another poll while a bed move runs.
_TRANSIENT = (502, 504)


def is_bed_move_file(*names: object) -> bool:
  """Whether a job file (display name or short name) is LowerBed's job."""
  return any(isinstance(n, str) and n.lower() == BED_MOVE_FILE for n in names)


def bed_move_gcode(target_z_mm: float) -> bytes:
  """The one-move job: absolute Z, no homing, no heating, no extrusion.

  M862.6 declares input shaping: without it, Buddy firmware stops a remote
  print at a "Not sliced for Input Shaping" dialog (ATTENTION) by default.
  The firmware never refuses G1 before homing, and keeps Z homed after the
  stock end G-code (M84 X Y E; Z is always on), so no G28: homing Z drives
  the bed up into the nozzle, with the part on it.
  """
  return (
    "; OMTS: lower the bed for unloading (services/prusalink).\n"
    "; No homing: a finished part is on the bed.\n"
    'M862.6 P"Input shaper"\n'
    "G90\n"
    f"G1 Z{target_z_mm:.2f} F{BED_MOVE_FEED_MM_MIN}\n"
    "M400\n"
  ).encode()


class PrusaLinkClient:
  def __init__(
    self,
    url: str,
    username: str,
    password: str,
    timeout: float = 5.0,
    locator=None,
    unload_bed_max_c: float = DEFAULT_UNLOAD_BED_MAX_C,
    unload_bed_z_mm: float | None = None,
    bed_move_timeout: float = DEFAULT_BED_MOVE_TIMEOUT_S,
    sleep=time.sleep,
    clock=time.monotonic,
  ):
    """`locator` (an object with `current()` and `forget()`) finds the URL.

    Used when no printer is configured: the printer is then looked up on
    every request until found, and forgotten again if it stops answering.
    """
    self.locator = locator
    if not url and locator is None:
      raise ValueError("printer_url is required without a locator")
    parsed = urllib.parse.urlsplit(url or "http://locator.invalid")
    if (
      parsed.scheme not in ("http", "https")
      or not parsed.hostname
      or parsed.username is not None
      or parsed.password is not None
      or parsed.path not in ("", "/")
      or parsed.query
      or parsed.fragment
      or parsed.port == 0
    ):
      raise ValueError(
        "printer_url must be an HTTP(S) origin without credentials"
      )
    if not username or not password:
      raise ValueError("PrusaLink Digest username and password are required")
    if not math.isfinite(timeout) or not 0 < timeout <= 60:
      raise ValueError("timeout_seconds must be in (0, 60]")
    if not math.isfinite(unload_bed_max_c) or not 0 < unload_bed_max_c <= 100:
      raise ValueError("unload_bed_max_c must be in (0, 100]")
    self.unload_bed_max_c = unload_bed_max_c
    if unload_bed_z_mm is not None and (
      not math.isfinite(unload_bed_z_mm)
      or not 0 < unload_bed_z_mm <= MAX_BED_Z_MM
    ):
      raise ValueError(f"unload_bed_z_mm must be in (0, {MAX_BED_Z_MM:g}]")
    if not math.isfinite(bed_move_timeout) or not 0 < bed_move_timeout <= 300:
      raise ValueError("bed_move_timeout_seconds must be in (0, 300]")
    self.unload_bed_z_mm = unload_bed_z_mm
    self.bed_move_timeout = bed_move_timeout
    self._sleep, self._clock = sleep, clock
    # The job memory: a real printer stops listing a job once it ends, so
    # the last print seen (and LowerBed's own jobs, to leave them out) is
    # kept here. In memory only: after a restart a finished job is unknown.
    # A job is told apart by its file name (BED_MOVE_FILE or not), looked up
    # once per new job id.
    self._memory_lock = threading.Lock()
    self._last_print: int | None = None
    self._previous_print: int | None = None
    self._move_jobs: set[int] = set()
    self._move_lock = threading.Lock()
    self._storage = "usb"
    self.url = url.rstrip("/")
    self.username = username
    self.password = password
    self.timeout = timeout

  def _target(self) -> str:
    if self.locator is None:
      return self.url
    url = self.locator.current()
    if not url:
      raise ServiceError(
        502,
        "printer_not_found",
        "No printer configured and no mock printer found",
      )
    self.url = url
    return url

  def _opener(self) -> urllib.request.OpenerDirector:
    # A separate opener per request avoids sharing Digest nonce state across
    # concurrent HTTP/gRPC workers. Do not inherit workstation proxy settings.
    credentials = urllib.request.HTTPPasswordMgrWithDefaultRealm()
    credentials.add_password(None, self.url, self.username, self.password)
    return urllib.request.build_opener(
      urllib.request.ProxyHandler({}),
      _NoRedirect(),
      urllib.request.HTTPDigestAuthHandler(credentials),
    )

  @contextlib.contextmanager
  def _upstream_errors(self):
    try:
      yield
    except urllib.error.HTTPError as exc:
      exc.close()
      if exc.code in (404, 409):
        raise ServiceError(
          exc.code, "upstream_error", f"PrusaLink HTTP {exc.code}"
        )
      if exc.code == 401:
        raise ServiceError(
          502, "upstream_authentication", "PrusaLink rejected credentials"
        )
      raise ServiceError(502, "upstream_error", f"PrusaLink HTTP {exc.code}")
    except TimeoutError:
      raise ServiceError(504, "upstream_timeout", "PrusaLink request timed out")
    except urllib.error.URLError as exc:
      if isinstance(exc.reason, TimeoutError):
        raise ServiceError(
          504, "upstream_timeout", "PrusaLink request timed out"
        )
      self._forget()
      raise ServiceError(502, "upstream_unavailable", "Cannot reach PrusaLink")
    except (ValueError, UnicodeDecodeError):
      raise ServiceError(
        502,
        "invalid_response",
        "Invalid response or unsupported PrusaLink authentication",
      )
    except (OSError, http.client.HTTPException):
      self._forget()
      raise ServiceError(
        502, "upstream_unavailable", "PrusaLink connection failed"
      )

  def _forget(self) -> None:
    if self.locator is not None:
      self.locator.forget()

  def request(self, method: str, path: str) -> dict | None:
    request = urllib.request.Request(
      self._target() + path,
      method=method,
      headers={"Accept": "application/json"},
    )
    with self._upstream_errors():
      with self._opener().open(request, timeout=self.timeout) as response:
        if method != "GET":
          if response.status != 204:
            raise ServiceError(502, "invalid_response", "Expected HTTP 204")
          return None
        if response.status == 204 and path == "/api/v1/job":
          return None
        if response.status != 200:
          raise ServiceError(502, "invalid_response", "Expected HTTP 200")
        body = response.read(MAX_RESPONSE_BYTES + 1)
        if len(body) > MAX_RESPONSE_BYTES:
          raise ServiceError(
            502, "invalid_response", "PrusaLink response too large"
          )
        if response.headers.get_content_type() != "application/json":
          raise ServiceError(
            502, "invalid_response", "Expected JSON from PrusaLink"
          )
        result = json.loads(body)
        if not isinstance(result, dict):
          raise ServiceError(502, "invalid_response", "Expected a JSON object")
        return result

  def get_job_file(self) -> JobFile | None:
    """The running job's file and where to download it, or None.

    PrusaLink lists it as `file.refs.download` in `GET /api/v1/job`. The
    reference must be a plain `/api/...` path on the printer: anything that
    could point elsewhere (a host, `..`, a query) is refused.
    """
    data = self.request("GET", "/api/v1/job")
    if data is None:
      return None
    file = data.get("file")
    refs = file.get("refs") if isinstance(file, dict) else None
    ref = refs.get("download") if isinstance(refs, dict) else None
    if not isinstance(file, dict) or ref is None:
      raise ServiceError(
        404, "no_download_reference", "The job has no downloadable file"
      )
    if (
      not isinstance(ref, str)
      or not _DOWNLOAD_PATH.fullmatch(ref)
      or ".." in ref.split("/")
    ):
      raise ServiceError(502, "invalid_response", "Invalid download reference")
    name = file.get("display_name") or file.get("name")
    if not isinstance(name, str) or not 0 < len(name) <= 255:
      raise ServiceError(502, "invalid_response", "Invalid job file name")
    size = file.get("size")
    self._note_job(
      integer(data.get("id"), "job.id"),
      file.get("display_name"),
      file.get("name"),
    )
    return JobFile(
      job_id=integer(data.get("id"), "job.id"),
      name=name,
      download_path=ref,
      size=None if size is None else integer(size, "file.size"),
      m_timestamp=(
        file["m_timestamp"]
        if isinstance(file.get("m_timestamp"), int)
        and not isinstance(file.get("m_timestamp"), bool)
        else None
      ),
    )

  def download(
    self, path: str, destination: Path, max_bytes: int = MAX_DOWNLOAD_BYTES
  ) -> int:
    """Streams a file from the printer to `destination`; returns its size.

    Bounded by `max_bytes`; written to a temporary name and renamed, so a
    partial download never looks like a finished one.
    """
    if not _DOWNLOAD_PATH.fullmatch(path) or ".." in path.split("/"):
      raise ServiceError(400, "invalid_path", "Invalid download path")
    request = urllib.request.Request(
      self._target() + path, method="GET", headers={"Accept": "*/*"}
    )
    partial = destination.with_name(destination.name + ".part")
    try:
      with self._upstream_errors():
        with self._opener().open(request, timeout=self.timeout) as response:
          if response.status != 200:
            raise ServiceError(502, "invalid_response", "Expected HTTP 200")
          declared = response.headers.get("Content-Length")
          if declared and declared.isdigit() and int(declared) > max_bytes:
            raise ServiceError(502, "file_too_large", "File exceeds limit")
          total = 0
          try:
            out = open(partial, "wb")
          except OSError as exc:
            raise _local_error(exc) from exc
          with out:
            while chunk := response.read(64 * 1024):
              total += len(chunk)
              if total > max_bytes:
                raise ServiceError(502, "file_too_large", "File exceeds limit")
              try:
                out.write(chunk)
              except OSError as exc:
                raise _local_error(exc) from exc
      os.replace(partial, destination)
      return total
    finally:
      partial.unlink(missing_ok=True)

  def get_status(self) -> pb.PrinterStatus:
    return self._parse_status(self.request("GET", "/api/v1/status"))

  def _parse_status(self, data: dict | None) -> pb.PrinterStatus:
    if data is None or not isinstance(data.get("printer"), dict):
      raise ServiceError(502, "invalid_telemetry", "Missing printer telemetry")
    printer = data["printer"]
    result = pb.PrinterStatus(state=state(printer.get("state")))
    for source, target in (
      ("temp_bed", "bed_temperature_c"),
      ("temp_nozzle", "nozzle_temperature_c"),
      ("axis_z", "axis_z_mm"),
      ("target_bed", "target_bed_c"),
    ):
      if source in printer:
        setattr(result, target, number(printer[source], source))
    storage = data.get("storage")
    if isinstance(storage, dict) and isinstance(storage.get("name"), str):
      if re.fullmatch(r"[a-z]{1,16}", storage["name"]):
        self._storage = storage["name"]
    live_id = None
    progress = None
    if "job" in data:
      if not isinstance(data["job"], dict):
        raise ServiceError(502, "invalid_telemetry", "Invalid job telemetry")
      job = data["job"]
      if "id" in job:
        live_id = integer(job["id"], "job.id")
      if "progress" in job:
        progress = number(job["progress"], "job.progress")
    kind = None if live_id is None else self._is_move(live_id)
    move = kind is True
    if live_id is not None and not move:
      # A print, or a job not named yet (reported, not remembered).
      result.job_id = live_id
      if progress is not None:
        result.progress_percent = progress
    elif move or result.state in _ENDED:
      # The printer lists no print: the one it printed last, if seen.
      with self._memory_lock:
        remembered = self._last_print
      if remembered is not None:
        result.job_id = remembered
        result.job_id_remembered = True
    result.print_finished = result.state == pb.FINISHED
    if self.unload_bed_z_mm is not None:
      result.unload_bed_z_mm = self.unload_bed_z_mm
      result.bed_at_unload_height = (
        result.HasField("axis_z_mm")
        and result.axis_z_mm >= self.unload_bed_z_mm - BED_TOLERANCE_MM
      )
    result.ready_for_unload = (
      result.print_finished
      and result.HasField("bed_temperature_c")
      and result.bed_temperature_c < self.unload_bed_max_c
      and (self.unload_bed_z_mm is None or result.bed_at_unload_height)
    )
    result.unload_bed_max_c = self.unload_bed_max_c
    result.observed_at.GetCurrentTime()
    return result

  def _is_move(self, job_id: int) -> bool | None:
    """Whether a listed job is LowerBed's, by its file name.

    The current print needs no lookup; any other id (a new one, or a move
    job's, which a printer restart may reuse) is looked up by name, which
    only happens while such a job is listed.
    """
    with self._memory_lock:
      if job_id == self._last_print and job_id not in self._move_jobs:
        return False
    names: tuple = ()
    try:
      data = self.request("GET", "/api/v1/job")
    except ServiceError:
      data = None
    if isinstance(data, dict) and data.get("id") == job_id:
      file = data.get("file")
      if isinstance(file, dict):
        names = (file.get("display_name"), file.get("name"))
    if not any(isinstance(n, str) and n for n in names):
      # No name this time (the lookup failed, or the job already ended):
      # remember nothing until a later poll names it. While LowerBed runs it
      # is taken for the move job, else (None) for a print not named yet.
      return True if self._move_lock.locked() else None
    return self._note_job(job_id, *names)

  def _note_job(self, job_id: int, *names: object) -> bool:
    """Records a job the printer lists; True when it is LowerBed's job.

    Its file name decides (BED_MOVE_FILE: LowerBed's), and corrects an
    earlier guess; without a name, an id seen before keeps its kind and a
    new one counts as a print. The newest print is remembered for when the
    printer stops listing it.
    """
    named = any(isinstance(n, str) and n for n in names)
    with self._memory_lock:
      if named and is_bed_move_file(*names):
        self._move_jobs.add(job_id)
        if self._last_print == job_id:  # an unnamed guess, now corrected
          self._last_print = self._previous_print
        return True
      if named:
        self._move_jobs.discard(job_id)  # e.g. an id reused after a reboot
      elif job_id in self._move_jobs:
        return True
      if self._last_print != job_id:
        self._previous_print, self._last_print = self._last_print, job_id
      return False

  def get_job(self) -> pb.Job:
    data = self.request("GET", "/api/v1/job")
    if data is None:
      return pb.Job(has_job=False)
    file = data.get("file")
    if isinstance(file, dict):
      self._note_job(
        integer(data.get("id"), "job.id"),
        file.get("display_name"),
        file.get("name"),
      )
    else:
      self._note_job(integer(data.get("id"), "job.id"))
    result = pb.Job(
      has_job=True,
      id=integer(data.get("id"), "job.id"),
      state=state(data.get("state")),
      progress_percent=number(data.get("progress"), "job.progress"),
      time_printing_seconds=integer(data.get("time_printing"), "time_printing"),
    )
    if "time_remaining" in data:
      result.time_remaining_seconds = integer(
        data["time_remaining"], "time_remaining"
      )
    return result

  def command_job(self, command: pb.JobCommand, enabled: bool) -> None:
    if not enabled:
      raise ServiceError(403, "commands_disabled", "Job commands are disabled")
    if command.job_id < 0:
      raise ServiceError(400, "invalid_command", "job_id must be nonnegative")
    routes = {
      pb.JobCommand.PAUSE: ("PUT", "/pause"),
      pb.JobCommand.RESUME: ("PUT", "/resume"),
      pb.JobCommand.STOP: ("DELETE", ""),
      pb.JobCommand.CONTINUE: ("PUT", "/continue"),
    }
    if command.action not in routes:
      raise ServiceError(400, "invalid_command", "Unknown job command")
    method, suffix = routes[command.action]
    self.request(method, f"/api/v1/job/{command.job_id}{suffix}")

  def upload(self, storage: str, name: str, data: bytes, start: bool) -> None:
    """PUT /api/v1/files/{storage}/{name}, replacing any file of that name.

    With `start`, the printer starts it as a print (Print-After-Upload). A
    409 means the printer refused: busy, or (unverified) a finished print
    that must first be acknowledged on its screen.
    """
    if not re.fullmatch(r"[a-z]{1,16}", storage) or not re.fullmatch(
      r"[A-Za-z0-9._-]{1,64}", name
    ):
      raise ServiceError(400, "invalid_path", "Invalid upload path")
    request = urllib.request.Request(
      f"{self._target()}/api/v1/files/{storage}/{name}",
      data=data,
      method="PUT",
      headers={
        "Accept": "application/json",
        "Content-Type": "application/octet-stream",
        "Overwrite": "?1",
        "Print-After-Upload": "?1" if start else "?0",
      },
    )
    try:
      with self._upstream_errors():
        with self._opener().open(request, timeout=self.timeout) as response:
          if response.status not in (200, 201, 204):
            raise ServiceError(
              502, "invalid_response", f"Upload answered {response.status}"
            )
    except ServiceError as exc:
      if exc.status == 409:
        raise ServiceError(
          409,
          "printer_refused_job",
          "The printer refused the job (HTTP 409): it is printing, paused,"
          " busy or showing a dialog",
        ) from exc
      raise

  def lower_bed(self, target_z_mm: float | None = None) -> pb.BedMove:
    """Moves the bed down to `target_z_mm` (default: unload_bed_z_mm).

    Only for a FINISHED print (in IDLE after a reboot Z may not be homed,
    so axis_z is not to be trusted), and only down (a larger axis_z): a bed
    already that low is left alone. The move is a one-move job
    (BED_MOVE_FILE) that never homes, since a finished part is on the bed.
    The firmware parks the bed further down when any job ends (about 50 mm
    below where it was, at most to the bottom), so the bed ends at least as
    low as the target, not at it. Waits until the job has ended; fails if
    it stops at a dialog (ATTENTION), does not start, ends short or times
    out, and then stops the move job if it is still listed.
    """
    target = self.unload_bed_z_mm if target_z_mm is None else target_z_mm
    if target is None:
      raise ServiceError(
        409,
        "bed_lowering_disabled",
        "No unload bed height configured (unload_bed_z_mm)",
      )
    if not math.isfinite(target) or not 0 < target <= MAX_BED_Z_MM:
      raise ServiceError(
        400, "invalid_target", f"target_z_mm must be in (0, {MAX_BED_Z_MM:g}]"
      )
    if not self._move_lock.acquire(blocking=False):
      raise ServiceError(409, "bed_move_running", "The bed is already moving")
    try:
      return self._lower_bed(target)
    finally:
      self._move_lock.release()

  def _lower_bed(self, target: float) -> pb.BedMove:
    status = self.get_status()
    if status.state != pb.FINISHED:
      raise ServiceError(
        409,
        "printer_busy",
        f"The printer is {pb.PrinterState.Name(status.state)}: the bed is"
        " lowered only for a FINISHED print",
      )
    if not status.HasField("axis_z_mm"):
      raise ServiceError(
        502, "invalid_telemetry", "The printer does not report axis_z"
      )
    result = pb.BedMove(target_z_mm=target, axis_z_mm=status.axis_z_mm)
    if status.axis_z_mm >= target - BED_TOLERANCE_MM:
      return result
    start_z = self._settled_z(status.axis_z_mm)
    if start_z >= target - BED_TOLERANCE_MM:  # the end-of-print park did it
      result.axis_z_mm = start_z
      return result
    start, running, still = self._clock(), False, None  # still: (z, since)
    try:
      try:
        self.upload(self._storage, BED_MOVE_FILE, bed_move_gcode(target), True)
      except ServiceError as exc:
        if exc.status not in _TRANSIENT:
          raise
        # The printer may have taken and started it all the same: watch.
        logging.warning("Bed move upload unconfirmed: %s", exc)
      while True:
        self._sleep(0.5)
        now = self._clock() - start
        if now > self.bed_move_timeout:
          raise ServiceError(
            504,
            "bed_move_timeout",
            f"The bed move did not end in {self.bed_move_timeout:g} s",
          )
        try:
          raw = self.request("GET", "/api/v1/status")
          status = self._parse_status(raw)
        except ServiceError as exc:
          if exc.status in _TRANSIENT:
            continue  # a dropped poll: try again until the deadline
          raise
        job = raw.get("job") if isinstance(raw, dict) else None
        if isinstance(job, dict) and isinstance(job.get("id"), int):
          with self._memory_lock:
            if job["id"] in self._move_jobs:
              result.move_job_id = job["id"]
        if status.state in (pb.ERROR, pb.ATTENTION):
          raise ServiceError(
            409,
            "printer_needs_attention",
            f"The printer is {pb.PrinterState.Name(status.state)} during the"
            " bed move: its screen shows a dialog (a print check such as"
            " filament, firmware update or compatibility)",
          )
        if status.state in (pb.PRINTING, pb.PAUSED) or result.HasField(
          "move_job_id"
        ):
          running = True
        if status.state in (pb.PRINTING, pb.PAUSED, pb.BUSY):
          still = None
          continue
        z = status.axis_z_mm if status.HasField("axis_z_mm") else None
        moved = z is not None and z != start_z
        # The job has ended when the bed stands still (the firmware parks it
        # after FINISHED) and the printer lists no job any more.
        if still is None or still[0] != z:
          still = (z, self._clock())
        settled = z is not None and self._clock() - still[1] >= BED_SETTLE_S
        if status.state == pb.FINISHED and (running or moved):
          if not settled or self._job_listed():
            continue
          if z >= target - BED_TOLERANCE_MM:
            result.moved, result.axis_z_mm = True, z
            return result
          raise ServiceError(
            502,
            "bed_move_incomplete",
            f"The bed move ended at Z {z}, above Z {target:g}",
          )
        if status.state == pb.STOPPED and (running or moved):
          raise ServiceError(
            502, "bed_move_incomplete", "The bed move job was stopped"
          )
        if not running and not moved and now > BED_MOVE_START_S:
          raise ServiceError(
            504,
            "bed_move_not_started",
            "The printer accepted the bed move but did not start it",
          )
    except ServiceError:
      self._stop_move(result)
      raise

  def _settled_z(self, z: float) -> float:
    """Waits (up to BED_MOVE_START_S) until axis_z holds BED_SETTLE_S.

    Right after a print ends the firmware is still parking the bed; a move
    planned from a bed in motion could be mistaken for our own, or (an
    absolute G1) take the bed back up. Fails if it does not settle.
    """
    deadline = self._clock() + BED_MOVE_START_S
    since = self._clock()
    while True:
      self._sleep(0.5)
      try:
        status = self.get_status()
      except ServiceError as exc:
        if exc.status not in _TRANSIENT:
          raise
        status = None
      if status is not None:
        if status.state != pb.FINISHED:
          raise ServiceError(
            409,
            "printer_busy",
            f"The printer is {pb.PrinterState.Name(status.state)}: the bed"
            " is lowered only for a FINISHED print",
          )
        now_z = status.axis_z_mm if status.HasField("axis_z_mm") else None
        if now_z is None or now_z != z:
          z, since = (now_z if now_z is not None else z), self._clock()
        elif self._clock() - since >= BED_SETTLE_S:
          return z
      if self._clock() > deadline:
        raise ServiceError(
          504, "bed_not_settled", "The bed did not stand still to plan a move"
        )

  def _job_listed(self) -> bool:
    """Whether the printer still lists a job (a failed read counts as yes)."""
    try:
      return isinstance(self.request("GET", "/api/v1/job"), dict)
    except ServiceError:
      return True

  def _stop_move(self, result: pb.BedMove) -> None:
    """Best effort: stops the move job if the printer still lists it.

    A job left at a dialog would otherwise move the bed whenever someone
    confirms it, after LowerBed reported a failure. Stopped, the printer
    is STOPPED: a person decides what comes next.
    """
    try:
      data = self.request("GET", "/api/v1/job")
      if not isinstance(data, dict) or not isinstance(data.get("id"), int):
        return
      file = data.get("file") if isinstance(data.get("file"), dict) else {}
      if not (
        (result.HasField("move_job_id") and data["id"] == result.move_job_id)
        or is_bed_move_file(file.get("display_name"), file.get("name"))
      ):
        return
      self.request("DELETE", f"/api/v1/job/{data['id']}")
      logging.warning("Stopped bed move job %s after a failure", data["id"])
    except ServiceError as exc:
      logging.warning("Could not stop the bed move job: %s", exc)
