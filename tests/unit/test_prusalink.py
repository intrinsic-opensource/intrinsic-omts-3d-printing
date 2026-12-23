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

"""PrusaLink contract, authenticated HTTP integration and gRPC parity tests."""

import http.server
import json
import math
import os
import queue
import re
import shutil
import signal
import subprocess
import tempfile
import threading
import urllib.error
import urllib.request
from pathlib import Path
from unittest import mock as unittest_mock

import grpc
from absl.testing import absltest, parameterized
from google.protobuf import empty_pb2
from intrinsic.resources.proto import runtime_context_pb2

from services.prusalink import client, main, server
from services.prusalink import prusalink_pb2 as pb
from services.prusalink import prusalink_pb2_grpc as rpc
from tools.mock_printer import mock_printer as mock


class LifecycleTest(parameterized.TestCase):
  @parameterized.parameters(signal.SIGTERM, signal.SIGINT)
  def test_entrypoint_and_graceful_shutdown(self, stop_signal):
    binary = (
      Path(os.environ["TEST_SRCDIR"])
      / os.environ["TEST_WORKSPACE"]
      / "services/prusalink/prusalink_server"
    )
    storage = tempfile.mkdtemp()
    self.addCleanup(shutil.rmtree, storage, True)
    with subprocess.Popen(
      [
        str(binary),
        "--http-port=0",
        "--grpc-port=0",
        "--mock-port=1",
        "--mock-host=127.0.0.1",
        f"--storage-dir={storage}",
      ],
      stdout=subprocess.DEVNULL,
      stderr=subprocess.PIPE,
      text=True,
    ) as process:
      try:
        lines = queue.Queue()

        def read_logs():
          assert process.stderr is not None
          for line in process.stderr:
            lines.put(line)

        reader = threading.Thread(target=read_logs, daemon=True)
        reader.start()
        while True:
          line = lines.get(timeout=10)
          match = re.search(r"service HTTP 127.0.0.1:([0-9]+)", line)
          if match:
            break
          self.assertNotIn("startup failed", line)
        with urllib.request.urlopen(
          f"http://127.0.0.1:{match[1]}/healthz", timeout=2
        ) as response:
          health = json.load(response)
        # No printer given: the service says it is looking for the mock.
        self.assertEqual(health["route"], "mock")
        self.assertTrue(health["job_pull_enabled"])
        process.send_signal(stop_signal)
        self.assertEqual(process.wait(timeout=5), 0)
        reader.join(timeout=2)
        self.assertFalse(reader.is_alive())
      finally:
        if process.poll() is None:
          process.kill()
          process.wait(timeout=5)


class _Clock:
  """A fake clock that a fake sleep advances."""

  def __init__(self):
    self.now = 0.0

  def __call__(self):
    return self.now

  def sleep(self, seconds):
    self.now += seconds


class RealPrinterTest(parameterized.TestCase):
  """What a real CORE One answers (research/PRINTER_SERVICE_HANDOFF.md §4)."""

  def setUp(self):
    super().setUp()
    self.mock_server, self.simulator = mock.make_mock_server()
    thread = threading.Thread(
      target=self.mock_server.serve_forever, daemon=True
    )
    thread.start()
    self.addCleanup(self.mock_server.server_close)
    self.addCleanup(thread.join)
    self.addCleanup(self.mock_server.shutdown)

  def client(self, **kwargs):
    return client.PrusaLinkClient(
      f"http://127.0.0.1:{self.mock_server.server_port}",
      mock.MOCK_USERNAME,
      mock.MOCK_PASSWORD,
      2,
      **kwargs,
    )

  def finish(self, temp_bed=25):
    self.simulator.update({"state": "FINISHED", "temp_bed": temp_bed})

  def test_the_status_of_a_real_finished_print(self):
    printer = self.client()
    self.assertEqual(printer.get_status().job_id, 42)  # seen printing
    self.finish()
    raw = printer.request("GET", "/api/v1/status")
    self.assertNotIn("job", raw)  # as the real printer: no job once FINISHED
    self.assertIsNone(printer.request("GET", "/api/v1/job"))  # 204
    status = printer.get_status()
    self.assertEqual(status.job_id, 42)
    self.assertTrue(status.job_id_remembered)
    self.assertAlmostEqual(status.axis_z_mm, mock.FINISH_Z)
    self.assertEqual(status.target_bed_c, 0.0)
    self.assertTrue(status.ready_for_unload)

  def test_a_finished_print_never_seen_is_unknown(self):
    self.finish()
    status = self.client().get_status()
    self.assertFalse(status.HasField("job_id"))
    self.assertFalse(status.job_id_remembered)

  def test_the_live_job_wins_over_the_memory(self):
    printer = self.client()
    printer.get_status()
    self.simulator.update({"job_id": 43})
    status = printer.get_status()
    self.assertEqual(status.job_id, 43)
    self.assertFalse(status.job_id_remembered)
    self.finish()
    self.assertEqual(printer.get_status().job_id, 43)

  @parameterized.parameters(
    (None, 167.9, False, True),
    (230.0, 167.9, False, False),
    (230.0, 229.5, True, True),
    (230.0, 229.4, False, False),
    (230.0, 250.0, True, True),
  )
  def test_the_unload_height(self, target, z, at_height, ready):
    printer = self.client(unload_bed_z_mm=target)
    printer.get_status()
    self.finish()
    self.simulator.update({"axis_z": z})
    status = printer.get_status()
    self.assertEqual(status.HasField("unload_bed_z_mm"), target is not None)
    self.assertEqual(status.bed_at_unload_height, at_height)
    self.assertEqual(status.ready_for_unload, ready)

  @parameterized.parameters(0.0, -1.0, 271.0, float("nan"))
  def test_invalid_unload_height(self, target):
    with self.assertRaises(ValueError):
      self.client(unload_bed_z_mm=target)

  def test_the_bed_move_gcode_never_homes_and_declares_input_shaping(self):
    gcode = client.bed_move_gcode(230).decode()
    self.assertIn("G1 Z230.00 F600", gcode)
    self.assertIn('M862.6 P"Input shaper"', gcode)
    self.assertNotIn("G28", gcode)
    self.assertIsNotNone(mock.MockPrinter._last_z(gcode.encode(), True))

  def test_lower_bed(self):
    printer = self.client(unload_bed_z_mm=230)
    printer.get_status()
    self.finish(temp_bed=45)  # still hot: the bed moves while it cools
    move = printer.lower_bed()
    self.assertTrue(move.moved)
    self.assertAlmostEqual(move.axis_z_mm, 275)  # parked below the target
    self.assertEqual(move.target_z_mm, 230)
    self.assertEqual(move.move_job_id, 43)
    self.assertIn(f"usb/{client.BED_MOVE_FILE}", self.simulator.files)
    status = printer.get_status()
    # The move job is not a print: the print is still the one remembered.
    self.assertEqual(status.job_id, 42)
    self.assertTrue(status.job_id_remembered)
    self.assertTrue(status.bed_at_unload_height)
    self.assertEqual(status.bed_temperature_c, 45)  # the move heats nothing
    self.assertFalse(status.ready_for_unload)  # still hot
    again = printer.lower_bed()  # already there: no second job
    self.assertFalse(again.moved)
    self.assertEqual(self.simulator.job_id, 43)

  def test_a_move_job_ending_short_is_a_failure(self):
    printer = self.client(unload_bed_z_mm=230)
    printer.get_status()
    self.finish()
    self.simulator._park = staticmethod(lambda z: z - 10)
    with self.assertRaises(client.ServiceError) as cm:
      printer.lower_bed()
    self.assertEqual(cm.exception.code, "bed_move_incomplete")

  def test_the_move_job_seen_running_is_not_a_print(self):
    printer = self.client(unload_bed_z_mm=230)
    printer.get_status()
    self.finish()
    seen = []
    original = printer._parse_status

    def parse(data):
      result = original(data)
      if data and "job" in data:
        seen.append((data["job"]["id"], result.job_id))
      return result

    printer._parse_status = parse
    printer.lower_bed()
    self.assertIn((43, 42), seen)  # the move job (43) reported as print 42

  @parameterized.parameters(
    "PRINTING", "PAUSED", "ERROR", "ATTENTION", "BUSY", "IDLE", "STOPPED"
  )
  def test_lower_bed_refuses_unless_finished(self, state):
    printer = self.client(unload_bed_z_mm=230)
    self.simulator.update({"state": state})
    with self.assertRaises(client.ServiceError) as cm:
      printer.lower_bed()
    self.assertEqual(cm.exception.status, 409)
    self.assertNotIn(f"usb/{client.BED_MOVE_FILE}", self.simulator.files)

  def test_lower_bed_needs_a_configured_or_valid_height(self):
    self.finish()
    with self.assertRaises(client.ServiceError) as cm:
      self.client().lower_bed()
    self.assertEqual(cm.exception.code, "bed_lowering_disabled")
    for target in (0, 300, float("inf")):
      with self.assertRaises(client.ServiceError) as cm:
        self.client().lower_bed(target)
      self.assertEqual(cm.exception.code, "invalid_target")

  def test_a_move_job_stopped_at_a_dialog_fails_clearly(self):
    printer = self.client(unload_bed_z_mm=230)
    printer.get_status()
    self.finish()

    begin = self.simulator._begin

    def dialog(key, data):  # the print preview's checks stop it
      begin(key, data)
      self.simulator._set_state("ATTENTION")

    self.simulator._begin = dialog
    with self.assertRaises(client.ServiceError) as cm:
      printer.lower_bed()
    self.assertEqual(cm.exception.code, "printer_needs_attention")
    # Told apart by its file name: still the print, not the move job.
    self.simulator.update({"state": "FINISHED"})
    self.assertEqual(printer.get_status().job_id, 42)

  def test_a_job_is_told_apart_by_its_file_name_whatever_its_id(self):
    printer = self.client(unload_bed_z_mm=230)
    printer.get_status()
    self.finish()
    printer.lower_bed()  # job 43 is the move
    # The printer restarts and reuses id 43 for a real print.
    self.simulator.start_job("part.gcode", b"G1 X1 E1\n")
    self.simulator.job_id = 43
    status = printer.get_status()
    self.assertEqual(status.job_id, 43)
    self.assertFalse(status.job_id_remembered)

  def test_a_move_job_that_never_starts_times_out(self):
    clock = _Clock()
    printer = self.client(unload_bed_z_mm=230, sleep=clock.sleep, clock=clock)
    self.finish()
    self.simulator._begin = lambda key, data: None
    with self.assertRaises(client.ServiceError) as cm:
      printer.lower_bed()
    self.assertEqual(cm.exception.code, "bed_move_not_started")
    # The settle wait before the upload, then the start window.
    self.assertLess(
      clock.now, client.BED_SETTLE_S + client.BED_MOVE_START_S + 2
    )

  def test_a_bed_still_parking_is_waited_for_before_any_move(self):
    clock = _Clock()
    printer = self.client(unload_bed_z_mm=230, sleep=clock.sleep, clock=clock)
    printer.get_status()
    self.finish()
    parking = iter([190.0, 240.0, 260.0])

    def sleep(seconds):  # the firmware's park, still going on
      clock.sleep(seconds)
      z = next(parking, None)
      if z is not None:
        self.simulator.update({"axis_z": z})

    printer._sleep = sleep
    move = printer.lower_bed()
    # The park took it past the target: no move job, never back up.
    self.assertFalse(move.moved)
    self.assertEqual(move.axis_z_mm, 260.0)
    self.assertEqual(self.simulator.job_id, 42)

  def test_an_unnamed_new_job_is_never_remembered_as_the_print(self):
    printer = self.client(unload_bed_z_mm=230)
    printer.get_status()  # job 42, a print
    self.simulator.job_id = 99  # a job whose name cannot be read
    request = printer.request

    def no_job(method, path, *args, **kwargs):
      if path == "/api/v1/job":
        raise client.ServiceError(504, "printer_timeout", "no answer")
      return request(method, path, *args, **kwargs)

    printer.request = no_job
    status = printer.get_status()  # reported live, not remembered
    self.assertEqual((status.job_id, status.job_id_remembered), (99, False))
    self.simulator.update({"state": "FINISHED"})  # no longer listed
    status = printer.get_status()  # never named: the last named print
    self.assertEqual((status.job_id, status.job_id_remembered), (42, True))
    self.simulator.update({"state": "PRINTING"})
    printer.request = request
    status = printer.get_status()  # named now: a print
    self.assertEqual((status.job_id, status.job_id_remembered), (99, False))

  def test_lower_bed_over_grpc_and_http(self):
    printer = self.client(unload_bed_z_mm=200)
    printer.get_status()
    self.finish()
    grpcd, port = server.make_grpc_server(printer, False, "127.0.0.1", 0)
    grpcd.start()
    self.addCleanup(lambda: grpcd.stop(0).wait())
    with grpc.insecure_channel(f"127.0.0.1:{port}") as channel:
      stub = rpc.PrusaLinkServiceStub(channel)
      move = stub.LowerBed(pb.LowerBedRequest(target_z_mm=190), timeout=10)
      self.assertTrue(move.moved)
      with self.assertRaises(grpc.RpcError) as cm:
        stub.LowerBed(pb.LowerBedRequest(target_z_mm=300), timeout=10)
      self.assertEqual(cm.exception.code(), grpc.StatusCode.INVALID_ARGUMENT)

    def serve(enabled):
      httpd = server.make_http_server(printer, enabled, "127.0.0.1", 0)
      thread = threading.Thread(target=httpd.serve_forever, daemon=True)
      thread.start()
      self.addCleanup(httpd.server_close)
      self.addCleanup(thread.join)
      self.addCleanup(httpd.shutdown)
      return urllib.request.Request(
        f"http://127.0.0.1:{httpd.server_port}/v1/bed/lower", method="POST"
      )

    # It starts a job: over HTTP only with job commands enabled.
    with self.assertRaises(urllib.error.HTTPError) as cm:
      urllib.request.urlopen(serve(False), timeout=10)
    self.assertEqual(cm.exception.code, 403)
    cm.exception.close()
    with urllib.request.urlopen(serve(True), timeout=10) as response:
      body = json.loads(response.read())
    # The park after the gRPC move (190 + 50) left it lower than 200.
    self.assertFalse(body["moved"])
    self.assertEqual(body["target_z_mm"], 200)
    self.assertGreaterEqual(body["axis_z_mm"], 200)


class PrusaLinkTest(parameterized.TestCase):
  def setUp(self):
    super().setUp()
    self.mock_server, self.simulator = mock.make_mock_server()
    self.start_http(self.mock_server)
    self.printer = client.PrusaLinkClient(
      f"http://127.0.0.1:{self.mock_server.server_port}",
      mock.MOCK_USERNAME,
      mock.MOCK_PASSWORD,
      0.2,
    )
    self.httpd = server.make_http_server(
      self.printer,
      True,
      "127.0.0.1",
      0,
      "/ext/services/prusalink",
    )
    self.start_http(self.httpd)
    self.url = f"http://127.0.0.1:{self.httpd.server_port}"
    self.grpcd, port = server.make_grpc_server(
      self.printer, True, "127.0.0.1", 0
    )
    self.grpcd.start()
    self.addCleanup(lambda: self.grpcd.stop(0).wait())
    self.channel = grpc.insecure_channel(f"127.0.0.1:{port}")
    self.addCleanup(self.channel.close)
    self.stub = rpc.PrusaLinkServiceStub(self.channel)

  def start_http(self, httpd):
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    self.addCleanup(httpd.server_close)
    self.addCleanup(thread.join)
    self.addCleanup(httpd.shutdown)

  def request(self, path, data=None):
    request = urllib.request.Request(
      self.url + path,
      data=json.dumps(data).encode() if data is not None else None,
      headers={"Content-Type": "application/json"},
    )
    with urllib.request.urlopen(request, timeout=2) as response:
      return response.status, json.loads(
        response.read()
      ) if response.status != 204 else None

  @parameterized.parameters(
    ("FINISHED", 29.999, True),
    ("FINISHED", 30.0, False),
    ("FINISHED", 30.001, False),
    ("FINISHED", None, False),
    ("PRINTING", 25, False),
    ("PAUSED", 25, False),
    ("IDLE", 25, False),
    ("STOPPED", 25, False),
    ("ERROR", 25, False),
    ("ATTENTION", 25, False),
  )
  def test_unload_threshold_http_and_grpc(self, state, temperature, ready):
    self.simulator.update({"state": state, "temp_bed": temperature})
    _, http_result = self.request("/ext/services/prusalink/v1/status")
    result = self.stub.GetStatus(empty_pb2.Empty(), timeout=2)
    self.assertEqual(http_result["ready_for_unload"], ready)
    self.assertEqual(result.ready_for_unload, ready)
    self.assertEqual(result.print_finished, state == "FINISHED")
    self.assertEqual(
      result.HasField("bed_temperature_c"), temperature is not None
    )
    self.assertGreater(result.observed_at.seconds, 0)

  @parameterized.parameters(
    (40.0, 39.9, True),
    (40.0, 40.0, False),
    (20.0, 25.0, False),
    (20.0, 19.9, True),
  )
  def test_unload_threshold_is_configurable(
    self, threshold, temperature, ready
  ):
    printer = client.PrusaLinkClient(
      f"http://127.0.0.1:{self.mock_server.server_port}",
      mock.MOCK_USERNAME,
      mock.MOCK_PASSWORD,
      0.2,
      unload_bed_max_c=threshold,
    )
    self.simulator.update({"state": "FINISHED", "temp_bed": temperature})
    status = printer.get_status()
    self.assertEqual(status.ready_for_unload, ready)
    self.assertEqual(status.unload_bed_max_c, threshold)

  def test_status_carries_the_default_threshold(self):
    self.simulator.update({"state": "FINISHED", "temp_bed": 25})
    result = self.stub.GetStatus(empty_pb2.Empty(), timeout=2)
    self.assertEqual(result.unload_bed_max_c, client.DEFAULT_UNLOAD_BED_MAX_C)

  @parameterized.parameters(0.0, -5.0, 101.0, float("nan"), float("inf"))
  def test_invalid_unload_threshold(self, threshold):
    with self.assertRaises(ValueError):
      client.PrusaLinkClient(
        "http://printer", "u", "p", unload_bed_max_c=threshold
      )

  def test_digest_authentication_is_required(self):
    with self.assertRaises(urllib.error.HTTPError) as cm:
      urllib.request.urlopen(self.printer.url + "/api/v1/status", timeout=2)
    self.assertEqual(cm.exception.code, 401)
    cm.exception.close()
    wrong = client.PrusaLinkClient(self.printer.url, "maker", "wrong", 0.2)
    with self.assertRaises(client.ServiceError) as cm:
      wrong.get_status()
    self.assertEqual(cm.exception.code, "upstream_authentication")
    self.assertEqual(self.printer.get_status().state, pb.PRINTING)

  def test_pause_resume_continue_stop_and_conflict(self):
    for action, expected in (
      ("pause", pb.PAUSED),
      ("resume", pb.PRINTING),
      ("pause", pb.PAUSED),
      ("continue", pb.PRINTING),
      ("stop", pb.STOPPED),
    ):
      self.assertEqual(self.request(f"/v1/jobs/42/{action}", {})[0], 204)
      self.assertEqual(self.printer.get_status().state, expected)
    with self.assertRaises(urllib.error.HTTPError) as cm:
      self.request("/v1/jobs/42/resume", {})
    self.assertEqual(cm.exception.code, 409)
    cm.exception.close()
    with self.assertRaises(grpc.RpcError) as cm:
      self.stub.CommandJob(
        pb.JobCommand(job_id=42, action=pb.JobCommand.RESUME)
      )
    self.assertEqual(cm.exception.code(), grpc.StatusCode.FAILED_PRECONDITION)

  def test_grpc_command_and_job(self):
    self.stub.CommandJob(pb.JobCommand(job_id=42, action=pb.JobCommand.PAUSE))
    self.assertEqual(self.stub.GetJob(empty_pb2.Empty()).state, pb.PAUSED)
    self.assertEqual(self.request("/v1/job")[1]["id"], "42")
    self.simulator.update({"job_id": None, "state": "IDLE"})
    self.assertFalse(self.stub.GetJob(empty_pb2.Empty()).has_job)
    self.assertEqual(self.request("/v1/job")[1]["has_job"], False)

  def test_commands_are_opt_in_and_there_are_no_mock_controls(self):
    httpd = server.make_http_server(self.printer, False, "127.0.0.1", 0)
    self.start_http(httpd)
    self.url = f"http://127.0.0.1:{httpd.server_port}"
    for path, status in (
      ("/v1/jobs/42/pause", 403),
      ("/simulation/state", 404),
      ("/simulation/job/x.gcode", 404),
    ):
      with self.assertRaises(urllib.error.HTTPError) as cm:
        self.request(path, {})
      self.assertEqual(cm.exception.code, status)
      cm.exception.close()
    self.assertEqual(self.printer.get_status().state, pb.PRINTING)

  @parameterized.parameters((401, 502), (404, 404), (409, 409), (500, 502))
  def test_upstream_errors_not_success(self, upstream, expected):
    self.simulator.update({"failure": upstream})
    with self.assertRaises(urllib.error.HTTPError) as cm:
      self.request("/v1/status")
    self.assertEqual(cm.exception.code, expected)
    self.assertIn("error", json.loads(cm.exception.read()))
    cm.exception.close()
    self.simulator.update({"failure": None})
    self.assertEqual(self.request("/v1/status")[0], 200)

  def test_invalid_http_inputs(self):
    for path, body, expected in (
      ("/v1/jobs/99999999999999999999/pause", {}, 400),
      ("/v1/jobs/99/pause", {}, 404),
      ("/not-a-route", None, 404),
    ):
      with self.assertRaises(urllib.error.HTTPError) as cm:
        self.request(path, body)
      self.assertEqual(cm.exception.code, expected)
      cm.exception.close()

  @parameterized.parameters(
    ({},),
    ({"printer": {}},),
    ({"printer": {"state": "UNKNOWN"}},),
    ({"printer": {"state": "FINISHED", "temp_bed": True}},),
    ({"printer": {"state": "FINISHED", "temp_bed": math.nan}},),
    ({"printer": {"state": "FINISHED", "temp_bed": "25"}},),
    ({"printer": {"state": "FINISHED"}, "job": None},),
    ({"printer": {"state": "PRINTING"}, "job": {"id": -1}},),
    ({"printer": {"state": "FINISHED", "temp_bed": 10**1000}},),
  )
  def test_invalid_telemetry_is_rejected(self, payload):
    with unittest_mock.patch.object(
      self.printer, "request", return_value=payload
    ):
      with self.assertRaises(client.ServiceError) as cm:
        self.printer.get_status()
      self.assertEqual(cm.exception.status, 502)

  @parameterized.parameters(
    ("broken", "application/json", 502),
    ("[]", "application/json", 502),
    ("{}", "text/html", 502),
    ("{}", "application/json", 504),
  )
  def test_invalid_network_response_and_timeout(
    self, body, content_type, expected
  ):
    class Handler(http.server.BaseHTTPRequestHandler):
      def do_GET(handler):
        if expected == 504:
          threading.Event().wait(0.4)
          return
        handler.send_response(200)
        handler.send_header("Content-Type", content_type)
        handler.end_headers()
        handler.wfile.write(body.encode())

    httpd = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    self.start_http(httpd)
    printer = client.PrusaLinkClient(
      f"http://127.0.0.1:{httpd.server_port}", "u", "p", 0.05
    )
    with self.assertRaises(client.ServiceError) as cm:
      printer.get_status()
    self.assertEqual(cm.exception.status, expected)

  def test_runtime_context_requires_config_and_ports(self):
    context = runtime_context_pb2.RuntimeContext(
      port=30000,
      http_port=30001,
      http_path_prefix="/ext/services/prusalink",
      level=runtime_context_pb2.RuntimeContext.PHYSICS_SIM,
    )
    context.config.Pack(
      pb.PrusaLinkConfig(timeout_seconds=5, printer_url="http://p")
    )
    with tempfile.TemporaryDirectory() as directory:
      path = Path(directory) / "context.pb"
      path.write_bytes(context.SerializeToString())
      config, grpc_port, http_port, prefix = main.load_runtime(str(path))
      self.assertEqual(
        (config.timeout_seconds, config.printer_url), (5, "http://p")
      )
      self.assertEqual(
        (grpc_port, http_port, prefix),
        (30000, 30001, "/ext/services/prusalink"),
      )
      context.http_port = 0
      path.write_bytes(context.SerializeToString())
      with self.assertRaises(ValueError):
        main.load_runtime(str(path))
      context.http_port = 30001
      context.config.Pack(empty_pb2.Empty())
      path.write_bytes(context.SerializeToString())
      with self.assertRaises(ValueError):
        main.load_runtime(str(path))

  @parameterized.parameters(
    "ftp://printer",
    "http://user:pass@printer",
    "http://printer/api",
    "http://printer?query=1",
    "",
  )
  def test_invalid_configuration(self, url):
    with self.assertRaises(ValueError):
      client.PrusaLinkClient(url, "u", "p")


if __name__ == "__main__":
  absltest.main()
