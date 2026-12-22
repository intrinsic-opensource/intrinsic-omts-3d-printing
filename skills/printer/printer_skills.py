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

"""Stateless skills for fresh PrusaLink readiness observations.

All read only, except lower_printer_bed, which moves the printer's bed (never
a robot) through the service's LowerBed.
"""

import logging
import math
import time
from contextlib import contextmanager

import grpc
from google.protobuf import empty_pb2
from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface

from services.prusalink import prusalink_pb2 as service_pb
from services.prusalink import prusalink_pb2_grpc as service_rpc
from skills.printer import read_printer_status_pb2 as pb

CAPABILITY = "omts.prusalink.PrusaLinkService"
INVALID_INPUT = 1001
SERVICE_FAILURE = 1002
PRINT_FAILED = 1003
INVALID_OBSERVATION = 1004
BED_MOVE_FAILED = 1005


def positive(value: float, name: str, maximum: float) -> float:
  if not math.isfinite(value) or not 0 < value <= maximum:
    raise skill_interface.SkillError(
      INVALID_INPUT, f"{name} must be finite and in (0, {maximum}]"
    )
  return value


def check_job(job_id: int | None, required: bool = False) -> None:
  if (required and job_id is None) or (job_id is not None and job_id < 0):
    raise skill_interface.SkillError(
      INVALID_INPUT, "A nonnegative expected_job_id is required"
    )


def readiness(
  status: service_pb.PrinterStatus, expected_job_id: int | None
) -> pb.PrinterReadiness:
  if (
    status.state not in service_pb.PrinterState.values()[1:]
    or not status.HasField("observed_at")
    or not 0
    <= time.time()
    - (status.observed_at.seconds + status.observed_at.nanos / 1e9)
    <= 10
    or (
      status.HasField("bed_temperature_c")
      and not math.isfinite(status.bed_temperature_c)
    )
  ):
    raise skill_interface.SkillError(
      INVALID_OBSERVATION, "Invalid or stale PrusaLink observation"
    )
  if not status.HasField("job_id"):
    decision = pb.PrinterReadiness.JOB_UNKNOWN
  elif expected_job_id is not None and status.job_id != expected_job_id:
    decision = pb.PrinterReadiness.JOB_MISMATCH
  elif status.state in (
    service_pb.ERROR,
    service_pb.STOPPED,
    service_pb.ATTENTION,
  ):
    decision = pb.PrinterReadiness.PRINTER_BLOCKED
  elif status.state != service_pb.FINISHED:
    decision = pb.PrinterReadiness.WAITING_FOR_PRINT
  elif not status.HasField("bed_temperature_c"):
    decision = pb.PrinterReadiness.TEMPERATURE_UNAVAILABLE
  elif not status.HasField("unload_bed_max_c"):
    raise skill_interface.SkillError(
      INVALID_OBSERVATION, "PrusaLink status has no unload temperature"
    )
  elif status.bed_temperature_c >= status.unload_bed_max_c:
    decision = pb.PrinterReadiness.WAITING_FOR_COOLING
  elif status.HasField("unload_bed_z_mm") and not status.bed_at_unload_height:
    decision = pb.PrinterReadiness.WAITING_FOR_BED
  elif not status.print_finished or not status.ready_for_unload:
    raise skill_interface.SkillError(
      INVALID_OBSERVATION, "Inconsistent PrusaLink readiness observation"
    )
  else:
    decision = pb.PrinterReadiness.READY_TO_UNLOAD
  return pb.PrinterReadiness(
    printer_status=status,
    decision=decision,
    outcome=pb.PrinterReadiness.SNAPSHOT,
    ready_for_unload=decision == pb.PrinterReadiness.READY_TO_UNLOAD,
    connected=True,
  )


# What the service puts in front of an error about the printer itself (as
# opposed to the service being down, which has no such prefix).
_PRINTER_ERRORS = ("upstream_", "printer_not_found")


class PrinterUnreachable(skill_interface.SkillError):
  """The service is up; the printer did not give a valid answer."""

  def __init__(self, detail: str):
    super().__init__(SERVICE_FAILURE, f"PrusaLink GetStatus failed: {detail}")
    self.detail = detail


def cancel(context: skill_interface.ExecuteContext) -> None:
  if context.canceller.cancelled:
    raise skill_interface.SkillCancelledError()


@contextmanager
def connection(context: skill_interface.ExecuteContext):
  handle = context.resource_handles.get("printer")
  if handle is None or not handle.connection_info.HasField("grpc"):
    raise skill_interface.SkillError(
      INVALID_INPUT, "Missing printer gRPC equipment"
    )
  connection = handle.connection_info.grpc
  if not connection.address or bool(connection.header) != bool(
    connection.server_instance
  ):
    raise skill_interface.SkillError(
      INVALID_INPUT, "Invalid printer connection metadata"
    )
  metadata = (
    ((connection.header, connection.server_instance),)
    if connection.header
    else ()
  )
  with grpc.insecure_channel(connection.address) as channel:
    yield service_rpc.PrusaLinkServiceStub(channel), metadata


def _observe(stub, metadata, timeout, context, expected_job_id):
  cancel(context)
  try:
    status = stub.GetStatus(
      empty_pb2.Empty(), metadata=metadata, timeout=timeout
    )
  except grpc.RpcError as exc:
    cancel(context)
    logging.error("PrusaLink GetStatus failed: %s", exc.code())
    details = exc.details() or ""
    if exc.code() in (
      grpc.StatusCode.UNAVAILABLE,
      grpc.StatusCode.DEADLINE_EXCEEDED,
    ) and details.startswith(_PRINTER_ERRORS):
      raise PrinterUnreachable(details) from exc
    raise skill_interface.SkillError(
      SERVICE_FAILURE, f"PrusaLink GetStatus failed: {exc.code().name}"
    ) from exc
  cancel(context)
  return readiness(status, expected_job_id)


class PrinterSkill(skill_interface.Skill):
  @classmethod
  def required_equipment(cls) -> dict[str, str]:
    return {"printer": CAPABILITY}

  def get_footprint(self, request, context) -> footprint_pb2.Footprint:
    # The runtime adds the manifest's READ lease using the bound resource name.
    return footprint_pb2.Footprint(lock_the_universe=False)

  def preview(self, request, context):
    raise NotImplementedError(
      "Printer skills need live telemetry; preview cannot assert readiness"
    )


class ReadPrinterStatus(PrinterSkill):
  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.ReadPrinterStatusParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.PrinterReadiness:
    params = request.params
    expected = (
      params.expected_job_id if params.HasField("expected_job_id") else None
    )
    check_job(expected)
    timeout = positive(
      params.rpc_timeout_seconds
      if params.HasField("rpc_timeout_seconds")
      else 5,
      "rpc_timeout_seconds",
      10,
    )
    context.canceller.ready()
    with connection(context) as (stub, metadata):
      try:
        return _observe(stub, metadata, timeout, context, expected)
      except PrinterUnreachable as exc:
        return pb.PrinterReadiness(
          decision=pb.PrinterReadiness.PRINTER_UNREACHABLE,
          outcome=pb.PrinterReadiness.SNAPSHOT,
          ready_for_unload=False,
          connected=False,
          connection_error=exc.detail,
        )


class WaitForPrinterReady(PrinterSkill):
  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.WaitForPrinterReadyParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.PrinterReadiness:
    params = request.params
    expected = (
      params.expected_job_id if params.HasField("expected_job_id") else None
    )
    check_job(expected, required=True)
    timeout = positive(
      params.timeout_seconds if params.HasField("timeout_seconds") else 120,
      "timeout_seconds",
      3600,
    )
    poll = positive(
      params.poll_interval_seconds
      if params.HasField("poll_interval_seconds")
      else 1,
      "poll_interval_seconds",
      60,
    )
    rpc_timeout = positive(
      params.rpc_timeout_seconds
      if params.HasField("rpc_timeout_seconds")
      else 5,
      "rpc_timeout_seconds",
      10,
    )
    context.canceller.ready()
    deadline = time.monotonic() + timeout
    previous_decision = None
    result = None
    with connection(context) as (stub, metadata):
      while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
          if result is None:
            raise skill_interface.SkillError(
              SERVICE_FAILURE, "No observation before deadline"
            )
          result.outcome = pb.PrinterReadiness.TIMED_OUT
          return result
        result = _observe(
          stub, metadata, min(rpc_timeout, remaining), context, expected
        )
        if result.decision != previous_decision:
          logging.info(
            "Printer job %s: %s",
            expected,
            pb.PrinterReadiness.Decision.Name(result.decision),
          )
          previous_decision = result.decision
        if result.decision in (
          pb.PrinterReadiness.JOB_MISMATCH,
          pb.PrinterReadiness.JOB_UNKNOWN,
          pb.PrinterReadiness.PRINTER_BLOCKED,
        ):
          raise skill_interface.SkillError(
            PRINT_FAILED,
            f"Cannot wait for job {expected}: {pb.PrinterReadiness.Decision.Name(result.decision)}",
          )
        if result.ready_for_unload:
          result.outcome = pb.PrinterReadiness.READY
          return result
        if result.decision == pb.PrinterReadiness.WAITING_FOR_BED:
          result.outcome = pb.PrinterReadiness.BED_NOT_LOWERED
          return result
        remaining = deadline - time.monotonic()
        if remaining <= 0 or poll >= remaining:
          if remaining > 0 and context.canceller.wait(remaining):
            raise skill_interface.SkillCancelledError()
          result.outcome = pb.PrinterReadiness.TIMED_OUT
          return result
        if context.canceller.wait(poll):
          raise skill_interface.SkillCancelledError()


class LowerPrinterBed(PrinterSkill):
  """Lowers the bed of a finished print to the unload height.

  Refuses unless the printer is FINISHED (and, with expected_job_id, with
  that job). The service checks the height again, sends the one-move job and
  waits for the bed; a bed already there is left alone.
  """

  def get_footprint(self, request, context) -> footprint_pb2.Footprint:
    # The manifest's WRITE lease on the printer is added by the runtime.
    return footprint_pb2.Footprint(lock_the_universe=False)

  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.LowerPrinterBedParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.LowerPrinterBedResult:
    params = request.params
    expected = (
      params.expected_job_id if params.HasField("expected_job_id") else None
    )
    check_job(expected)
    timeout = positive(
      params.timeout_seconds if params.HasField("timeout_seconds") else 330,
      "timeout_seconds",
      600,
    )
    move = service_pb.LowerBedRequest()
    if params.HasField("target_z_mm"):
      # The service's cap (client.MAX_BED_Z_MM): a CORE One prints to 270.
      move.target_z_mm = positive(params.target_z_mm, "target_z_mm", 270)
    context.canceller.ready()
    with connection(context) as (stub, metadata):
      before = _observe(stub, metadata, 5, context, expected)
      if before.decision in (
        pb.PrinterReadiness.JOB_MISMATCH,
        pb.PrinterReadiness.PRINTER_BLOCKED,
      ) or (
        expected is not None
        and before.decision == pb.PrinterReadiness.JOB_UNKNOWN
      ):
        raise skill_interface.SkillError(
          PRINT_FAILED,
          "Not lowering the bed:"
          f" {pb.PrinterReadiness.Decision.Name(before.decision)}",
        )
      if not before.printer_status.print_finished:
        raise skill_interface.SkillError(
          PRINT_FAILED,
          "Not lowering the bed: the printer is"
          f" {service_pb.PrinterState.Name(before.printer_status.state)},"
          " not FINISHED",
        )
      try:
        result = stub.LowerBed(move, metadata=metadata, timeout=timeout)
      except grpc.RpcError as exc:
        cancel(context)
        raise skill_interface.SkillError(
          BED_MOVE_FAILED,
          f"PrusaLink LowerBed failed: {exc.code().name}: {exc.details()}",
        ) from exc
      logging.info(
        "Bed %s at Z %.2f (target %.2f)",
        "lowered" if result.moved else "already",
        result.axis_z_mm,
        result.target_z_mm,
      )
      after = _observe(stub, metadata, 5, context, expected)
    return pb.LowerPrinterBedResult(move=result, readiness=after)
