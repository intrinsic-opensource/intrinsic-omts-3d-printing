# Printer service handoff: PrusaLink service, job models and skills

Status and plan for the printer-side service work on `feat/prusalink-skills`
(service `ai.omts.prusalink`, the five `ai.omts.*` printer skills, the mock
printer, and the G-code to STL converter). It was split out of
`research/HANDOFF.md` (its former sections 5e, Printer LAN telemetry and
readiness skills, and 5f, What the printer will print, plus part of 7; removed
there in `64a3223`) so that this branch does not edit that file. The 5e and 5f
now in `HANDOFF.md` are other work (the outfeed line and the printer door).
The reBot cell plan stays in `HANDOFF.md`.

How to run it: [`tools/printer/README.md`](../tools/printer/README.md) (step by
step, after a reboot). The service: [`services/prusalink/README.md`](../services/prusalink/README.md).
The mock: [`tools/mock_printer/README.md`](../tools/mock_printer/README.md).

## 1. What exists

Goal: while a print runs, know what is printed (shape, supports) and when the
part can be unloaded, using only what the printer itself reports. The printer
is the only part guaranteed to be in the system, so nothing depends on a
slicer or its project files.

```
G-code sent to the printer -> printer prints as usual
  -> service polls GET /api/v1/job, downloads each new job, checks it is
     G-code, converts it to an STL, serves it
  -> skills read printer state and model state
```

* **Service** (`services/prusalink`, part of `//:rebot_solution`, on by
  default; `--no//:printer_service` leaves it out). Reads the printer given by
  `--//:printer_url`, `--//:printer_username`, `--//:printer_password`, or,
  with none, the mock found on the cluster's host; the route is logged and in
  `/healthz`. `JobWatcher` polls every 2 s; a job not read before (job id,
  name, size, file time) is downloaded from `file.refs.download` into
  `<storage>/jobs/<id>_<name>/`. Same content (SHA-256) copies the earlier
  conversion (`reused: true`); a file that is not G-code ends as
  `MODEL_FAILED`; a restart does not re-read converted jobs.
* **Served files** per job: `model.stl` (= `compound.stl`, everything printed
  except the purge line), `part.stl` (the designed object: no supports, brim,
  skirt or wipe tower), `supports.stl`, and `by_type/<type>.stl`. Supports are
  whatever the slicer labelled `;TYPE:Support material*`.
* **Skills** (none moves a robot; all but `lower_printer_bed`, which moves the
  printer's bed, are read-only): `read_printer_status`,
  `wait_for_printer_ready` (`FINISHED` and bed strictly below 30 C, and at the
  unload height when one is set; the 30 C is a placeholder, not a Prusa
  value), `read_job_model`, `wait_for_job_model`, `lower_printer_bed`.
  PrusaLink has no `print_finished` or `ready_for_unload`; the service computes
  them. Readiness is never latched; observations older than 10 s are rejected.
* **`tools/printer/gcode_to_stl.py`.** Rebuilds an STL from `.gcode` or
  `.bgcode` alone: each extrusion becomes a box (length x `;WIDTH:` x
  `;HEIGHT:`), grouped by `;TYPE:`. Decodes binary G-code (heatshrink and
  MeatPack) in pure Python; follows G2/G3 arcs. On a Core One L G-code job (not the project printer),
  binary and ASCII exports gave identical toolpaths (56,088 segments, 153
  layers) and the solid types summed to about 514 mm3 against the source STL's
  518.9 mm3.
* **Mock printer** (`tools/mock_printer`): one file, standard library, live
  screen, 7 s print and 7 s cooling by default, spec-conformant uploads (409
  while printing, `Overwrite`). Printing time stops when the job finishes.
  Checked against Prusa's OpenAPI text, not a real printer.
* **`tools/printer/printer_skills.py`.** Runs the skills through the
  Executive; `--mode=monitor` is a live screen.
* **Skill allowlist patch.** The pinned SDK refuses new skill manifests that
  declare equipment unless they are in `skill_manifest_deps`;
  `bazel/patches/printer_skill_dependencies.patch` adds the five printer
  skills' manifests (the only entries it adds).
  See section 5.
* **Bed lowering** (`LowerBed`, `ai.omts.lower_printer_bed`): section 4.3.

## 2. Verified

On the local k3s cluster, after a redeploy, with the mock only:

* The service found the mock at the pod's gateway `10.42.0.1:18081`.
* `wait_for_job_model` returned READY with the STL (33.6 MB, 153 layers) after
  one `curl` upload; `wait_for_printer_ready` returned READY after the job
  finished and cooled; the STL was fetched through the ingress.
* A resend was `reused`; a non-G-code file gave `MODEL_FAILED` and the wait
  failed; a stopped mock gave `printer_not_found` (502) with the model still
  served, and the service recovered when the mock returned.
* After a reboot the cluster came back by itself with the service deployed;
  the mock and the monitor were started again by hand. A stuck Executive
  (about 1 CPU, no log lines, every skill call blocked) was fixed by
  `kubectl rollout restart deploy/executive -n app-intrinsic-app-chart`; the
  cause was not found.
* `bazel build --nobuild //...` and `bazel test //tests/...` pass (29 targets).
  `ruff` and `buildifier` were not run (not installed on the dev machine).

## 3. Error handling

Rules the service follows, checked in an audit of every `except` in the
service, converter and skills:

* The downloaded file is untrusted. Damaged `.bgcode` input raises only
  `ValueError` from the converter (library errors such as `zlib.error` and
  `struct.error` are converted); inflating a block is bounded by the size the
  block declares. Whatever else a bad file breaks, `JobWatcher` still ends the
  job as `MODEL_FAILED` with the error type, so it is never left in
  `DOWNLOADING` or `CONVERTING` and skills do not wait on it.
* A dropped connection (502, 504) is retried on the next poll; every other
  failure is permanent for that job (a resend is a new job).
* Our own disk (full, read-only, no permission) is `local_storage_error`
  (500), not "printer unreachable", and does not make the service look for the
  mock again.
* An unexpected error in an HTTP handler answers 500 `internal_error`, and in a
  gRPC handler `INTERNAL`; it never drops the call. A caller that leaves while
  a model is streamed is ignored.
* The watcher thread outlives any single bad poll; an unexpected poll error is
  shown in `poll_error`.
* Discovery treats a server that does not speak HTTP on the mock's port as
  "not the mock".

## 4. The real printer, and what is still unverified

### 4.1 Seen on a real CORE One (2026-12-22, over the LAN, curl)

One reading, in `FINISHED` with the bed cool, captured as raw HTTP:

* Login: Digest, `realm="Printer API"` (the mock's is `PrusaLink mock`, which
  is how discovery tells them apart).
* `GET /api/v1/status`: `{"storage":{"path":"/usb/","name":"usb",
  "read_only":false},"printer":{"state":"FINISHED","temp_bed":28.6,
  "target_bed":0.0,"temp_nozzle":29.5,"target_nozzle":0.0,"axis_z":167.9,
  "axis_x":242.0,"axis_y":211.0,"flow":100,"speed":100,"fan_hotend":0,
  "fan_print":0}}`. **No `job` key.**
* `GET /api/v1/job`: **204**.

Before this change the skills could therefore never report
`READY_TO_UNLOAD` on a real printer: readiness needs a job id, and
`wait_for_printer_ready` needs it to match. The service now remembers the
last print it saw (`job_id_remembered`), and the mock behaves like the
printer (`--keep-finished-job` for the old behaviour).

### 4.2 From the firmware source (Prusa-Firmware-Buddy, master and v6.8.1)

Read, not tried on the printer:

* A job is listed (status `job`, `/api/v1/job` 200) only while PRINTING,
  PAUSED or ATTENTION (`printer_state::has_job()`): it disappears the moment
  the print is FINISHED, by design. FINISHED lasts until the finished screen
  is closed, a new print starts, the printed file is deleted, Prusa Connect
  sets the printer idle, or a reboot. PrusaLink never reports READY.
* `PUT /api/v1/files/usb/<name>` with `Print-After-Upload: ?1` answers 201.
  A new print is accepted in IDLE, READY, STOPPED and FINISHED (no need to
  close the finished screen); 409 when printing, paused, busy or at a dialog
  (the file is stored anyway).
* A remote start still runs the print preview's checks: unfinished selftest,
  new firmware available, printer/G-code compatibility, filament missing or of
  the wrong type, and input shaping. A file without `M862.6 P"Input
  shaper"` stops at "Not sliced for Input Shaping" by default: the printer
  shows ATTENTION and waits for someone at the screen.
* No PrusaLink endpoint runs G-code or moves an axis (only Prusa Connect, the
  cloud, has a G-code command).
* `G1` is never refused before homing and never triggers homing. Z homes
  toward the nozzle (load-cell probing on the bed). The stock end G-code's
  `M84 X Y E` and the idle timeout leave Z enabled and homed; a bare `M84`
  unhomes Z, and the Z soft-endstop clamp is then skipped.
* At the end of a print the firmware parks the bed at
  `max(z, top of the print) + 50` mm, at least 168 mm in v6.8.1 (the 167.9
  seen) and at least `Z_MAX_POS - 50` (225) in master. Max Z: 270
  (slicer), 275 (firmware).
* `axis_x`/`axis_y` are only reported while nothing moves; `axis_z` always.

### 4.3 Bed lowering, as built

`LowerBed` / `ai.omts.lower_printer_bed` (services/prusalink/README.md):
the one-move job `omts_lower_bed.gcode` (`M862.6`, `G90`, `G1 Z`, `M400`, no
`G28`) moves the bed down to `unload_bed_z_mm` when a print is FINISHED, hot
or not, before the door opens. The firmware's park when that job ends puts
the bed about 50 mm lower still (at most at the bottom), so "at the unload
height" means "at least that low", and a bed parked below the tuned height
is not raised back: the arm must reach a part lower than tuned. `unload_printer` does it in its status step;
`watch_printers_bt` before its readiness check. The simulated printer's bed is
fixed at about Z 230 (bed top 0.143 m, hotend box bottom about 0.37 m in the
model's collision boxes: an estimate), which is where the bed views and grasps
were tuned, so 230 is the first value to try; measure the real bed height at a
known `axis_z` before trusting it.

### 4.4 Still unverified

Check before building on them.

* **On the printer:** the bed-move job end to end (201, no dialog with
  `M862.6`, the move, FINISHED again), `file.refs.download` and its path form
  while printing, the 8.3 short `file.name`, and the status/job bodies while
  PRINTING and PAUSED (`pwatch` across a print).
* **Lost memory:** a print that finishes while the service is down is
  `JOB_UNKNOWN` (the memory is in-process only); unloading it needs a person.
* **Bed height vs reach:** whether the reBot reaches a part with the bed at the
  chosen height through the door; the simulation has no bed joint.
* **Pulling a job's G-code from a real Core One**, once, with a job running:
  * that `GET /api/v1/job` lists `file.refs.download` and the path serves the
    file (Prusa's spec gives `/api/files/local/<name>/raw`; the file `GET`
    returns metadata only), and on which firmware;
  * that the downloaded bytes equal what was sent (compare SHA-256);
  * how soon after the job starts the file can be downloaded;
  * what happens when the job was started from USB or the printer's own
    storage, and whether the file is still there after the print;
  * that a real `.bgcode` from the printer decodes (only one encoder's output
    has been tried);
  * that the Digest login covers the download.
* **A real printer behind the cluster.** The `--//:printer_url` route (real
  Digest login, a printer on another machine) was built and unit-tested but
  never run against hardware. A password as a secret has no path into the
  cluster (`password_env`); the flag writes it into the solution config, so it
  is for test credentials only.
* **Large jobs through the cluster.** Only a 600 KB job was pulled; the limit is
  256 MiB and the STL is about 55 times the G-code size.
* **Newer slicer output.** G-code from slicer 3.x was read from source only: the
  `;TYPE:`, `;WIDTH:`, `;HEIGHT:` tags are unchanged, and
  `;MOVING_UNRETRACT_START/END` (skipped by the parser) is new. No such file
  was converted.
* **Several objects, or one model of several bodies.** Not separated: one
  compound per job. Object labels in the G-code (`; printing object <name>
  id:N copy M`, or `M486`) could split objects when the slicer emits them;
  bodies inside one object have no label. `; objects_info` exists only in
  ASCII G-code, not in the `.bgcode` a Core One receives.
* **Model fidelity.** A layer-stepped envelope at toolpath resolution, not the
  designer's mesh; boxes overlap; large files; no model frame, so the pose
  against a source STL cannot come from G-code alone.
* **Persistence.** The storage is the service pod's filesystem, so models are
  lost when the pod restarts. k3s has a local-path provisioner; a volume at
  `--storage-dir` would keep them, but whether the service manifest allows one
  was not checked. The pod image has no shell or `tar`, so files can only be
  fetched through the service's HTTP routes.
* **Not built:** feeding the STL to pose-model training or into the world as a
  scene object, and a guarded behavior `wait_for_job_model` -> consume ->
  `wait_for_printer_ready` -> unload, with a persistent per-job guard and a
  fresh recheck. `omts_app` is **not** printer-gated.

## 5. The allowlist patch

`printer_skill_dependencies.patch` edits `skill_manifest_deps` in
`@intrinsic-core//intrinsic/assets/build_defs/allowlists.bzl`. It is a
stopgap on Core internals:

* Core's comment says manifest `dependencies` (`required_equipment`) are to be
  replaced by dependencies declared in the skill's parameter. The pinned
  commit (`50927e35`) supports that model: `ai.omts.detect_aruco_markers`
  takes its camera as a `ResolvedDependency` parameter and needs no allowlist
  entry (`MODULE.bazel` notes it). Moving the printer skills, which depend on
  the PrusaLink service, has not been tried.
* The check matches `//<package>:<name>` with no repository name, so the
  entries are looser than they look.
* The patch has about three lines of context. A pin bump that edits the list
  near `preplan_motion_manifest` or the `keep-sorted end` marker breaks module
  resolution. `MODULE.bazel` says to re-check it on every bump. To retire it:
  move `skills/printer/*.manifest.textproto` to the parameter-based model, set `incompatible_disallow_manifest_dependencies = True` in
  `skills/printer/BUILD`, and delete the patch, its `exports_files` entry and
  its `MODULE.bazel` line.
* `bazel build --nobuild //...` after any bump catches a stale label or a
  patch that no longer applies.

## 6. Next small demos

1. Persist the models (volume, or save to a host path through the HTTP route).
2. The guarded behavior in section 4.
3. The real printer, with the checks in section 4.
