# PrusaLink LAN service

Intrinsic service asset **`ai.omts.prusalink`**, instance **`prusalink`**. It is
part of `//:rebot_solution` (on by default) and does three things with the
printer's PrusaLink API:

1. **Telemetry**: status and current job, for the skills
   `ai.omts.read_printer_status` / `wait_for_printer_ready`. It computes
   `print_finished` and `ready_for_unload` itself (PrusaLink has neither):
   `ready_for_unload` is true only for `state == FINISHED` with a bed
   temperature below `unload_bed_max_c` (default 30 °C, a placeholder and not a
   Prusa value; set it with `--//:printer_unload_bed_max_c=<°C>` or
   `--unload-bed-max-c`). The status carries the threshold it used
   (`unload_bed_max_c`), so the skills never keep a copy of it. With an
   unload bed height (`unload_bed_z_mm`, see 3) it also needs the bed that
   low. A real Core One stops listing the job once it is `FINISHED`
   (`/api/v1/job` answers 204, the status has no `job`): the service
   remembers the last print it saw and reports that id with
   `job_id_remembered: true`. A print that ended while the service was not
   running is `JOB_UNKNOWN`.
2. **Job model**: every new job the printer reports is downloaded (G-code or
   bgcode), checked, and converted to an STL, for the skills
   `ai.omts.read_job_model` / `wait_for_job_model`.
3. **Bed lowering** (`LowerBed`, skill `ai.omts.lower_printer_bed`): moves
   the bed of a finished print down to `unload_bed_z_mm` (PrusaLink's
   `axis_z`, the nozzle-to-bed distance; larger is lower), so a gripper has
   room above the part. Off unless the height is set
   (`--//:printer_unload_bed_z_mm=<mm>` or `--unload-bed-z-mm`; at most 270).
   PrusaLink cannot run G-code, so the service uploads and starts a one-move
   job, `omts_lower_bed.gcode`: `M862.6 P"Input shaper"` (without it the
   firmware stops at an input-shaping dialog), `G90`, `G1 Z<height> F600`,
   `M400`. No `G28`: homing Z drives the bed up into the nozzle, onto the
   part. Only for a FINISHED print (in IDLE after a reboot Z may not be
   homed) and only downward; a bed already that low gets no job. The
   firmware parks the bed further down when any job ends, ours included
   (Buddy v6.8.1, `Configuration_COREONE.h`: `PARK_HEAD_ON_PRINT_FINISH`;
   `marlin_server.cpp` `lift_head()`: Z to `max(z, highest printed Z) + 50`,
   at least 168, at most `Z_MAX_POS`, 275), so the bed ends at least as low as
   asked, not exactly there. That cannot loop: the service and the firmware
   both only move the bed down, and a bed at or below the height gets no job
   (`moved: false`); the watch tree and the unload flow also ask once per
   job. The service waits for the job to end, and fails clearly when the
   printer shows a dialog (ATTENTION), never starts the job, or the bed ends
   higher; it then stops the move job if the printer still lists it (the
   printer is then STOPPED: `PRINTER_BLOCKED` until a person decides). The
   move job is not a print (told apart by its file name): it is not pulled,
   and the job memory keeps the print.

```
 slicer / curl ──► PRINTER (real, or tools/mock_printer)          machine A
                         ▲  poll GET /api/v1/job every 2 s
                         │  GET <file.refs.download>             (HTTP, Digest)
 ───────────────────────┼────────────────────────────────────────────────────
                         │                                        machine B
   PRUSALINK SERVICE (container in the cluster)
     JobWatcher: new job id? ─► download ─► gcode_to_stl ─► <storage>/jobs/<id>_<name>/
     HTTP + gRPC:  status, job, model status, model.stl
                         ▲
   SKILLS (Executive) ───┘  read_printer_status  wait_for_printer_ready
                            read_job_model      wait_for_job_model
                            lower_printer_bed (PUT omts_lower_bed.gcode)
```

The printer never calls the service: PrusaLink has no push. The service polls.

## Which printer it reads

| Given | Route | Log line |
| --- | --- | --- |
| a printer URL | that printer, with the given username and password | `ROUTE: printer http://… as user '…' (explicitly configured)` |
| nothing | the mock printer (`tools/mock_printer`), searched on this machine | `ROUTE: mock printer found at http://…` / `ROUTE: no printer configured and no mock printer found at …; still looking` |

The mock is searched at `127.0.0.1`, the container's default gateway (the host,
from inside a k3s pod: `10.42.0.1`), `host.docker.internal` and
`host.containers.internal`, port `18081`. Only a server that answers with a
Digest challenge for the realm `PrusaLink mock` counts, so a real printer or
any other web server is never mistaken for it. If it is not up yet, or stops
answering, the service keeps looking and recovers when it comes back. The route
taken is in the log and in `GET /healthz` (`route`, `printer_url`).

**In the cluster** the printer is set when the solution is built:

```bash
bazel run //:rebot_solution -c opt \
  --//:printer_url=http://192.168.1.50 --//:printer_username=maker \
  --//:printer_password=<digest password> -- --address=localhost:17080
```

The URL is `http://` or `https://`, a host name or IP, and optionally a port
(no path, query or credentials in it); login is Digest. It is fixed when the
solution is built: to change it, redeploy with new flags. The pod must be able
to reach that address (not checked anywhere); there is no certificate option
for `https`. To use a mock on another machine or port, pass its address the same
way (`--//:printer_url=http://HOST:PORT --//:printer_username=maker
--//:printer_password=mock-only`); `--mock-host` and `--mock-port` below only
apply when running the binary directly.

With none of these the service looks for the mock. `--no//:printer_service`
leaves the service and its skills out of the solution. The password flag
writes the password into the solution's config (the asset bundle); use it for
test credentials only. In the cluster this flag is the only way to give the
service its login: `password_env` (an environment variable) only works when you
run the binary directly, because a service manifest can set an environment
variable only to a plain value and nothing in this solution sets one.

**Job commands** (pause, resume, stop, continue a print on the printer) are off
unless you build with `--//:printer_job_commands`; the service then answers
HTTP 403 / `PERMISSION_DENIED`. No skill and no behavior tree uses them: the
skills only read. Running the binary directly: `--enable-job-commands`.

**Running the binary directly** (no cluster), same choices as arguments:

```bash
bazel run //services/prusalink:prusalink_server -- \
  [--printer-url=http://192.168.1.50 --username=maker --password=… \
   | --password-env=PRUSALINK_PASSWORD] \
  [--storage-dir=/tmp/prusalink] [--poll-interval=2] [--max-download-mb=256] \
  [--no-job-pull] [--enable-job-commands] \
  [--mock-port=18081] [--mock-host=HOST ...] \
  [--http-port=18080] [--grpc-port=18082] [--host=127.0.0.1]
```

## Several printers (registered with `setup_printer`)

Printers registered with `//tools/printer:setup_printer` get one instance of
this service each, `printer_<name>`, each with its own config (address, login),
instead of the single `prusalink` instance: the solution reads the printers
folder when it is built (`bazel/printer_profiles.bzl`; `--repo_env=OMTS_PRINTERS_DIR`,
default `~/.config/omts/printers`) and the flags above are used only when none
is registered. A skill talks to one printer, the one bound as its `printer`
equipment; going through several is the caller's loop (`tools/printer:watch_printers_bt`).
`read_printer_status` returns `connected = false` (decision `PRINTER_UNREACHABLE`)
for a printer that does not answer, instead of failing. Deploy again after
changing the folder. The passwords are written into the solution's config.

## Where the model goes, and what happens on a resend

Each job gets a folder in the service's storage
(`<storage-dir>/jobs/<job id>_<file name>/`, default `/tmp/prusalink`, inside
the container in a cluster, so it is lost when the container restarts; jobs
converted before a restart are recognized on startup and not read again):

```
compound.stl      everything printed except Custom (start lines): part + supports + brim
part.stl          the designed object only (no supports, brim, wipe tower)
supports.stl      the support structures only (when the job has any)
by_type/*.stl     one STL per extrusion type (perimeters, infill, supports, ...)
job.bgcode|gcode  the downloaded file
job.json          job id, name, size, sha256, layers, reused, warnings
summary.json      volumes and bounds per type
```

It is served at `GET /v1/jobs/<id>/model.stl` (on the cluster ingress:
`http://localhost:17080/ext/services/prusalink/v1/jobs/<id>/model.stl`), and the
skills and gRPC clients get its path and state (`ModelStatus`).

- **A new job** is recognized by its job id, file name and size. A job is read
  once; polling the same job again does nothing.
- **The same model sent again** gets a new job id on the printer, so it is a
  new job here: read again, with its own folder. When the file's content
  (SHA-256) equals an earlier one, the earlier conversion is copied and the
  record says `reused: true`, so the conversion runs once.
- **A job that is not G-code** (wrong extension, no extrusion moves, corrupt
  bgcode, larger than `--max-download-mb`) ends as `MODEL_FAILED` with the
  reason; it is not retried. A dropped connection is retried on the next poll.
- The model is a layer-stepped envelope rebuilt from the toolpaths, not the
  designer's mesh. See [`tools/printer/README.md`](../../tools/printer/README.md).

## HTTP and gRPC contract

| HTTP | gRPC | Behavior |
| --- | --- | --- |
| `GET /healthz` | — | Liveness, route, printer URL, storage, command and pull flags, `unload_bed_z_mm` |
| `GET /v1/status` | `GetStatus(Empty)` | Fresh state, temperatures (and the bed's target), job id/progress (or the remembered print, `job_id_remembered`), `axis_z_mm`, `unload_bed_z_mm`, `bed_at_unload_height`, `print_finished`, `ready_for_unload`, observation time |
| `GET /v1/job` | `GetJob(Empty)` | Current job; upstream 204 becomes `has_job: false` |
| `GET /v1/model` | `GetModelStatus(ModelRequest)` | The newest job's model: `NO_JOB`, `DOWNLOADING`, `CONVERTING`, `MODEL_READY`, `MODEL_FAILED` |
| `GET /v1/jobs` | `ListModels(Empty)` | Every job read since the service started |
| `GET /v1/jobs/{id}/model` | `GetModelStatus(job_id)` | That job's model (404 if never seen) |
| `GET /v1/jobs/{id}/model.stl`, `.../part.stl`, `.../supports.stl`, `.../by_type/{type}.stl` | — | The STL (`model/stl`) |
| `POST /v1/jobs/{id}/pause\|resume\|stop\|continue` | `CommandJob(JobCommand)` | Job commands; off unless `--//:printer_job_commands` (or `--enable-job-commands`), HTTP 403 otherwise |
| `POST /v1/bed/lower` | `LowerBed(LowerBedRequest)` | Lowers the bed to the configured height (gRPC: or `target_z_mm`); `moved`, `axis_z_mm`, `move_job_id`. The HTTP route needs job commands enabled (else 403 `commands_disabled`: it starts a job); gRPC `LowerBed`, which the skill uses, needs only the unload height. 409: `bed_lowering_disabled` (no height), `printer_busy`, `printer_refused_job`, `printer_needs_attention` (a dialog), `bed_move_running`; 502: `bed_move_incomplete` (the job ended short), `invalid_telemetry` (no `axis_z`); 504: `bed_not_settled` (the bed still moving before the move), `bed_move_not_started`, `bed_move_timeout` |

HTTP results are protobuf JSON with snake_case names; `int64` ids and times are
strings; absent optionals are omitted, not zero. Upstream 404/409 are kept;
authentication failures, an unreachable printer and bad telemetry are 502/504;
`printer_not_found` (502) means no printer is configured and no mock was found.
With `--no-job-pull` the model routes answer 409 `job_pull_disabled`.
Both interfaces are unauthenticated; do not expose them beyond a trusted
network. Printer requests bypass proxy settings and reject redirects.

## Skills

All bind the service with capability `omts.prusalink.PrusaLinkService`, and
none moves a robot or touches the world. Four are read-only (READ lease);
`lower_printer_bed` moves the printer's bed (WRITE lease).

| Skill | Returns |
| --- | --- |
| `ai.omts.read_printer_status` | `decision`: `WAITING_FOR_PRINT`, `WAITING_FOR_COOLING`, `WAITING_FOR_BED` (cool, bed not yet at the unload height), `TEMPERATURE_UNAVAILABLE`, `PRINTER_BLOCKED`, `JOB_MISMATCH`, `JOB_UNKNOWN`, `READY_TO_UNLOAD`; `ready_for_unload`. Optional `expected_job_id`. |
| `ai.omts.lower_printer_bed` | Lowers a `FINISHED` print's bed to the unload height (hot or not), through `LowerBed`; the `BedMove` and a fresh readiness. Optional `expected_job_id`, `target_z_mm`, `timeout_seconds` (330). Refuses another state or job (1003); a failed move is 1005. Run it before the door opens. |
| `ai.omts.wait_for_printer_ready` | Polls the above until `READY_TO_UNLOAD` (`READY`) or the timeout (`TIMED_OUT`); a cool, finished print whose bed is not at the unload height returns at once (`BED_NOT_LOWERED`). Requires `expected_job_id`. Fails on a blocked printer or a changed job. |
| `ai.omts.read_job_model` | `decision`: `NO_JOB`, `DOWNLOADING`, `CONVERTING`, `MODEL_READY`, `MODEL_FAILED`; `model_ready`; the `ModelStatus` with the STL path. Optional `expected_job_id` (that job's model even if a newer job started). |
| `ai.omts.wait_for_job_model` | Polls until `MODEL_READY` (`READY`) or the timeout. Optional `expected_job_id`, and `after_job_id` to wait for a job newer than one already handled. Fails on `MODEL_FAILED`. |

A process chain: `wait_for_job_model` (start the next process when the model of
a new job exists) ... `wait_for_printer_ready(expected_job_id = that job)`
(start unloading). Readiness is never latched: every call is a fresh reading,
and observations older than 10 s are rejected.

The SDK pinned here disallows new skill manifests that declare equipment unless
they are allowlisted; [`printer_skill_dependencies.patch`](../../bazel/patches/printer_skill_dependencies.patch)
lists these five. Remove it when moving to a supported dependency model.

## Working check: lowering the bed without waiting for a print

**A. No printer (mock, about 2 minutes).** Each line is one command, on the
machine with the repository; the first two keep running in the background.

```bash
python3 tools/mock_printer/mock_printer.py --host 127.0.0.1 --port 18095 --print-seconds 3 --cool-seconds 5 &
bazel run //services/prusalink:prusalink_server -- --printer-url http://127.0.0.1:18095 --username maker --password mock-only --http-port 18096 --grpc-port 18097 --storage-dir /tmp/omts-bedcheck --unload-bed-z-mm 200 --enable-job-commands &
printf 'G90\nG1 Z0.2 F600\nG1 X10 E1\nG1 Z31.5\n' | curl -s --digest -u maker:mock-only -X PUT -H 'Print-After-Upload: ?1' --data-binary @- http://127.0.0.1:18095/api/v1/files/usb/part.gcode -w '%{http_code}\n'
sleep 5; curl -s localhost:18096/v1/status; echo
curl -s -X POST localhost:18096/v1/bed/lower; echo
curl -s -X POST localhost:18096/v1/bed/lower; echo
kill %1 %2
```

Expected: `201`; then `FINISHED`, `job_id` 1 with `job_id_remembered`,
`axis_z_mm` 167.9 (the park), `bed_at_unload_height` false; the first
`bed/lower` gives `"moved": true`, `axis_z_mm` 250 (200, then the park) and
`move_job_id` 2; the second gives `"moved": false` (no job sent). The status
then still names job 1, and once cool says `ready_for_unload` true.

**B. The real printer, by hand (curl only, the PC next to the printer).**
This sends what `LowerBed` sends; nothing in this repository is needed. Bed
empty, nobody's hands inside. `PR` is the printer's address and `P` the
password (`read -rsp 'PrusaLink password: ' P; echo`); replace `maker` with
the PrusaLink user.

1. The state: `curl -s --digest -u maker:"$P" "http://$PR/api/v1/status"; echo`.
   If it says `FINISHED` (the last print's screen still open), go to step 3.
2. Otherwise make it `FINISHED` with a short job. It homes, which is safe only
   with an empty bed (homing drives the bed up to the nozzle):
   `printf '; OMTS check: home, bed to Z 20\nM862.6 P"Input shaper"\nG28\nG90\nG1 Z20 F600\nM400\n' | curl -s --digest -u maker:"$P" -X PUT -H 'Print-After-Upload: ?1' -H 'Overwrite: ?1' --data-binary @- "http://$PR/api/v1/files/usb/omts_check_home.gcode" -w '%{http_code}\n'`.
   Expect `201`, then (step 4's loop) `PRINTING` and `FINISHED` with
   `axis_z` about 168 (20, then the firmware's park).
3. The move job, as the service sends it (to Z 200):
   `printf '; OMTS bed move\nM862.6 P"Input shaper"\nG90\nG1 Z200 F600\nM400\n' | curl -s --digest -u maker:"$P" -X PUT -H 'Print-After-Upload: ?1' -H 'Overwrite: ?1' --data-binary @- "http://$PR/api/v1/files/usb/omts_lower_bed.gcode" -w '%{http_code}\n'`.
   Expect `201`. A `409` means the printer is not in a state that takes a
   job (printing, a dialog or a menu open).
4. Watch it (40 s, also saved):
   `mkdir -p ~/prusalink_capture; for i in $(seq 40); do curl -s --digest -u maker:"$P" "http://$PR/api/v1/status" | grep -o '"state":"[A-Z]*"\|"axis_z":[0-9.]*' | tr '\n' ' '; echo; sleep 1; done | tee -a ~/prusalink_capture/bedmove.txt`.
   Expect `PRINTING`, then `FINISHED` with `axis_z` going up to 200 and then
   to about 250 (the park). `ATTENTION` means the screen shows a dialog:
   note what it says, then cancel it there.
5. Not again: a second step 3 now would move the bed back up to 200 (an
   absolute `G1`); the service would not send it (`moved: false`).

What this shows, and the service cannot: that the move job starts without a
dialog, how long it takes, and how far the park goes. To check the service
itself against the printer, run step A's `prusalink_server` line with
`--printer-url http://<printer>` and `--username`/`--password-env`, from a
machine that reaches the printer (`--enable-job-commands` stays: the HTTP
route starts a job), with the printer `FINISHED` and its bed
above the height (step 2), then `curl -s -X POST localhost:18096/v1/bed/lower`.

## Test and run

```bash
bazel test --test_output=errors //tests/unit:test_prusalink \
  //tests/unit:test_jobwatch //tests/unit:test_discovery \
  //tests/unit:test_mock_printer //tests/unit:test_printer_skills \
  //tests/unit:test_job_model_skills //tests/unit:test_gcode_to_stl
```

The step-by-step run (mock printer, service, skills, what to watch) is in
[`tools/printer/README.md`](../../tools/printer/README.md); the mock itself in
[`tools/mock_printer/README.md`](../../tools/mock_printer/README.md).

Seen on a real Core One (2026-12-22): the Digest realm `Printer API`, and in
`FINISHED` a status without `job` (plus `axis_z`, `target_bed`, `storage` and
more) and a 204 from `/api/v1/job`. Read from the firmware source, not tried:
the upload's 201, a new job accepted in `FINISHED`, and the dialogs that can
stop it. Not verified: `file.refs.download` while printing, and `LowerBed` on
the printer. Not covered:
several objects or several bodies in one job (one merged model), and
PrusaSlicer 3.x output. See `research/PRINTER_SERVICE_HANDOFF.md` §4.
