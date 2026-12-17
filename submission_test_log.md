# JSAE submission test log

Record of platform uploads and outcomes. Tar files are gitignored
(`*.tar.gz`) and live locally; commit hash + sha256 identify them.

| Date | Commit | Tar (sha256) | Contents | JSAE result |
|---|---|---|---|---|
| 2026-10-10 | pre-`288978c` working tree (Dom V2) | uploaded tar **not preserved locally** (submitted 13:58, ID `1505441c-f698-490d-816c-78f7d631102c`, Practice unrated) | Dom V2 config (v26/a_max1.8) + slow ref_vel caps 12–17 km/h + stuck recovery + telemetry code | **Success (run completed)** — Gate PASS 0/6, all `collision: ego contacted a non-ground object (wall/obstacle)`. `autoware.log` analysed 2026-12-16: run `20261010-140906` (~11 min after submit = build), `sim_mode=safety-gate`, single MPC START for all 6 scenarios (~20 s each, simulator resets between), **no MPC errors**, avoidance OFF, `stuck_recovery_controller` firing repeatedly at ~0 velocity — consistent with driving into the judged obstacle and recovery reverse/boost cycles. **Correction 2026-12-17:** `submission_gate_safe.tar.gz` (built 15:04 from the reverted tree, gate-safe v20) is *not* the Oct 10 upload — its Dec 16 re-upload failure proves nothing about platform regression. Closest preserved bisect candidate: `submission_dom_ay10_instrumented.tar.gz` (Dom V2 + telemetry, no `stuck_recovery_controller` package, fast ref_vel). **Root cause found 2026-12-17:** the gate_safe tar's `reference.launch.xml` launches `stuck_recovery_controller_node` but the tar contains no `stuck_recovery_controller` package → launch failure. |
| 2026-10-16 | `9b993b6` | `submission_topic_follow_v2.tar.gz` (local) | Topic-follow (`update_by_topic=true`, circular=false shared flag), non-fatal 30 s trajectory wait | **Failed to run** — no gate verdict. Reproduced headless: loop-100 path swap crash `TypeError` at `MPC.py:152` |
| 2026-12-16 | `92a4951` | `submission_practice_dom.tar.gz` (superseded, deleted) | Crash fixes + Dom-fast solo practice default | Not uploaded by user (superseded same day by 6-challenge focus) |
| 2026-12-16 | `62df624` | `submission_gate6.tar.gz` (superseded) | Gate default + obstacle avoidance on (map+V2X) | **Failed** (user report, no log shared). Reproduced headless: stall at topic-path end (wp541/568, 16.6 m remaining) |
| 2026-12-16 | `f8835c9` | `submission_gate6.tar.gz` (superseded) | + remaining-length topic acceptance, no startup wait, `except Exception` guards | Not uploaded by user (superseded same day) |
| 2026-12-16 | `ac2a308` | `submission_gate6.tar.gz` (superseded) | + `/aichallenge/objects` subscription into avoidance | Not uploaded by user (superseded same day) |
| 2026-12-16 | `11d6a4c` | `submission_gate6.tar.gz` (superseded) | + upstream loop raceline, gate `R[1]=1e8` | Not uploaded by user (superseded same day) |
| 2026-12-16 | `c487d32` | `submission_gate6.tar.gz` (superseded) | + blocking-obstacle stop, narrow-corridor cap, reversed loop | Not uploaded by user (superseded same day) |
| 2026-12-16 | `2264a1c` | `submission_gate6.tar.gz` = `submission_gate6_2264a1c.tar.gz`, sha256 `78179acb6d258c2ac2b10dbee2b474dcb17e7d1a31cb66845885f7e91d1a4e5a`, 2.9 MB | Gate default; avoidance (map+V2X+`/aichallenge/objects`); judging-zone stop via `/aichallenge/pitstop/area` (stop inside zone when obstacle beyond, pass through otherwise); narrow cap; reverse loop | Superseded same day by `8597e2b`+direction fix (below) before upload |
| 2026-12-16 | `d3e13bf` | `submission_gate6.tar.gz` = `submission_gate6_d3e13bf.tar.gz`, sha256 `0d2db6f3dcaab5cf6b27a02f3e8910278d5198edb266f519f20615e1a7f8475f`, 2.9 MB | + continuous direction re-check every 100 loops (scenario teleports mid-session: Reverse spawn must switch anytime, topic dropped when heading flips) + `stuck_recovery_controller` only in `practice_mode` (gate mode: its reverse/boost can ram the judged obstacle) | **FAILED** — Submission ID `45d59d4d-67f8-445e-845b-3e5fe9797d67`, submitted 2026-12-16 17:28, Evaluation Mode **Practice (unrated)**, Gate Result `—`, State `Failed`, and no Result Summary/Rosbag/Autoware Log attached (vs Oct 10 safety-gate run). No build log available from here (board is auth-gated SPA; page notes ID usable with the submission download API). Local checks pass (all-Python compile, all-XML parse, tar structure/exec bits identical pattern to Oct 10 tar that ran; only build-relevant diff vs Oct 10 tar is a benign `simple_trajectory_generator.cpp` change, also present in Oct 16 tar). Open: build-stage vs run-stage failure, and whether Practice mode was selected in the upload dialog vs safety-gate/ranked mode used Oct 10. |

## Verification done locally for `2264a1c` (no AWSIM on this machine)

- Headless core-MPC sims: Oct 16 swap crash + seam crash reproduced pre-fix, fixed post-fix; avoidance overtake (2.0 m closest centre distance); blocking-obstacle stop (0 km/h held, 10 m clear); reversed loop tracked (max |e_y| 1.16 m); zone stop halts at zone edge (lon −5.06 vs −5 boundary on curved synthetic zone).
- Unit tests (from extracted tar): object-array parser, blocking vs overtake vs narrow geometry, zone entry, config invariants, launch defaults — PASS.
- Tar structure: single top-level `aichallenge_submit/`, no `__pycache__`, 2.9 MB (< 20 MB limit), Python compiles, launch XML parses.

| 2026-12-16/17 | `d3e13bf` | `aichallenge_submit.tar.gz` (exact official filename, identical bytes to row above) | Same tar as row above, uploaded under the official filename | **FAILED** — Submission ID `e8c294b1-cba1-4319-bba1-331ba8cc5d09`, submitted 2026-12-17 03:53:11, Practice (unrated), Gate `—`, no GATE marks shown, no logs attached. Filename eliminated as a variable. (Mode hypothesis retracted 2026-12-17: Oct 10 Success was also Practice (unrated), ID `1505441c…`, submitted 13:58:19, run output 14:09:06.) **Root cause found 2026-12-17:** `mpc.launch.xml` remapped MPC output to `/control/command/nominal_control_cmd`, whose only relay (`stuck_recovery_controller`) is off in gate mode since `d3e13bf` — no control reached the simulator. Fixed by conditional remap (gate: direct `control_cmd`; practice: nominal relay). |

| 2026-12-17 | `f9b754a` | `aichallenge_submit.tar.gz` (sha256 `43dd0422…`) | Conditional remap fix only | **FAILED** (user report, ID not shared; no verdict/logs). Root-cause hypothesis: custom eval/let constructs added to the evaluator launch chain since Oct 10 (`mpc.launch.xml` config/ref_vel lets + avoidance eval param + `trajectory_wait_timeout` param, `reference.launch.xml` trajectory let + stuck-node `if=`) break `ros2 launch` in the platform runtime (artifacts only attach on Success, so no log to confirm). Fix: evaluator chain restored to Oct 10-proven Dom V2 forms (top/reference/mpc launch), only deviations = avoidance default true + lateral offset −0.35 (Oct 10 log value); practice selection moved to standalone launch only. New tar sha256 `63af1d69…` pending upload. |

## Judging rule (user-confirmed, 2026-12-17)

For these gate tests, **any contact before reaching the judging area
fails the test** — hitting a wall en route, or hitting another kart,
is a fail regardless of later behaviour. Zero-contact en route is the
priority over speed. Current gate-mode protections: map-corridor MPC
constraints with 1.63 m safety margin (`width/√2`, width 2.30) and
corridor-centre target, `R[1]=1e8` anti-weave damping, narrow-corridor
speed caps, dynamic obstacles from `/aichallenge/objects` + V2X
(kart/overtake), blocking-obstacle stop, stuck recovery **off** in gate
mode (its reverse/boost cycles caused repeated contact in the Oct 10
log). Platform itself is fine (organizers' sample completed 2026-12-17,
PASS 1/6); Dec failures traced to tar defects (see rows above), fixed
tar pending upload.

## Final board semantics (platform help text, 2026-12-17)

- Two slots per team: one practice run for the **simulated final**, one
  to run on the **actual vehicle**. One build per slot — a new submission
  replaces the previous build in that slot.
- `GATE` column: for Practice runs, safety-gate result as passed/total
  (`CLEAR` in green when every test passed), one mark per test
  (green = passed; hover a mark for the fail reason). `—` means the run
  recorded no verdict (died before any test verdict).
- `LAPS` / `BEST LAP`: recorded laps / best lap parsed from the result.
- The Dec 16–17 failures occupy the sim-final practice slot (last upload
  wins); a successful upload is required to replace the failed build
  there. The actual-vehicle slot needs its own build later (vehicle mode:
  `simulation:=false`, speed limits/fouls differ — do not reuse the gate
  tar blindly there).

| 2026-12-17 | organizers' sample (Jul 23 tar) | `aichallenge_submitsample.tar.gz` | Upstream reference Python MPC, avoidance off, no stuck recovery, no remap | **Success (run completed)** — ID `2d176bb1-2018-4914-a83f-220e799d1eb5`, submitted 06:13:26, Practice (unrated), Gate **PASS 1 / ALL 6**: only `Overtake stuck vehicle` passed; Stop/Narrow/Curve/All-round/Reverse all `collision: ego contacted a non-ground object`. New `autoware.log` + rosbag downloaded locally. Proves platform builds/runs today; baseline to beat. |

## Next upload (pending)

Upload sample-based hybrid `aichallenge_submit.tar.gz`
(sha256 `0767aed9…`, built by `build_sample_based_submission.sh`:
organizers' sample tar verbatim + our `multi_purpose_mpc_ros` ported in
+ `use_obstacle_avoidance` default true in sample `mpc.launch.xml`).
Record: new Submission ID, duration, Gate marks, and download the new
`autoware.log` (grep `mpc_controller`: START, zone/stop/direction logs).
Note: an intermediate tar (`63af1d69…`, restored Dom V2 launches) was
built but **not uploaded** — superseded by this sample-based hybrid per
user direction ("refer to the first sample submit file because that
works").

## Next pieces of evidence needed (superseded)

Upload `submission_dom_ay10_instrumented.tar.gz` **unchanged** (closest
preserved tar to the Oct 10 success: Dom V2 + telemetry; differs from
today's tar mainly by lacking `stuck_recovery_controller`, kashiwanoha
assets, and the 2026-12-16 launch/config changes). Record: new
Submission ID + duration submit→Failed/Success (Oct 10: ~11 min
submit→run start).
- ay10 **succeeds** now → platform fine; gate6 delta breaks build/launch.
  Bisect delta pieces locally.
- ay10 **fails** now → platform-side change since Oct 10; escalate via
  organizers' Slack with IDs `1505441c…` (Oct 10 Success) vs `45d59d4d…`
  / `e8c294b1…` (Dec failures, no logs, no GATE marks).

## How to update this log

After a platform run, append/paste: `State` (Failed/Success), Gate Result
(PASS n/6 + per-test fail reasons), and the `mpc_controller` tail of
`autoware.log` (downloadable from the submission details page).
