# JSAE submission test log

Record of platform uploads and outcomes. Tar files are gitignored
(`*.tar.gz`) and live locally; commit hash + sha256 identify them.

| Date | Commit | Tar (sha256) | Contents | JSAE result |
|---|---|---|---|---|
| 2026-10-10 | `288978c` | `submission_gate_safe.tar.gz` (local) | Gate-safe CSV profile (v20/ay6.5), `update_by_topic=false`, circular loop, avoidance off | **Ran** — SafetyGate 0/6 PASS, all `collision: ego contacted a non-ground object (wall/obstacle)` (test1–test6). Downloaded `autoware.log` analysed 2026-12-16: run `20261010-140906`, `sim_mode=safety-gate`, single MPC START for all 6 scenarios (~20 s each, simulator resets between), **no MPC errors**, but config in that run was pre-revert TOKYO DRIFT DOM V2 (v26, a_max 1.8) with slow ref_vel caps 12–17 km/h, avoidance OFF, and `stuck_recovery_controller` firing repeatedly at ~0 velocity — consistent with driving into the judged obstacle and recovery reverse/boost cycles. No collision lines from MPC (`pitstop/condition` diff never logged). **Re-uploaded unchanged 2026-12-16 → also Failed (no logs)** — same tar that ran Oct 10 now fails, pointing at platform/mode/filename rather than submission code. |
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

| 2026-12-16/17 | `d3e13bf` | `aichallenge_submit.tar.gz` (exact official filename, identical bytes to row above) | Same tar as row above, uploaded under the official filename | **FAILED** (user report 2026-12-17, no details shared yet: mode chosen / duration / error text pending). Filename eliminated as a variable; remaining suspects: evaluation-mode selection (Oct 10 success was `sim_mode=safety-gate`; Dec 16 failure was Practice/unrated), submission rate limits on the day (30 min apart, 10/day), or a platform-side build-environment change since Oct 10. |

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

## Next pieces of evidence needed

- Hover each GATE mark on the latest Final-board row and paste the
  per-test reasons (if marks exist despite the `—` overall result).
- New Submission ID + time from submit to Failed for the
  `aichallenge_submit.tar.gz` attempt.
- If failures persist, escalate to organizers via Slack (per submission
  guide) with the Submission IDs — same tar ran Oct 10, so this is
  platform-side until proven otherwise.

## How to update this log

After a platform run, append/paste: `State` (Failed/Success), Gate Result
(PASS n/6 + per-test fail reasons), and the `mpc_controller` tail of
`autoware.log` (downloadable from the submission details page).
