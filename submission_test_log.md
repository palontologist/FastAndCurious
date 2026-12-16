# JSAE submission test log

Record of platform uploads and outcomes. Tar files are gitignored
(`*.tar.gz`) and live locally; commit hash + sha256 identify them.

| Date | Commit | Tar (sha256) | Contents | JSAE result |
|---|---|---|---|---|
| 2026-10-10 | `288978c` | `submission_gate_safe.tar.gz` (local) | Gate-safe CSV profile (v20/ay6.5), `update_by_topic=false`, circular loop, avoidance off | **Ran** — SafetyGate 0/6 PASS, all `collision: ego contacted a non-ground object (wall/obstacle)` (test1–test6) |
| 2026-10-16 | `9b993b6` | `submission_topic_follow_v2.tar.gz` (local) | Topic-follow (`update_by_topic=true`, circular=false shared flag), non-fatal 30 s trajectory wait | **Failed to run** — no gate verdict. Reproduced headless: loop-100 path swap crash `TypeError` at `MPC.py:152` |
| 2026-12-16 | `92a4951` | `submission_practice_dom.tar.gz` (superseded, deleted) | Crash fixes + Dom-fast solo practice default | Not uploaded by user (superseded same day by 6-challenge focus) |
| 2026-12-16 | `62df624` | `submission_gate6.tar.gz` (superseded) | Gate default + obstacle avoidance on (map+V2X) | **Failed** (user report, no log shared). Reproduced headless: stall at topic-path end (wp541/568, 16.6 m remaining) |
| 2026-12-16 | `f8835c9` | `submission_gate6.tar.gz` (superseded) | + remaining-length topic acceptance, no startup wait, `except Exception` guards | Not uploaded by user (superseded same day) |
| 2026-12-16 | `ac2a308` | `submission_gate6.tar.gz` (superseded) | + `/aichallenge/objects` subscription into avoidance | Not uploaded by user (superseded same day) |
| 2026-12-16 | `11d6a4c` | `submission_gate6.tar.gz` (superseded) | + upstream loop raceline, gate `R[1]=1e8` | Not uploaded by user (superseded same day) |
| 2026-12-16 | `c487d32` | `submission_gate6.tar.gz` (superseded) | + blocking-obstacle stop, narrow-corridor cap, reversed loop | Not uploaded by user (superseded same day) |
| 2026-12-16 | `2264a1c` | `submission_gate6.tar.gz` = `submission_gate6_2264a1c.tar.gz`, sha256 `78179acb6d258c2ac2b10dbee2b474dcb17e7d1a31cb66845885f7e91d1a4e5a`, 2.9 MB | Gate default; avoidance (map+V2X+`/aichallenge/objects`); judging-zone stop via `/aichallenge/pitstop/area` (stop inside zone when obstacle beyond, pass through otherwise); narrow cap; reverse loop | **PENDING — upload to JSAE and paste result + `autoware.log` tail here** |

## Verification done locally for `2264a1c` (no AWSIM on this machine)

- Headless core-MPC sims: Oct 16 swap crash + seam crash reproduced pre-fix, fixed post-fix; avoidance overtake (2.0 m closest centre distance); blocking-obstacle stop (0 km/h held, 10 m clear); reversed loop tracked (max |e_y| 1.16 m); zone stop halts at zone edge (lon −5.06 vs −5 boundary on curved synthetic zone).
- Unit tests (from extracted tar): object-array parser, blocking vs overtake vs narrow geometry, zone entry, config invariants, launch defaults — PASS.
- Tar structure: single top-level `aichallenge_submit/`, no `__pycache__`, 2.9 MB (< 20 MB limit), Python compiles, launch XML parses.

## How to update this log

After a platform run, append/paste: `State` (Failed/Success), Gate Result
(PASS n/6 + per-test fail reasons), and the `mpc_controller` tail of
`autoware.log` (downloadable from the submission details page).
