---
layout: default
title: Qualifying Horizon (2.5.0) on a robot
parent: Testing
nav_order: 2
---

# Qualifying Horizon (2.5.0) on a robot
{: .no_toc }

What has to be seen on a real Systemcore robot before 2.5.0 is released. Everything 2.5.0 adds passes its
desktop tests; none of it has run on a robot.
{: .fs-6 .fw-300 }

1. TOC
{:toc}

---

## How to use this page

Work down it on a practice robot built from `main`, with catalyst-agent 2.1.0 installed
(`cd agent && ./build.sh`). Each check says what to do, what passing looks like, and where to read the answer.
Write the result beside each one, with the date and the robot. A check that fails is a bug against 2.5.0, not
a footnote: the release waits for it.

Start every session with the alarm on, so a fault cannot go unnoticed:

```java
CatalystFaults.alarmOnFault(true);   // or -Dcatalyst.alarmOnFault=true
```

and end it with `python tools/catalyst-run-report.py <copy of /home/systemcore/catalyst/runs> --all`, which
exits 1 if any run had a bug.

## 1. Catalyst Core: the loop kernel

| Check | Passes when | Read it at |
|---|---|---|
| Ten minutes of teleop driving, every mechanism moved | Average loop under 20 ms, overruns past 30 ms counted and few | `CatalystCore.loopStats()`; the run report's `loop` |
| Same, with `CatalystCore.setEnabled(false)` | Nothing behaves differently; loop time no lower than with it on | the same two places |
| Zero an encoder mid-loop, then read the position | The read after zeroing is the new value, not the loop's snapshot | your own log line |

The changelog's figure of roughly 20 refreshes per motor per loop before the kernel is from reading the code.
Record the two loop times above: that is the first measurement of what it saves.

## 2. Fault isolation

| Check | Passes when | Read it at |
|---|---|---|
| A test command that throws on its third loop, inside a sequence | Only its sequence is cancelled; the drivetrain keeps driving that loop; the alarm is raised | Driver Station, `Catalyst/Core/Faults/Alarm`, `CatalystFaults.bugs()` |
| A mechanism whose `periodic()` throws every loop | Reported once with a stack trace, then every 5 s with a count; no loop overruns from the reporting | Driver Station; loop stats |
| `CatalystFaults.report("Shooter", "distance was NaN", "used the last good shot")` | Appears in the run report's `bugs` with the fallback | run report |
| A failed `assert` in a test | Still fails the test (not isolated) | `./gradlew test` |

## 3. Run reports

| Check | Passes when | Read it at |
|---|---|---|
| Enable, disable, power the robot off at the breaker | A complete JSON file for the run in `/home/systemcore/catalyst/runs/`, not half of one | the file |
| 31 runs | The newest 30 are kept | the folder |
| A run with a thrown command | `summary.verdict` is `bugs`, and the bug's first stack frame in the team's code is named | `tools/catalyst-run-report.py` |

The path and the write timing have only been tested on a desktop.

## 4. catalyst-agent 2.1.0

| Check | Passes when | Read it at |
|---|---|---|
| `curl http://10.TE.AM.2:9010/api/health` | `version` is `2.1.0` and `routes` lists `/api/logs` and `/api/runs` | the reply |
| `curl .../api/logs` after a match with `DataLogManager` running | Every `.wpilog` the robot wrote is listed with its size | compare with `ls` over SSH |
| `curl -r 1000- .../api/logs/<name> -o part` | `206`, and `part` is the log from byte 1000 | `cmp` against the whole file |
| `curl .../api/runs/latest` | The newest run report, whole | the reply |
| The agent's CPU while a log is pulled during a disabled period | No loop overruns in the robot program | loop stats |

**The log folder is the one WPILib documents (`/home/systemcore/logs`, or `/U/logs` on a USB stick), not one
seen on a Systemcore.** If `/api/logs` is empty while logs exist, find where they are and set
`CATALYST_LOG_DIRS`, then fix the default in `catalyst_agent.py`.

## 5. Reach: collision-free motion

Do these with the mechanisms' current limits low and the motion profile at a quarter speed first.

| Check | Passes when | Read it at |
|---|---|---|
| `ReachCommands.moveTo` past the obstacle the model describes, both directions | No contact, at quarter speed and then full | eyes, and the closest approach if you log it |
| The same with the elevator much slower than the arm, then the other way round | No contact either way | eyes |
| Knock the arm off its path by hand mid-move | It replans from where the arm is; it does not swing back through the obstacle | `group.plans()` goes up |
| A goal inside the obstacle | Refused: nothing moves, the reason shows as the state machine's `Blocker` | the state machine's telemetry |
| `ReachGroup` inside your `Superstructure` replacing the hand-written `edge(...).stage(...)` | Every transition the old stages covered is still collision-free | eyes |

## 6. Possession

| Check | Passes when | Read it at |
|---|---|---|
| Intake 20 pieces with the beam break | 20 acquisitions, no chattering between EMPTY and HELD | `Possession/<name>/Acquisitions`, `State` |
| Pull a held piece out by hand with no release commanded | `LOST`, `Drops` goes up, the reason names the sensor | `Possession/<name>/` |
| Sensorless (current dip) pickup on the roller, 20 pieces | Confirms every pickup; the start-up current spike is never counted as one | the same |
| Unplug the beam break with a piece held | `Degraded` true, the state held, not dropped | the same |
| A handoff between two mechanisms, 20 times | `HandoffCore` ends `DONE` each time; a jam forced by hand ends `JAMMED`, not `DONE` | your log of its outcome |

Set the thresholds from these runs, not from the defaults.

## 7. Scoring

On a practice field with one scoring structure mapped in a `ScoringMap`.

| Check | Passes when | Read it at |
|---|---|---|
| `PlacementCommands.score` from 2 m off, ten times | `SCORED` each time; the robot lines up at the standoff before driving in | `scorer.outcome()`, `scorer.last().reason()` |
| Change the preferred face during the release | The robot stays on the target it is releasing on | eyes |
| Hold the piece in by hand during the release | `JAMMED`, and the target is not marked filled | outcome; `TargetOccupancy` |
| Cancel the command mid-release | The roller stops | eyes |
| Red alliance, the same map flipped with `forAlliance(true)` | Same ids, scored from the red side | outcome |

Tune `PlacementGate.Config` and `ApproachPlanner.Limits` here; the defaults (5 cm along, 2 cm lateral, 0.45 m
standoff in the examples) are a starting point.

## 8. Reflexes

| Check | Passes when | Read it at |
|---|---|---|
| A `HotDrive`-style reflex with a low threshold, driven until it engages | Engages after `after` seconds, not on one sample; the response takes effect; releases after `clearsAfter` | `React/<name>/State`; the run report's notes |
| Two reflexes in one group, the higher one forced on while the lower is engaged | The lower is released and the higher engaged in the same loop; the lower comes back when the higher clears | `React/Engaged`; the actuator |
| A lost-piece reflex with `atMost(1.0)`, piece pulled out by hand | The intake runs for a second, then stops and the reflex reports it gave up | `reflexes.events()`; eyes |
| Disable mid-engagement with `releaseAll` in `disabledInit` | Nothing stays derated or running | the actuator |

## 9. Telemetry and the handheld

| Check | Passes when | Read it at |
|---|---|---|
| `python tools/check-handheld-contract.py` | Every listed key still published | exit 0 |
| A Catalyst Linux handheld on the robot's Ethernet after a match | Logs pull, resume after the cable is pulled mid-copy, and a lost piece shows on its Health page | the handheld |
| The state machine at rest | No measurable loop cost from telemetry (it was 139 bytes a tick on the desktop) | loop stats |

## 10. The robot bundle

`gradle/catalyst-bundle.gradle` has built and published a bundle only from `example/` with the library's own
build. The path through GradleRIO's `jar` and `systemcoreRelease` configuration has never run, because
GradleRIO 2027 ships only in the WPILib installer.

| Check | Passes when |
|---|---|
| A robot project from the WPILib 2027 installer applies the plugin and runs `catalystBundle` | `build/catalyst-bundle/bundle.json` lists every file with its SHA-256 |
| The bundle deployed and run | The robot program starts and behaves as the GradleRIO deploy of the same commit does |

## 11. Catalyst Ghost

Original idea: Louis Sheng, FRC team 5805. [Catalyst Ghost]({% link advanced/ghost.md %}) has only run against a
simulated drivetrain. Make every recording in the simulation, deploy it, and run it on the practice field with
vision on unless a row says otherwise. Run each rehearsal first in the simulation and read `lastResult()` there.
Read the answer at `/Catalyst/CatalystGhost/` (`Finished`, `State`, `WaitingFor`, `Status`, `ErrorMeters`) and
`ghost.lastResult()`.

| Check | Passes when | Read it at |
|---|---|---|
| A straight drive of 3 m, ten times | Ends within 0.05 m and 3 degrees of the recorded end, `Finished` true each time | `lastResult().finalError()`; a tape measure |
| A full drive with its actions (intake, spin up, shoot) | Every action starts where the driver did it, within about 0.2 m; `ran()` lists them all in order; `Finished` true | `lastResult()`; eyes |
| Shoved sideways mid-run, then released | The robot returns to the route and still does every action; `State` shows `WAITING_FOR_ROBOT` while it is held back; `Finished` true | `State`; `lastResult().worstError()` |
| Held still for over 1.5 s while 0.5 m off the route | The run ends `STUCK` and reports where; the drive is stopped | `State`; `lastResult().problems()` |
| With `.recovery(GhostRecovery.REPLAN)` (added 2026-12-27), pushed about 0.8 m forward along the route mid-run, on open carpet | The robot does not drive back: `State` shows `REJOINING`, it rejoins further along within 0.15 m of its own distance from the route, every action still happens where the driver did it, `Finished` true, and the run is shorter than the same push with `RETURN` | `State`; `Rejoin` on the field view; `lastResult().replans()` and `seconds()` |
| With `REPLAN`, pushed forward to just short of where an action starts | It goes back for the action rather than skip it: `Replans` stays 0 and the action happens in place | `Replans`; eyes |
| Over the bump, without vision | Note where it ends: wheel slip makes the pose wrong, and this is the number that decides whether the drive is usable without vision | tape measure against the recorded end |
| Over the bump, with vision | Ends nearer the recorded end than without it; the shot is lined up with `facing` or `liningUpWith` | tape measure; `lastResult().finalError()` |
| Shooter held below speed | The shot is not fired and the robot waits where it was recorded; after the patience (2 s unless set) the shot is skipped, not forced, and the run is not finished | `WaitingFor`; `lastResult().problems()` |
| No game piece in the robot | The shot with `onlyIf("has a piece", ...)` is skipped and the rest of the route is driven; the run is not finished | `lastResult().problems()` |
| Placed 1 m from where the drive began | The robot does not move; the result says how far it was from the start | `lastResult().problems()` |
| Placed 0.3 m and 10 degrees off, inside the default tolerance | It runs and the correction brings it onto the route | `ErrorMeters`; `lastResult()` |
| The same drive on the Red Alliance, and `autoMirrored` on each | Red drives the flipped route from `startOf(name)`; mirrored drives left for right with the same actions | eyes; the field view |
| Cancel the autonomous mid-run | The drive stops at once and every action it started is cancelled | eyes |
| A drive recorded in the simulation, deployed, selected as `Ghost: <name>` | It is in the selector and `check(name)` reports nothing | the selector; the Driver Station messages |

Set `acceleration(...)` from what the robot holds on a tired battery, and the gains from these runs. The defaults
(6 m/s^2, and gains of 4 and 5) are a starting point.

## When every check has passed

Remove the "not released" and "not run on a robot" warnings from the 2.5.0 pages, replacing each with what was
measured; put the measured numbers in the CHANGELOG entries that now say "not run on a robot"; then cut the
release with `devtools release FrcCatalyst 2.5.0`. On the same commit, change the version chip in `docs/assets/banner.svg` and the tag in
`docs/_includes/hero3d.html` to 2.5.0 and drop their "in development" notes, so `docs/tools/versions.test.mjs`
passes.
