---
layout: default
title: Arc Jobs
parent: Advanced
nav_order: 9.6
---

# Arc Jobs
{: .no_toc }

Hand work to a Catalyst Arc's background job service, and carry on without it when it is not there.
{: .fs-6 .fw-300 }

> **Added 2026-12-28 for the Catalyst Arc (CatalystLinux 1.8.0).** Catalyst Horizon (2.5.0), not released.
> Desktop-tested only, against a fake Arc; not yet run on a robot.

## Table of contents
{: .no_toc .text-delta }

1. TOC
{:toc}

---

## What it is

A Catalyst Arc is a coprocessor board on the robot network. Besides its pose for
[Catalyst Ghost]({% link advanced/ghost.md %}) (Arc assist), it runs a job service: the robot asks for a piece
of work over NetworkTables, the Arc does it on its own cores, and the answer comes back a few milliseconds
later. `frc.lib.catalyst.arc.ArcJobs` is the robot's side.

```java
ArcJobs arc = ArcJobs.connect();               // default NetworkTables instance, /Catalyst/Arc/Jobs

arc.planPath(here, goal, obstacles, new ArcJobs.PathLimits(3.0, 4.0, 0.45))
   .thenAccept(path -> this.path = path)        // on the robot thread, in poll()
   .exceptionally(e -> { this.path = localPlan(here, goal); return null; });
```

**The Arc is never needed.** A call made while the Arc is not there fails at once and sends nothing. A call
that is sent always ends: with the answer, the Arc's error, or a timeout (0.5 s; 0.3 s for `path.plan`). So
robot code asks, carries on, and uses the answer if one comes in time.

## Calls

| Method | Job | Completes with |
|---|---|---|
| `planPath(from, to, obstacles, limits)` | `path.plan` | `List<Pose2d>`, start to goal (0.3 s timeout) |
| `canHealth()` | `can.health` | `CanHealth`: `devices` (`CanDevice`: id, type, manufacturer, number, fps, last seen, flags), `busLoad`, `mode` |
| `startLog(name)` / `stopLog()` / `listLogs()` | `log.start` / `log.stop` / `log.list` | the result object |
| `sysStatus()` | `sys.status` | the result object |
| `echo(payload, workMs)` | `echo` | the result object, with `payload` back |
| `call(job, args)` / `call(job, args, timeout)` | any | the result object (`Map<String, Object>`) |

`ghost.smooth` and any job a later Arc adds are reached through `call`. Every future that fails, fails with an
`ArcJobException` whose `reason()` is one of:

- `UNAVAILABLE`: the Arc's beat is not fresh, or it does not list the job. Nothing was sent.
- `INVALID`: a pose, obstacle or limit was not a number. Nothing was sent.
- `TIMEOUT`: no answer in time. An answer that arrives later is counted as `Late` and ignored.
- `FAILED`: the Arc answered `"ok": false`; the message carries its error text.
- `MALFORMED`: the answer could not be read as the job's result. An answer too broken to name its call is
  counted, and that call times out.
- `EVICTED`: more than 32 calls were waiting, and this was the oldest.
- `CLOSED`: `close()` was called while it waited.

`available()` is true while the Arc's `Status` beat has changed within the last 0.5 s, and `available(job)`
while it also lists the job. `mode()` is `WAITING` (never seen), `ONLINE` or `LOST`; `status()` gives the Arc's
queue, workers and CPU temperature.

## Threading: poll, never join

Nothing here blocks, and nothing runs on another thread.

- A request is published when the call is made.
- Answers are read, timeouts checked and futures completed in `poll()`, on the thread that calls it. A
  `thenAccept` therefore runs on the robot thread, between commands, and may touch robot state.
- `CatalystOpMode` calls `ArcJobs.pollAll()` at the start of every loop, enabled and disabled, before the
  scheduler, so a command sees an answer in the loop it is read. A robot that does not use `CatalystOpMode`
  calls `arc.poll()` (or `ArcJobs.pollAll()`) once a loop itself. Calling it twice is harmless.
- **Never `join()` or `get()` one of these futures on the robot thread.** Its answer is completed by the next
  `poll()` on that same thread, so the robot would wait forever. Use `thenAccept`, or check `isDone()`.
- A timeout is noticed at the first poll after it passes: late by at most one loop.

The methods are synchronized, so a call from another thread is safe; its future is still completed in `poll()`.

## The contract

Under `/Catalyst/Arc/Jobs` (another base: `ArcJobs.connect(nt, base)`):

| Topic | Direction | Type | Value |
|---|---|---|---|
| `Request` | robot → Arc | `string` | `{"id": n, "job": "name", "args": {...}}` |
| `Response` | Arc → robot | `string` | `{"id": n, "ok": true, "result": {...}, "ms": t}` or `{"id": n, "ok": false, "error": "text", "ms": t}` |
| `Status` | Arc → robot | `double[]` | `[beat, queued, running, workers, cpu_temp_c]`, every 100 ms |
| `Jobs` | Arc → robot | `string[]` | the job names it serves |

`Request` is published with `SEND_ALL` and `KEEP_DUPLICATES`, so requests made back to back in one loop all
arrive; `Response` is subscribed with `SEND_ALL` and a queue of 128, so none is dropped between polls. Answers
are matched by id, in any order. Ids are unique for the program run. Units are SI, poses
`{"x": m, "y": m, "theta": rad}` in the Blue Alliance frame. `path.plan` takes `from`, `to`,
`obstacles` (`[{"x", "y", "r"}]`), `max_v`, `max_a` and `robot_radius`, and returns `poses` and `duration`.

JSON is read and written with Catalyst's own `MiniJson`, so no dependency is added.

## Telemetry

Under `/CatalystArc/Jobs/`: `Mode`, `Pending`, `Sent`, `Completed`, `Failed`, `Timeouts`, `Malformed`, `Late`,
`LatencyMs` (the last round trip as the robot saw it, which includes up to a loop of waiting for the poll),
`ArcMs` (the last job's time on the Arc) and `ArcStatus` (`[queued, running, workers, cpu_temp_c]`). Losing the
Arc is a Driver Station warning, `[ArcJobs] Arc lost`, once each time it goes.

## Ghost REPLAN does not use it (yet)

Catalyst Ghost's `GhostRecovery.REPLAN` still plans its short route back on the robot (`GhostRejoin`). That route
is decided in the loop the robot is hit, as a timed curve that starts as the robot moves, keeps to the robot's
limits, stays within 0.15 m of the recorded route and is never quicker than it. A list of poses from the Arc
0.3 s later fits none of that without a second follower, so asking the Arc first is not offered.

## Tests

`ArcJobsTest` runs the client against a fake Arc on loopback NetworkTables (the robot a server, the fake Arc a
client, as on a robot): a round trip, `path.plan` and `can.health` typed, an Arc error, timeouts and a late
answer, five back-to-back requests answered last first, an Arc absent then present then lost, a job it does not
list, malformed answers, a pose that is not a number, the pending cap, `close()`, and a callback that makes the
next call.
