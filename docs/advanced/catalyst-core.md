---
layout: default
title: Catalyst Core
parent: Advanced
nav_order: 14
---

# Catalyst Core
{: .no_toc }

The loop kernel: the one place that knows which robot loop is running, and the two pieces built beside it.
{: .fs-6 .fw-300 }

## Table of contents
{: .no_toc .text-delta }

1. TOC
{:toc}

---

{: .warning }
> **This page describes Catalyst Horizon (2.5.0), which is not released.** The published vendordep still installs
> 2.0.1, and the `frc.lib.catalyst.core` package is not in it. It builds only from the `next/2.x-major`
> branch.
>
> **Nothing here has run on a robot.** The loop kernel is covered by desktop unit tests (`CatalystCoreTest`).
> The performance reasons below come from reading the code, not from measuring a robot, and each one says
> so.

## What Core is

Catalyst Core is a small package, `frc.lib.catalyst.core`, with three pieces:

| Piece | What it does | Page |
|---|---|---|
| `CatalystCore` | The loop kernel: knows which robot loop is running, so a device is read once per loop. | This page |
| `CatalystFaults` | Fault isolation: one part of the program throwing does not stop the rest. | [Fault Isolation]({% link advanced/fault-isolation.md %}) |
| `CatalystRunReport` | One JSON file per run: opmodes, loop timing, bugs. | [Run Reports]({% link advanced/run-reports.md %}) |

## The problem the kernel solves

Everything hardware-facing in the library used to refresh a device's signals every time it read one.
Reading the code, a motor's position, velocity, voltage, currents and temperature were each refreshed
separately by the mechanism, its telemetry and its health checks: roughly 20 refreshes per motor per loop,
each a map lookup and a native call. On a twelve-motor robot that is some 250 separate refreshes a loop, most
of them re-reading a number another part of the library had read a millisecond earlier, and two readers in
one loop could see two different positions.

That figure is an estimate from reading the code. It is not a measurement, and it has not been measured on a
robot.

## How it works

`CatalystCore` counts loops. Anything that reads a sensor asks `CatalystCore.currentLoop()` for the number of
the loop now running, and keeps the number it last refreshed on. If it differs, it refreshes; if not, it
answers from the snapshot it already has.

Two readers use it in 2.5.0:

- **`CatalystMotor`.** The first read of a motor in a loop refreshes its six signals in one call, and every
  later read in that loop answers from the same snapshot. Zeroing or setting an encoder discards the
  motor's snapshot, so the next read is fresh.
- **`SwerveSubsystem`.** Pose, heading, chassis velocity and the module arrays each used to call Phoenix's
  `getState()`, eight to twelve times a loop by the same code reading. Now there is one a loop. Resetting the
  pose discards the loop's copy.

### It cannot make a robot worse than not having it

The kernel only counts as running while something calls `CatalystCore.beginLoop()` every loop.
`CatalystOpMode` does, before it runs the scheduler, in both `periodic()` and `disabledPeriodic()`.

If nothing has called it within `CatalystCore.STALE_SECONDS` (0.05 s, two and a half 20 ms loops),
`currentLoop()` answers `CatalystCore.NOT_RUNNING` (-1) and every reader goes back to reading the device on
every read, exactly as before the kernel existed. That happens when:

- the robot program does not use `CatalystOpMode`;
- the loop has stalled;
- the code is running outside the robot loop altogether.

A loop that overruns past 50 ms drops back to live reads for its remainder. That is the safe direction: late
data is never served as this loop's data.

### Opting in with your own main loop

A robot program with its own main loop opts in with one line at the top of it:

```java
CatalystCore.beginLoop();
```

Call it once per loop, before anything reads a sensor.

### Switching it off

```java
CatalystCore.setEnabled(false);   // every read goes to the device, as before 2.5.0
```

This is the switch to throw if a robot ever behaves differently with the kernel running, and the first thing
to try before suspecting it. `CatalystCore.isEnabled()` reads it back; it is on by default.

## What it measures

The kernel measures the time from one loop's start to the next, and answers it through:

```java
CatalystCore.LoopStats stats = CatalystCore.loopStats();   // loops, averageMs, maxMs, overruns
CatalystCore.loopCount();   // loops begun since the program started, running or not
CatalystCore.isRunning();   // true while currentLoop() would answer a loop number
```

An **overrun** is a loop longer than `CatalystCore.OVERRUN_SECONDS` (0.03 s) from one start to the next. A
gap of half a second or more is treated as the program being paused or not looping, not as a slow loop, and
is not counted.

The kernel does not publish anything to NetworkTables itself. Its numbers reach you through the
[run report]({% link advanced/run-reports.md %}), whose `loop` object is `loopStats()`, and
[`CatalystFaults`]({% link advanced/fault-isolation.md %}) uses the loop number to say which loop a bug first
happened in (`firstLoop`).

## How `CatalystOpMode` uses it

Each enabled loop, `CatalystOpMode.periodic()` does, in order:

1. `CatalystCore.beginLoop()`, so the first read of each device from here on is fresh and the rest reuse it.
2. `CatalystFaults.remind()`, which repeats the fault alarm if one is raised.
3. The scheduler, run through `SchedulerGuard`.
4. The Systemcore status publish and the health monitor update.
5. Your `onPeriodic()`.

Each of steps 3 to 5 is guarded on its own, so a throw from one does not skip the others. The scheduler runs
first so that your `onPeriodic()` reads the state this loop produced rather than the previous loop's.
`disabledPeriodic()` does the same, ending with your `onDisabledPeriodic()`.

`onStart()` and `onEnd()` are guarded as well, and the run report is started when the first opmode starts and
written when an opmode ends. The detail of each is on the
[Fault Isolation]({% link advanced/fault-isolation.md %}) and [Run Reports]({% link advanced/run-reports.md %})
pages.

A robot that does not use `CatalystOpMode` gets none of this wiring for free: it calls
`CatalystCore.beginLoop()` itself, runs its scheduler with `SchedulerGuard.run(...)`, and starts the report
with `CatalystRunReport.start()`.

## Other per-loop changes in 2.5.0

These are not part of the kernel but came from the same reading of the publish path. None is measured on a
robot yet, and no telemetry key or published value changes.

- A health check's detail text is built only while its condition holds. It used to be built every loop for
  every check: about 45 `String.format` calls a loop on a twelve-motor robot describing motors with nothing
  wrong. As a result `HealthCheck.currentDetail()` on a check that is not firing now holds the last detail it
  had while its condition held.
- A mechanism's log keys (`<name>/<key>`) are built once instead of concatenated on every call.
- `CatalystLog.getSink()` is a volatile read instead of a lock taken a few hundred times a loop.
- `NetworkTablesSink` looks its entry up without allocating.
- The state machine does a tenth of the work when it has nothing to do. A tick while holding a state
  allocated 1,449 bytes on a five-state, two-binding machine and now allocates 139, as measured by
  `StateMachineLoopCostTest`, which fails if it climbs back past 500. The list of legal targets, which is for
  the dashboard only, is recomputed when the machine's state, phase, enabled flag, fault or confirmation
  changes and otherwise at 10 Hz, so a guard that flips reaches the dashboard within a tenth of a second.
  `request()` still evaluates its own target afresh, so no decision changes. A user guard or interlock is
  therefore called less often by telemetry than before.

## See also

- [Fault Isolation]({% link advanced/fault-isolation.md %})
- [Run Reports]({% link advanced/run-reports.md %})
- [Logging & AdvantageKit Bridge]({% link advanced/logging.md %}): where `/Catalyst/...` telemetry goes.
