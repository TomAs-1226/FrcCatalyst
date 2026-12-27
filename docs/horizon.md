---
layout: default
title: What's new in Horizon
nav_order: 1.4
---

# What's new in Catalyst Horizon (2.5.0)
{: .no_toc }

Catalyst Core, fault isolation, run reports, reflexes, one-command scoring and a robot that can be built
anywhere. Everything here is new since 2.0.1.
{: .fs-6 .fw-300 }

{: .warning }
> **Horizon is not released.** It is on `main` and builds only from source; the published vendordep still
> installs 2.0.1, which has none of this. Every feature below is covered by desktop tests against the real
> WPILib 2027 scheduler, and **none of it has run on a robot yet**. 2.5.0 is released when the
> [qualifying checklist]({% link testing/qualifying-2-5.md %}) has passed on one.

1. TOC
{:toc}

---

## The short version

Horizon is the 2.x line carried on, not a fork: **it only adds**. No class, method or telemetry key that
2.0.1 has was renamed or removed, so a 2.0.1 robot builds against it unchanged.

| Area | What you get | Page |
|---|---|---|
| **Catalyst Core** | One device read per motor per loop, loop timing, and the kernel the rest stands on | [Catalyst Core]({% link advanced/catalyst-core.md %}) |
| **Fault isolation** | Code that throws stops only its own command group; the rest of the robot keeps its loop | [Fault Isolation]({% link advanced/fault-isolation.md %}) |
| **Run reports** | Every run leaves a JSON report of bugs, loop timing and opmodes, with a reader script | [Run Reports]({% link advanced/run-reports.md %}) |
| **Catalyst React** | Reflexes: the robot answers heat, brownout, stale sensors and lost pieces by itself | [Catalyst React]({% link advanced/react.md %}) |
| **Pick and place** | Collision-free reach, scoring-target selection, possession sensing, and scoring as one command | [Pick and Place]({% link advanced/pick-and-place.md %}) |
| **Catalyst Ghost** | Drive once in simulation or on a practice field, and run that drive as the autonomous, with every action where the driver did it | [Catalyst Ghost]({% link advanced/ghost.md %}) |
| **NetworkTables** | Possession, reflexes, faults and loop timing published under `/Catalyst/`, with a checked contract | [below](#what-horizon-publishes-on-networktables) |
| **Systemcore agent 2.1.0** | Match logs and run reports served to the Catalyst Linux handheld | [Systemcore]({% link advanced/systemcore.md %}) |
| **Robot bundle** | Build and publish a robot program from any machine with Gradle, for Catalyst Code to deploy | [Systemcore]({% link advanced/systemcore.md %}#building-the-robot-without-gradlerios-deploy-the-robot-bundle) |

---

## Catalyst Core

Catalyst Core is the loop kernel: it knows which robot loop is running, and everything that reads a device
goes through it. The first read of a motor in a loop refreshes its six signals in one call, and every later
read in that loop (telemetry, health checks, the mechanism itself) answers from that snapshot. Reading the
2.0.1 code put that at roughly 20 device refreshes per motor per loop; the drivetrain gets the same
treatment, one Phoenix `getState()` a loop where it made eight to twelve. Those figures come from reading
the code, not from a robot.

`CatalystOpMode` ticks the kernel for you. It is safe when nothing ticks it: if no loop has begun in 50 ms,
every read goes straight to the device as in 2.0.1.

```java
CatalystCore.beginLoop();              // only if your program runs its own main loop
CatalystCore.LoopStats s = CatalystCore.loopStats();
// s.averageMs(), s.maxMs(), s.overruns() past 30 ms
CatalystCore.setEnabled(false);        // read every device directly, exactly as 2.0.1 did
```

The rest of Horizon is built on it: fault isolation, run reports and reflexes all use its clock and its
place in the loop. [Catalyst Core]({% link advanced/catalyst-core.md %}) has the details.

## Fault isolation

In 2.0.1 an exception from one command's body came straight out of `Scheduler.run()`: every command that
had not yet run that loop was skipped, and uncaught, it restarted the robot program. In Horizon:

- a `CatalystCommand` that throws is **cancelled with its group**, so a sequence does not go on to "score"
  after an arm move failed, and its mechanisms go back to their default commands;
- every other command **runs that same loop** as usual;
- commands that are not Catalyst's (plain WPILib, another library) are guarded by every Catalyst group they
  are put in, and by `SchedulerGuard`, which `CatalystOpMode` uses;
- each step of `CatalystOpMode`'s loop, and `onStart` and `onEnd`, is guarded separately.

```java
CatalystFaults.guard("Vision", vision::update);           // isolate code of your own
CatalystFaults.report("Shooter", "distance was NaN",      // file a bug without throwing
        "used the last good shot");
CatalystFaults.alarmOnFault(true);                        // in testing: make every fault impossible to miss
```

A failed `AssertionError` and the JVM's own failures (out of memory) are **not** isolated, so tests still
fail and a broken JVM still stops. [Fault Isolation]({% link advanced/fault-isolation.md %}).

## Run reports

Not crashing makes a failure easy to miss, so every run writes one JSON file: the opmodes that ran, loop
timing, each bug with its stack and what the robot did instead, and health events. It is written from a
background thread, so the loop never waits on the disk, to `/home/systemcore/catalyst/runs/` on a
Systemcore (the newest 30 are kept).

```bash
python tools/catalyst-run-report.py            # every run; exits 1 when there were bugs
python tools/catalyst-run-report.py --json     # the same, as data
```

[Run Reports]({% link advanced/run-reports.md %}).

## Catalyst React

A reflex is the `if (motorHot) slowDown();` every team writes, done properly once: it engages only after its
condition has held for a while, releases only after it has been gone for a while, can cool down and give
up, shares a group with the reflexes that act on the same thing, and says why in telemetry and the run
report.

```java
Reflex hotDrive = Reflex.when("HotDrive", () -> drive.hottestMotorCelsius() > 80)
        .after(0.5).clearsAfter(3.0).cooldown(5.0)
        .group("DriveSpeed", 1)
        .then(Response.set(drive::setSpeedScale, 0.6, 1.0));
```

[Catalyst React]({% link advanced/react.md %}).

## Pick and place

Four pieces that fit together, each usable alone:

- **Reach** (`placement.reach`): plans the order mechanisms move in so an arm never swings through the
  elevator. `ReachCommands.moveTo(runner, goal)` is a collision-free move as one command, and `ReachGroup`
  puts the planner inside a `Superstructure` state.
- **Targets** (`placement.target`): `ScoringMap` holds every place the robot can score and chooses the best
  legal one for a query.
- **Possession** (`placement.possession`): a beam break, a current spike or a roller slowing down, turned
  into "holding / not holding", with confidence and a reason. `RollerMechanism.getVelocity()` is new for it.
- **Scoring as one command**: `PlacementCommands.score(...)` chooses a target, lines up, drives in, waits
  for the mechanism, releases, and calls the target filled only when the piece is seen to leave. It ends
  `SCORED`, `NO_PIECE`, `NO_TARGET`, `JAMMED` or `TIMED_OUT`, each with a reason.

[Pick and Place]({% link advanced/pick-and-place.md %}).

## Catalyst Ghost

Drive the robot once, in simulation or on a practice field, and run that drive as the autonomous. The
driver's buttons run actions through the ghost, so the recording says where each one was done; on replay the
path and the actions share one clock that waits for the robot, so a shove or a slow climb over the bump
delays the route instead of losing it. The drive is slowed to the robot's acceleration limit and never sped
up, and a shot can wait for the flywheel, a game piece and the lineup, or be skipped and reported if they
never come.

```java
CatalystGhost ghost = CatalystGhost.on(swerve)
        .acceleration(6.0)
        .action("intake", intake.run())
        .action("shoot", shooter.feed(), shot -> shot
                .onlyIf("has a piece", intake::hasPiece)
                .whenReady("shooter at speed", shooter::atSpeed)
                .mustFinish())
        .build();
driver.start().toggleOnTrue(ghost.record("trench left"));   // press, drive, press
ghost.addTo(autoSelector);                                  // every saved drive is an auto
```

Original idea: Louis Sheng, FRC team 5805. Desktop tests only; it has never run on a robot, and it is only
as accurate as the robot's pose. [Catalyst Ghost]({% link advanced/ghost.md %}).

## What Horizon publishes on NetworkTables

Everything below is under `/Catalyst/`, on the same NetworkTables 4 server WPILib already runs, so
AdvantageScope, Elastic and the Catalyst Linux handheld read it with no setup. Publishing is opt-in where a
class is pure logic, so tests stay free of NetworkTables.

| Prefix | What it holds | Turned on by |
|---|---|---|
| `Core/Faults/` | `Total`, `LastUnit`, `LastMessage`, and `Alarm` while one is raised | written on every fault |
| `Possession/<name>/` | `State`, `Holding`, `Confidence`, `Degraded`, `Reason`, `SecondsInState`, `Acquisitions`, `Drops` | `PossessionCore.publishAs("<name>")` |
| `React/<name>/` | `State`, `Engaged`, `Engagements`, `Reason`; `React/Engaged` lists every engaged reflex | `Reflexes.publish()` |

Horizon also cut per-loop publishing cost: health-check text is built only while a check is failing,
mechanism log keys are built once, and `NetworkTablesSink` no longer allocates to find an entry. No key or
published value changed.

**The handheld's names are a checked contract.** The Catalyst Linux handheld reads 30 names under
`/Catalyst/` and five agent routes. [Catalyst Linux handheld]({% link advanced/catalyst-linux.md %}) lists
each one with the file that publishes it, and `python tools/check-handheld-contract.py` fails CI when one
stops being published.

## Systemcore agent 2.1.0

The on-robot agent now serves what the handheld asks for between matches: `/api/logs` and
`/api/logs/<name>` (match logs, resumable from a byte, so a pulled cable does not start the copy over),
`/api/runs` and `/api/runs/latest` (run reports), and a list of every route with its version in
`/api/health`. It is still read-only. The released 2.0.1 line ships agent 2.0.3, which has none of these.
[Systemcore]({% link advanced/systemcore.md %}).

## Robot bundle

`gradle/catalyst-bundle.gradle` lets a robot program be built and published from any machine with Gradle,
not only a laptop with the WPILib installer. One `apply from:` line in a robot project adds
`catalystBundle` (writes `build/catalyst-bundle/`: `robot.jar`, `deploy/`, `natives/` and a `bundle.json`
with the SHA-256 of every file), `catalystPublish` (pushes the bundle to the branch
`catalyst-bundle/<current branch>` without touching your working tree) and `catalystInstallWorkflow`
(a GitHub Actions workflow that builds it on every push). Catalyst Code on the iPad fetches, verifies and
deploys it. The plugin never talks to the robot itself.
[Systemcore: the robot bundle]({% link advanced/systemcore.md %}#building-the-robot-without-gradlerios-deploy-the-robot-bundle).

## Smaller changes and fixes

- The state machine does about a tenth of the work while holding a state: 139 bytes allocated a tick,
  down from 1,449, held there by a test.
- A mechanism whose `periodic()` keeps throwing is reported every five seconds instead of fifty times a
  second.
- `RotationalMechanism.track` no longer sends a NaN target to the motor.
- A source build now finds the WPILib install on macOS and Linux, not only Windows.
- The installation guide's JVM-flags snippet works on GradleRIO alpha-7.

The [CHANGELOG](https://github.com/TomAs-1226/FrcCatalyst/blob/main/CHANGELOG.md) has every entry, with
the measurements behind it.

## Trying it now

Build from source on `main` (see [Installation]({% link getting-started/installation.md %})), on the same
stack as 2.0.1: WPILib 2027 alpha-7, Systemcore image 14, Phoenix 26.70.0-alpha-2 with 26.70.x device
firmware, Java 25. Then work through the [qualifying checklist]({% link testing/qualifying-2-5.md %}) on a
practice robot; that is what stands between Horizon and the 2.5.0 release.
