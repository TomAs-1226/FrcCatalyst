---
layout: default
title: Fault Isolation
parent: Advanced
nav_order: 14.1
---

# Fault Isolation
{: .no_toc }

One part of the robot program throwing does not stop the rest, and what went wrong is written down as a bug to fix afterwards.
{: .fs-6 .fw-300 }

## Table of contents
{: .no_toc .text-delta }

1. TOC
{:toc}

---

{: .warning }
> **This page describes Catalyst Horizon (2.5.0), which is not released.** The published vendordep still installs
> 2.0.1, and `CatalystFaults` is not in it. It builds only from the `next/2.x-major` branch.
>
> **Covered by desktop tests, not run on a robot.** The behaviour below is tested against the real command
> scheduler on a desktop (`CatalystFaultsTest`, `CommandFaultIsolationTest`, `ForeignCommandTest`,
> `PeriodicFaultTest`, `OpModeFaultTest`). Nobody has watched it keep a real robot driving through a real
> fault.

This is one of three pieces of [Catalyst Core]({% link advanced/catalyst-core.md %}), alongside the loop
kernel and the [run report]({% link advanced/run-reports.md %}).

## Why it exists

A robot loop is one thread running every mechanism, every command and every piece of telemetry in turn.
Measured on the alpha-7 scheduler before this existed:

- An exception from a command's body came straight out of `Scheduler.run()`, and every command that had not
  yet run that loop was skipped.
- Uncaught in the robot loop, it restarted the robot program: several seconds of a dead robot because, say,
  an intake's sensor returned something a command did not expect.
- An exception escaping a scheduler periodic left the scheduler throwing on every later loop.
- An opmode whose `onStart` threw restarted the program into the same opmode, which threw again.

`CatalystFaults` is where the library stops that climb. The failing piece is cut short, the failure is
counted and reported, and everything else runs as if nothing had happened.

Surviving a failure also makes it easy to miss. So each unit that fails keeps a **bug record**, and every run
writes a [run report]({% link advanced/run-reports.md %}) that says what failed, where, and what the robot did
instead.

## What is isolated, and what is not

`CatalystFaults.shouldIsolate(Throwable)` is the single test:

| Isolated | Why |
|---|---|
| Every `RuntimeException` | The ordinary bug. |
| `StackOverflowError` | A runaway recursion is an ordinary bug, and the stack is back once it has unwound. |
| `LinkageError` | A class missing from the jar on a path nobody ran before the match. |

| Not isolated | Why |
|---|---|
| `AssertionError` | A failed assertion should still fail its test. |
| `OutOfMemoryError` and the JVM's other failures | Nothing here can make it safe to continue. |

The guard only exists around entry points the library controls. Code that runs somewhere else has nothing
around it:

- **Boot time.** Anything thrown while the robot program is being constructed, such as a builder rejecting a
  bad configuration, happens before any loop and before any guard. It fails the way it always did.
- **Your own code outside the opmode loop.** A team's `Robot` class, a thread you started, a callback another
  library invokes: if it does not run through `CatalystOpMode`, a command or a mechanism's `periodic()`, it is
  unguarded. Wrap it yourself with `CatalystFaults.guard(...)` (below) or call `watchThreads()` for threads.

## How each kind of failure is handled

| What failed | What happens | The bug is filed under |
|---|---|---|
| A `CatalystCommand` throws | The **outermost** command it is part of is cancelled, so a sequence does not carry on to its next step past one that failed. Its mechanisms go back to their default commands. Every other command runs that same loop as usual. | `Command <name of the outermost command>` |
| A mechanism's `periodic()` or `simulationPeriodic()` throws | That loop's call is cut short and it is called again next loop. | `<mechanism name>.periodic` or `.simulationPeriodic` |
| A step of `CatalystOpMode`'s loop throws | That step is skipped for the loop; the others still run. | `Scheduler`, `SystemCoreStatus`, `HealthMonitor`, `<opmode>.onPeriodic`, `<opmode>.onDisabledPeriodic` |
| An opmode's `onStart` or `onEnd` throws | The opmode carries on without the rest of that method. `onEnd` still releases everything the opmode owned. | `<opmode>.onStart`, `<opmode>.onEnd` |
| The driver board's periodic throws | That update is skipped and tried again next loop. | `DriverBoard` |
| A background thread dies | Recorded as a bug (needs `watchThreads()`, below). | `Thread <thread name>` |

`<opmode>` is `CatalystOpMode.name()`, the class's simple name unless you override it.

Two refinements are worth knowing:

- **A step that fails on its first loop stops its group.** A child command started by a group runs its first
  loop at once, on top of the group. When it threw there, the group was cancelled but its body carried on from
  the middle of that call: a sequence ran its next step in the same loop, and a parallel group started its
  remaining members, which nothing ever cancelled. The failing command now records the failure and unwinds the
  group out of the call. A failure on any later loop was already handled.
- **Reporting is rate-limited.** The first failure of a unit goes to the Driver Station with its stack trace.
  After that the unit is reported at most once every `CatalystFaults.REPORT_SECONDS` (5) seconds, with its
  count. A mechanism whose `periodic()` kept throwing used to write fifty stack traces a second, which is a
  loop overrun of its own.

## The bug record

Every unit that has failed keeps a `CatalystFaults.Bug`:

| Field | Meaning |
|---|---|
| `unit` | The name it was guarded under, such as `Command scoreHigh`. |
| `kind` | `exception` for something thrown, `reported` for a problem the code noticed and reported itself. |
| `exception` | The exception's class name; empty for a reported problem. |
| `message`, `lastMessage` | The first failure's message and the latest one's. |
| `fallback` | What the robot did instead of crashing. |
| `count` | How many times it happened. |
| `firstSeconds`, `lastSeconds` | Seconds after the program started. |
| `firstLoop` | The Catalyst Core loop number it first happened in, or -1. |
| `enabled` | Whether the robot was enabled the first time. |
| `stack` | The first failure's top stack frames, innermost first, up to `CatalystFaults.STACK_FRAMES` (12). |

`bug.signature()` is the unit, the exception and the first stack frame (or the message when there is no
stack). It is the same in every run the bug appears in, which is how
[`tools/catalyst-run-report.py`]({% link advanced/run-reports.md %}) counts how many runs a bug shows up in.

Reading them:

```java
CatalystFaults.bugs();      // every Bug so far, oldest first
CatalystFaults.faults();    // every failed unit as a Fault(unit, count, lastMessage)
CatalystFaults.of("Vision");// one unit's Fault: its count (zero when it has never failed) and last message
CatalystFaults.total();     // failures isolated since the program started, over every unit
CatalystFaults.lastUnit();  // the unit that failed most recently, or empty
```

### Guarding your own code

```java
CatalystFaults.guard("Vision", vision::update);   // a throw here costs only this call
```

`guard` returns `true` when the body ran without throwing. To avoid looking the name up every loop, hold a
unit and say what happens instead:

```java
private static final CatalystFaults.Unit VISION = CatalystFaults.unit("Vision")
        .fallback("the frame was ignored and the last pose kept");

VISION.run(vision::update);
```

Code that already has a safe answer can file a bug **without throwing**:

```java
if (!Double.isFinite(distance)) {
    CatalystFaults.report("Shooter", "distance to the goal was " + distance, "used the last good shot");
    distance = lastGoodDistance;
}
```

`record(name, throwable)` and `record(name, throwable, fallback)` file a failure you caught yourself.

### Threads

```java
CatalystFaults.watchThreads();
```

A background thread that dies of an uncaught exception does not stop the robot loop, which is exactly why
nobody notices that vision or logging went quiet. `watchThreads()` records it as a bug named
`Thread <name>`. Whatever default handler was installed before still runs afterwards, and calling it again
does nothing. `CatalystOpMode.start()` calls it for you.

## Alarm on fault, for testing

There is no switch that makes the library crash on purpose. What a test session needs is for a fault to be
impossible to overlook:

```java
CatalystFaults.alarmOnFault(true);
```

or, with no code change, the JVM property `-Dcatalyst.alarmOnFault=true`
(`CatalystFaults.ALARM_PROPERTY`).

With it on, the first fault raises an alarm that stays raised:

- The Driver Station gets an error naming every bug so far, every `CatalystFaults.ALARM_SECONDS` (5)
  seconds, of the form `FAULT ALARM: 2 bugs this run (Vision x3, Command scoreHigh x1). The robot kept
  running. Fix these before a match; the run report has the details.` At most six units are named.
- `Catalyst/Core/Faults/Alarm` is `true` in telemetry.
- It stays that way until `CatalystFaults.clearAlarm()`. The bugs stay recorded, and the next fault raises it
  again.

The robot keeps running exactly as it does with the alarm off. `isAlarmOnFault()` and `isAlarmRaised()` read
the state. `CatalystOpMode` repeats the alarm each loop through `CatalystFaults.remind()`; a robot with its
own main loop calls that itself.

To run code of your own the first time each bug appears, whether or not the alarm is on:

```java
CatalystFaults.onFault(bug -> leds.warn());   // lights, a rumble, a note on a dashboard
```

A listener that throws is ignored.

### Telemetry keys

Published under `Catalyst/Core/Faults/` each time a failure is recorded:

| Key | Value |
|---|---|
| `Total` | `CatalystFaults.total()`. |
| `LastUnit` | The unit that failed most recently. |
| `LastMessage` | That failure's message. |
| `Alarm` | Whether the alarm is raised. Written when it is raised or cleared. |

## Commands that are not Catalyst's

A `CatalystCommand` isolates its own failures. A command written against WPILib directly, or scheduled by
another library, has nothing around it. Two mechanisms cover that.

**Adoption inside Catalyst groups.** Every Catalyst factory and decorator that is handed a command wraps it
first, in a `CatalystCommand`: `sequence`, `parallel`, `race`, `either`, `defer`, `repeatingSequence`,
`then`, `together`, `racing`, and the state machine's pursue and hold commands. Inside a Catalyst group a raw
command therefore fails like one of Catalyst's own: only its group is cancelled and nothing else misses a
loop. A Catalyst command, and `null`, come back as they are. The wrapping method itself,
`CatalystCommand.adopt`, is package-private; you get its effect by passing your command to a Catalyst
combinator. `CatalystCommand.of(command)` is the public way to wrap one yourself.

**`SchedulerGuard` as the net underneath.** `SchedulerGuard.run(scheduler)` runs one loop of a scheduler and
catches what escapes it. `CatalystOpMode` already runs its scheduler through it. A robot that calls the
scheduler itself calls `SchedulerGuard.run(Scheduler.getDefault())` instead of `scheduler.run()`. For a raw
command scheduled on its own, with no Catalyst group around it:

- The bug is filed under that command's name (`Command <name>`) instead of `Scheduler`. If the exception did
  not come from a command (a trigger condition or a periodic callback), it is filed under `Scheduler`.
- The commands that were skipped run again next loop, 20 ms later. They are not run a second time in the same
  loop, because that would also run every command that had already had its turn.
- **A raw default command that throws is registered again, wrapped in a `CatalystCommand`.** Unguarded, a
  default command that throws is scheduled again next loop, throws again, and costs the commands after it a
  loop on every loop. Guarded from its first failure, its later failures are isolated like any other
  Catalyst command's.

**The stated limit.** The first throw of a raw command scheduled directly still costs the commands after it
that one loop (20 ms). `SchedulerGuard` can only react after the exception has left `Scheduler.run()`. To
avoid even that, build the command with Catalyst (`Commands.run`, `Commands.sequence`, ...) or wrap it with
`CatalystCommand.of(...)` before scheduling it.

## What it cannot do

- Nothing here can make a *wrong* answer right. A mechanism whose `periodic()` was cut short for a loop still
  did not do its work that loop. The `fallback` text in the bug says what the robot did instead.
- It does not decide what is safe. A command cancelled mid-move leaves its mechanisms to their default
  commands, which is what the scheduler does for any cancelled command.
- Everything above is tested on a desktop against the real scheduler. The Driver Station reporting path in
  particular has not been seen on a robot.

## See also

- [Run Reports]({% link advanced/run-reports.md %}): where the bugs are written for every run, and the tool
  that reads them.
- [Catalyst Core]({% link advanced/catalyst-core.md %}): the loop kernel, and how `CatalystOpMode` ties the
  pieces together.
- [Health Monitoring]({% link advanced/health.md %}): per-mechanism condition checks, which are separate from
  failures that throw.
