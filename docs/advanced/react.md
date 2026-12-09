---
layout: default
title: Catalyst React
parent: Advanced
nav_order: 14.4
---

# Catalyst React
{: .no_toc }

Reflexes: the robot answers its own faults and events by itself, safely and visibly.
{: .fs-6 .fw-300 }

## Table of contents
{: .no_toc .text-delta }

1. TOC
{:toc}

---

{: .warning }
> **This page describes Catalyst Horizon (2.5.0), which is not released.** The published vendordep still installs
> 2.0.1, and `frc.lib.catalyst.react` is not in it. It builds only from the `next/2.x-major` branch.
>
> **Not yet run on a robot.** Every timing and every group rule on this page is covered by desktop tests
> (`ReflexesTest`) against a made-up clock.

## Why

Catalyst already notices a great deal: a motor running hot, a battery sagging, vision gone stale, a piece lost
from the intake, a part of the program that threw. What happens next has been left to each team, usually as an
`if` in `periodic()`:

```java
if (drive.hottestMotorCelsius() > 80) drive.setSpeedScale(0.6);
```

That line engages on one noisy sample, never undoes itself, fights the brownout code that sets the same scale,
and leaves nothing in the log to say it happened. A **reflex** is that `if` done once, properly:

- it engages only after its condition has **held** for a while, and releases only after it has been **gone** for
  a while;
- it can **cool down** before it engages again, and **give up** after a time limit;
- reflexes that act on the same thing share a **group**, and only the highest priority one is in effect;
- every engagement is in **telemetry** and the **run report**, with a reason in words.

## A reflex

```java
Reflex hotDrive = Reflex.when("HotDrive", () -> drive.hottestMotorCelsius() > 80)
        .after(0.5)          // the condition must hold 0.5 s before it engages
        .clearsAfter(3.0)    // and be gone 3 s before it releases
        .cooldown(5.0)       // then wait 5 s before it may engage again
        .group("DriveSpeed", 1)
        .because(() -> String.format("drive motor at %.0f C", drive.hottestMotorCelsius()))
        .then(Response.set(drive::setSpeedScale, 0.6, 1.0));
```

`drive.hottestMotorCelsius()` and `drive.setSpeedScale` stand for your own code.

| Setting | Default | Meaning |
|---|---|---|
| `after(s)` | 0 | How long the condition must hold before engaging |
| `clearsAfter(s)` | 0 | How long it must be gone before releasing. A condition that returns inside this keeps the reflex engaged, with no second `engage()` |
| `cooldown(s)` | 0 | After a release, how long before it may engage again |
| `atMost(s)` | unbounded | The longest it stays engaged; past this it releases, cools down and records that it gave up |
| `group(name, priority)` | none | Reflexes that act on the same thing; higher priority wins |
| `because(supplier)` | how long the condition held | The reason in words, read when it engages |

## A response

A `Response` is what the reflex does: `engage()` once, `hold()` every later loop while it is in effect, and
`release()` once when it ends, however it ends.

| Factory | Engage | Release |
|---|---|---|
| `Response.set(target, engaged, normal)` | sets a number: a current limit, a speed scale | sets it back |
| `Response.flag(consumer)` | `true` | `false` |
| `Response.of(engage, release)` | your action | your action |
| `Response.none()` | nothing: the reflex is a named warning in telemetry and the run report | nothing |

Keep a response bounded and undoable. It runs on the robot loop, so it must not block.

## Running them

```java
Reflexes reflexes = new Reflexes()
        .add(Reflex.when("Brownout", Conditions.below(RobotController::getBatteryVoltage, 7.5))
                .after(0.1).clearsAfter(1.0)
                .group("DriveSpeed", 2)
                .then(Response.set(drive::setSpeedScale, 0.5, 1.0)))
        .add(hotDrive)
        .add(Reflex.when("PieceLost", Conditions.lost(() -> intakeHeld))
                .atMost(1.0).cooldown(3.0)
                .then(Response.flag(intake::setIntaking)))
        .publish();

// Every loop, before the commands that read what the responses set:
reflexes.update(Timer.getTimestamp());

// On disable, so nothing stays derated or running:
reflexes.releaseAll(Timer.getTimestamp());
```

`intakeHeld` is the `Possession` the intake's `PossessionCore.update(now)` last returned
([Pick and Place]({% link advanced/pick-and-place.md %})).

Inside one `update(now)`, in order:

1. Every condition is read once.
2. Reflexes whose condition has cleared for `clearsAfter`, or that have been engaged for `atMost`, are
   released.
3. Reflexes that are ready engage: on their own if they have no group, otherwise one per group.
4. Every reflex still in effect is held.

A release always comes before the engage that replaces it, so two responses never act on the same thing in the
same loop.

## Groups

In the example, `Brownout` (priority 2) and `HotDrive` (priority 1) both set the drive's speed scale, so they
share the `DriveSpeed` group:

- With only the motor hot, `HotDrive` engages and the scale is 0.6.
- When the battery sags, `Brownout` outranks it. In that loop `HotDrive` is released (scale back to 1.0), then
  `Brownout` engages (scale 0.5). `HotDrive` waits as `SUPPRESSED`.
- When the battery recovers, `Brownout` releases and `HotDrive` engages again in the same loop, if its motor is
  still hot.

Equal priority keeps whichever is already engaged; between two that become ready together, the one added first
wins.

## Conditions

Any `BooleanSupplier` is a condition. `Conditions` has the ones that are easy to get nearly right; a reading that
is not a number never makes one true.

| Condition | True while |
|---|---|
| `above(value, threshold)`, `below(value, threshold)` | the reading is past the threshold |
| `stale(lastSeconds, now, maxAge)` | a timestamped reading is older than `maxAge`, or has never come |
| `lost(possession)` | a mechanism's possession is `LOST` |
| `newFault()` | `CatalystFaults` has isolated a failure since it was made, or since `reset()` |
| `not`, `and`, `or` | as named |

## When something throws

A condition that throws counts as false. A response that throws is recorded and the reflex carries on: one whose
`engage()` threw still gets its `release()`, so whatever it half did is undone. Both are recorded in
[Fault Isolation]({% link advanced/fault-isolation.md %})'s `CatalystFaults` under `React.<name>`, and neither
stops the other reflexes.

## Telemetry and the run report

Nothing is published until `publish()` is called. After it, every loop:

| Key | Type | |
|---|---|---|
| `/Catalyst/React/<name>/State` | string | `IDLE`, `ARMING`, `ENGAGED`, `CLEARING`, `SUPPRESSED` or `COOLDOWN` |
| `/Catalyst/React/<name>/Engaged` | boolean | in effect now (`ENGAGED` or `CLEARING`) |
| `/Catalyst/React/<name>/Engagements` | integer | since the program started |
| `/Catalyst/React/<name>/Reason` | string | why it last engaged |
| `/Catalyst/React/Engaged` | string[] | the names in effect now |

Each engagement also goes into the [run report]({% link advanced/run-reports.md %})'s notes as
`React/<name>/Engagements` and `React/<name>/LastReason`. In code, `reflexes.events()` keeps the newest 200
engagements, releases, give-ups and take-overs with their times and reasons.

## What is and is not verified

- `ReflexesTest` covers every timing, group take-over and hand-back, a throwing condition and a throwing engage,
  `releaseAll`, telemetry, and a lost-piece reflex that tries for a second and gives up.
- None of it has run on a robot. [Qualifying Horizon (2.5.0) on a robot]({% link testing/qualifying-2-5.md %})
  lists what to check.

## See also

- [Fault Isolation]({% link advanced/fault-isolation.md %}): where a throwing reflex is recorded, and the faults
  `Conditions.newFault()` counts.
- [Run Reports]({% link advanced/run-reports.md %}): where each engagement is written.
- [Pick and Place]({% link advanced/pick-and-place.md %}): the `Possession` that `Conditions.lost` reads.
- [Health Monitoring]({% link advanced/health.md %}): checks that report a problem; a reflex is what acts on one.
