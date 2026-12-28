---
layout: default
title: Catalyst Ghost
parent: Advanced
nav_order: 9.5
---

# Catalyst Ghost
{: .no_toc }

Drive the robot once, in simulation or on a practice field, and run that drive as the autonomous.
{: .fs-6 .fw-300 }

Original idea: Louis Sheng, FRC team 5805.
{: .fs-4 .fw-300 }

## Table of contents
{: .no_toc .text-delta }

1. TOC
{:toc}

---

{: .warning }
> **This page describes Catalyst Horizon (2.5.0), which is not released.** The published vendordep still installs
> 2.0.1, and `CatalystGhost` is not in it. It builds only from source on `main`.
>
> **Tested on a desktop only. It has never run on a robot.** The recording, the plan and the playback are covered
> by desktop tests (`CatalystGhostTest`, `GhostPlanTest`, `GhostRejoinTest`, `GhostOnSwerveTest`, `CatalystSimGhostTest`) against simulated drivetrains. Nothing here has been
> seen on a Systemcore, on carpet, or with a real pose estimate. The on-robot checks are in
> [Qualifying Horizon]({% link testing/qualifying-2-5.md %}#11-catalyst-ghost).

## What it is

A normal autonomous is drawn on a screen and tuned until the robot does what the drawing says. Catalyst Ghost
goes the other way: a driver drives the route once, pressing the same buttons they would in a match, and that
drive becomes the autonomous. The curve, the lineup and every action (intake on, spin up, shoot) are replayed
where the driver did them.

It is not [GhostReplay]({% link driver/index.md %}), which draws a
recorded drive on a field view for a new driver to practise against. Ghost drives the robot.

Three things make a recording usable as an autonomous rather than a replay:

- **Path and actions share one clock, and the clock waits for the robot.** If the robot is shoved or slowed on
  the bump, the whole route is still driven, and an action still happens where the driver did it.
- **The drive is slowed to what the robot can do, never sped up.** A simulation has no tyre slip, so it
  accelerates harder than carpet allows.
- **A shot is conditional.** The recording says where the driver shot. It cannot say that the flywheel is at
  speed today, so each action can say what has to be true before it runs again.

## Wiring

Everything is in `RobotContainer`. This is the class's own example:

```java
CatalystGhost ghost = CatalystGhost.on(swerve)
        .acceleration(6.0)
        .action("intake", intake.run())
        .action("spinUp", shooter.spinUp(70))
        .action("shoot", shooter.feed(), shot -> shot
                .onlyIf("has a piece", intake::hasPiece)
                .whenReady("shooter at speed", shooter::atSpeed)
                .aligned(0.05, 1.5)
                .mustFinish())
        .build();

// The driver's buttons run the same actions, through the ghost, so it sees them.
driver.rightBumper().whileTrue(ghost.button("intake"));
driver.leftBumper().whileTrue(ghost.button("spinUp"));
driver.faceDown().onTrue(ghost.button("shoot"));
driver.start().toggleOnTrue(ghost.record("trench left"));   // press, drive, press

ghost.addTo(autoSelector);                                  // every saved drive is an auto
```

- `CatalystGhost.on(swerve)` takes the pose, the field-frame drive call and the top speeds from a
  `SwerveSubsystem`. For any other holonomic drive there is
  `CatalystGhost.on(mechanism, pose, drive, maxSpeed, maxAngularSpeed)`, where `drive` is a
  `CatalystGhost.FieldDrive` (`drive(vx, vy, omega)`, a field-frame velocity), `pose` is on the Blue Alliance
  origin, `maxSpeed` is metres per second and `maxAngularSpeed` is radians per second.
- `action(name, command)` registers something the driver does. A name may not be blank, may not contain a line
  break or leading or trailing spaces, and may be registered once.
- `button(name)` returns the registered action as a command to put on the driver's button. It is the action
  itself; while a recording runs, it is also written down. Asking for a name that was never registered throws and
  lists the names that were.
- **Bind the driver's buttons to `ghost.button(...)`, not to the raw commands.** An action pressed any other way
  is not in the recording.
- `record(name)` is the command for a `toggleOnTrue`. It requires nothing, so the driver drives as usual. A
  drive's name becomes a file name: a letter or digit first, then letters, digits, spaces, `-` and `_`, up to 64
  characters.
- `addTo(selector)` offers every saved drive in an `AutoSelector` as `Ghost: <name>`. The first auto added to a
  selector is its default, so add the one you want to fall back on before calling this.

## Recording in Catalyst Sim

Catalyst Sim (MO), team 5805's 3D practice simulator, records Ghost files itself. Press F8 (D-pad down), drive,
and press it again. Give its pause page the robot project's folder, and the file goes straight to
`src/main/deploy/ghosts/`. It runs a C# copy of the robot's control policy, not this program, so the robot program
must register the action names it writes:

| Name | When the simulator writes it |
|---|---|
| `intake` | any of the intake buttons is held |
| `spinUp` | the robot is getting ready to score, and while it scores |
| `shoot` | the robot is feeding Fuel into the shooter to score, not while it waits for the aim |
| `shuttleSpinUp`, `shuttle` | the same two, for shuttling |
| `eject`, `stow` | that button's request is on |
| `unjam` | the unjam runs; it ends by itself |

`spinUp` and `shoot` overlap, so they have to be commands that can run together: the flywheel and hood in one, the
feeder in the other. Turning to aim is in the route. `ghost.check(name)` lists any name the program is missing.

## The workflow

These steps record with the robot program's own simulation.

1. **In the simulation, press record.** Pressing the record button starts a recording. Status appears at `/Catalyst/CatalystGhost/Status`.
2. **Drive the route**, using the action buttons where you want the actions. Waiting at the start and at the end
   is trimmed away, so there is no need to rush.
3. **Press the button again.** The drive is saved, and the log says how long it is, how many actions it holds,
   and by how much it was slowed to stay within the acceleration limit. A recording also stops by itself at the
   autonomous length (20 s unless set), and says so.
4. **Rehearse it in the simulation.** Put the robot back at the start, select `Ghost: <name>` and run the
   autonomous. `addTo` lists the drives once, when the program starts, so restart the simulation to see a new
   *name* in the selector. A name that was already there runs the new take at once. Then read the verdict ([How to tell it finished](#how-to-tell-it-finished)). A simulation that
   finishes is the cheapest check there is, and a run that did not finish tells you what is missing before the
   robot does.
5. **Deploy.** The file is `src/main/deploy/ghosts/<name>.ghost`, which is the deploy directory's `ghosts/`
   folder, so it only reaches the robot with a deploy. A drive recorded after the last deploy is not on the robot.
6. **Place the robot** where the drive began (`ghost.startOf(name)` gives that pose on the current alliance), and
   **select** `Ghost: <name>`.

The drive is read when the autonomous starts, so the latest take under that name is the one that runs.

Saving over an older drive keeps that one as `<name>.ghost.bak`. A recording that cannot be an autonomous is
reported and **not saved**, so a bad take never replaces a good one: nothing was driven, or the pose jumped (it
was reset part-way, for instance by a vision correction or a pose reset). The file is written beside the old one
and moved over it, so a full disk cannot leave half a drive.

## How the playback works

**One clock.** The plan has a clock. The path and every action are placed on it, and it advances while the robot
keeps up. When the robot falls behind the planned position, the clock slows from 0.10 m behind and has stopped at
0.50 m behind. It changes rate gradually (the robot cannot stop at once either). When the robot catches up, the
clock runs again. So a slow climb over the bump costs time and nothing else: the route is the one that was driven,
and the intake still starts where it did.

**Actions start at the place.** An action starts once the robot is within 0.15 m of where it was done, or 0.4 s
after the clock reached it, so a small lasting offset cannot lose it. An action the driver held and let go of
(an intake) is cancelled where the driver let go, after running for as long as the driver held it. An action that
ends by itself (a shot) is left to end, and the drive carries on at the moment the driver did, unless it is marked
`mustFinish`.

**Slowed, never sped up.** The plan keeps the driver's route and changes only its timing, only ever slower. It
slows the drive wherever it asked for more than the limits: top speed, acceleration, and cornering, where the
grip a corner needs is taken out of what is left for speeding up. The actions move with the route, so an action
at a place is still at that place. The plan also smooths stick jitter (0.06 s wide, which a deliberate turn is many
times longer than) and holds the robot at rest at both ends.

**The robot follows with correction.** The commanded velocity is the plan's, plus a correction per metre and per
radian of error (the gains below), limited to the robot's top speeds.

## When the robot is hit

> **Added 2026-12-27.** Desktop-tested only; never run on a robot.

A robot knocked off its route in autonomous can do one of two things, chosen in the builder:

```java
CatalystGhost ghost = CatalystGhost.on(swerve)
        .recovery(GhostRecovery.REPLAN)     // GhostRecovery.RETURN unless set
        .action("intake", intake.run())
        .build();
```

**`RETURN` (the default): go back to where it was knocked off.** The clock stops, the robot drives straight back to
the point of the route it was knocked from, and the run carries on from there. The whole recorded route is driven.
This is how every ghost behaved before the option existed.

**`REPLAN`: take a short way back to a point further along.** When the robot is knocked **0.30 m or more ahead of
or beside** where it should be, the ghost plans a short new route from where it is to a point further along the
recorded route, drives it, and carries on from that point. A robot only behind is not replanned: that is what the
clock waits for anyway. The rejoin point is chosen like this:

- Points every 0.1 s of plan are tried, up to **2 s** of plan past the point the robot was knocked from.
- **No action is skipped or moved.** The rejoin point is at least 0.5 s of plan before the next action is due (so the
  robot is back on the route, settled, when it is), and not past the end of an action that is running. An intake
  the driver was holding still stops where they let go. If that leaves nowhere to rejoin, the robot returns.
- Each point is scored by when it puts the run back on schedule, and returning is scored the same way. The best
  point is used **only when it is back on schedule at least 0.25 s sooner than returning.** Otherwise the robot
  returns, as with `RETURN`.

The short route is a smooth curve (a cubic in time for x, y and heading) that starts as the robot is moving and
ends as the plan moves at the rejoin point, so the command does not jump at either end. It is the shortest such
curve (3 s at most) that:

- keeps to the robot's `maxSpeed`, `acceleration` and angular speed;
- turns the short way round to the plan's heading;
- **goes no further from the recorded route than the robot already is, plus 0.15 m.** Nothing on the field is
  sensed, so the recorded route is the one stretch known to be clear, and the short route stays by it;
- **is no quicker than the recorded route** from the point of it nearest the robot to the rejoin point. REPLAN
  wins time only from what the hit did (carried the robot forward, or left it moving the right way), never by
  hurrying.

**Hit again on the way back.** A robot pushed 0.30 m or more off the short route is replanned from where it lands,
or returns if nothing ahead is better. A robot pushed along it carries on from where it is. A robot that cannot
move ends the run as stuck, as on the route: `stuck 0.62 m from its way back to the route at 3.1 of 9.4 s`.

**Choosing.** `REPLAN` saves time when the robot is hit forward or sideways and the field beside the route is open.
In the desktop tests, a robot pushed 0.8 m ahead mid-route finished in 6.5 s with `REPLAN` against 7.3 s with
`RETURN` (6.9 s planned); pushed 0.6 m ahead and 0.4 m aside, 6.6 s against 7.2 s. Keep `RETURN` where the route
threads between field elements (a trench, the bump), where leaving it by even 0.15 m could catch something, or
when the exact route matters more than time.

**It is only as good as the pose.** Either way the robot drives by its pose, and a hit is when wheels slip most.
If odometry slipped in the hit and vision has not yet corrected it, the robot returns to, or rejoins at, the wrong
place. Use vision, or an Arc (below).

`GhostResult.replans()` counts the short routes planned in a run (0 with `RETURN`), and `summary()` ends with
`replanned 1 time` when there was one. Under `/Catalyst/CatalystGhost/`, `Recovery` says which is on, `Replans`
counts them, `Rejoin` is the short route being driven (empty when there is none), and `State` is `REJOINING` while
it is driven. On the Red Alliance the short route is planned on the turned-around drive, like the rest of it.

Covered by desktop tests: `GhostRejoinTest` (the choice of rejoin point and the short route), and in
`CatalystGhostTest` a robot shoved forward and diagonally mid-route with each recovery, shoved just short of an
action, shoved again on its way back, stuck on its way back, and replanning on the Red Alliance.

## Shot conditions

Each condition goes on an action through the third argument of `action(...)`. A rule with a condition holds the
robot where the action was recorded until the condition is met, with the clock stopped, and then until an action
the driver held has run for as long as they held it. If the robot was still moving or turning when the action
began, as it is when robot code fires on a predicted aim, it is held where it came to rest during the action.
**Leave the conditions off
an action that is meant to start on the move.**

| Condition | Means | When it is not met |
|---|---|---|
| `onlyIf(what, condition)` | Something waiting cannot fix: a shot without a game piece | After a 0.3 s look the action is **skipped** and the run is not finished: `"shoot skipped, not true: has a piece"` |
| `whenReady(what, condition)` | Something on its way: a flywheel spinning up | Waits for up to the patience (2 s), then the action is **skipped**, never forced: `"... skipped, not ready: <what>"` |
| `aligned(meters, degrees)` | The robot is this close to its target pose before the action starts. Both must be positive | Waits for up to the patience, then skipped: `"... skipped, not aligned: 0.12 m, 3.4 degrees off"` |
| `patience(seconds)` | The longest to wait for `whenReady` and `aligned`. 2 s unless set; 0 or more | (A setting.) It does not apply to `onlyIf` |
| `facing(supplier)` | Turn to this field heading around the action instead of the recorded one, for instance the heading to the goal from a vision-corrected pose. The supplier returns an `Optional<Rotation2d>` | Empty, or more than 25 degrees from the recorded heading: the recorded heading is kept |
| `liningUpWith(supplier)` | Line up with this field pose around the action instead of the recorded one. The supplier returns an `Optional<Pose2d>` | Empty, or more than 0.5 m or 25 degrees from the recorded pose: the recorded pose is kept |
| `mustFinish()` | Do not drive on before an action that ends by itself has ended | The run waits up to 2 s for it; after that it carries on and reports `"... was still running 2 s after it should have ended"` |

Several `onlyIf` and `whenReady` conditions may be given; the first one that is not met is the one reported. If
the same action is pressed again while its last press is still running, the two are treated as one press carried on.

**The recording is the plan and vision finishes it.** `facing` and `liningUpWith` ease the target toward the live
one from half a second before the action, and back after it. A reading that is wildly different (a bad vision
frame) is ignored, not followed. They move the target at about 1 m/s and 90 degrees/s at most.

An action that needs the drivetrain **cannot be registered**: registering one throws, because the ghost is
driving. Where an aiming command turned the robot is already in the recording; to aim live as well, use `facing`.

## How to tell it finished

`ghost.lastResult()` is empty before the first run, and after that a `GhostResult`:

| Field | Meaning |
|---|---|
| `finished()` | **True only when the robot reached the end of the route and every recorded action ran** |
| `seconds()`, `planSeconds()` | How long it took, and how long it takes with nothing in the way |
| `worstError()`, `finalError()` | The furthest the robot was from its target, and how far it stopped from the last one, in metres |
| `ran()` | The actions that ran, in order |
| `problems()` | What went wrong, in order; empty when finished |
| `summary()` | One line for a driver |

A run is **not** finished if an action was skipped (`shoot skipped, not true: has a piece`), if an action never
ran (`shoot never ran`), if the autonomous was cut off (`cut off at 6.0 of 9.4 s`), if the robot was stuck
(`stuck 0.62 m from the route at 3.1 of 9.4 s`), or if it stopped more than 0.05 m or 3 degrees from the end after
1 s of trying (`stopped 0.08 m and 4 degrees from the end`). An action the scheduler refused is also reported:
`"<action> was refused: something else is using its mechanism"`, and an action name the program does not have:
`"this robot program has no action ..."`.

A robot that is not at the start does not move. It reports `"<name> not started: the robot is 0.62 m and 4
degrees from where the drive began"` and `finished()` is false. By default the robot may be within 0.5 m and 20
degrees of the start (`startTolerance(meters, degrees)`). A drive that does not exist reports
`"<name> cannot run: there is no ..."`.

Whatever way it ends, the drive is told to stop, and every action it started is cancelled.

**What is published**, under `/Catalyst/CatalystGhost/`:

| Key | What it holds |
|---|---|
| `Status` | The last message: what was saved, or what went wrong, or the summary of a run |
| `Finished` | The last run's `finished()` |
| `Route` | The planned route, as poses, for a field view (at most 100) |
| `Target` | Where the robot should be now |
| `ErrorMeters` | How far it is from the target |
| `Clock` | Where in the plan the run is, seconds |
| `State` | `RUNNING`, `WAITING_FOR_ROBOT` (the clock has slowed), `WAITING_FOR_ACTION`, `REJOINING` (on a short way back after a hit, with `REPLAN`), `DONE` or `STUCK` |
| `WaitingFor` | What is being waited for, for instance `shoot: not ready: shooter at speed`; empty when nothing |
| `Recovery` | What a hit is answered with: `RETURN` or `REPLAN` ([When the robot is hit](#when-the-robot-is-hit)) |
| `Replans` | How many short ways back have been planned in this run |
| `Rejoin` | The short way back being driven, as poses, for a field view; empty when there is none |

A problem is also sent to the Driver Station as a warning beginning `[CatalystGhost]`. Reading `State` and
`WaitingFor` in AdvantageScope is the quickest way to see why a rehearsal is not moving.

`ghost.check(name)` lists what would stop a saved drive from running as it was driven: it takes longer than the
autonomous, or it uses an action this program does not have. It is also run, with the problems sent as warnings,
for every drive `addTo` offers and for each recording as it is saved.

## With a Catalyst Arc: Arc assist

> **Added 2026-12-27 for the Catalyst Arc (CatalystLinux 1.7.0).** Desktop-tested only; not yet run on a robot.

The Systemcore runs the ghost. A Catalyst Arc is an extra sensor board: it fuses the robot's gyro and vision
pose with its own optical-flow sensor, which reads the carpet and does not slip like a wheel. With
`.arcAssist()`, the ghost drives by the Arc's pose while the Arc is alive, and by the robot's own pose when
it is not:

```java
CatalystGhost ghost = CatalystGhost.on(swerve)
        .arcAssist()
        .action("Intake", intake.run())
        .build();
```

On the Arc, `ghostd run --rio 10.TE.AM.2` publishes `Pose`, `State` and `Health` under
`/Catalyst/Ghost/Rebuilt/` every cycle (the Arc's `catalyst-ghostd` service does this once
`/data/catalyst/ghostd.conf` has `ENABLED=yes` and the robot's address).

**If the Arc dies, the ghost carries on.** The pose the ghost drives by is always the robot's own pose plus a
correction:

- **Arc alive and sure** (a new `Health` beat within 0.3 s, `ok`, position sigma at most 0.3 m and heading
  sigma at most 5°, state not `STOPPED`): the correction moves the pose to the Arc's, at most 1 m/s and 90°/s,
  so switching never makes the pose jump. The first fix is taken at once.
- **Arc gone or unsure** (unplugged, rebooting, burnt out mid-match): the correction is held where it was, and
  the ghost carries on with the robot's own odometry from the last good fix. Correcting a shove or wheel slip
  is then only as good as odometry and vision on the Systemcore, but the autonomous does not stop. A
  Driver Station warning says `[CatalystGhost] Arc lost`.
- **Arc back**: it is used again.
- An Arc pose more than 1.5 m from the pose in use is refused and counted, so a confused Arc cannot drag the
  robot across the field.

Published under `/Catalyst/CatalystGhost/Arc/`: `Mode` (`WAITING`, `ARC` or `FALLBACK`), `Correction`
(`[dx m, dy m, dθ deg]`) and `Rejected`. `ghost.arcAssist()` returns the assist for a dashboard.
`.arcAssist(nt, base)` reads another NetworkTables instance or topic base.

Covered by desktop tests: `ArcAssistTest` and, in `CatalystGhostTest`, a robot whose wheels slip by 15% that
finishes within 0.1 m with the Arc alive, and still finishes when the Arc dies 2 s into the run.

## Red alliance, and autoMirrored

A saved drive is in the Blue Alliance frame whichever alliance it was recorded on, so one recording serves both:
recording on red flips it as it is saved, and `auto(name)` is **turned around on the Red Alliance**. `startOf(name)`
says where to put the robot on the current alliance.

`autoMirrored(name)` is the same drive on the other side of the field, left for right, on the same alliance. One
recording through the left trench gives the auto through the right. **The actions stay the same**, so it suits a
robot that intakes and shoots along its centre line.

## Choosing acceleration and gains

| Setting | Default | Notes |
|---|---|---|
| `acceleration(m/s^2)` | 6 (`GhostLimits.DEFAULT_ACCELERATION`) | What the real robot holds, braking and cornering included. **Use the number it holds with a tired battery, not its best one.** The default is cautious, for a robot that has not been measured |
| `maxSpeed(m/s)` | the drivetrain's top speed | Run slower than the top speed |
| `gains(translationKp, headingKp)` | 4 and 5 | Correction per metre and per radian of error |
| `autoSeconds(s)` | 20 | Where a recording stops, and what a drive is checked against |
| `startTolerance(m, degrees)` | 0.5 m and 20 degrees | How far from the start the robot may be placed and still run |
| `directory(path)` | `ghosts/` in the deploy directory | Where drives are saved |

A **high acceleration** gives a faster drive, and the robot wheel-slips or the correction fights it. A **low** one
adds seconds to every drive. The log at saving tells how much was added: **a large number means the simulation was
quicker than the robot**, so either drive more gently or accept the slower run. Measure rather than guess: rehearse,
then read `worstError()` and `planSeconds()` against `seconds()`.

The limits are checked to be positive and finite, and a bad one is refused when the plan is built.

## The file format

Plain text, one line each, so a drive diffs in git and edits by hand. Poses are in the Blue Alliance frame, in
metres and degrees.

```
# catalyst-ghost 1
# pose,seconds,x,y,degrees   Blue Alliance frame, metres
pose,0.0000,1.5000,5.5000,180.000
pose,0.0200,1.5040,5.4998,180.012
# action,start,end,released|finished,name
action,1.2000,3.4000,released,intake
action,5.1000,5.4000,finished,shoot
```

`released` is an action the driver let go of, such as an intake held down; `finished` is one that ended by itself,
such as a shot. The first line must be exactly the header: anything else is "not a ghost file". **A damaged file is
refused whole** and the message names the line, because half a route is not an autonomous.

## Limits

State these to the team before relying on it.

- **Tested on a desktop only, never on a robot.** Every number on this page is from the code and the desktop tests.
- **It can only be as accurate as the robot's pose.** The route is followed by pose. Wheel slip over a bump makes
  the pose wrong, and the robot follows the wrong pose faithfully. **Without vision to correct it, the robot ends
  up where its pose thinks it is, not where the driver was.** Use vision, and `facing` or `liningUpWith` at the
  shot.
- **The simulation's field does not include the bump or the trench unless the team's simulation models them.** If
  it does not, the driver drove through them at a speed the simulated robot could, and the real robot cannot. Drive
  those parts of the recording at a speed the real robot manages.
- **Actions that need the drivetrain (auto-aim) cannot be registered.** Use `facing` to aim live.
- **Waits use up autonomous time, and it does not speed up to win the time back.** A shot that waits 2 s for the
  flywheel is 2 s later for the rest of the drive. `check` compares the planned length only, so a drive that
  just fits can still be cut off if it waits. `REPLAN` wins back only time a hit gave it, never by hurrying.
- **Nothing on the field is sensed.** After a hit, `RETURN` drives straight back to the route and `REPLAN` keeps
  within 0.15 m of the robot's own distance from it, but neither sees a robot or a field element in the way.
- **Getting a new drive onto the robot needs a deploy.** The drives are read from the deploy directory's
  `ghosts/` folder, so a drive made in the simulation reaches the robot with the next deploy. **Recording on
  the robot itself has not been tried.** If you do, copy the `.ghost` file back into the project before the next
  deploy, which may replace that folder.
- **A pose reset during a recording spoils the take** and is refused. Record it again.
- A recording is limited to the autonomous length.
