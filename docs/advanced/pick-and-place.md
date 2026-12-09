---
layout: default
title: Pick and Place
parent: Advanced
nav_order: 13
---

# Pick and Place
{: .no_toc }

Collision-free superstructure motion, scoring-target selection, and knowing whether the robot holds a game piece.
{: .fs-6 .fw-300 }

## Table of contents
{: .no_toc .text-delta }

1. TOC
{:toc}

---

{: .warning }
> **This page describes Catalyst Horizon (2.5.0), which is not released.** The published vendordep still installs
> 2.0.1, and none of the classes below are in it. They are on the `next/2.x-major` branch and build only
> from source. Do not plan a robot around them yet.
>
> **None of this has run on a robot.** The three packages are pure logic with the clock and every
> measurement passed in, and they are covered by desktop unit tests with simulated joints and sensors.
> A desktop test shows the logic does what it says; it does not show your arm clears your intake.

## What this is

A pick-and-place game asks three things of a robot that are each easy to get nearly right:

1. **Move the superstructure without hitting yourself.** The order the elevator and arm move in used to be
   written by hand per transition, and a forgotten edge was found by the robot.
2. **Choose where to score, and keep to the choice.** Dozens of targets at several heights, and a robot
   between two of them whose costs differ by less than its pose noise.
3. **Know whether you are holding the piece.** A beam break that chatters, a distance sensor that freezes, a
   current spike at start-up that looks like a pickup.

Catalyst 2.5.0 adds three packages under `frc.lib.catalyst.placement`, one for each, plus a way to plug the
first into the state machine:

| Package | Question it answers |
|---|---|
| `placement.reach` | How do these joints get from here to there without touching anything? |
| `placement.target` | Which target do I go for, how do I approach it, and may I release now? |
| `placement.possession` | Do I hold a piece, and did the handoff to the next mechanism work? |
| `statemachine.mech.ReachGroup` | The reach planner, inside a `Superstructure`. |

Nothing in `placement` touches hardware, and the planning and decision classes do not touch the scheduler
either. Every reading and the clock are arguments, which is why a whole match of decisions can run in a unit
test. The places that do meet the command scheduler are `ReachCommands` and `PlacementCommands`, which build
commands, and `ReachGroup`, which plugs into `Superstructure`. The one that writes to NetworkTables is
`PossessionCore`, and only after `publishAs(name)`.

---

## Reach: collision-free motion

### Why not draw a straight line

Catalyst mechanisms each run their own motion profile, so two joints sent to new setpoints together do not
move in proportion. A route that is safe along its centre line is only safe on a robot whose arm and
elevator happen to be equally quick. `ReachPlanner` therefore guarantees something stronger: between
consecutive waypoints, **every grid cell in the box they span is free**, not just the cells on the straight
line. In the 2.5.0 test that carries an arm past an intake, the closest approach stays above the requested
2 cm margin at every simulated loop, in both directions, at three elevator-to-arm speed ratios spanning
200:1. That is a simulated result, not a measurement of a robot.

What it does not guarantee: anything narrower than a grid cell, overshoot past a setpoint, or anything the
checker does not know about. Leave margin for those.

### The pieces

| Class | Job |
|---|---|
| `ReachSpace` | The joint space: which joints, their ranges, a grid resolution and a top speed each. At most `ReachSpace.MAX_JOINTS` (4) joints and `ReachSpace.MAX_CELLS` (2,000,000) cells. |
| `ReachChecker` | `boolean isFree(double[] q)`. Your own rule for which configurations are safe. |
| `ReachModel` | A side-view geometric model of the mechanism and what it can hit. `ReachPlanner.forModel` turns it into a checker. |
| `ReachPlanner` | Searches the joint space and returns a `ReachPath`. |
| `ReachPath` | The result: a status, the waypoints, an estimated time, and a reason when there is no route. |
| `ReachFollower` | Each loop, picks the furthest waypoint that is safe to head for from where the joints actually are. |
| `ReachRunner` | Binds a follower to position getters and setpoint outputs, and plans again when the mechanism is knocked off its path. |
| `ReachCommands` | Turns a runner move into one command. |

A point in the space is a `double[]` with one value per joint, in the order the joints were added and in the
units the robot code already uses for that mechanism: metres for an elevator, degrees for an arm if that is
what the arm's setpoint takes. The planner never converts units.

### Describing the mechanism

`ReachModel` is a side view in metres, `x` forward and `y` up. The chain is built like a turtle drawing: it
has a position and a heading, and each element moves or turns it. Angles are counter-clockwise from `+x`.

```java
ReachModel model = ReachModel.builder()
    .at(0.10, 0.20).facingDegrees(90)                       // elevator base, pointing up
    .prismatic("elevator", 0.0, 1.20, 0.02, 1.5)            // metres, m/s
    .turnDegrees(-90)                                       // arm zero is horizontal, forward
    .revoluteDegrees("arm", -80, 100, 2.0, 220)             // degrees, deg/s
    .link("arm", 0.55, 0.03)                                // 55 cm bar, 3 cm half-thickness
    .disc("claw", 0.0, 0.0, 0.09)                           // end effector at the bar's tip
    .box("intake", 0.30, 0.00, 0.50, 0.40)
    .floor(0.0)
    .keepIn(-0.60, 0.0, 0.85, 1.95)
    .build();

ReachPlanner planner = ReachPlanner.forModel(model, 0.03);   // 3 cm of margin
```

The builder's `prismatic` and `revolute` / `revoluteDegrees` take `(name, min, max, resolution, maxSpeed)`.
`maxSpeed` is only used to compare routes, so the planner can prefer the one that takes less time. A joint
added with `revoluteDegrees` takes degrees everywhere, so the numbers match the arm's own setpoints.

`link` is a rounded bar, `disc` is something fixed to the chain that does not move it on (an end effector,
a carried piece, a motor that sticks out), `box` is a fixed rectangle nothing moving may touch, `floor` is a
box that covers everything at or below a height, and `keepIn` is the rectangle every moving part must stay
inside. A 2D model cannot see a part that passes beside another rather than through it; leave those pairs
out with `allowContact(a, b)`. Rigid bodies joined by a joint are never checked against each other.

The second argument to `ReachPlanner.forModel` is the margin in metres on top of the distance half a grid
cell of motion can cover. Use it for overshoot, flex and build tolerance.

**Resolution is the honest part.** The planner tests each grid cell by its centre, so anything narrower than
a cell can be missed. Choose a resolution the mechanism can actually hold, a centimetre or two and a degree
or two.

If you already know your rule, skip the geometry and give the planner a checker directly:

```java
ReachSpace space = ReachSpace.builder()
    .joint("elevator", 0.0, 1.2, 0.02, 1.5)
    .joint("arm", -80, 100, 2.0, 220)
    .build();

// The arm may not be below 30 degrees while the elevator is under 0.3 m.
ReachPlanner planner = new ReachPlanner(space, q -> !(q[0] < 0.3 && q[1] < 30));
```

A checker must give the same answer every time until you call `planner.invalidate()`, because the planner
asks about each cell at most once and remembers the answer.

### Planning

```java
ReachPath path = planner.plan(new double[] {0.0, 90.0}, new double[] {0.95, -35.0});
if (path.found()) {
    for (double[] waypoint : path.waypoints()) { /* ... */ }
} else {
    System.out.println(path.status() + ": " + path.reason());
}
```

`ReachPath.Status` is one of `FOUND`, `START_BLOCKED` (the start is in collision and nothing free is close
enough to escape to), `GOAL_BLOCKED`, `NO_ROUTE`, `BUDGET_EXCEEDED` (the search hit the limit set by
`planner.maxExpansions(...)`) and `INVALID` (a value was not a finite number).

Each cell is checked once and remembered, so the first plan through a region pays for the geometry and later
plans do not. Call `plan` from robot init for the moves you know about if the first one must not cost a loop
overrun. A planner is not thread-safe.

### Following the plan on real mechanisms

`ReachRunner` knows a mechanism only as a number to read and a number to write, so it works with a
`LinearMechanism`, a `RotationalMechanism`, or a subsystem of your own. The constructor takes the planner and
one tolerance per joint, "how close counts as arrived", in the joint's own unit.

```java
ReachRunner reach = new ReachRunner(planner, new double[] {0.02, 2.0})
    .joint("elevator", elevator::getPosition)
    .joint("arm",      arm::getAngle);

reach.request(0.95, -35);   // plan from where the joints are now, and start
reach.periodic();           // once per loop while the move runs
reach.arrived();            // true when every joint is within tolerance of the goal
```

`ReachFollower` releases the arm the moment the elevator clears, instead of waiting at each corner, because
each loop it heads for the furthest waypoint that is safe from where the joints actually are.

If the mechanism is knocked off its path, `ReachRunner` plans again, up to `maxReplans` times for one request
(default 3). After that it holds, and `blocker()` says so. `finished()` is true when there is nothing more
the request will do: it arrived, it was refused, or it gave up. `blocker()` is empty when nothing is wrong.

A refused request moves nothing. It does not fall back to a straight line.

### One command: `ReachCommands.moveTo`

`LinearMechanism.track(DoubleSupplier)` is new in 2.5.0, so an elevator can follow a computed setpoint the
way `RotationalMechanism.track` already lets an arm. Together with `ReachRunner.setpoint(name)` that makes a
collision-free move one thing to bind to a button:

```java
controller.y().onTrue(ReachCommands.moveTo(reach, new double[] {0.95, -35},
    elevator.track(reach.setpoint("elevator")),
    arm.track(reach.setpoint("arm"))));
```

The command plans when it starts, runs each tracking command against the runner's setpoints, and ends when
`runner.finished()` is true. It requires whatever the tracking commands require, so it takes the elevator and
the arm away from anything else while it runs. Check `reach.arrived()` afterwards to tell "arrived" from
"refused". A refused request ends the command on its first loop without giving the mechanisms a new target.

To act on the difference, use `moveToOrElse`:

```java
ReachCommands.moveToOrElse(reach, new double[] {0.95, -35},
    scoreCommand,        // runs only if the move arrived
    rumbleCommand,       // runs if it was refused or gave up
    elevator.track(reach.setpoint("elevator")),
    arm.track(reach.setpoint("arm")));
```

That is how to write "go there, then score" so a refused move does not score from wherever the mechanism
happens to be. If the whole command is interrupted, neither follow-up runs.

---

## Reach inside the state machine: `ReachGroup`

If you already have a [`Superstructure`]({% link advanced/statemachine.md %}), you do not need to write the
runner and the commands yourself. `ReachGroup` plugs the planner into the state machine's bindings.

A state still says where the elevator and the arm end up. The group reads where every joint is, plans a route
to the state's goals, and feeds each mechanism the waypoint to chase this loop. The hand-written
`edge(...).stage(...)` that existed only to keep the arm out of the chassis is no longer needed.

### Binding joints

Make one group per planner, giving one path tolerance per joint in the planner's joint order. Then bind the
joints with `group.linear(...)`, `group.rotational(...)` or `group.joint(...)` where you would have used
`Mechanisms.linear` and `Mechanisms.rotational`, and pass the result to the builder's `bind` as usual:

```java
ReachGroup reach = new ReachGroup(planner, 0.02, 2.0);   // one path tolerance per joint

var b = Superstructure.builder(SuperState.class, "Superstructure");
Handle<LinearGoal>     elevator = b.bind("elevator", reach.linear("elevator", elevatorMech));
Handle<RotationalGoal> arm      = b.bind("arm",      reach.rotational("arm", armMech));

// states, edges and everything else are written the same way as without the group
```

The name passed to `linear` and `rotational` is the joint's name in the planner's `ReachSpace`. An unknown
name, or binding the same joint twice, throws `IllegalArgumentException`.

- `reach.linear(joint, LinearMechanism)` is an elevator or slide, in metres.
- `reach.rotational(joint, RotationalMechanism)` is an arm, pivot or wrist, in degrees.
- `reach.joint(joint, binding, position, target, tracker)` is any position-controlled mechanism: the
  mechanism's ordinary binding, a supplier for where it is, a function from a goal to the position it asks
  for (NaN when the goal names none), and a function that makes a command following a changing setpoint,
  such as `LinearMechanism::track`.

Nothing else in the builder changes, and **`Superstructure` steps the group by itself** once a loop, before
any command runs. `Superstructure.reachGroups()` lists the groups it found behind its bindings. A machine
built directly on `StateMachineCore` rather than `Superstructure` has to call `group.update()` itself.

### When the goal is unreachable

If the planner refuses, the group does not make the move:

- Every joint it controls **holds where it was**. The positions are latched once per refusal, so a loaded
  arm does not creep down half a second at a time.
- It never falls back to driving the joints straight to their goals. The straight line is the move the
  planner was added to prevent.
- The reason is available as `group.blocker()`, and the binding's note starts with `reach: `, which the state
  machine shows as the blocker for the transition. The state machine's own deadline then reports the
  transition as stuck.
- A refused plan is tried again every half second, and at once when a goal changes.

A joint the state machine is not driving, because a driver has taken it over or the state released it, is
treated as an obstacle where it is. The other joints plan around it and plan again once it has moved.

Whether a state has been reached is still each mechanism's own measurement against the state's goal, with the
mechanism's own tolerance. The tolerances given to `ReachGroup` only decide when a waypoint counts as passed.

`update()` never throws. A planner or position supplier that fails leaves the joints holding, with the
failure as the blocker.

Other queries: `group.following()` (true while following a planned path), `group.path()`, `group.plans()`
(how many times the planner has been asked) and `group.planner()`.

This is tested with stand-in joints and a wall between them, and through a real `Superstructure` on the
scheduler, on a desktop. It has not run on a robot.

---

## Target: choosing where to score

All of `placement.target` is pure logic. The package's own sketch of a robot loop:

```java
// once
ScoringMap map = ScoringMap.builder()
        .addRing(ScoringMap.ring(new Translation2d(4.489, 4.026), 1.30, 6)
                .idPrefix("reef").lateralOffsets(0.164, -0.164).valueByLevel(2, 3, 4, 5))
        .build()
        .forAlliance(isRed);
TargetOccupancy occupancy = new TargetOccupancy();
TargetSelector selector = new TargetSelector(map, occupancy);
PlacementGate gate = new PlacementGate();
ApproachPlanner.Limits limits = ApproachPlanner.Limits.of(0.45);
ApproachPlanner.Phase phase = ApproachPlanner.Phase.PRE_ALIGN;

// every loop, with a piece in hand
TargetSelector.Selection pick = selector.select(now, pose, fieldVelocity,
        TargetSelector.Query.any().onlyLevel(elevatorLevel).preferGroup(operatorFace));
if (pick.changed()) {
    phase = ApproachPlanner.Phase.PRE_ALIGN;
    gate.reset();
}
if (pick.hasTarget()) {
    Pose2d goal = pick.target().robotPose();
    ApproachPlanner.Step step = ApproachPlanner.plan(phase, pose, goal, limits);
    phase = step.phase();
    drive.driveTo(step.goal());

    if (gate.update(now, pose, fieldVelocity, yawRate, goal, elevator.atGoal(), claw.hasPiece()).ready()) {
        claw.release();
        occupancy.markFilled(pick.target().id(), now);
    }
}
```

`drive.driveTo`, `elevator.atGoal()` and `claw.hasPiece()` are stand-ins for your own drivetrain and
mechanism code; they are not Catalyst methods.

### ScoringMap and ScoringTarget

A `ScoringTarget` is `(id, robotPose, level, group, value)`. The pose is the **robot's** pose when it
scores, heading included, not the position of the peg. That is the only form the selector, the approach
planner and the release gate can all use without knowing the robot's dimensions. `level` is a 0-based height
tier. `group` is what the target belongs to (empty for none), and `value` is points or a priority weight.

Author poses in **blue-alliance** coordinates and call `forAlliance(isRed)` to get the red view. Ids survive
the flip unchanged, so "the left branch of face 3 at level 2" has one name on both alliances.

`ScoringMap.builder()` takes single targets with `add(...)` and generated rings with `addRing(...)`.
`ScoringMap.ring(centre, radiusMeters, faceCount)` describes a radially symmetric structure: faces evenly
spaced counter-clockwise, the robot scoring at the radius facing the centre. Refine the ring with
`firstFaceBearing`, `lateralOffsets` (positive is to the robot's left as it faces the structure), `levels`,
`valueByLevel` (which also sets the number of levels) and `idPrefix`.

A generated target is named `<prefix><face>.<slot>.<level>`, all 0-based, in group `<prefix><face>`. With the
prefix `"reef"`, `reef3.1.2` is face 3, the second lateral offset, level 2, in group `reef3`.

Lookups: `targets()`, `find(id)`, `contains(id)`, `inGroup(group)`, `atLevel(level)`, `size()`. A map is
immutable, so one can be shared by the selector, a dashboard and the tests.

### TargetOccupancy

Which targets are open. `markFilled`, `markBlocked` and `markReserved` each take the id and the time, and
the last two have an overload taking a duration after which the mark expires by itself. `clear(id)` and
`clearAll()` remove marks, and `state(id, now)` answers `OPEN`, `FILLED`, `BLOCKED` or `RESERVED`.

- `FILLED` is permanent until cleared.
- `BLOCKED` means this robot cannot reach it right now. It may expire, because a block nobody remembers to
  lift is a target lost for the rest of the match.
- `RESERVED` means **someone else** has claimed it, typically a partner. Do not reserve this robot's own
  choice here: the selector would see its own target as taken and leave it.

Only `OPEN` targets are offered to the selector. `revision()` goes up by one each time the answer changes,
so a dashboard can tell cheaply when to look again.

### TargetSelector

`select(nowSeconds, robotPose, fieldVelocity, query)` returns a `Selection` with the chosen target (or none),
its cost, the runner-up, a one-line reason for the log, whether the target changed since the last call, and
whether it is locked.

Lowest cost wins. With the default distance weight one unit of cost is one metre of travel, and the other
terms are expressed as metres of driving they are worth: distance, heading change, how directly the robot is
already moving toward the target, level, value, and bonuses for the query's preferred group or level. Ties
break by id, so the same inputs always give the same answer. Every weight is on `TargetSelector.Config`.

The selector holds its choice. A different target replaces it only when it has been cheaper by a margin,
continuously, for a dwell time (defaults 0.35 cost and 0.30 s, from `Config.hysteresis`). Noise gets through
neither test. The exceptions are deliberate:

- If the chosen target stops being legal (a partner filled it, it was blocked, the query no longer allows
  it), the switch happens in that call and the reason says what happened.
- The operator outranks the arithmetic. A preferred group or level is a large bias that takes effect in the
  call it changes in. `Query.preferTarget(id)` wins outright when that target is legal.
- `lock(id)` or `lockCurrent()` holds a target against cost, the query and the operator's preferences until
  `unlock()`. A lock releases itself if the target stops being open, because holding a robot on a target that
  cannot be scored on is the one thing a lock must not do.

A `Query` is immutable. `where(predicate)`, `onlyLevel` and `onlyGroup` are filters, and a target that fails
one is not legal. `preferGroup`, `preferLevel` and `preferTarget` are biases and never make a target illegal.
`useMap(newMap)` swaps the map when the alliance becomes known after construction; the choice and the lock
carry over because ids are the same on both sides.

### ApproachPlanner

A holonomic robot sent straight at a scoring pose from the side arrives sideways and scrapes along the
structure. `ApproachPlanner.plan(previousPhase, robotPose, targetPose, limits)` is the two-step fix: line up
at a pose backed off from the target (`Phase.PRE_ALIGN`), and only then drive in along the target's own
heading (`Phase.FINAL`). The caller holds the phase and feeds it back in; reset it to `PRE_ALIGN` on a new
target.

The two phases have hysteresis between them, so a robot exactly on a threshold is not told to go in, back
out and in again on alternate loops. `Limits.of(standoff)` uses: go in within 5 cm of the approach axis and
10 cm of the standoff, back out beyond 15 cm of the axis or 30 cm past the standoff.
`ApproachPlanner.preAlignPose(targetPose, standoff)` gives the backed-off pose by itself.

### PlacementGate

"May I release now?" `gate.update(now, robotPose, fieldVelocity, yawRate, targetPose, mechanismReady,
pieceHeld)` returns a `Verdict` with `ready()`, the first unmet condition as `blocker()`, a `reason()` with
numbers, and the signed errors. There is an overload without `pieceHeld` for a robot with no piece sensor,
which assumes the piece is held.

The position error is split along the target pose's heading and across it, each with its own tolerance; the
lateral one is usually the tighter. Every condition has to hold continuously for a dwell before the gate
opens, and any one failing starts the dwell again. `isReady(now)` stops being true once updates stop arriving.

Defaults from `PlacementGate.Config`: 5 cm along, 2 cm lateral, 2 degrees of heading, 0.15 m/s and 0.30 rad/s,
a 0.10 s dwell and a 0.10 s maximum age.

Blockers are reported in this fixed order (`PlacementGate.BLOCKER_ORDER`): `bad input`, `no piece`,
`lateral error`, `along error`, `heading error`, `linear speed`, `angular speed`, `mechanism not ready`,
`settling`. Naming one makes the log and the driver see one clear reason instead of a row of red lights.

### One attempt: `Scorer` and `PlacementCommands.score`

The loop above, with the parts that are easy to get nearly right done once. `Scorer` holds one attempt:
choose a target, line up, drive in, wait for the gate, release, and call the target filled only when the
piece is seen to leave.

```java
Scorer scorer = new Scorer(selector, occupancy, new PlacementGate(), ApproachPlanner.Limits.of(0.45));

controller.rightBumper().onTrue(PlacementCommands.score(PlacementCommands.Wiring.of(scorer)
        .pose(drive::getPose)
        .velocity(() -> { var v = drive.getFieldRelativeSpeeds(); return new Translation2d(v.vx, v.vy); })
        .yawRate(drive::getYawRateRadPerSec)
        .query(() -> TargetSelector.Query.any().onlyLevel(level))
        .mechanismReady(() -> elevator.atSetpoint(0.02))
        .holding(() -> held.holding())
        .driveTo(goal -> drive.driveTo(goal))
        .release(claw::setEjecting)
        .requiring(drive, claw)));
```

`drive.driveTo` and `claw.setEjecting` stand for your own code; `held` is the `Possession` that the
mechanism's `PossessionCore.update(now)` last returned, and its `holding()` stays true while releasing until
the piece is seen to leave. `release` is called every loop
with whether to eject, and with `false` when the command ends however it ends, so a cancelled attempt never
leaves a roller running.

What it does that the sketch leaves out:

- **A new target starts the approach over.** The phase goes back to `PRE_ALIGN` and the gate is reset.
- **The target is locked from the moment of release.** An operator changing the preferred face mid-release
  does not drive the robot off the target it is ejecting on. The lock is let go when the attempt ends.
- **Filled means the piece left.** The target is marked `FILLED` when `holding` goes false after the release,
  not when the release was asked for.

`scorer.outcome()` says how it ended:

| Outcome | When |
|---|---|
| `SCORED` | The piece left on the target, now marked filled |
| `NO_PIECE` | Nothing was held when it started, or the piece was lost on the way in |
| `NO_TARGET` | No target was legal for the query |
| `JAMMED` | Still holding `releaseSeconds` (1 s) after the release |
| `TIMED_OUT` | No release within `attemptSeconds` (8 s); the reason carries the gate's last blocker |

`scorer.last().reason()` is one line for the log or the driver: the approach while lining up, the gate's
blocker while it is closed, and how it ended. The limits are `new Scorer.Limits(attemptSeconds,
releaseSeconds)`. In the 2.5.0 tests a simulated robot two metres off and facing the wrong way lines up, drives
in, releases within 2 cm of the target and scores; a piece that will not leave ends `JAMMED` with the target
still open.

---

## Possession: holding a piece, and handing it on

### PieceSignal

One filtered source of evidence, updated every loop with its own `update` method. Each kind owns the
filtering its sensor needs, and each can answer `UNKNOWN` instead of guessing, so a broken sensor is left out
of the vote. A signal not updated for `PieceSignal.STALE_AFTER_SECONDS` (0.25 s) reads as unknown.

| Factory | Source | Role |
|---|---|---|
| `PieceSignal.beamBreak(name, riseSeconds, fallSeconds)` | A beam break or other boolean sensor that looks at the piece. | `TRUSTED`, weight 1 |
| `PieceSignal.distance(name, presentBelowMeters, hysteresisMeters)` | A time-of-flight or CANrange pointed where the piece sits. | `TRUSTED`, weight 1 |
| `PieceSignal.stall(name, debounceSeconds)` | A mechanism's own stall flag, such as a claw closing on something. | `ACQUIRE_ONLY`, weight 0.6 |
| `PieceSignal.currentSpike(name, thresholdAmps, freeSpeed, dipFraction, debounceSeconds, blankingSeconds)` | Sensorless: a roller's current and speed dip. | `ACQUIRE_ONLY`, weight 0.6 |

The sensorless signal needs the speed dip as well as the current because a motor starting from rest draws
stall current for a few loops with nothing in the intake. It also ignores everything for `blankingSeconds`
after the command goes from stopped to running or changes direction. Its speed input is the roller's
**measured** speed, which is why 2.5.0 adds `RollerMechanism.getVelocity()`: `getSpeed()` is the voltage
being applied, which does not drop when a piece loads the roller.

`as(role, weight)` changes a signal's role and weight. The three kinds are updated differently:

```java
beam.update(now, !beamBreakInput.get());                       // PieceSignal.Binary
range.update(now, distanceMeters);                              // PieceSignal.Range
spike.update(now, commandedOutput, statorAmps, rollerRps);      // PieceSignal.Current
```

### PossessionCore

Fuses any number of signals into one of five states: `EMPTY`, `ACQUIRING`, `HELD`, `RELEASING` and `LOST`.
`update(now)` returns a `Possession` with the state, a confidence, whether the answer is `degraded` (every
signal unknown, so the state is remembered rather than observed), how long it has been in that state, a
reason, and counts of acquisitions and drops. `Possession.holding()` is true for `HELD` and `RELEASING`.

The rules that matter:

- **Unknown signals do not vote.** If every signal is unknown, the state is retained and flagged degraded.
- **A sensorless signal can confirm a pickup but cannot un-confirm one.** An `ACQUIRE_ONLY` signal counts
  only while `commandIntake()` is in force, so a current spike during an eject is not a pickup, and its
  "absent" is never counted because current falls as soon as the piece is seated.
- **A piece that vanishes without a commanded release is `LOST`**, and counted as a drop. `LOST` is latched
  until `acknowledgeLoss()`, `seed(...)` or a new confirmation.
- **`commandRelease()` is the only way from `HELD` to `EMPTY` that is not a drop.**

Tell the core what the mechanism is doing with `commandIntake()`, `commandRelease()` and `commandIdle()`;
the intent stays in force until replaced. `seed(held)` states what is true without evidence, for a preload.
`PossessionCore.Config.defaults()` is a 0.6 confirm threshold, 0.06 s to confirm, 0.10 s to call a piece
gone, and a 0.5 s blind release.

`publishAs("Intake")` makes every `update` publish the decision under
`/Catalyst/Possession/<name>/`: `State`, `Holding`, `Confidence`, `Degraded`, `Reason`, `SecondsInState`,
`Acquisitions` and `Drops`. It is off unless called, so the core stays pure logic in tests. The name must be
plain (not blank, no `/`). These keys are API, held to the same rule as everything else the
[Catalyst Linux handheld]({% link advanced/catalyst-linux.md %}) reads.

### HandoffCore

Sequences a transfer from a giver to a receiver from what is observed each loop, never from elapsed time
alone: `POSITIONING` until both are in position, `TRANSFERRING` (only ever commanded on a loop in which both
are in position), `CONFIRMING` until the receiver holds and the giver is empty for a dwell, and `RESEATING`
between a failed attempt and the retry. It ends in `DONE` or a named failure: `TIMED_OUT`, `JAMMED` (both
report holding, so the piece is bridging the gap), `PIECE_LOST` (neither holds) or `ABORTED`.

```java
HandoffCore handoff = new HandoffCore();

HandoffCore.Step step = handoff.update(now, inIntake.holding(), inClaw.holding(),
        intakeArmAtHandoff, clawAtHandoff);
switch (step.giver()) {
    case FEED_OUT -> { intakePiece.commandRelease(); runRoller(-0.4); }
    case REVERSE  -> { intakePiece.commandIntake();  runRoller(0.4); }
    default       -> { intakePiece.commandIdle();    runRoller(0.0); }
}

handoff.start();   // when the driver asks and the intake holds a piece
```

`Step` carries the phase, an `Action` for each side (`HOLD`, `FEED_OUT`, `FEED_IN`, `REVERSE`, `STOP`), the
attempt number and a reason. `finished()`, `succeeded()` and `failed()` summarize it. Time is added up per
phase per attempt, so flickering inputs cannot restart a timeout and every handoff ends. `HandoffCore.Config`
sets the timeouts and the bounded re-seat retry.

`runRoller` above stands in for your own motor code.

### PieceInventory

For robots that carry more than one piece. Each named station has a capacity, the robot has a total
capacity, and pieces move only along declared paths:

```java
PieceInventory inventory = new PieceInventory(2)     // the game's possession limit
        .station("intake", 1)
        .station("hopper", 2)
        .path("intake", "hopper");

inventory.add("intake");                              // a piece entered
inventory.move("intake", "hopper");                   // a handoff completed
inventory.remove("hopper");                           // scored or dropped
```

Each of `add`, `remove`, `move` and `seed(station, count)` returns a `Change(accepted, reason)`. A change
that cannot be true is refused with a reason and changes nothing, so the count stays inside what is
physically possible, and the refusal itself says which sensor to distrust. Drive it from possession edges.

---

## What is and is not verified

- The reach planner's clearance, the selector's hysteresis, the gate's dwell and the possession rules are
  covered by unit tests under `src/test/java/frc/lib/catalyst/placement/` with simulated joints and sensors.
  `ReachGroup` has `ReachGroupTest` and, through a real `Superstructure`, `SuperstructureReachTest`.
  `Scorer` and `PlacementCommands` have `ScorerTest`, against a simulated holonomic robot.
- No part of it has run on a robot. Treat every tolerance, margin and default on this page as a starting
  point to be checked on your own mechanism.
  [Qualifying Horizon (2.5.0) on a robot]({% link testing/qualifying-2-5.md %}) lists what to check.
- A 2D side-view model sees only the plane it is drawn in.

## See also

- [State Machine]({% link advanced/statemachine.md %}): the `Superstructure` that `ReachGroup` plugs into.
- [Fault Isolation]({% link advanced/fault-isolation.md %}): what happens when code in this package throws
  inside a command.
