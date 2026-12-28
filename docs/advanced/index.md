---
layout: default
title: Advanced
nav_order: 5.5
has_children: true
---

# Advanced Features
{: .no_toc }

Competition-tested algorithms and utilities that successful teams build in-house every season.
{: .fs-6 .fw-300 }

## Table of contents
{: .no_toc .text-delta }

1. TOC
{:toc}

---

## Robot Identity

One line in `RobotContainer`, and the robot publishes its own spec sheet on NetworkTables:

```java
RobotIdentity.declare("Ratchet");
```

Team number, season, which robot controller this is with its serial and image, the Catalyst and WPILib
versions, the brownout threshold, the CAN inventory, the gyro — and, as soon as a `SwerveSubsystem`
exists, drivetrain type, module count and positions, track width, wheelbase, odometry rate and top
speed. None of that is a parameter: anything passed in can drift, and a team that regears the drive
and forgets to edit an identity block would publish last month's robot with this month's confidence.

Since v1.11.0 the sheet also says which parts of Catalyst the robot runs — Autopilot, Strategist,
Sequence, Goal Director, Physics Core — each recorded by the component that built it rather than
declared.

A fact Catalyst does not know is absent from the wire. Not zero, not `-1`, not an empty string.

The full guide, including the builder for the facts nothing can measure and the complete key list, is
in **[Robot Identity](robot-identity.html)**.

---

## Horizon (2.5.0, unreleased): pick and place, Catalyst Core, fault isolation and reflexes

{: .note }
These pages describe Catalyst Horizon, the 2.5.0 line, which is not released. The published vendordep still
installs 2.0.1.
All of it is covered by desktop tests and none of it has run on a robot.
[What's new in Horizon]({% link horizon.md %}) is the overview.

- **[Pick and Place]({% link advanced/pick-and-place.md %})**: collision-free superstructure motion
  (`ReachPlanner`, and `ReachGroup` inside a `Superstructure`), scoring-target selection with hysteresis,
  scoring as one command (`Scorer`, `PlacementCommands.score`), and possession sensing and handoff, with
  `PossessionCore.publishAs` publishing what a mechanism holds.
- **[Catalyst Ghost]({% link advanced/ghost.md %})**: drive the robot once in simulation or on a practice
  field, and run that drive as the autonomous: the same curve, the same lineup, and every action where the
  driver did it, slowed to what the robot can do and waiting for it when it falls behind. Original idea:
  Louis Sheng, FRC team 5805.
- **[Arc Jobs]({% link advanced/arc-jobs.md %})**: hand path planning, CAN health and logging to a Catalyst
  Arc's job service (`ArcJobs`), and carry on without it: a call while the Arc is away fails at once, and every
  call sent ends in an answer, an error or a timeout. *Added 2026-12-28 for the Catalyst Arc (CatalystLinux 1.8.0).*
- **[Catalyst Core]({% link advanced/catalyst-core.md %})**: the loop kernel, which reads each device once
  per loop.
- **[Fault Isolation]({% link advanced/fault-isolation.md %})**: one part of the program throwing does not
  stop the rest, and every survived failure is logged as a bug.
- **[Run Reports]({% link advanced/run-reports.md %})**: one JSON file per run, and
  `tools/catalyst-run-report.py` to read them.
- **[Catalyst React]({% link advanced/react.md %})**: reflexes. When a condition holds long enough, take a
  bounded, undoable action; one per group by priority; every engagement in telemetry and the run report.
- **[Catalyst Linux handheld]({% link advanced/catalyst-linux.md %})**: what the pocket handheld reads from
  a robot, the Agent routes and NetworkTables names this library keeps in place for it.
- **catalyst-agent 2.1.0**: the [Systemcore agent]({% link advanced/systemcore.md %}#running-catalyst-on-the-systemcore-itself)
  serves match logs and run reports (`/api/logs`, `/api/logs/<name>`, `/api/runs`, `/api/runs/<name>`),
  and lists its routes in `/api/health`. The released 2.0.1 line ships agent 2.0.3.
- **[Qualifying Horizon (2.5.0) on a robot]({% link testing/qualifying-2-5.md %})**: what to check on a
  robot before trusting any of the above.
- **[The robot bundle]({% link advanced/systemcore.md %}#building-the-robot-without-gradlerios-deploy-the-robot-bundle)**:
  build a robot program without GradleRIO's deploy.

---

## StateSpaceController

Optimal control using LQR (Linear Quadratic Regulator) + Kalman filter for mechanism control. This is the in-house approach successful teams use for precise mechanism control — it automatically computes optimal gains and provides lag-free noise rejection.

**Advantages over PID:**
- LQR automatically computes optimal gains given error and effort constraints
- Kalman filter provides lag-free noise rejection (vs. moving average which adds lag)
- Model-based: changes in gear ratio or motor count auto-adjust gains

### Velocity Control (Flywheels)

```java
StateSpaceController.Velocity flywheelController = StateSpaceController.createFlywheel(
    DCMotor.getKrakenX60(1), 0.01, 1.5,  // motor, MOI, gearing
    3.0,    // model std dev (how much we trust the model)
    0.01,   // encoder std dev (how much we trust the encoder)
    8.0,    // max acceptable velocity error (rad/s)
    12.0    // max voltage
);

// In periodic:
flywheelController.setReference(targetVelocityRadPerSec);
flywheelController.correct(encoderVelocityRadPerSec);
flywheelController.predict(0.020);
motor.setVoltage(flywheelController.getVoltage());
```

### Position Control (Elevators, Arms)

```java
StateSpaceController.Position elevatorController = StateSpaceController.createElevator(
    DCMotor.getKrakenX60(2), 5.0, 0.0254, 10.0,  // motor, mass, drumRadius, gearing
    0.05,   // position model std dev
    3.0,    // velocity model std dev
    0.001,  // encoder position std dev
    0.01,   // encoder velocity std dev
    0.02,   // max acceptable position error (m)
    0.4,    // max acceptable velocity error (m/s)
    12.0    // max voltage
);

// In periodic:
elevatorController.setReference(targetPosition, targetVelocity);
elevatorController.correct(encoderPosition, encoderVelocity);
elevatorController.predict(0.020);
motor.setVoltage(elevatorController.getVoltage());
```

### Factory Methods

| Method | Use Case |
|--------|----------|
| `createFlywheel()` | Velocity control from motor model |
| `createFlywheelFromGains()` | Velocity control from SysId kV/kA |
| `createElevator()` | Position control for linear mechanisms |
| `createArm()` | Position control for single-jointed arms |
| `createPositionFromGains()` | Position control from SysId kV/kA |

---

## MotionConstraintCalculator

Physics-based motion constraint calculator that computes realistic max velocities, accelerations, and torques from motor specifications and mechanism geometry. Useful for setting Motion Magic constraints that match actual motor capabilities.

### Elevator Constraints

```java
var constraints = MotionConstraintCalculator.elevator(
    MotorType.KRAKEN_X60, 2,      // motor type, motor count
    10.0,                          // gear ratio
    0.0254,                        // drum radius (1 inch)
    5.0,                           // mass (kg)
    40.0                           // current limit (amps)
);

// Use the computed values
double cruiseVelocity = constraints.maxVelocityRotations * 0.8; // 80% of max
double acceleration = constraints.maxAccelerationRotations * 0.6;
double gravityFF = constraints.gravityFF; // voltage to hold position
```

### Arm Constraints

```java
var armConstraints = MotionConstraintCalculator.arm(
    MotorType.KRAKEN_X60, 1,   // motor type, count
    50.0,                       // gear ratio
    0.5,                        // arm length (m)
    3.0,                        // mass (kg)
    40.0,                       // current limit (amps)
    130.0                       // range of motion (degrees)
);

double peakGravityFF = armConstraints.peakGravityFF; // at horizontal
double travelTime = armConstraints.fullTravelTime;    // estimated full-range time
```

### Flywheel Constraints

```java
var fwConstraints = MotionConstraintCalculator.flywheel(
    MotorType.KRAKEN_X60, 2, 1.5, 0.01, 40.0, 0.05
);

double maxRPS = fwConstraints.maxVelocityRPS;
double spinUpTime = fwConstraints.spinUpTime90Percent;
double surfaceSpeed = fwConstraints.surfaceSpeedMPS;
```

---

## SignalProcessor

Advanced signal processing filters for sensor data conditioning, providing better alternatives to simple moving averages.

### ExponentialMovingAverage

Responds faster than a simple moving average while still smoothing noise:

```java
// From alpha (0.1 = heavy smoothing, 0.9 = light)
var ema = new SignalProcessor.ExponentialMovingAverage(0.3);

// From time constant (more intuitive)
var ema2 = SignalProcessor.ExponentialMovingAverage.fromTimeConstant(0.1, 0.020);

double filtered = ema.calculate(rawSensorValue);
```

### MedianFilter

Removes impulse noise (spikes) while preserving edges — use for sensors with occasional outliers:

```java
var median = new SignalProcessor.MedianFilter(5); // 5-sample window
double cleaned = median.calculate(noisySensor);
```

### LowPassFilter

First-order IIR filter specified by cutoff frequency:

```java
var lowPass = new SignalProcessor.LowPassFilter(10.0, 0.020); // 10 Hz cutoff
double smooth = lowPass.calculate(rawValue);
```

### CompositeFilter

The recommended approach for noisy FRC sensors — chains median (removes spikes) then low-pass (smooths):

```java
var filter = new SignalProcessor.CompositeFilter(5, 10.0, 0.020);
double result = filter.calculate(noisySensor); // spike-free + smooth
```

### RateOfChange

Calculates the derivative of a signal with built-in smoothing:

```java
var rateCalc = new SignalProcessor.RateOfChange(0.3); // smoothing alpha
double velocity = rateCalc.calculate(position, Timer.getTimestamp());
```

---

## PoseHistory

Temporal pose tracking with interpolation for latency compensation. Stores timestamped poses and provides interpolated lookups at arbitrary past timestamps.

```java
PoseHistory history = new PoseHistory(1.5); // 1.5 seconds of history

// In periodic:
history.addSample(drive.getPose());

// Get pose at a past timestamp (for vision latency compensation):
Pose2d pastPose = history.getPoseAtTime(visionTimestamp);

// Velocity estimation from pose differences:
double speed = history.getTranslationalVelocity();       // m/s
Translation2d velVector = history.getVelocityVector();     // (vx, vy)
double angularVel = history.getAngularVelocity();          // rad/s

// Distance and heading change since a past time:
double distTraveled = history.getDistanceSince(startTimestamp);
double headingChange = history.getHeadingChangeSince(startTimestamp);
```

---

## DynamicAutoBuilder

Runtime path generation using PathPlanner's on-the-fly capabilities. Generates paths at runtime from the robot's current position to target poses for adaptive autonomous routines.

{: .note }
Requires PathPlanner's `AutoBuilder` to be configured first (done automatically by `SwerveSubsystem`).

### Pathfind to a Pose

```java
PathConstraints constraints = DynamicAutoBuilder.defaultConstraints(3.0, 2.0);
Command driveTo = DynamicAutoBuilder.pathfindToPose(
    new Pose2d(5.0, 2.0, Rotation2d.fromDegrees(0)), constraints);
```

### Pathfind Then Follow a Pre-made Path

```java
Command autoScore = DynamicAutoBuilder.pathfindThenFollowPath("ScorePath", constraints);
```

### Generate Path Through Waypoints

```java
Command complexPath = DynamicAutoBuilder.generatePath(
    drive::getPose,                  // current pose supplier
    List.of(
        new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(45)),
        new Pose2d(5.0, 4.0, Rotation2d.fromDegrees(90))
    ),
    constraints,
    Rotation2d.fromDegrees(90),      // end heading
    0.0                              // end velocity (0 = stop)
);
```

### Alliance Mirroring

```java
// Automatically mirrors for red alliance
Pose2d scorePose = DynamicAutoBuilder.alliancePose(
    new Pose2d(2.0, 5.5, Rotation2d.fromDegrees(0))
);

// Manual mirror
Pose2d redPose = DynamicAutoBuilder.mirrorForRed(bluePose);
```

---

## Enhanced Swerve Drive

The `SwerveSubsystem` includes several advanced drive features:

### Skew Correction

Pose exponential discretization — corrects translation skew during combined translation and rotation:

```java
drive.setSkewCorrectionEnabled(true);
```

### Slew Rate Limiting

Smooth acceleration/deceleration profiles to prevent wheel slip:

```java
// Two arguments: translation rate, rotation rate. Acceleration and braking share the
// translation rate.
drive.enableSlewRateLimiting(3.0, 6.0);   // 3 m/s per second, 6 rad/s per second

// Three arguments: acceleration and braking split, plus rotation.
drive.enableSlewRateLimiting(2.0, 5.0, 6.0);   // accelerate at 2, brake at 5, rotate at 6
```

Read the two-argument form carefully: the second number is the **rotation** rate, not a decel rate,
so `enableSlewRateLimiting(2.0, 5.0)` limits rotation to 5 rad/s per second and still accelerates and
brakes at the same 2 m/s per second. A decel rate only exists in the three-argument overload, and
there is no one-argument overload at all — pass one number and it will not compile.

### Snap-to-Angle

Auto-snap to predefined angles when the robot heading is within tolerance:

```java
drive.setSnapToAngles(
    new double[]{0.0, 90.0, 180.0, 270.0}, // snap angles
    5.0                                      // tolerance (degrees)
);
```

### Advanced Drive Command

Combines deadband, slew limiting, heading lock, snap-to-angle, skew correction, and speed multiplier into one optimized drive command:

```java
drive.setDefaultCommand(drive.advancedDrive(
    () -> -driver.getLeftY(),
    () -> -driver.getLeftX(),
    () -> -driver.getRightX(),
    0.05                          // deadband
));
```

### Slow Mode

Toggle slow mode for precise alignment:

```java
drive.setSpeedMultiplier(0.3); // 30% speed
driver.leftBumper().whileTrue(drive.slowModeWhileHeld(0.3));
```

### Auto-Align Drive

Drive normally while auto-rotating to face a target:

```java
driver.rightBumper().whileTrue(drive.autoAlignDrive(
    () -> -driver.getLeftY(),
    () -> -driver.getLeftX(),
    () -> targetHeadingDegrees,
    0.05
));
```

---

## Enhanced Vision

The `VisionSubsystem` includes additional filtering capabilities:

- **Ambiguity-scaled standard deviations** — higher ambiguity = less trust
- **High-speed rejection** — ignores vision measurements when driving fast
- **Heading divergence filtering** — rejects single-tag poses that disagree with the gyro
- **Kalman innovation tracking** — logs the innovation norm for tuning

```java
VisionConfig.builder()
    .addLimelight("limelight-front", frontCameraPose)
    .baseXYStdDev(0.5)                    // expected XY error at 1 m off one tag (default 0.5)
    .baseRotStdDev(0.9)                   // expected heading error in radians (default 0.9)
    .xyDistanceScaling(1.0)               // xyStdDev = base * (1 + distance^2 * scaling)
    .rotDistanceScaling(1.5)              // heading degrades faster with distance than XY does
    .singleTagRotDistanceThreshold(4.0)   // past 4 m, a single tag's heading is ignored outright
    .rejectDuringHighSpeed(3.0)           // reject when > 3 m/s
    .maxHeadingDivergence(15.0)           // reject if heading disagrees > 15 deg
    .fieldDimensions(16.54, 8.07)         // REBUILT 2026 bounds
    .build();
```

---

## Enhanced SuperstructureCoordinator

{: .note }
**Start with [the state machine guide](statemachine.html) instead.** As of v1.2.0 the
`frc.lib.catalyst.statemachine` package supersedes everything in this section: it accepts all ten
Catalyst mechanism types plus your own subsystems, enforces a legal-transition graph, and logs
every decision it makes. The features below are the coordinator's versions of the same ideas —
collision zones become interlocks, transition rules become per-edge staging — and the section is
kept because `SuperstructureCoordinator` is deprecated but frozen, so code written against it
still works.

The state machine coordinator now supports the advanced patterns successful teams build in-house:

### Collision Zones

Define unsafe mechanism configurations to prevent physical collisions:

```java
superstructure.addCollisionZone("ElevatorArmConflict",
    () -> elevator.getPosition() < 0.3 && arm.getAngle() > 45.0
);
```

### Timeouts

Safety timeout that automatically stops transitions:

```java
superstructure.withTimeout(3.0); // 3 second transition timeout
```

### Entry/Exit Actions

Run code when entering or leaving a state:

```java
superstructure.defineState("SCORE_HIGH")
    .setLinear("elevator", 1.1)
    .setRotational("arm", 95.0)
    .onEntry(() -> leds.setSolidColor(Color.GREEN))
    .onExit(() -> leds.setSolidColor(Color.BLUE))
    .done();
```

### Conditional Transitions

Only transition if a condition is met:

```java
superstructure.transitionToIf("SCORE_HIGH",
    () -> intake.hasGamePiece());
```

### Telemetry

Automatic NetworkTables publishing of current state, target state, transition progress, and collision zone status.

---

## Enhanced LED Patterns

Eight new pattern commands beyond the original set:

| Pattern | Description |
|---------|-------------|
| `fire()` | Realistic fire/flame animation |
| `gradient(color1, color2)` | Static two-color gradient |
| `scrollingGradient(color1, color2, speed)` | Moving gradient wave |
| `strobe(color, hz)` | High-frequency flashing |
| `larsonScanner(color, width, speedHz)` | Cylon/KITT-style scanner; `speedHz` is back-and-forth cycles per second and is not optional |
| `dynamicProgress(color, progress)` | Dynamic progress bar (0-1) |
| `statusIndicator(readyColor, notReadyColor, condition)` | Whole strip in one of two colours, picked each loop by a `BooleanSupplier` |
| `alignmentIndicator(color, progress)` | Auto-alignment visual feedback |

```java
// Fire effect for celebration
leds.fire();

// Show scoring progress
leds.dynamicProgress(Color.GREEN, () -> elevator.getPosition() / 1.2);

// Alignment feedback for driver
leds.alignmentIndicator(Color.GREEN, () -> alignProgress);
```
