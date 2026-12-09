<p align="center">
  <img src="docs/assets/banner.svg" alt="FrcCatalyst Horizon: 2.0.1 installs today, Horizon 2.5.0 in development" width="100%"/>
</p>

<p align="center">
  <a href="https://github.com/TomAs-1226/FrcCatalyst/actions"><img src="https://img.shields.io/github/actions/workflow/status/TomAs-1226/FrcCatalyst/build.yml?style=for-the-badge&logo=github&label=Build" alt="Build status"/></a>
  <a href="https://github.com/TomAs-1226/FrcCatalyst/releases"><img src="https://img.shields.io/github/v/release/TomAs-1226/FrcCatalyst?include_prereleases&style=for-the-badge&logo=semanticrelease&label=Release&color=182034&labelColor=0b0f1a" alt="Latest release"/></a>
  <a href="https://tomas-1226.github.io/FrcCatalyst/"><img src="https://img.shields.io/badge/Docs-Horizon-182034?style=for-the-badge&logo=readthedocs&labelColor=0b0f1a" alt="Documentation"/></a>
  <a href="https://github.com/TomAs-1226/FrcCatalyst/blob/main/LICENSE"><img src="https://img.shields.io/github/license/TomAs-1226/FrcCatalyst?style=for-the-badge&label=License&color=182034&labelColor=0b0f1a" alt="License"/></a>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/WPILib-2027.0.0--alpha--7-182034?style=flat-square&labelColor=0b0f1a" alt="WPILib 2027.0.0-alpha-7"/>
  <img src="https://img.shields.io/badge/Systemcore%20OS-beta%2014-e94560?style=flat-square&labelColor=0b0f1a" alt="Systemcore OS beta 14"/>
  <img src="https://img.shields.io/badge/Java-25-182034?style=flat-square&logo=openjdk&labelColor=0b0f1a" alt="Java 25"/>
  <img src="https://img.shields.io/badge/Phoenix%206-26.70.0--alpha--2-182034?style=flat-square&labelColor=0b0f1a" alt="Phoenix 6 26.70.0-alpha-2"/>
  <img src="https://img.shields.io/badge/LimelightLib-2.0.0--beta9--alpha7-182034?style=flat-square&labelColor=0b0f1a" alt="LimelightLib 2.0.0-beta9-alpha7"/>
</p>

**The whole-robot library for FRC, on CTRE Phoenix 6.** Mechanisms, swerve, a state machine for the
entire robot, physics, autonomy and telemetry — configured through builders instead of rewritten
every season.

**Catalyst Horizon** is the line on `main`, heading for 2.5.0: Catalyst Core reads each motor once a
loop, code that throws stops only its own command group, every run leaves a report, reflexes answer
heat, brownout and lost pieces by themselves, and scoring a piece is one command. It only adds: nothing
2.0.1 has was renamed or removed. **Horizon is not released yet** and has passed desktop tests only;
what installs today is 2.0.1, on the same platform (WPILib 2027 alpha-7, Systemcore OS beta 14, Phoenix
alpha, all still prerelease):

```gradle
implementation 'com.github.TomAs-1226:FrcCatalyst:v2.0.1'
```

<p align="center">
  <img src="docs/assets/release-horizon.svg" alt="FrcCatalyst Horizon, 2.5.0 in development: Catalyst Core, fault isolation and run reports, Catalyst React, pick and place, and scoring as one command. Not released; 2.0.1 is what installs." width="100%"/>
</p>

## In development: Catalyst Horizon (2.5.0)

> **Catalyst Horizon (2.5.0) is not released.** It is on `main` and builds only from source. The
> published vendordep installs 2.0.1, which has none of what follows; 2.0.1's source is the `v2.0.1`
> tag.

**[What's new in Horizon](https://tomas-1226.github.io/FrcCatalyst/horizon.html)** on the docs site walks through every
feature below on one page.

Horizon is the 2.x line carried on, not a fork: everything below is additive, and no existing class,
method or telemetry key changes. It is covered by desktop tests only; none of it has run on a robot.
What it adds:

- **Catalyst Core**, a loop kernel (`core.CatalystCore`): it knows which robot loop is running, so a
  device, and `SwerveSubsystem`'s drivetrain state, is read once per loop. `CatalystOpMode` ticks it;
  a program with its own loop calls `CatalystCore.beginLoop()`.
  [Catalyst Core](docs/advanced/catalyst-core.md)
- **Fault isolation** (`core.CatalystFaults`): one part of the program throwing does not stop the
  rest; the failure is counted and reported.
  [Fault isolation](docs/advanced/fault-isolation.md)
- **Run reports** (`core.CatalystRunReport`): one JSON file per run, read by
  `tools/catalyst-run-report.py`. [Run reports](docs/advanced/run-reports.md)
- **Pick and place**: `placement.reach` (collision-free superstructure motion, `ReachCommands.moveTo`),
  `placement.target` (`ScoringMap`, `TargetOccupancy`, `TargetSelector`, `PlacementGate`, and
  `Scorer` with `PlacementCommands.score` to score as one command) and `placement.possession`
  (`PossessionCore`, `HandoffCore`, `PieceInventory`). `statemachine.mech.ReachGroup` puts the reach
  planner inside `Superstructure`. [Pick and place](docs/advanced/pick-and-place.md)
- **Catalyst React** (`react.Reflexes`): reflexes. When a condition has held long enough, take a
  bounded, undoable action, one per group by priority, with every engagement in telemetry and the run
  report. [Catalyst React](docs/advanced/react.md)
- **catalyst-agent 2.1.0**: the Systemcore agent serves match logs and run reports
  (`/api/logs`, `/api/runs`). The released 2.0.1 line ships agent 2.0.3.
  [Systemcore](docs/advanced/systemcore.md)
- **The Catalyst Linux handheld contract**: the NetworkTables names the handheld reads, checked in
  CI by `tools/check-handheld-contract.py`. [Catalyst Linux handheld](docs/advanced/catalyst-linux.md)
- **The robot bundle** (`gradle/catalyst-bundle.gradle`): build and publish a robot program anywhere
  Gradle runs. [Robot bundle](#robot-bundle)

What it still needs on a robot before 2.5.0 is released: [Qualifying Horizon (2.5.0) on a
robot](docs/testing/qualifying-2-5.md).

## Versions and compatibility

Which Catalyst goes on which robot is kept on one page,
**[Versions and compatibility](https://tomas-1226.github.io/FrcCatalyst/versions.html)**. As of
8 December 2026:

| If you are | Use |
|---|---|
| On a Systemcore with CTRE motors | **2.0.1** (tag `v2.0.1`), on JitPack: WPILib 2027.0.0-alpha-7, Systemcore OS image 14, Phoenix 6 **26.70.0-alpha-2**. Your devices need 26.70.x firmware. |
| Competing this season on a roboRIO | **1.12.0**: tag `v1.12.0`, WPILib 2026.2.1, on JitPack. It lives on branch `1.x`; its documentation is at [/v1/](https://tomas-1226.github.io/FrcCatalyst/v1/). |
| Trying what comes next | **Catalyst Horizon (2.5.0)** on `main`. **Not released**: source build only, same stack as 2.0.1. The published vendordep installs 2.0.1. See [In development: Catalyst Horizon](#in-development-catalyst-horizon-250). |
| Still on Systemcore image 13 | **2.0.0-alpha.5** on `systemcore-alpha6`, WPILib 2027.0.0-alpha-6, Phoenix 26.50.0-alpha-1. Source build only — WPILib alpha-6 is on no public Maven. Nothing new lands here. |

**The alpha-7 line could not drive a CTRE robot until 2026-09-18**, because no Phoenix was built for
WPILib alpha-7. Phoenix 26.70.0-alpha-2 fixed that and this line moved to it, which is why the two
2.x lines were merged back together and why this is the line 2.0.0 and 2.0.1 ship from. Moving a robot here
means re-flashing every TalonFX, CANcoder and Pigeon to 26.70.x firmware; budget an afternoon, not a
`git checkout`.

`python tools/catalyst-versions.py` prints the live map from git and Maven local: every tag and
branch head with the WPILib and vendor versions it pins, and every local build traced to the commit
its sources came from. `--online` adds the upstream Systemcore matrix, JitPack's build status and
the vendordeps the docs site serves; `--apps` adds CatalystApp and CatalystConsole when they are
checked out beside this repository. It only reads, and needs nothing beyond Python 3.8. A version
number in Maven local is whatever `build.gradle` said when that build was published, which is not
always the tag with the same number; the script says which commit each one really is.

`v2.0.1` is the library's current release; the platform under it (WPILib 2027 alpha-7, Systemcore OS
beta 14, Phoenix alpha) is still prerelease, and desktop tests are not on-robot qualification. These
docs are served at the site root and, under the old address, at `/beta/`. See "What state this is
in" below.

---

## What is FrcCatalyst?

**FrcCatalyst** is a plug-and-play Java library for FRC teams using **CTRE Phoenix 6 hardware**. It provides production-ready mechanism building blocks, hardware wrappers, and utilities so your team can focus on strategy and game-specific logic instead of writing boilerplate.

> **One import. One builder call. A fully functional mechanism with telemetry, simulation, safety limits, and command factories.**

### Why FrcCatalyst?

| Feature | Raw WPILib/Phoenix | FrcCatalyst |
|---------|-------------------|-------------|
| Elevator with gravity FF | ~150 lines | **8 lines** |
| Swerve + PathPlanner + Vision | ~400 lines | **15 lines** |
| Mechanism with sim + telemetry | Build it yourself | **Built-in** |
| Browser sim cockpit for any mechanism | Hand-write per robot | **Generic `SimDashboard`** |
| Safe temperature cutoffs | Manual | **Automatic** |
| Limit switch auto-zeroing | Manual wiring | **One builder call** |
| Whole-robot state machine | Hand-rolled per season | **Declarative graph + full logging** |
| A spec sheet the dashboard can read | Hand-typed and out of date by week two | **`RobotIdentity.declare("Ratchet")`** |

---

## What state this is in

A drawing files status in the title block, so this one does too. A ticked box was measured. An
unticked box was not.

| | | |
|:--|:--|:--|
| **&#9745;** | **2.0.0 source validation** | The tagged release passed the full library/example CI; see the release for exact evidence and known limitations |
| **&#9744;** | **On-robot qualification of 2.0.0 / 2.0.1** | Desktop tests are not on-robot qualification; the changes new since RC1 need their own robot validation |
| **&#9744;** | **Catalyst Horizon (2.5.0)** | Not released. Its 1,519 desktop tests pass in CI on Linux and on a self-hosted Mac; what it needs on a robot is listed in [Qualifying 2.5.0](docs/testing/qualifying-2-5.md) |
| **&#9632;** | **Historical competition use** | The maintainer reports Catalyst was competition-tested at SoCal Showdown and performed well |

2.0.0 includes the regression fixes from the October 15 current-library audit, and what proved
itself on team 5805's robot through CAMIS 2026 (see the changelog). Desktop tests do not establish
robot qualification.

The library is released at 2.0.1; the platform under it is still prerelease. It is pinned to WPILib `2027.0.0-alpha-7`, which has
already changed `Mechanism` from an interface to a class and back across three builds, and it
requires **Systemcore OS beta 14** — a build against alpha-7 aborts on beta 13 before your robot
code runs, so a mismatch looks like a robot that deploys and then does nothing.

**It can drive CTRE devices, as of 2026-09-18.** Phoenix 6 `26.70.0-alpha-2` is the first build for
WPILib alpha-7, and this line moved to it. **It requires 26.70.x device firmware** — every TalonFX,
CANcoder and Pigeon has to be re-flashed, so moving a robot onto this line is an afternoon of work,
not a `git checkout`. The 2.0.1 source pins optional PathPlanner `2027.0.0-alpha-4.1` and includes
WPILib's Commands v2 bridge while Catalyst uses Commands v3. PathPlanner remains `compileOnly`:
a robot that uses it needs its matching vendordep and Maven repository. Source compilation is not
hardware or autonomous-path qualification.

Put it on an offseason robot over the offseason, so the port to 2027 is behind you rather than
ahead of you in January. **If you are competing on a roboRIO, use
[v1.12.0](https://github.com/TomAs-1226/FrcCatalyst/releases/tag/v1.12.0)** — WPILib 2026, roboRIO,
branch `1.x`, [1.x documentation](https://tomas-1226.github.io/FrcCatalyst/v1/).

## Four things you would otherwise build yourself

**[Physics Core](https://tomas-1226.github.io/FrcCatalyst/advanced/physics.html)** is the part that
notices what the robot *did*. It fuses wheel odometry and the IMU into one velocity with a
confidence attached, scores which wheel is lying when a tyre breaks loose, tracks a centre of mass
that moves as your elevator does, and predicts where the robot will be at the instant a shot leaves
it. Strictly advisory: it writes no pose, schedules no command and changes no setpoint. Marked
against a ground-truth simulator, where fused velocity carried 48% less error than the wheels alone
through a slip.

**[A state machine for the whole robot](https://tomas-1226.github.io/FrcCatalyst/advanced/statemachine.html)**,
not a preset applier. You declare which transitions are legal, and an edge you did not declare is a
request the robot refuses — with a reason, in the log. Arrival is *measured* from sensors rather
than assumed, so a transition that times out leaves the machine where the robot actually is instead
of where it was asked to go. All ten mechanism types plus subsystems you wrote yourself, and
`superstructure.explain()` prints in plain language what you built and why it is stuck.

**[Autonomy 2.0](https://tomas-1226.github.io/FrcCatalyst/advanced/autonomy.html)** is a package of
small decision cores that answer *what should the robot do next* and nothing else. Each one takes an
immutable `Situation` snapshot and returns a record with a reason string in it; none of them
schedules a command or writes a setpoint, so a core you disagree with cannot break a robot that
ignores it. Every facet of that snapshot carries its own validity flag — a robot with no current
measurement reports `power().valid() == false` rather than a plausible zero.

**[The Systemcore work](https://tomas-1226.github.io/FrcCatalyst/advanced/systemcore.html)** is the
part of the 2027 platform you would otherwise absorb yourself. Five CAN buses, with a planner that
knows `can_s0`+`can_s1` share one SPI controller, so a "split" across that pair buys far less than
it looks. A machine that reports on itself: per-bus CAN utilisation measured rather than estimated,
eMMC wear, storage, and the device's own brownout thresholds instead of the roboRIO's 6.8 V. Autos
as OpModes the Driver Station lists natively, status on the Driver Station itself, and the Pigeon
and the onboard IMU read as one.

---

## Catalyst 2.x needs two JVM flags

Commands v3 runs on JDK continuations reached by reflection, so a 2027 robot program must launch
with:

```
--add-opens java.base/jdk.internal.vm=ALL-UNNAMED
--add-opens java.base/java.lang=ALL-UNNAMED
```

Nothing fails at build time or at startup. The robot boots, the dashboard connects, and the first
command scheduled throws from inside WPILib. Both flags are needed, and the second only shows itself
once the first is fixed. Full detail in
[Systemcore & WPILib 2027](https://tomas-1226.github.io/FrcCatalyst/advanced/systemcore.html).

Also required: Java 25 and Gradle 9.4.1 or later (the wrapper WPILib's alpha-7 template ships).

## Quick Start

### 1. Add the dependency

**Easiest:** in WPILib VS Code, run **Manage Vendor Libraries → Install new libraries (online)** and paste:

```
https://tomas-1226.github.io/FrcCatalyst/beta/vendordep/FrcCatalyst.json
```

Install the **Phoenix 6** vendordep too, at 26.70.0-alpha-2 or later — Catalyst builds on it, and
anything older was built for WPILib alpha-6 and will not link here.

**PathPlanner is optional.** The 2.0.1 source compiles against `2027.0.0-alpha-4.1` and includes
the Commands v2 bridge. PathPlanner itself remains `compileOnly`; add the matching vendor dependency
if your robot uses it. Missing or incompatible configuration is reported rather than silently enabled.

PhotonVision has no 2027 build, so `PhotonSource` is excluded from the source set — use
`LimelightSource`.

> **That URL installs 2.0.1.** The `/beta/` in it is kept on purpose: every rc.1 robot's `jsonUrl`
> already points there, so they see the update. A roboRIO / WPILib 2026 project keeps
> `https://tomas-1226.github.io/FrcCatalyst/vendordep/FrcCatalyst.json`, which still installs 1.12.0.
> See [installation and compatibility](docs/getting-started/installation.md).

<details><summary>A source build, in <code>build.gradle</code></summary>

First check out the intended commit and run `./gradlew build publishToMavenLocal`.
The local publication declared by this source is:

```gradle
repositories {
    mavenLocal()
}

dependencies {
    implementation "com.frccatalyst:FrcCatalyst:2.0.1"
}
```
</details>

### 2. Build a mechanism

```java
// A two-stage elevator with every option set. Most of these have defaults; this is
// what the builder can carry, not what it needs.
LinearMechanism elevator = new LinearMechanism(
    LinearMechanism.Config.builder()
        .name("Elevator")
        .motor(13)
        .follower(14, true)
        .motorType(MotorType.KRAKEN_X60)
        .gearRatio(10.0)
        .drumRadius(0.0254) // 1 inch
        .stages(2) // 2-stage cascade
        .range(0.0, 1.2) // meters
        .mass(5.0) // kg
        .pid(50, 0, 0.5)
        .gravityGain(0.35)
        .motionMagic(2.0, 4.0, 20.0)
        .currentLimit(40)
        .reverseLimitSwitch(0, true) // DIO 0, auto-zero
        .maxTemperature(70) // safety cutoff
        .position("STOW", 0.0)
        .position("INTAKE", 0.3)
        .position("AMP", 0.8)
        .position("HIGH", 1.1)
        .build()
);

// Use it
elevator.setDefaultCommand(elevator.holdPosition());
operatorController.a().onTrue(elevator.goTo("HIGH"));
operatorController.b().onTrue(elevator.goTo("STOW"));
```

## Robot bundle

`gradle/catalyst-bundle.gradle` is a Gradle script plugin that builds your robot program into a
folder Catalyst Code on the iPad can fetch, verify and deploy. It does not need GradleRIO's deploy.
Add one line to the robot project's `build.gradle`:

```gradle
apply from: 'https://raw.githubusercontent.com/TomAs-1226/FrcCatalyst/v2.5.0/gradle/catalyst-bundle.gradle'
```

Pin it to the Catalyst tag the project builds against. **2.5.0 is not released yet**, so until that
tag exists this line resolves nowhere. Inside this repo, `example/` applies the file by path.

It adds three tasks to the project that holds the robot's main class:

| Task | What it does |
|---|---|
| `catalystBundle` | Writes `<project>/build/catalyst-bundle/`: `robot.jar`, `deploy/`, `natives/` and `bundle.json`. |
| `catalystPublish` | Builds the bundle, then force-pushes it as a single parentless commit to the branch `catalyst-bundle/<current branch>` on `origin`. It uses a throwaway index, so the working tree, the index and the current branch are untouched. It refuses uncommitted changes unless you pass `-PcatalystAllowDirty`, and refuses a detached HEAD. The bundle names the commit it was built from, so push that source commit too. |
| `catalystInstallWorkflow` | Writes `.github/workflows/catalyst-bundle.yml`, which builds the bundle on every push and uploads it as the artifact `catalyst-bundle`. It refuses to replace a file that differs unless you pass `-PcatalystOverwrite`. |

Optional properties, in `gradle.properties` or as `-P` flags:

| Property | Meaning |
|---|---|
| `catalystMainClass` | The robot's main class. Default `frc.robot.Main`. Only the project containing that source file gets the tasks. |
| `catalystJvmArgs` | JVM arguments for the robot's run command, separated by spaces. |
| `catalystTeam` | The team number. |
| `catalystNatives` | `none` leaves `natives/` out. |
| `catalystAllowDirty` | Lets `catalystPublish` publish a tree with uncommitted changes. |
| `catalystOverwrite` | Lets `catalystInstallWorkflow` replace a workflow file that differs. |

Catalyst Code fetches the bundle, checks the SHA-256 of every file against `bundle.json`, and
deploys it. The plugin only builds and publishes; nothing in the library talks to the robot.

The limits, plainly:

- `natives/` holds WPILib's hal, wpimath, ntcore, wpinet, wpiutil, datalog, telemetry and tunables,
  plus each vendordep's `jniDependencies` valid for `linuxsystemcore`. cscore and OpenCV are not
  collected. A native coordinate that does not resolve fails the build rather than producing a bundle
  that boots and then dies on the robot.
- With GradleRIO applied, the plugin uses GradleRIO's own `jar` and `systemcoreRelease`
  configuration instead. **That path has never been run**: GradleRIO 2027 ships only in the WPILib
  installer.
- `robot.jar` is reproducible: the same commit on the same JDK gives the same SHA-256.

Measured in `example/`: the bundle is about 29 MB, with 10 native zips and 16 aarch64 libraries, and
`robot.jar` had the same SHA-256 across a clean rebuild.

## Getting help

- **A bug**: open a [GitHub Issue](https://github.com/TomAs-1226/FrcCatalyst/issues) and fill in the
  form if the repository offers one.
- **A question**: ask in [GitHub Discussions](https://github.com/TomAs-1226/FrcCatalyst/discussions)
  if it is enabled for the repository, otherwise open an Issue.

Say which versions you are on: **Catalyst, WPILib, Phoenix 6 and the Systemcore image**. Paste the
**Driver Station console output** too; most install and startup failures name the cause there.

---

## Release history

Every release, from 0.3.0-beta to 2.0.1, is in the
[CHANGELOG](CHANGELOG.md) with the reasons and the measurements behind each change, and summarised by
line on the [Releases](https://tomas-1226.github.io/FrcCatalyst/releases.html) page. What is coming in
Horizon is in the CHANGELOG's `[Unreleased]` section.

## Architecture

```
frc.lib.catalyst
|
+-- core/               The loop kernel (2.5.0, Horizon — not released)
|   +-- CatalystCore        Which robot loop is running; a device is read once per loop
|   +-- CatalystFaults      Fault isolation: one part throwing does not stop the rest
|   +-- CatalystRunReport   One JSON file per run: opmodes, loop timing, bugs
|
+-- hardware/           Motor, encoder, gyro wrappers
|   +-- CatalystMotor       TalonFX with builder config + telemetry + fault detection
|   +-- CatalystEncoder     CANcoder wrapper
|   +-- CatalystGyro        Pigeon2 IMU wrapper
|   +-- MotorType           Motor specs enum (Kraken, Falcon)
|
+-- mechanisms/          Generic reusable mechanisms
|   +-- LinearMechanism             Elevator, slide, telescoping arm
|   +-- RotationalMechanism         Arm, wrist, turret, hood
|   +-- TurretMechanism             Aiming turret — continuous angle, wrap-safe
|   +-- FlywheelMechanism           Shooter, accelerator wheel
|   +-- RollerMechanism             Intake, conveyor, indexer (with ramp, pulse, voltage feed)
|   +-- WinchMechanism              Climber, deployment
|   +-- ClawMechanism               Motor-driven gripper with stall-based grip detection
|   +-- DifferentialWristMechanism  Two-motor diffy wrist (pitch + roll)
|   +-- PneumaticMechanism          Single/double solenoid with pressure-aware safety
|   +-- ServoMechanism              PWM servo — hood, ratchet release, funnel flapper
|   +-- SuperstructureCoordinator   Deprecated in v1.2.0 — use statemachine/ below
|
+-- statemachine/        Whole-robot state machine (v1.2.0)
|   +-- StateMachineCore         The engine: graph, guards, staging, deadlines, logging
|   +-- StateGraph               Declared legal transitions + route planning
|   +-- StateSpec, EdgeSpec      Per-state goals; per-edge guards, staging, timeouts
|   +-- Binding, Handle          What a mechanism must answer; typed reference to one
|   +-- Phase, RejectReason      Where a transition is; why one was refused
|   +-- Routing, FaultPolicy     Direct-only vs shortest-path; what a blown deadline does
|   +-- TransitionRecord         One history entry: outcome + per-mechanism arrival times
|   +-- Snapshot                 Whole-machine state as one immutable object
|   +-- goals/                   LinearGoal, RotationalGoal, WristGoal, FlywheelGoal,
|   |                            TurretGoal, ClawGoal, RollerGoal, WinchGoal,
|   |                            PneumaticGoal, ServoGoal
|   +-- mech/Mechanisms          Factory facade: 10 typed bindings + 4 escape-hatch tiers
|   +-- mech/ReachGroup          Reach planner inside Superstructure (2.5.0, Horizon — not released)
|   +-- robot/Superstructure     Public entry point — builder, commands, triggers
|
+-- placement/           Pick and place (2.5.0, Horizon — not released)
|   +-- reach/                   Collision-free superstructure motion: ReachPlanner, ReachCommands
|   +-- target/                  ScoringMap, TargetOccupancy, TargetSelector, Scorer, PlacementCommands
|   +-- possession/              PossessionCore, HandoffCore, PieceInventory
|
+-- react/               Reflexes: Reflex, Response, Reflexes, Conditions (2.5.0, Horizon — not released)
|
+-- io/                  Hardware-abstraction layer (v0.3)
|   +-- *MechanismInputs            Per-loop input snapshots (replay-friendly)
|   +-- *MechanismIO                Hardware contracts; no Phoenix 6 implementations ship
|
+-- logging/             In-house logging core (v0.3)
|   +-- CatalystLog                 Static facade — swap sinks at robot init
|   +-- LogSink                     Pluggable sink interface (NT default, AK-bridgeable)
|   +-- NetworkTablesSink           Default sink — same /Catalyst/... layout as v0.2
|   +-- CompoundSink                Fan-out to multiple sinks simultaneously
|   +-- CatalystInputs              Symmetric toLog/fromLog contract for Inputs POJOs
|
+-- identity/            The robot's own spec sheet (v1.10.0)
|   +-- RobotIdentity               Declare a robot; publishes everything Catalyst can derive
|   +-- SpecSheet                   Optional-only fact set — no bare-value overloads to lie with
|   +-- CatalystFeatures            Which parts of Catalyst this robot runs (v1.11.0)
|   +-- CatalystVersion             Compiled-in version and git stamp, survives shading
|
+-- subsystems/          Complex subsystems
|   +-- SwerveSubsystem      Swerve drive with skew correction, snap-to, advanced drive
|   +-- VisionSubsystem      Multi-camera with innovation tracking + speed rejection
|   +-- LEDSubsystem         17 addressable LED pattern commands
|
+-- util/                Utilities
    +-- FeedforwardGains         kS/kV/kA/kG storage + calculators
    +-- TrapezoidProfileHelper   Motion profile factories
    +-- AlertManager             Centralized fault system
    +-- MechanismVisualizer      Mechanism2d dashboard helper
    +-- CharacterizationHelper   SysId routine wrapper
    +-- CatalystMath             Joystick curves, geometry, physics
    +-- InterpolatingTable       Shooter lookup tables
    +-- SlewRateLimiter          Asymmetric rate limiting
    +-- MovingAverage            Sliding window filter
    +-- TimedBoolean             Debounced boolean
    +-- StateSpaceController     LQR + Kalman filter (optimal control)
    +-- SignalProcessor          EMA, median, low-pass, composite filters
    +-- MotionConstraintCalculator Physics-based motion constraints
    +-- PoseHistory              Temporal pose tracking + interpolation
    +-- DynamicAutoBuilder       Runtime PathPlanner path generation
    +-- TunableNumber            Dashboard-editable constants (live PID tuning)
    +-- AutoSelector             PathPlanner auto chooser with safe defaults
    +-- GamePieceTracker         Multi-stage piece tracking with Triggers
```

---

## Mechanisms

Every mechanism provides:
- **Builder-pattern config** with sensible defaults
- **Motion Magic** position control (on TalonFX)
- **WPILib ProfiledPID** as an alternative to Motion Magic
- **Named position presets** (`goTo("STOW")`)
- **Gravity compensation** (elevator static, arm cosine)
- **Built-in simulation** (proper DCMotor models)
- **Automatic telemetry** to NetworkTables
- **Safety features** (temperature cutoff, limit switches, soft limits)
- **Pre-built commands** (goTo, hold, jog, zero)

### LinearMechanism

For elevators, linear slides, and telescoping arms.

```java
LinearMechanism elevator = new LinearMechanism(
    LinearMechanism.Config.builder()
        .name("Elevator")
        .motor(13).follower(14, true)
        .motorType(MotorType.KRAKEN_X60)
        .gearRatio(10.0)
        .drumRadius(0.0254)
        .stages(2) // cascading stages
        .range(0.0, 1.2).mass(5.0)
        .pid(50, 0, 0.5).gravityGain(0.35)
        .motionMagic(2.0, 4.0, 20.0)
        .reverseLimitSwitch(0, true) // auto-zero
        .position("STOW", 0.0)
        .position("HIGH", 1.1)
        .build()
);
```

**Catalyst Horizon (2.5.0), not released; the published vendordep installs 2.0.1.** On Horizon,
`elevator.track(DoubleSupplier metersSupplier)` follows a setpoint re-read every loop (clamped to the
range, NaN ignored) until something ends the command, the way `RotationalMechanism.track` already
lets an arm.

### RotationalMechanism

For arms, wrists, turrets, and hoods.

```java
RotationalMechanism arm = new RotationalMechanism(
    RotationalMechanism.Config.builder()
        .name("Arm")
        .motor(15)
        .motorType(MotorType.KRAKEN_X60)
        .gearRatio(50.0)
        .length(0.5).mass(3.0) // for simulation + FF estimation
        .range(-10, 120)
        .pid(80, 0, 1.0).gravityGain(0.4)
        .motionMagic(200, 400, 2000)
        .hardStop(1, true, 0.0) // DIO 1, auto-zero at 0 degrees
        .position("STOW", 0).position("SCORE", 100)
        .build()
);
```

### FlywheelMechanism

For shooters with optional dual-motor differential spin.

```java
FlywheelMechanism shooter = new FlywheelMechanism(
    FlywheelMechanism.Config.builder()
        .name("Shooter")
        .motor(20).secondMotor(21) // dual flywheels
        .gearRatio(1.5)
        .pid(0.3, 0, 0).feedforward(0.12, 0.11)
        .velocityTolerance(3.0) // RPS
        .build()
);

// Spin with backspin for shot arc control
shooter.spinUp(70, 50); // top 70 RPS, bottom 50 RPS
```

### RollerMechanism

For intakes with game piece detection.

```java
RollerMechanism intake = new RollerMechanism(
    RollerMechanism.Config.builder()
        .name("Intake")
        .motor(16)
        .intakeSpeed(0.8).ejectSpeed(-0.6)
        .stallDetection(25, 0.2) // 25A for 0.2s = game piece
        .beamBreak(2) // DIO 2
        .build()
);

// Auto-stops when game piece detected
intake.intake();
```

**Catalyst Horizon (2.5.0), not released; the published vendordep installs 2.0.1.** On Horizon,
`intake.getVelocity()` returns the measured roller velocity in rotations per second, after the gear
ratio. `getSpeed()` is the applied voltage as a fraction, so only `getVelocity()` drops when a game
piece loads the roller.

### ClawMechanism

Motor-driven gripper. Closes onto a piece, then drops to a low passive hold
voltage once stall-current detection trips — so the motor doesn't cook trying
to grip harder.

```java
ClawMechanism claw = new ClawMechanism(
    ClawMechanism.Config.builder()
        .name("Claw")
        .motor(30)
        .closeVoltage(6.0).openVoltage(-4.0).holdVoltage(1.5)
        .stallDetection(25.0, 0.2) // 25A for 0.2s => piece gripped
        .currentLimit(40)
        .build()
);

operator.a().onTrue(claw.closeUntilGripped());
operator.b().onTrue(claw.open());
```

### DifferentialWristMechanism

Two motors coupled through a bevel differential to give pitch + roll control
with a single mechanism. Resolves `(pitch, roll) ↔ (leftRotations, rightRotations)`
for you and drives both axes via Motion Magic.

```java
DifferentialWristMechanism wrist = new DifferentialWristMechanism(
    DifferentialWristMechanism.Config.builder()
        .name("Wrist")
        .leftMotor(40).rightMotor(41)
        .gearRatio(20.0)
        .pitchRange(-90, 90).rollRange(-180, 180)
        .pid(40, 0, 0.5)
        .motionMagic(50, 100, 500)
        .position("STOW", 0, 0)
        .position("SCORE", 60, 90)
        .build()
);

wrist.goTo("SCORE");
```

### PneumaticMechanism

Single or double solenoid actuator with command factories, pressure-aware
safety, and cycle counting. Covers climbers, hatch ejectors, shifters, kickers.

```java
PneumaticMechanism climbHook = new PneumaticMechanism(
    PneumaticMechanism.Config.builder()
        .name("ClimbHook")
        .doubleSolenoid(PneumaticsModuleType.REV_PH, 0, 1)
        .compressor(PneumaticsModuleType.REV_PH)
        .requirePressureAbove(40.0) // refuse to fire below 40 psi
        .build()
);

driver.x().onTrue(climbHook.extend());
driver.y().onTrue(climbHook.retract());
```

---

## State machine

`Superstructure` coordinates every mechanism on the robot from one enum of states. You declare what
each state means — the goal every mechanism holds — and which transitions between states are legal.
A transition you did not declare is one the robot refuses to make, and it says why in the log.

The invariant worth understanding before anything else: **`current()` is only ever a state whose
arrival was proven**, meaning every gating mechanism was measured to be at its goal. If a transition
times out, the machine stays where it actually is rather than pretending it arrived, so the next
transition plans its route from the truth. This is exactly what `SuperstructureCoordinator` got
wrong, and it is why that class is now deprecated.

```java
public enum SuperState { STOW, INTAKE, CARRY, AIM }

var b = Superstructure.builder(SuperState.class, "Superstructure");

var elevator = b.bind("elevator", Mechanisms.linear(elevatorMech));
var arm      = b.bind("arm",      Mechanisms.rotational(armMech));
var intake   = b.bind("intake",   Mechanisms.roller(intakeMech));
var claw     = b.bind("claw",     Mechanisms.claw(clawMech));
var shooter  = b.bind("shooter",  Mechanisms.flywheel(shooterMech));

superstructure = b
    // The safe posture, stated once. Every state inherits it unless it says otherwise, so a
    // mechanism you forget in one state does not stay where the last state parked it.
    .defaults(s -> s
        .set(claw,    ClawGoal.hold())
        .set(intake,  RollerGoal.idle())
        .set(shooter, FlywheelGoal.idle()))

    .state(SuperState.STOW, s -> s
        .set(elevator, LinearGoal.meters(0.0))
        .set(arm,      RotationalGoal.degrees(0)))

    .state(SuperState.INTAKE, s -> s
        .set(elevator, LinearGoal.meters(0.05))
        .set(arm,      RotationalGoal.degrees(-20))
        .set(intake,   RollerGoal.intakeUntilPiece(3.0))
        .set(claw,     ClawGoal.open()))

    .state(SuperState.CARRY, s -> s
        .set(elevator, LinearGoal.meters(0.15))
        .set(arm,      RotationalGoal.degrees(10))
        .set(claw,     ClawGoal.grip(1.5)))

    .state(SuperState.AIM, s -> s
        .set(elevator, LinearGoal.meters(0.30))
        .set(arm,      RotationalGoal.degrees(35))
        .set(shooter,  FlywheelGoal.rpm(4200))
        .entryGuard(clawMech::hasPiece, "no piece"))   // refuse to aim with an empty claw

    .hub(SuperState.STOW)                              // STOW connects to everything
    .allow(SuperState.INTAKE, SuperState.CARRY)
    .allowBoth(SuperState.CARRY, SuperState.AIM)

    // Raise the elevator BEFORE the arm swings out, or the arm hits the chassis.
    .edge(SuperState.STOW, SuperState.AIM, e -> e.stage(elevator).stage(arm))

    .build();

// In robotInit, tell it where the robot is physically built. Nothing moves; this only
// establishes the origin the first transition plans from.
superstructure.engine().seed(SuperState.STOW);

// Bindings. The String is recorded in the transition history, so the log says who asked.
operator.a().onTrue(superstructure.goTo(SuperState.INTAKE, "op.a"));
operator.y().onTrue(superstructure.goTo(SuperState.AIM,    "op.y"));
superstructure.arrivedAt(SuperState.CARRY).onTrue(leds.flash(Color.kGreen));
```

Any subsystem you wrote yourself works here too. `Mechanisms.instant`, `.custom`, `.commands` and
`.build` cover everything from an LED strip with no arrival concept up to a vendor-SDK wrapper that
needs its own tolerance, range checking and blocker notes.

Full guide — every goal type, the four escape-hatch tiers, the logging schema, fault policies, and
migrating off `SuperstructureCoordinator`: [docs/advanced/statemachine.md](docs/advanced/statemachine.md).

---

## Logging & AdvantageKit Bridge

Every mechanism routes telemetry through `CatalystLog`, a static facade backed
by a pluggable `LogSink`. By default a `NetworkTablesSink` keeps the v0.2
`/Catalyst/<name>/...` layout. To send everything to AdvantageKit instead,
install a thin sink at robot init:

```java
CatalystLog.setSink(new LogSink() {
    @Override public void log(String key, double v)  { Logger.recordOutput(key, v); }
    @Override public void log(String key, boolean v) { Logger.recordOutput(key, v); }
    // ... wire the remaining typed overloads similarly
});
```

Catalyst itself has **no AdvantageKit dependency** — the bridge lives in your
code. Full details and a fan-out example in [docs/advanced/logging.md](docs/advanced/logging.md).

---

## Swerve Drive

Wraps CTRE Tuner X generated swerve code with PathPlanner, vision, heading lock, point-at-target, skew correction, and advanced drive features.

```java
SwerveSubsystem drive = new SwerveSubsystem(
    TunerConstants.createDrivetrain(),
    4.5, // max speed m/s
    SwerveSubsystem.PathPlannerConfig.builder()
        .translationPID(5.0, 0, 0)
        .rotationPID(5.0, 0, 0)
        .build()
);

// Enable advanced features
drive.setSkewCorrectionEnabled(true);
drive.enableSlewRateLimiting(2.0, 5.0);  // translation m/s per second, rotation rad/s per second
drive.setSnapToAngles(new double[]{0.0, 90.0, 180.0, 270.0}, 5.0);

// Advanced drive: deadband + slew + heading lock + snap + skew correction
drive.setDefaultCommand(drive.advancedDrive(
    () -> -controller.getLeftY(),
    () -> -controller.getLeftX(),
    () -> -controller.getRightX(),
    0.05
));

// Slow mode for precision
driver.leftBumper().whileTrue(drive.slowModeWhileHeld(0.3));
```

---

## Vision

Multi-camera pose estimation with Kalman filter tuning, innovation tracking, and multi-layer
filtering.

```java
VisionSubsystem vision = new VisionSubsystem(VisionConfig.builder()
    .addLimelight("limelight-front",
        new Transform3d(0.3, 0, 0.5, new Rotation3d(0, Math.toRadians(-15), 0)))
    .addLimelight("limelight-back",
        new Transform3d(-0.3, 0, 0.5, new Rotation3d(0, Math.toRadians(-20), Math.PI)),
        true)                          // MegaTag2
    .driveSubsystem(drive)
    .baseXYStdDev(0.3)
    .baseRotStdDev(0.7)
    .xyDistanceScaling(1.0)
    .rejectDuringSpin(2.0)
    .rejectDuringHighSpeed(3.0)        // reject when > 3 m/s
    .maxHeadingDivergence(15.0)        // reject if heading disagrees > 15 deg
    .maxLatency(0.5)
    .build());
```

`addPhotonCamera(...)` was removed in 2.0.0 — PhotonVision has no 2027 build, and the
`AprilTagFieldLayout` it took is gone from WPILib 2027 as well. Use `addLimelight(...)`, or
`addCamera(...)` with your own `CameraSource`. The field bounds default to the REBUILT field,
16.541 m x 8.069 m; `fieldDimensions(...)` overrides them for an off-season field.

---

## Utilities

| Utility | Description |
|---------|-------------|
| `FeedforwardGains` | Store and calculate kS/kV/kA/kG for any mechanism type |
| `TrapezoidProfileHelper` | Factory methods for WPILib ProfiledPIDController |
| `AlertManager` | Centralized fault/warning system with NetworkTables publishing |
| `MechanismVisualizer` | Mechanism2d dashboard builder (elevator + arm visualization) |
| `CharacterizationHelper` | SysId routine wrapper for one-line characterization setup |
| `Superstructure` | Whole-robot state machine: every mechanism type, legal-transition graph, proven arrival, full logging |
| `SuperstructureCoordinator` | **Deprecated in v1.2.0** (frozen, not removed) — use `Superstructure` |
| `InterpolatingTable` | TreeMap-based linear interpolation (shooter distance tables) |
| `CatalystMath` | Joystick curves, angle math, geometry helpers, physics |
| `SlewRateLimiter` | Asymmetric rate limiter (different accel/decel profiles) |
| `MovingAverage` | Sliding window average filter |
| `TimedBoolean` | Debounced boolean with rising/falling edge detection |
| `StateSpaceController` | LQR + Kalman filter for optimal mechanism control |
| `SignalProcessor` | EMA, median, low-pass, composite sensor filters |
| `MotionConstraintCalculator` | Physics-based max velocity/acceleration from motor specs |
| `PoseHistory` | Temporal pose tracking with interpolation for latency compensation |
| `DynamicAutoBuilder` | Runtime path generation with PathPlanner |
| `TunableNumber` | Dashboard-editable constants for live PID tuning |
| `AutoSelector` | PathPlanner auto chooser with safe fallbacks |
| `GamePieceTracker` | Multi-stage game piece state machine with Triggers |
| `RobotIdentity` | Robot spec sheet on NetworkTables — declare the name, Catalyst derives the rest |
| `CatalystVersion` | Which build of Catalyst is running, version and git stamp |

---

## Encoder Architecture

By default, FrcCatalyst uses the **TalonFX internal encoder** — no extra hardware needed. For mechanisms requiring absolute positioning (e.g., an arm that must know its angle on startup), you can optionally fuse a CANcoder:

```java
// Default: internal encoder only (simplest, no extra hardware)
CatalystMotor.builder(1)
    .sensorToMechanismRatio(10.0)   // 10 motor rotations = 1 mechanism rotation
    .build();

// FusedCANcoder (requires Phoenix Pro license)
CatalystMotor.builder(1)
    .fusedCANcoder(20, 1.0)         // CANcoder ID 20, 1:1 rotor-to-sensor
    .sensorToMechanismRatio(10.0)
    .build();

// SyncCANcoder (no Pro license needed)
CatalystMotor.builder(1)
    .syncCANcoder(20, 1.0)
    .sensorToMechanismRatio(10.0)
    .build();
```

| Mode | Pro Required | Accuracy | Use Case |
|------|-------------|----------|----------|
| Internal (default) | No | Good | Elevators, flywheels, most mechanisms |
| FusedCANcoder | Yes | Best | Swerve azimuth, precision arms |
| SyncCANcoder | No | Good+ | Arms that need boot-up absolute position |
| RemoteCANcoder | No | Moderate | Legacy setups |

---

## Physics Estimation

FrcCatalyst can estimate feedforward gains and max speeds from your mechanism's physical specs:

```java
var config = LinearMechanism.Config.builder()
    .motorType(MotorType.KRAKEN_X60)
    .gearRatio(10.0)
    .drumRadius(0.0254)
    .mass(5.0)
    .stages(2)
    .build();

double gravityFF = config.estimateGravityFF();  // ~0.35V
double maxSpeed = config.estimateMaxSpeed();      // ~1.9 m/s
```

---

## Testing

Run `./gradlew build` with Java 25 to compile the library and example and execute the JUnit suite.
Run `node --test "docs/tools/**/*.test.mjs"` for browser-tool and release-metadata checks, and
`python -B -m unittest discover -s agent -p 'test_*.py'` for service packaging/parser tests.
CI preserves full-build test reports, including failures. Use results for the exact candidate commit;
older counts and results do not qualify a changed tree.

Coverage includes physics/estimation, swerve/vision, utilities, autonomy, hardware wrappers, state
machines, Systemcore availability, robot identity, Commands v3 and mechanisms. Desktop simulation
does not prove hardware behavior. The separate Numbers shooting simulation remains an unresolved
downstream gate, and ARES 2.0 prototype integration is deferred.
A separate end-to-end project at [FrcCatalystTest](https://github.com/TomAs-1226/FrcCatalystTest)
exercises the library in simulation across every mechanism type.

---

## Requirements

Catalyst 2.0.1 (`v2.0.1`), the released 2.x line:

| Dependency | Version |
|-----------|---------|
| WPILib | 2027.0.0-alpha-7 |
| Systemcore OS | beta 14 (`limelightosr-2027.0.0-beta14-210`) |
| Java | 25 |
| Gradle | 9.4.1+ |
| CTRE Phoenix 6 | 26.70.0-alpha-2, published 2026-09-18: **requires 26.70.x device firmware** |
| PathPlanner | 2027.0.0-alpha-4.1; optional `compileOnly`, Commands v2 bridge included |
| LimelightLib | 2.0.0-beta9-alpha7 |

The WPILib and OS versions are a pair, not a floor: a build against alpha-7 aborts on Systemcore OS
beta 13 before robot code runs. PhotonVision and ChoreoLib have no 2027 build, so `PhotonSource` is
excluded from this branch.

Catalyst 1.x — `v1.12.0`, on branch `1.x`, the line for a roboRIO robot on WPILib 2026:

| Dependency | Version |
|-----------|---------|
| WPILib | 2026.2.1 |
| CTRE Phoenix 6 | 26.1.1 |
| PhotonVision | v2026.3.1 |
| PathPlanner | 2026.1.2 |
| Java | 17+ |

---

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for guidelines.

---

## Acknowledgements

- **tcrvo / yteam3211** — feedback on the differential wrist (now uses Phoenix-6's native differential control) and inspiration for the Catalyst Builder UI. Their original [FRC Catalyst Subsystem Generator](https://yteam3211.github.io/frc-catalyst-subsystem-generator) was the seed for `docs/tools/builder/`.
- **avrahamavraham** — caught that `ClawMechanism` only supported one follower and `FlywheelMechanism` had no follower path. Both fixed in v0.3.5-beta.

The rest of the design is in-house work informed by general FRC engineering literature (whitepapers, ChiefDelphi threads, WPILib + CTRE docs) — not copied from any specific team's codebase.

---

## License

This project is available under the [MIT License](LICENSE).

---

<p align="center">
  <sub>Made by an FRC team for FRC teams.</sub>
</p>
