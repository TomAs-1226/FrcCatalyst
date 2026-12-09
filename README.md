<p align="center">
  <img src="docs/assets/banner.svg" alt="FrcCatalyst Horizon: 2.0.1 installs today, Horizon 2.5.0 in development" width="100%"/>
</p>

<p align="center">
  <a href="https://github.com/TomAs-1226/FrcCatalyst/actions"><img src="https://img.shields.io/github/actions/workflow/status/TomAs-1226/FrcCatalyst/build.yml?style=for-the-badge&logo=github&label=Build" alt="Build status"/></a>
  <a href="https://github.com/TomAs-1226/FrcCatalyst/releases"><img src="https://img.shields.io/github/v/release/TomAs-1226/FrcCatalyst?include_prereleases&style=for-the-badge&logo=semanticrelease&label=Release&color=182034&labelColor=0b0f1a" alt="Latest release"/></a>
  <a href="https://tomas-1226.github.io/FrcCatalyst/"><img src="https://img.shields.io/badge/Docs-2.0-182034?style=for-the-badge&logo=readthedocs&labelColor=0b0f1a" alt="Documentation"/></a>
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

Catalyst 2.0 is Rev 2 of that library; 2.0.1 is its current release. The platform
under it (WPILib 2027 alpha-7, Systemcore OS beta 14, Phoenix alpha) is still prerelease. New computer, new JVM, new command framework underneath —
and **974 of its 986 public methods kept their name.** Of the twelve that did not, nine were
Commands v2 lifecycle overrides that no team ever called (`initialize`, `execute`, `end`,
`isFinished`); the other three are `getServo`, `getModuleStates` and `addPhotonCamera`, all in the
migration notes. That is what a second generation is supposed to cost you, and it is the number to
hold this release to.

```gradle
implementation 'com.github.TomAs-1226:FrcCatalyst:v2.0.1'
```

<p align="center">
  <img src="docs/assets/release-2.0.svg" alt="FrcCatalyst 2.0 — what moved underneath, and the five command decorators you have to rename" width="100%"/>
</p>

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
| **&#9744;** | **Catalyst Horizon (2.5.0)** | Not released. Desktop tests only; what it needs on a robot is listed in [Qualifying 2.5.0](docs/testing/qualifying-2-5.md) |
| **&#9632;** | **Historical competition use** | The maintainer reports Catalyst was competition-tested at SoCal Showdown and performed well |

2.0.0 includes the regression fixes from the October 15 current-library audit, and what proved
itself on team 5805's robot through CAMIS 2026 (see the changelog). Desktop tests do not establish
robot qualification; historical release notes below describe their named builds.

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
- **The robot bundle** (`gradle/catalyst-bundle.gradle`, above).

What it still needs on a robot before 2.5.0 is released: [Qualifying Horizon (2.5.0) on a
robot](docs/testing/qualifying-2-5.md).

## Getting help

- **A bug**: open a [GitHub Issue](https://github.com/TomAs-1226/FrcCatalyst/issues) and fill in the
  form if the repository offers one.
- **A question**: ask in [GitHub Discussions](https://github.com/TomAs-1226/FrcCatalyst/discussions)
  if it is enabled for the repository, otherwise open an Issue.

Say which versions you are on: **Catalyst, WPILib, Phoenix 6 and the Systemcore image**. Paste the
**Driver Station console output** too; most install and startup failures name the cause there.

---

## v2.0.0-beta.2: WPILib 2027 and Limelight Systemcore

The 2027 port. Commands v3, Java 25, five CAN buses, and a control system that reports on itself.

**Required:** two JVM flags (see above), Java 25, Gradle 9.4.1+, and Systemcore OS beta 14. CTRE
devices also need a Phoenix 6 release for alpha-7, which did not exist yet when beta.2 was released
(Phoenix 26.70.0-alpha-2 has existed since 2026-09-18).

New because the platform is new:

- **Five CAN buses.** `CatalystCANBus` and a planner that knows `can_s0`+`can_s1` share an SPI
  controller and `can_s3`+`can_s4` share another — so a "split" across a pair buys far less than it
  looks, which is invisible from robot code.
- **A machine that reports on itself.** Processor, temperature, memory, storage, eMMC wear, per-bus
  CAN, fault counters, the 3.3 V rail, and the brownout thresholds the device holds rather than the
  roboRIO's 6.8 V. A roboRIO reported almost none of this, which is why a robot that browned out
  because logs filled the disk used to fail pointing at nothing.
- **Catalyst Agent**, an optional package running on the Systemcore that answers what NetworkTables
  cannot: which core is pinned and by what, what filled the disk, how many times the robot program
  restarted and what it printed on the way down.
- **OpModes.** Autos as annotated classes the Driver Station lists and selects natively.
- **DriverBoard.** Status on the Driver Station itself — the one screen a driver is certainly
  looking at.
- **Dual IMU.** The Pigeon and Systemcore's onboard IMU read as one, measuring angular acceleration
  from two accelerometers instead of differentiating a gyro.
- Onboard IMU, typed SmartIO pins, I²C with the SCL/SDA swap handled, Hailo game-piece detection,
  and a Systemcore simulator that makes a full disk or a pinned core reachable in a test.

What changed for you — five decorators, because Commands v3 took the names and gave them
incompatible return types:

| was | now |
|---|---|
| `until` | `untilTrue` |
| `andThen` | `then` |
| `alongWith` | `together` |
| `raceWith` | `racing` |
| `withTimeout` | `timeoutAfter` |

`AutoSelector.getChooser()` returns `Selectable<String>` — alpha-7 deleted `SendableChooser`,
`SmartDashboard` and `Sendable` outright, so there is no type left to return. Two methods on it
rename with it: `setDefaultOption` → `addDefault`, `addOption` → `add`. The widget also moves from
`/SmartDashboard/<key>` to `/<key>`, so a hardcoded dashboard layout needs repointing.
`ServoMechanism.getServo()` is `getPwm()`, and servos cannot be driven from Systemcore at all — it
is 3.3 V and nowhere near the current. Everything else kept its name. PhotonVision and ChoreoLib
have no 2027 build.

At the time of this historical beta.2 entry, 867 tests passed on Windows and Linux; the documentation
carries a list of the facts that could not be verified rather than guessing at them.

---

Everything below is the 1.x line: WPILib 2026 on a roboRIO, current release `v1.12.0`. It is the
branch to use on a robot you are competing with, and none of it describes 2.x.

## v1.12.0: the devices, not the count

The spec sheet has always known every CAN device the robot is driving. It was publishing the tally —
`Hardware/CanDevices: 15`, `Hardware/Inventory: ["CANcoder|4", "Pigeon2|1", "TalonFX|10"]` — and
throwing away the part a pit crew needs. The map now goes out whole as well:

```text
Hardware/Devices  ["canivore|1|TalonFX", "canivore|2|TalonFX", "canivore|3|CANcoder", ...,
                   "rio|0|Pigeon2", "rio|20|TalonFX", "rio|21|TalonFX"]
```

`bus|id|type`, sorted by bus and then numerically by id, so the list reads down a bus the way a
wiring loom does. The type is each device's own class name rather than a guess, so a module built on
a TalonFXS reports a TalonFXS. At two in the morning in a pit the question is which id is on which
wire, and whether the device that stopped answering is on the rio bus or the CANivore — a tally
cannot say. `CanDevices` and `Inventory` are unchanged and still published: a count is the right
shape for a glance, and this is the right shape for a diagnosis.

Key list in [docs/advanced/robot-identity.md](docs/advanced/robot-identity.md).

---

## v1.11.0: what the robot is made to do

The spec sheet says what the robot is made of. This says what it is made to do, under
`/Catalyst/Robot/Catalyst/`:

```text
Catalyst/InUse                  ["Autopilot", "Goal Director", "Physics Core", "Sequence", "Strategist"]
Catalyst/Autopilot/Names        ["Cycle"]
Catalyst/GoalDirector/Names     ["STOW"]
Catalyst/PhysicsCore/Names      ["BALANCED"]
Catalyst/Sequence/Names         ["ThreePiece", "LeaveAndShoot"]
Catalyst/Strategist/Names       ["CoPilot"]
```

Nothing is declared, and there is no builder call to add. Autopilot, Strategist, Sequence, Goal
Director and Physics Core each record themselves as they are built, with the name they were built
under — `Autopilot.build()` records an autopilot because an autopilot was just built. A feature list
a team maintains by hand is a list of what they meant to use; this one is a list of what came up, and
when the two differ the second is the one worth seeing on a driver station. A robot that runs none of
them publishes no `Catalyst` group at all rather than five false flags.

Registration normally lands *after* `declare(...)`, since teams declare at the top of
`RobotContainer` and build their behaviours further down, so each record refreshes the sheet — and
NT4's retained values mean a dashboard connecting mid-match still receives the finished list.

Key list in [docs/advanced/robot-identity.md](docs/advanced/robot-identity.md).

---

## v1.10.0: the robot says who it is

One line in `RobotContainer` and the robot publishes a spec sheet under `/Catalyst/Robot/`:

```java
RobotIdentity.declare("Ratchet");
```

Team number, season, which roboRIO this is and its serial and image, the Catalyst and WPILib versions,
the brownout threshold, the CAN inventory — and, as soon as a `SwerveSubsystem` exists, the drivetrain
type, module count and positions, track width, wheelbase, odometry rate and top speed. None of it is
passed in, because anything passed in can drift: a team that regears the drive and forgets to edit an
identity block would publish last month's robot with this month's confidence.

`RobotIdentity.named(...)` takes the handful of facts nothing can measure — frame perimeter, bumpers,
height, your own code version, what the power distribution channels are wired to, and the Tuner X
module constants (the only route to the gear ratios, since Phoenix does not hand them back).

**A fact Catalyst does not know is absent from the wire.** Not zero, not `-1`, not an empty string. A
robot with no swerve publishes no drivetrain group at all; a project with no PathPlanner settings
publishes no mass. A dashboard can tell an absent key from a published one; it cannot tell a
placeholder from a measurement, because a zero on the wire looks exactly like a zero that was
measured. Catalyst Console leaves an unpublished fact off the sheet rather than dashing it, since a
dash beside "Gyro" reads as a robot that has no gyro when the truth is that it never mentioned one.

Publishing happens once at boot and that is enough. NT4 servers keep the last value of every topic and
send it to each subscriber on subscribe, so a dashboard that connects mid-match, or reconnects after
the radio drops, gets the sheet without the robot repeating itself. Nothing is marked persistent —
a persistent topic would be saved to the rio and republished by the *next* boot, so a build that
crashed before declaring itself would serve last week's numbers with a fresh timestamp.

Catalyst also names its own build now. `CatalystVersion.describe()` returns `1.10.0 (6e02513, dirty)`
— the version and git stamp are compiled in by the build, so they survive being shaded into a robot's
fat jar, which is where `Package.getImplementationVersion()` used to come back null.

Full key list in [docs/advanced/robot-identity.md](docs/advanced/robot-identity.md). 867 tests.

---

## v1.8.0: Contact physics, and a driver station console

### Catalyst Console

[**Catalyst Console**](https://github.com/TomAs-1226/CatalystConsole) is a driver station dashboard for
teams running Catalyst. Live telemetry, alerts straight from `AlertManager`, live tuning of whatever
the robot declares tunable, Physics Core state, the REBUILT field in 3D with your robot on it, and
Driver Station logs laid out so they can actually be read.

It ships inside the Catalyst desktop app — install that and there is a **Driver Console** entry that
launches it — and is available on its own as well.

It never controls the robot: FRC requires the official NI Driver Station and only one DS may hold that
connection, so there is no code path here that opens it. Nothing it does may impede driving, and it
never invents a number — an unpublished topic shows a dash. Most of what it displays, Catalyst already
publishes, so for most teams there is nothing to wire up.

### Contact physics


Simulated robots used to drive through walls, and game pieces did not exist. Both are now solid, and
what happens when they meet depends on what they are made of — a foam ball dies on carpet and comes
back off the polycarbonate, because `ContactMaterial` carries that difference rather than a single
global bounciness.

`CollisionField` holds the solid parts of the field and treats the robot as an oriented box, since a
robot at 45 degrees needs noticeably more room than one square to the wall. `SimulatedRobot` takes an
opt-in collision field, and an impact leaves the wheel velocity alone on purpose: a swerve wheel
measures rolling along its own axis, so a robot stopped dead by a wall has encoders still claiming
forward motion. That gap is exactly what `DisturbanceEstimator` decomposes, and it only exists if the
simulation reproduces it.

44 new tests, including a test autonomous routine checked against ground truth. 369 in total.

## v1.7.0: Physics Core validated in simulation

Physics Core shipped feature-complete in 1.6.0 and had never been run against a known truth. `SimulatedRobot`
provides one, and `PhysicsValidator` marks Physics Core against the RFC's acceptance criteria:

```text
Physics Core simulation validation: 9/9 passed
  PASS  Fused velocity beats encoders during slip - 48% less velocity error than the wheels alone
  PASS  Impacts are reported once, promptly - one event, 40 ms after impact
  PASS  Confidence falls without vision and recovers with it - 0.97 -> 0.59 -> 0.99
  PASS  Release-state prediction beats aiming from the present - 1 cm vs 36 cm (96% better)
  ...
```

**Building it found three real defects that 300 unit tests had missed.** Fusion was silently disabled
for anyone calling `update(PhysicsSample)` directly; the collision detector fired every time the robot
launched off the line; and the wheel-trust floor was high enough that the filter re-joined the wheels
part way through a slip. The headline number went from **0.08% to 48%** once they were fixed.

The simulator deliberately does things Physics Core does not model — wheel radius error, accelerometer
bias, encoder noise, wheels that skid through a sideways hit — because a simulator built from the
estimator's own assumptions proves nothing.

Also new: **[Measuring Your Robot](docs/advanced/physics-measurement.md)**, covering how to measure
each input with pit tools and, more usefully, which ones matter. **Mass does not affect the traction
limit at all** — a heavier robot needs more force and gets proportionally more grip, and the two cancel
exactly. `ModelUncertainty` will tell you which measurement is actually limiting you.

## v1.6.0: Physics Core, completed

Everything the [Physics Core RFC](https://github.com/TomAs-1226/FrcCatalyst/issues/33) asked for. On
top of v1.5.0's shadow mode:

- **A live centre of mass.** Describe your elevator and arm once and the tipping margin tracks them —
  raise a 10 kg carriage 1.2 m on a 60 kg robot and the CoM moves 20 cm, which a static constant
  cannot see. Also gives you the field-relative end-effector pose for free.
- **Closed-form ballistics**, so a shot gate has a real time of flight instead of a magic constant.
- **Online identification** of `kS`/`kV`/`kA` and battery internal resistance from normal driving —
  **reported, never applied.** There is no method that writes a gain.
- **Fault isolation** that names a cause: which residuals move *together* separates wheel slip from a
  wheel-radius calibration error.
- **Capability evaluation** — "feasible? 1.42 s, 9.4 V minimum, 4.2 cm error, 7.1 cm tip margin, low
  risk" — before the action is scheduled.
- **Counterfactual replay** over recorded samples, and a disturbance injector so detectors can be
  tested without a field.

```java
if (evaluator.evaluateDriveTo(physics.state(), scoringSpot, 55).isReliable()) { score(); }

drive.setSpeedMultiplier(limits.speedScale());   // opt-in: it computes, you apply
```

**Still not intrusive.** The one piece that could change how the robot drives has no installer and no
periodic hook. 214 HAL-free tests. See the [guide](docs/advanced/physics.md) and
[roadmap](docs/ROADMAP.md).

## v1.5.0: Physics Core (optional physical-intelligence layer)

Every other part of Catalyst tells the robot what to do. **Physics Core** is the part that notices
what the robot *did*. It fuses wheel odometry and the IMU into one velocity with an honest confidence
attached, scores which wheel is lying when a tyre breaks loose, notices when something hit the robot,
and predicts where the robot will be at the instant a shot actually leaves it.

```java
LaunchState launch = physics.predictLaunchState();     // 120 ms ahead, at release
var shot = aimingSolver.calculate(launch.pose(), launch.fieldVelocity());

if (physics.analyze().isSlipping()) { /* your odometry is drifting right now */ }
if (physics.state().quality().level() == LOST) { /* stop trusting the pose */ }
```

**Entirely optional and strictly advisory.** It writes no pose, schedules no command, blocks no
transition, and changes no setpoint — every existing API works identically without it. This release is
Phase 1 (shadow mode): observation only, 94 HAL-free unit tests, telemetry under `Catalyst/Physics/...`.
See the [Physics Core guide](docs/advanced/physics.md) and the [roadmap](docs/ROADMAP.md).

## v1.4.0: Catalyst Desktop (optional companion app)

An **optional** desktop app (Windows now, macOS via CI) puts every Catalyst tool in one native window,
installs the vendordep into your robot project with one click (offline), auto-updates, and carries an
AI-agent connector — an MCP server exposing the tools and a distilled knowledge graph to agents. **No
library API changes:** the app is entirely optional and the library works exactly as above without it.
Grab the installer from the [latest release](https://github.com/TomAs-1226/FrcCatalyst/releases/latest).

## v1.3.3: LoopMonitor

A small measurement tool for the loop-overrun problem team 3211 hit. Drop a `LoopMonitor` in
`robotPeriodic()` — it tracks your real loop time, publishes it under `Catalyst/Loop/Robot/...`, and
raises one warning when the rolling average sits over the 20 ms budget (so a single startup spike
does not cry wolf). Pairs with the [loop-cost guide](docs/advanced/logging.md): measure first, then
reach for the levers. Additive, and the stats are unit-tested with no HAL. See the [CHANGELOG](CHANGELOG.md).

## v1.3.2: field-centric red flip & loop-cost guidance

Two fixes from team 3211's competition report. Field-centric drive now sets the operator perspective
explicitly on the request, so the red-alliance forward flip is guaranteed rather than relying on the
CTRE default (`SwerveSubsystem.periodic()` already publishes the perspective from the alliance each
loop). A new [loop-cost section](docs/advanced/logging.md) lays out how to keep the loop under 20 ms —
disable tunables at competition, profile vision, halve telemetry, prefer a CANivore. See the
[CHANGELOG](CHANGELOG.md).

## v1.3.1: audit fixes

A full adversarial audit of the library. Nine verified issues fixed — including two that could crash
the robot loop (a throwing `zeroed()` escaping a rejected request; `Action.run(Command)` on reuse) —
plus a state machine that now resumes a transition interrupted by a disable, and a `spinUpAndWait`
that no longer stops the wheel just before a shot. One subtle swerve skew-sign discrepancy is
reported for simulation review rather than flipped blind. See the [CHANGELOG](CHANGELOG.md).

## What's New in v1.3.0: an understandable state machine, servos, live debugging

Built around making the state machine easy to read and debug ([#29](https://github.com/TomAs-1226/FrcCatalyst/issues/29)),
plus a couple of lean components. All additive.

- **`explain()`** — `superstructure.explain()` prints a plain-language dump of what you built and why
  it's stuck. The one-call "just tell me what's going on" button.
- **State Machine Internals page** — a "how it works under the hood" guide with a symptom → log-key
  debug map. See [docs/advanced/statemachine-internals.md](docs/advanced/statemachine-internals.md).
- **Browser state-graph tool** — paste your machine's graph from the log and *see* it: states, edges,
  guards, and flagged dead-ends/unreachable states.
- **`ServoMechanism`** — a lean PWM-servo mechanism (hoods, ratchets, funnel flappers), a first-class
  state-machine member too.
- **`SimDashboard.statusPanel(...)`** — a live text card in the sim cockpit; the example wires a servo
  to a tiny state machine and shows its `explain()` output live.

Full notes: [CHANGELOG.md](CHANGELOG.md).

## What's New in v1.2.1: shooter, sim, and logging plumbing

A maintenance release that clears the issue backlog and the ready PRs. All additive.

- **Torque-current FOC velocity control** for shooters ([#20](https://github.com/TomAs-1226/FrcCatalyst/pull/20)) —
  `FlywheelMechanism` torque-current mode with a per-loop amps-feedforward `track(...)`, closing the
  last [#17](https://github.com/TomAs-1226/FrcCatalyst/issues/17) gap.
- **Swerve sim opt-out** ([#19](https://github.com/TomAs-1226/FrcCatalyst/pull/19)) — the internal
  sim thread stands down when maple-sim takes over, plus `getModuleTargets()` as the clean
  mechanism-level bridge seam.
- **`AimingSolverVector`** ([#27](https://github.com/TomAs-1226/FrcCatalyst/pull/27)) — a second,
  vector-adding shoot-on-the-fly solver alongside the time-of-flight `AimingSolver`.
- **All telemetry routes through `CatalystLog`** ([#24](https://github.com/TomAs-1226/FrcCatalyst/issues/24)) —
  swap the sink once and every stream follows; existing NT keys unchanged.

Full notes: [CHANGELOG.md](CHANGELOG.md).

## What's New in v1.2.0: a real state machine for the whole robot

Resolves [#22](https://github.com/TomAs-1226/FrcCatalyst/issues/22). The new
`frc.lib.catalyst.statemachine` package replaces `SuperstructureCoordinator`, which only ever
understood `LinearMechanism` and `RotationalMechanism` positions and so could not describe a whole
robot. Backward compatible — the coordinator is deprecated but frozen, not removed, and existing
robot code keeps working unchanged.

- **Every mechanism type, plus yours.** All nine Catalyst mechanisms (elevator, arm, differential
  wrist, turret, flywheel, roller, claw, winch, pneumatic) have a typed binding. Any `SubsystemBase`
  you wrote yourself reaches the same fidelity through four escape-hatch tiers in `Mechanisms`:
  `instant` (fire and forget), `custom` (a method call plus a real arrival test), `commands` (you
  already expose `Command` factories), and `build` (units, tolerance, ranges, notes, re-assertion).
  The engine knows nothing about the typed bindings — it knows only `Actuator` — so a team's own
  swerve or climber is not second-class.
- **A transition graph, not a preset applier.** You declare which state changes are legal; an edge
  you did not declare is a request the robot refuses, with a reason, in the log. On top of that:
  guards and entry guards, global interlocks, per-edge staged actuation (raise the elevator *then*
  swing the arm), optional multi-hop routing, per-state and per-edge deadlines, and fault policies.
- **Arrival is proven, never assumed.** `current()` is only ever a state whose every gating
  mechanism was *measured* to be at its goal. This is the bug that made the old coordinator
  dangerous: it set the current state to the target even when a transition was interrupted or timed
  out, so the next transition planned its route from a state the robot was not in. Now a timeout
  leaves the machine where it actually is.
- **Logging you do not have to build.** A structured schema under `/Catalyst/<prefix>/` covering the
  graph, the live phase, progress and deadlines; a `Blocker` string that names *which* mechanism is
  holding things up; a 50-entry transition history with outcomes and per-mechanism arrival times;
  and one-shot Driver Station warnings, so you can diagnose a stuck superstructure with no dashboard
  at all.

Full guide: [docs/advanced/statemachine.md](docs/advanced/statemachine.md).

## What's New in v1.1.0: audit fixes from a full robot port

Resolves the 15-finding v1.0.0 audit ([#17](https://github.com/TomAs-1226/FrcCatalyst/issues/17)) from porting Team 5805's clone of team581's 2026 comp-bot onto Catalyst. Backward compatible.

- **Swerve simulates now.** `SwerveSubsystem` starts a 200 Hz sim thread, so the drivetrain actually moves in the simulator instead of freezing.
- **`CatalystGyro` stopped wiping the Pigeon 2 mount pose** (the default config apply is gone; opt in with the new config-taking constructor).
- **Correctness fixes**: `LinearMechanism.zero()` sets `hasBeenZeroed`; `pathfindToPose()` is lazy; `xBrake()`/`idle()` hold their requirement; PathPlanner path following is closed-loop and keeps its feedforwards; `configurePathPlanner()` fails loudly.
- **New API**: runtime current limits (`CatalystMotor.setSupplyCurrentLimit(...)`), current-spike homing (`mechanism.homeOnCurrent(...)`), `RotationalMechanism.hasBeenZeroed()`, `SwerveSubsystem.setMaxAngularRate(...)`.
- **Packaging**: the vendordep now lists the PhotonVision, PathPlanner, and Phoenix repos so transitives resolve; corrected the install coordinate and test-coverage wording.

## 🎉 v1.0.0 is here: out of beta

**FrcCatalyst is 1.0.0.** After a long beta run (v0.3 through v0.10) and four
release candidates, the library is stable, documented, and ready for the 2026
season. Every mechanism, the swerve stack, Shoot-On-The-Fly aiming, the behavior
framework, logging, and the generic `SimDashboard` are covered by a real unit
test suite and proven in the simulator and on a real robot.

Thank you to everyone who filed issues and PRs through the beta, especially
**@avrahamavraham** and the teams following along on Chief Delphi. This is your
release too.

1.0.0 is the same code as rc4, promoted after the release-candidate series held
up. Semantic versioning starts here: the public API is stable, and breaking
changes wait for 2.0.0. Go build something awesome. 🚀

## What's New in v1.0.0-rc4: community PRs, telemetry, swerve, sim, vision

- **Merged 7 community PRs** (thanks @avrahamavraham): red-alliance field-centric fix, wheel-radius-based max angular rate, an `idle()` command + ChassisSpeeds publisher, struct logging, a logging enable/disable toggle, and custom `WpilogSink` destinations.
- **Struct + struct-array logging** end to end: `CatalystLog.log(key, struct, value)` and `(key, struct, array)` publish any WPILib struct type (poses, module states) as real objects in AdvantageScope, through both the NetworkTables and WPILOG sinks.
- **Swerve module telemetry**: measured and target `SwerveModuleState[]` publish to `/Catalyst/Swerve/ModuleStates` and `/ModuleTargets` for the AdvantageScope swerve view.
- **SimDashboard v2**: per-mechanism sparkline history, a pause/resume toggle, and CSV export of the live snapshot.
- **`SimCameraSource`**: a vision source that emits noisy, latency-delayed pose estimates from a simulated pose, so the multi-camera fusion pipeline runs in the simulator with no hardware.
- **WPILib 2027**: done, and it is this branch. See v2.0.0-beta.2 above.

## What's New in v1.0.0-rc3: Configurable simulation

- **`SimDashboard`** (`frc.lib.catalyst.sim.SimDashboard`): a generic, dependency-free simulation cockpit. Register any mechanism with `dash.add(...)` and it renders a fitting live widget from that mechanism's `describe()`, plus opt-in `.button()` / `.command()` / `.slider()` / `.toggle()` controls. Browser input is queued and run on the main thread, and `start()` / `update()` no-op off simulation, so the same calls are safe to leave in real robot code. Default port 5805.
- **Self-describing mechanisms**: every mechanism now implements `describe()`, returning a uniform `MechanismView` snapshot, so the dashboard (or your own tooling) can read its state without knowing its concrete type.
- **Real sim for four more mechanisms**: Roller, Claw, Winch and Differential Wrist now run physics in simulation (`FlywheelSim` / `DCMotorSim` / `ElevatorSim`), joining the rest. New sim-only helpers: `setSimHasPiece(boolean)` on Roller and Claw, and the `loadMass` / `momentOfInertia` builder fields.
- **`MechanismShowcase` example**: drives one of every mechanism kind through a `SimDashboard` on port 5806, side by side with the game cockpit on 5805.

## What's New in v1.0.0-rc2

- **`AllianceFlipUtil`** — write your field coordinates once in blue-origin, call `AllianceFlipUtil.apply(...)` for the current alliance. Configurable field size + symmetry (rotational / mirrored), unit-tested.
- **[Shoot-On-The-Fly Visualizer](https://tomas-1226.github.io/FrcCatalyst/tools/aiming/)** — a new browser tool: drag the robot, set a velocity, see the virtual goal / lead / turret bearing / feedforward rate update live, running the exact `AimingSolver` math. Copies the `track(...)` wiring.

## What's New in v1.0.0-rc1 — Preseason Release Candidate 1

The Shoot-On-The-Fly stack, hardened and proven. Backward compatible.

- **Fixed a real SOTF bug:** the aiming solver's virtual-goal iteration was off-by-one, so even a *perfect* shot landed slightly off when moving — an error that scaled with speed and could never reach zero. The solve now converges to a true fixed point; a closed-loop unit test over **4,459** pose/velocity cases confirms the ideal shot lands within **1.3 × 10⁻¹⁴ m** of the target.
- **`flywheel.track(...)` and `hood.track(...)`** — continuous setpoint tracking so RPM and hood follow the live distance during SOTF (closes the radial-motion gap; the turret already had `track`).
- **`turret.track(solution, heading, yawRate)`** — exact analytic-rate velocity feedforward, so the turret leads a moving goal even while the chassis spins. Plus `turret.aimErrorDeg(...)` / `isOnTarget(...)` for "ready to shoot" gating.
- **TurretMechanism now self-simulates** (`DCMotorSim`) — turret/SOTF code moves in the WPILib simulator with no hardware.
- **First JUnit test suite ships with the library** (`./gradlew test`): SOTF proof, solver self-consistency, lead geometry, NaN/edge cases, and turret continuous-wrap.
- Velocity-aware **NaN guard** in the solver so a pose glitch can't poison the aim.

## What's New in v0.10.1-beta

- **Fixed: `slowModeWhileHeld` (and the reset commands) no longer require the drivetrain**, so holding slow mode keeps you driving instead of interrupting the default command. No more `.proxy()` workaround, and it behaves in sim. Thanks to tcrvo (3211) for the report.

## What's New in v0.10.0-beta

- **Reactive autonomous architecture** — blend a planned PathPlanner route with reactive behavior (chasing pieces, auto-aligning) the way it's actually done in 2026:
  - **`PathCorrection`** — bend a path toward a live target *without leaving it* via PathPlanner's feedback-override (face a goal while following the path; shoot-on-the-move). Overrides are always cleared on command end — no leaks.
  - **`SwerveSubsystem.pathfindThenFollowPath(name)`** — rejoin the plan from wherever a deviation left you (the primitive most teams miss), plus `followPath(name)` for exact segments.
  - **Auto Builder** command templates map onto these; full [Autonomous Architecture](https://tomas-1226.github.io/FrcCatalyst/advanced/autonomous.html) guide explains plan-as-feedforward vs reaction-as-feedback.

## What's New in v0.9.0-beta

- **Auto Builder tool** — generate a behavior-framework auto (resilient `BehaviorEngine` sequence or utility `Strategist`) in the browser. Path-following stays with PathPlanner / Choreo; the tool builds the reactive strategy layer. [Open it](https://tomas-1226.github.io/FrcCatalyst/tools/auto/).
- **`BrownoutMonitor` is now passive by default** — no output throttling or tripping unless you explicitly `.enableThrottling()` / `.tripsRobotSafety(true)`, with warnings that those behaviours are aggressive.
- **maple-sim support** — `SimGamePieces` (game-piece viz) + `SwerveSubsystem.setSimPose(...)` seam + a [wiring guide](https://tomas-1226.github.io/FrcCatalyst/advanced/simulation.html). Dependency-free — you add maple-sim to your own project; Catalyst provides the integration.

## What's New in v0.8.0-beta

- **Choreo paths** — `swerve.followChoreoPath(name)` (via PathPlanner, no extra dep).
- **`driveToPiece`** — vision-pursuit primitive for the Autopilot acquire step.
- **`WheelRadiusCalibration`** — spin the robot, get the corrected wheel radius (fixes CAD-vs-real odometry drift).
- **`BrownoutMonitor`** — predict sag voltage, ease off output, preemptively trip `RobotSafety` before a brownout.
- **`CatalystMotor.optimizeCanBus()`** — cut CAN-bus load on high-device-count robots (opt-in).
- **`WpilogSink`** — record everything to a standard `.wpilog` that opens in AdvantageScope (no extra dep).
- Roadmap updated: Tier 2 complete; QuestNav + maple-sim saved for later with integration notes; Auto Builder / log-scrubber tools declined (PathPlanner + AdvantageScope already do those).

## What's New in v0.7.0-beta

- **`SystemCheck`** — pre-match self-test. Run every subsystem through a verification routine from one button; get a per-test pass/fail board, a `Ready` go/no-go, and a copy-paste report. Catches loose connectors, inverted motors, dead followers, stuck encoders — the failures that actually lose matches. No mainstream FRC library packages this. [Guide](https://tomas-1226.github.io/FrcCatalyst/advanced/system-check.html).
- **[Roadmap + competitive analysis](https://tomas-1226.github.io/FrcCatalyst/ROADMAP.html)** — where Catalyst stands vs YAGSL / AdvantageKit / maple-sim / QuestNav / Choreo, and what's next (QuestNav pose source, maple-sim physics sim, deterministic replay).

## What's New in v0.6.1-beta

- **Cleanup pass.** Audited every doc example against the source; fixed methods that were documented but never built and two browser tools generating non-compiling code.
- Added `SwerveSubsystem.getFieldRelativeSpeeds()` (the correct input for SOTF — robot-relative speeds would mis-aim), `getMaxSpeedMPS()`/`getMaxAngularRate()` getters, and `RobotSafety.trip(...)`/`tripCommand(...)`.
- Confirmed + documented PathPlanner `AutoBuilder` support.

## What's New in v0.6.0-beta

- **Behavior framework** (`frc.lib.catalyst.behavior`) — game-agnostic autonomous + assisted-driving orchestration:
  - **`BehaviorEngine`** — resilient autos that fall back (or bail to a sure-thing score) when a piece isn't where you expected.
  - **`Strategist`** — utility selector: "chase scattered pieces until the goal's met or time runs short, then go align and shoot," expressed as crossing score curves. No state machine.
  - **`Autopilot`** — teleop cycle co-pilot: hold a button, the robot runs acquire → score → repeat, releases to you instantly.
  - **`Action`** — the atomic building block (command + precondition + success + cost), composed from `pathfindToPose`, `AimingSolver`, mechanisms, vision. Carries forward to future games unchanged. See [the guide](https://tomas-1226.github.io/FrcCatalyst/advanced/behavior.html).
- **Multi-camera vision hardening** — `VisionSubsystem` now fuses 4+ cameras deterministically (snapshot, NaN-guard, timestamp-ordered adds, quality/index tiebreaks) so vision-driven decisions are reproducible.

## What's New in v0.5.1-beta

- **`ShotCompensation`** — live aim-bias module for when you're defended or the tables drift. Turret/distance/RPM/hood nudges (D-pad-bindable), a SOTF-aggressiveness scale, and a velocity deadband + clamp so a defender's hit can't fling the turret.
- **`AimingSolver` hardened** — consumes `ShotCompensation`, adds `.maxRange(...)` feasibility, and exposes the analytic field-bearing rate for turret feedforward.
- **Turret velocity feedforward** — `track(...)` now leads a moving goal via `kV` feedforward instead of lagging a loop behind.

## What's New in v0.5.0-beta

- **`TurretMechanism`** — single-axis turret with the continuous-angle wrap / soft-limit unwrap logic done right (picks the shortest reachable move, only unwraps when blocked). Field-relative aim, vision lock, optional CANcoder homing.
- **`AimingSolver`** — Shoot-On-The-Fly math (virtual-goal method, iterated). Pure + unit-testable; feed it robot pose + field velocity, get back a field aim bearing, distance, flight time, RPM and hood from your lookup tables. Pairs with `TurretMechanism.track(...)` for shoot-while-moving. Full writeup: [Turret & Shoot-On-The-Fly](https://tomas-1226.github.io/FrcCatalyst/advanced/aiming.html).

## What's New in v0.4.1-beta

- **`GhostReplay`** — record a teleop drive, replay it later as a ghost pose for driver practice. CSV files under the deploy directory, ghost pose published to NT for AdvantageScope field overlay.
- **Per-mechanism `bindRumble(events, pattern, channel)`** shortcut — picks the mechanism's natural event (Claw/Roller → has-piece, Flywheel → at-speed, DifferentialWrist → at-setpoint). One-liner instead of having to remember which trigger to bind.

## What's New in v0.4.0-beta

- **Driver feel** — `RumbleEvents` (bind any Trigger to controller rumble, five built-in patterns) and `DriverProfile` (deadband, response curve, max-speed cap, slow mode — swap drivers by swapping profiles).
- **`RobotState`** — one singleton wrapping `DriverStation` and `RobotController`. Cached, has ready-to-bind triggers (`lateMatch(20)`, `lowBattery(11.0)`, `autonomous()`).
- **SysId on every motor** — `mechanism.sysIdQuasistatic(Direction)` / `.sysIdDynamic(Direction)` work out of the box. Phoenix-6 SignalLogger captures the data; just call `SignalLogger.start()` in `robotInit()`.
- **`LimelightTriggers`** — `hasTarget()`, `tagInView(int)`, `detectorClass("note")`, `targetWithinArea(2.0)`, etc.
- **`SwerveSetpointGenerator`** — accel-clamped chassis-aware setpoint wrapper for the common skid case.
- **Health Dashboard timeline** — recent `HealthHistory` events as severity-colored swim-lanes with hover tooltips.

## What's New in v0.3.6.1-beta

- **Silent follower loss in Linear / Rotational, fixed.** `.follower(canId, oppose)` is now additive on every mechanism (same fix that landed for Claw and Flywheel in v0.3.5). The pre-existing `additionalFollower(...)` workaround is `@Deprecated` and now forwards to `.follower(...)`.
- **`RollerMechanism` now supports followers** — two-motor intakes with one builder call per follower.
- **Builder UI generated code that didn't compile** for elevator / arm / roller. The schema was using `gravity()` (no such method, it's `gravityGain()`), `toleranceDegrees()` (it's `tolerance()`), and `intakeVoltage / outtakeVoltage / holdVoltage` on Roller (it's `intakeSpeed / ejectSpeed / stallDetection`). All four fixed. The Intake preset now also wires a mirrored follower so 2-motor intakes work out of the box.

## What's New in v0.3.6-beta

- **`CANRegistry`** — every `CatalystMotor` (and any CANcoder it touches) now auto-claims its `(bus, id)` at construction. Duplicates throw with both sides named. Plan is published to `/Catalyst/CAN/Devices`.
- **CAN ID Planner ships a "Generate Catalyst Java" button** — emit a `CANIds.java` with `SCREAMING_SNAKE_CASE` constants and a static block that pre-registers every planned device. Call `CANIds.init()` from `Robot.robotInit()` and a missing or mis-named device crashes the program at boot instead of failing silently mid-match.

## What's New in v0.3.5.1-beta

- **Five hosted tools, no install required.** Open [tomas-1226.github.io/FrcCatalyst/tools/](https://tomas-1226.github.io/FrcCatalyst/tools/) and you get [🛠️ Catalyst Builder](https://tomas-1226.github.io/FrcCatalyst/tools/builder/), [🎚 Catalyst Tuner](https://tomas-1226.github.io/FrcCatalyst/tools/tuner/), [🩺 Health Dashboard](https://tomas-1226.github.io/FrcCatalyst/tools/health/), [📈 Motion Profile Visualizer](https://tomas-1226.github.io/FrcCatalyst/tools/motion/), and [⚡ MotorType Browser](https://tomas-1226.github.io/FrcCatalyst/tools/motors/) — all in one click.
- **Builder upgrades**: localStorage persistence, **download as `.java`**, **full subsystem class** mode (wraps the config in a `SubsystemBase` skeleton), and **import** to populate the form from an existing `Foo.Config.builder()...build()` snippet.
- **Tuner**: **Download gains JSON** — archive a working tune between events with one click.
- **Health Dashboard**: **Download report** — text snapshot of every check, ready to paste into team chat when triaging.
- **`RobotSafety.trippedTrigger()`** — returns a WPILib `Trigger` so you can bind safety responses in one line in `configureBindings()`.
- **`HealthHistory`** — fixed-capacity ring buffer of recent fire/clear events; auto-fed by `HealthMonitor`, published at `/Catalyst/Health/History`, queryable from robot code.

## What's New in v0.3.5-beta

- **`DifferentialWristMechanism` now uses Phoenix-6's native differential control** — `DifferentialMotionMagicVoltage` on the master with `DifferentialFollower` on the slave. Both targets are sent in one CAN frame and stay coordinated at firmware level. Slot 0 holds the pitch (average) gains; Slot 1 holds the roll (differential) gains, tunable separately via `.differentialPid(...)`. Thanks to **tcrvo** for flagging this on Chief Delphi.
- **Multi-follower support for Claw and Flywheel** — `ClawMechanism.Config.follower(canId, oppose)` is now additive (call it once per follower), and `FlywheelMechanism.Config.primaryFollower(...) / secondaryFollower(...)` add follower motors on each shaft. Thanks to **avrahamavraham** for catching that the single-follower limit was broken.
- **`RobotSafety` watchdog** — an opt-in cross-mechanism trip that fires when too many ERROR-severity health checks fire simultaneously. Hooks into `HealthMonitor`, publishes to `Catalyst/Safety/`, and runs your `onTrip` callback so team code decides what "all-stop" means.
- **Catalyst Builder UI** at `docs/tools/builder/index.html` — single-file form-driven Java code generator for every mechanism. Inspired by tcrvo / yteam3211's [FRC Catalyst Subsystem Generator](https://yteam3211.github.io/frc-catalyst-subsystem-generator).
- **More motor presets** — `KRAKEN_X44` / `KRAKEN_X44_FOC` (added in v0.3.3) joined by `NEO`, `NEO_VORTEX`, `NEO_550`, and `MINION`. `MotorType` also exposes a public constructor for anything we don't ship.

## What's New in v0.3.3-beta

> ⚠️ **Important fix — read if you used `MotorType.KRAKEN_X60_FOC` or `MotorType.FALCON_500_FOC` in earlier 0.3.x versions.** Those two presets shipped with the same stall torque as their non-FOC counterparts; Phoenix-6 FOC actually delivers ~30% more. `holdingVoltage(...)` was over-stated and sim torque under-stated by the same factor, so re-check hand-tuned `kG` values after upgrading. Details in [CHANGELOG.md](CHANGELOG.md).

- **Health Kit** — `frc.lib.catalyst.util.HealthCheck` + `HealthMonitor` give every mechanism a debounced fault layer with INFO/WARN/ERROR severities, live detail strings, and per-edge fire/clear hooks. Every built-in mechanism wires standard motor checks (over-current, high-temp, over-temp cutoff that auto-stops the motor) plus a few mechanism-specific ones (stall, not-zeroed, not-spinning-up, low-pressure). State publishes to `Catalyst/Health/...` on NT and forwards through the existing `AlertManager`.
- **Health Dashboard** — `docs/tools/health/index.html`, a single-file web viewer that connects to NT4 read-only, shows per-subsystem cards with severity-colored firing checks, filter buttons, and search. Pairs with the existing Tuner UI.
- **Kraken X44 presets** + a public `MotorType` constructor so teams using NEO, Minion, or any other motor can declare their own: `new MotorType("NEO 550", 0.97, 11000, 100, 1.4)`.
- **Teams can add their own health checks in one fluent call**: `HealthCheck.builder("Climber", "RopeSlack").severity(WARN).when(() -> ...).debounce(0.5).register();`

## What's New in v0.3.2-beta

- **Tunable PID + Motion Magic by default** — every closed-loop mechanism now publishes its gains under `Catalyst/Tuning/<MechanismName>/...` and applies dashboard edits live on the next robot loop. No extra robot code, no new dependencies, just deploy and tune. See [docs/advanced/tuning.md](docs/advanced/tuning.md). Lock everything for competition with one call: `TunableNumber.disableTuning()`.

## What's New in v0.3.1-beta

- **Fixed**: `ClawMechanism.hasPiece()` now OR-combines beam-break and stall detection (previously beam-break short-circuited the stall latch).
- **Added**: `PneumaticMechanism.timeInState()` for sequencing with `Commands.waitUntil`.

## What's New in v0.3.0-beta

- **Multi-follower support on `LinearMechanism`** — chain as many follower TalonFXs as you need. Each `withFollower(...)` call is now additive, fixing the v0.2 limitation that capped you at one.
- **In-house logging core** (`frc.lib.catalyst.logging`) — every mechanism routes telemetry through a pluggable `LogSink`. Default sink keeps the v0.2 `/Catalyst/...` NetworkTables layout so dashboards work unchanged.
- **AdvantageKit interop without bundling** — install a ~10-line `LogSink` to forward everything into AK, DataLog, or anything else. Catalyst itself has zero AK dependency. See [docs/advanced/logging.md](docs/advanced/logging.md).
- **IO + Inputs contract** (`frc.lib.catalyst.io`) — every mechanism now publishes a replay-shaped `*MechanismInputs` POJO each loop. Default Phoenix 6 / sim IO swaps land in v0.4.
- **Three new mechanisms** — `ClawMechanism`, `DifferentialWristMechanism`, `PneumaticMechanism`.
- **Configurable tolerances** — `RotationalMechanism` and `DifferentialWristMechanism` accept `tolerance(...)` in their builder; `LinearMechanism` already supports it.
- **Forward-limit auto-zero** on `LinearMechanism` (mirrors the existing reverse-limit support).
- **Bug fixes** — `RotationalMechanism.atPosition(name)` no longer ignores the configured tolerance; `LinearMechanism` auto-zero now seeds to `config.minPosition` instead of 0; sim motor count tracks the real follower count.

---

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
