---
layout: default
title: Installation
nav_order: 1
parent: Getting Started
---

# Installation
{: .no_toc }

Add FrcCatalyst to your WPILib robot project.
{: .fs-6 .fw-300 }

## Table of contents
{: .no_toc .text-delta }

1. TOC
{:toc}

---

## Prerequisites

- **WPILib 2027 alpha** installed ([download](https://github.com/wpilibsuite/allwpilib/releases)).
  Catalyst 2.x targets `2027.0.0-alpha-7`; the 2027 toolchain ships **Java 25**, and robot projects
  need Gradle 9.4.1 or later, the wrapper WPILib's alpha-7 template ships. Gradle 8.x fails with `Unsupported class file major version 69`.
- A **Limelight Systemcore** running the matching OS beta. The library and the OS are versioned
  together — see [Systemcore & WPILib 2027](../advanced/systemcore) before flashing anything.
- A **GradleRIO robot project** (created via the WPILib project generator).
- Vendordeps: **CTRE Phoenix 6** `26.70.0-alpha-2` or later — the first Phoenix build for WPILib
  alpha-7, published 2026-09-18. The 2.0.1 source pins **PathPlanner** `2027.0.0-alpha-4.1` as an
  optional compile-time dependency and LimelightLib `2.0.0-beta9-alpha7`, which the Catalyst
  vendordep supplies from 2.0.1 (see Option 1).

  {: .warning }
  > **CTRE devices need 26.70.x firmware.** Phoenix 6 `26.70.0-alpha-2` is the first Phoenix build
  > for WPILib alpha-7, but it **requires 26.70.x device firmware** — every TalonFX, CANcoder and
  > Pigeon has to be re-flashed before it will talk to this line, which makes moving a robot here
  > an afternoon's work, not a `git checkout`. See
  > [Versions and compatibility](https://tomas-1226.github.io/FrcCatalyst/versions.html).
  >
  > **PathPlanner is optional.** The 2.0.1 source includes the WPILib Commands v2 bridge needed by
  > PathPlanner while Catalyst uses Commands v3. PathPlanner itself remains `compileOnly`, so a
  > consumer that uses it must supply its matching vendordep/repository. This is a source dependency
  > statement, not a claim that autonomous behavior has been qualified on hardware.
  > Verify downloaded vendor JSON targets the intended 2027 version before building.

  **PhotonVision is not used.** There is no 2027 build, and Catalyst is Limelight-first on
  Systemcore — the pipeline is built into the hardware. If you had it installed for Catalyst 1.x,
  remove it.

## Which version this installs

**Catalyst `2.0.1`** (tag `v2.0.1`) is the library's current release, installed through JitPack as
`com.github.TomAs-1226:FrcCatalyst:v2.0.1`. The platform under it (WPILib 2027 alpha-7, Systemcore OS
beta 14, Phoenix 6 alpha) is still prerelease, and desktop tests are not on-robot qualification.
Release notes and artifacts are on the
[GitHub release](https://github.com/TomAs-1226/FrcCatalyst/releases/tag/v2.0.1).

Catalyst Horizon (2.5.0) is not released: it builds only from source on the `next/2.x-major` branch,
and it is not what the vendordep or the JitPack coordinate installs.

{: .note }
> **roboRIO with WPILib 2026?** This page is for Systemcore. A roboRIO project installs Catalyst
> 1.12.0 from `https://tomas-1226.github.io/FrcCatalyst/vendordep/FrcCatalyst.json`; its
> documentation, including its installation page, is at
> [/v1/](https://tomas-1226.github.io/FrcCatalyst/v1/getting-started/installation.html).

## Option 1: Vendordep (Recommended)

The easiest install. In WPILib VS Code, open the command palette and run
**WPILib: Manage Vendor Libraries → Install new libraries (online)**, then
paste:

```
https://tomas-1226.github.io/FrcCatalyst/beta/vendordep/FrcCatalyst.json
```

That adds FrcCatalyst 2.0.1 to your project and lets WPILib check for updates. The `/beta/` in that
address is kept on purpose: every 2.x robot installed before 2.0.0 already points there, so a robot
on RC1 sees the update. Old `/beta/` documentation links also still work.
A working 2.x project has these vendordeps in `vendordeps/`:

1. **Catalyst**, the URL above.
2. **CTRE Phoenix 6 `26.70.0-alpha-2`**, from the same **Manage Vendor Libraries** menu.
3. **Commands v3**, the vendordep that ships with WPILib 2027 (it is in the offline list).
4. **PathPlanner**, only if your robot uses it, at the `2027.0.0-alpha-4.1` build.

**LimelightLib comes with Catalyst; do not install it separately.** From 2.0.1 the Catalyst vendordep
carries `com.limelightvision:limelightlib-java:2.0.0-beta9-alpha7` itself. WPILib applies a
vendordep's Maven URLs only to that vendordep's own artifacts, and Limelight publishes no 2027
vendordep, so without this a fresh project failed with `Could not find
com.limelightvision:limelightlib-java`. PhotonVision is **not** part of this build.

{: .note }
> A new project's `.wpilib/wpilib_preferences.json` must hold your team number, or the GradleRIO
> build fails with `Could not find team number`. The WPILib project generator writes it; if you
> copied a project by hand, set `"teamNumber"` in that file.

## Option 2: JitPack (build.gradle)

If you'd rather add it by hand, put the JitPack repository and the
dependency in your robot project's `build.gradle`:

```gradle
repositories {
    // ... your existing repositories ...
    maven { url "https://jitpack.io" }
}

dependencies {
    // ... your existing dependencies ...
    implementation "com.github.TomAs-1226:FrcCatalyst:v2.0.1"
}
```

## Option 3: Local Maven (From Source)

If you prefer to build from source or need to modify the library:

```bash
# Clone FrcCatalyst
git clone https://github.com/TomAs-1226/FrcCatalyst.git
cd FrcCatalyst
git checkout v2.0.1
# Record and review the exact commit before building.
git rev-parse HEAD

# Test the library/example before publishing only to this machine.
./gradlew build publishToMavenLocal
```

The local Maven example below names the checked-out version. Publishing to local Maven does not
publish a release remotely. An included Gradle build can avoid local Maven publication entirely.

Then in your robot project's `build.gradle`:

```gradle
repositories {
    mavenLocal()
}

dependencies {
    implementation "com.frccatalyst:FrcCatalyst:2.0.1"
}
```

## Required: two JVM flags

Add these to your robot program's launch arguments. Without them the robot boots, the dashboard
connects, and the **first command scheduled** throws `ExceptionInInitializerError` from inside
WPILib — naming no class of yours, at whatever moment a driver first pressed a button.

```
--add-opens java.base/jdk.internal.vm=ALL-UNNAMED
--add-opens java.base/java.lang=ALL-UNNAMED
```

In `build.gradle`, after the template's `def deployArtifact = deploy.targets.systemcore.artifacts.wpilibJava`
line:

```groovy
def catalystJvmArgs = [
    "--add-opens", "java.base/jdk.internal.vm=ALL-UNNAMED",
    "--add-opens", "java.base/java.lang=ALL-UNNAMED",
]
deployArtifact.jvmArgs.addAll(catalystJvmArgs)              // on the robot
application.applicationDefaultJvmArgs += catalystJvmArgs    // simulateJava / run
test { jvmArgs catalystJvmArgs }                            // unit tests
```

The robot's flags belong on the Systemcore deploy artifact, not in a `frc { }` block: GradleRIO 2027
alpha-7 has no `frc` extension (it is `wpilib`), and the block fails with `Could not find method frc()`.

{: .warning }
> **Both are needed, and the second only appears once the first is fixed.** `jdk.internal.vm` gets
> the command scheduler *constructed*; `java.lang` gets a command *scheduled*. Add one, deploy, and
> you meet the other on the field.

Commands v3 runs on JDK continuations, which live in `jdk.internal.vm` and are reached by
reflection — hence the flags. Catalyst checks for both when it builds a command and throws something
legible if either is missing, so you find out at the line that built the command rather than several
seconds later. To ask directly:

```java
CommandRuntime.isAvailable();   // false means the flags are missing
```

## Verify Installation

Create a simple test in your `RobotContainer` to confirm everything is working:

```java
import frc.lib.catalyst.hardware.MotorType;
import frc.lib.catalyst.util.CatalystMath;

// In your RobotContainer constructor:
System.out.println("Kraken X60 free speed: "
    + MotorType.KRAKEN_X60.freeSpeedRPS() + " RPS");
System.out.println("Processed joystick: "
    + CatalystMath.processJoystick(0.5, 0.05, 2.0, 1.0));
```

If it compiles and prints the values, you're good to go!

## Next Steps

Head to the [Quick Start](quickstart) guide to build your first mechanism in under 5 minutes.

## Scope of this guide

This guide is for Systemcore OS beta 14 / WPILib alpha-7 / Java 25, not a roboRIO 2026 drop-in.
Preserve the two runtime `--add-opens` flags documented in the
[Systemcore guide](../advanced/systemcore). Device firmware must match the documented 26.70.x line.

2.0.1 is the library's current release, but desktop tests are not on-robot qualification: a green build
does not prove shot accuracy, wheel grip or calibration on your robot. The downstream Numbers
shooting simulation failure was diagnosed and repaired in an isolated team-repository fixture and
simulation model; see the
[17 October validation evidence]({% link advanced/shooting-simulation-validation.md %}).
Keep optional control/observer features at their documented defaults.
ARES 1.1 denotes the current multicamera scope; the ARES 2.0 ROS 2-style prototype is deferred.
Installing a library, desktop app or agent package never flashes firmware or deploys robot code.
