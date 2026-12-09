---
layout: default
title: Catalyst Linux handheld
parent: Advanced
nav_order: 14.3
---

# Catalyst Linux handheld
{: .no_toc }

What the pocket handheld reads from a Catalyst robot, and what this library promises to keep in place
for it.
{: .fs-6 .fw-300 }

1. TOC
{:toc}

---

{: .warning }
> **Parts of this page describe Catalyst Horizon (2.5.0), which is not released.** The published vendordep
> still installs 2.0.1. The `Possession/` names below and catalyst-agent 2.1.0, with its log and
> run-report routes, build only from the `next/2.x-major` branch; the released 2.0.1 line ships
> catalyst-agent 2.0.3, which has none of the 2.1.0 routes.

[Catalyst Linux](https://github.com/TomAs-1226/CatalystLinux) runs on an M5Stack CardputerZero and
is a pit companion for robots running Catalyst 2.x on Systemcore. It reaches the robot two ways,
both read-only: NetworkTables 4 on port 5810, and the [Catalyst Agent]({% link advanced/systemcore.md %}#running-catalyst-on-the-systemcore-itself)
over HTTP on port 9010. It never writes to either. A tuner that writes to the robot was offered for
it and not chosen.

Nothing on this page needs the handheld's own software to test. Its requests are recorded in
`agent/test_agent.py`, and the NetworkTables names below are checked by
`tools/check-handheld-contract.py`.

## The Agent routes it uses

| Route | Since agent | What the handheld does with it |
|---|---|---|
| `/api/system` | 2.0.0 | Asked every 3 seconds while a robot screen is open; the Robot and Health pages, the assistant's view of the Systemcore, and `lastRun` (2.1.0) |
| `/api/health` | 2.0.0 | Which routes this agent has (`routes`, from 2.1.0) |
| `/api/logs` | 2.1.0 | The list of `.wpilog` files to bring over: `logs[].name`, `logs[].bytes` |
| `/api/logs/<name>` | 2.1.0 | One log, resumed from the byte the handheld has (`Range: bytes=N-`); a `206` must start at N, a `416` means the copy is already whole |
| `/api/runs`, `/api/runs/<name>` | 2.1.0 | Each run's verdict, bugs and loop overruns, without reading a log |

Logs are pulled only while the robot program is not running an opmode (`OpMode/Running` below is
false), so a pull never competes with a match for the robot's processor or its network.

The agent's README describes each reply. A route's shape is versioned in `/api/health`'s `routes`;
a number goes up only when a reader written for the old shape would misread the new one.

## The NetworkTables names it reads

All are under `/Catalyst/`. These names are API: a rename breaks every handheld in the field with
no error, only an empty row. `tools/check-handheld-contract.py` reads the table below and fails if
the file named for a key no longer publishes its last segment.

| Key | Published by | What the handheld does with it |
|---|---|---|
| `Robot/Identity/Name` | `identity/RobotIdentity.java` | The robot's name on the Robot page and in 3D |
| `Robot/Identity/TeamNumber` | `identity/RobotIdentity.java` | Which team's event schedule and The Blue Alliance page |
| `Robot/Software/RobotCodeVersion` | `identity/RobotIdentity.java` | The `code` row: how the deployed build stands against the repository on the handheld |
| `Robot/Software/CatalystVersion` | `identity/RobotIdentity.java` | Library version on the Robot page |
| `Robot/Software/WPILibVersion` | `identity/RobotIdentity.java` | WPILib version on the Robot page |
| `Systemcore/BatteryVolts` | `system/SystemCoreStatus.java` | Battery on the glance page, the pit checklist, match trends |
| `Systemcore/BrownedOut` | `system/SystemCoreStatus.java` | Brownout warning |
| `Systemcore/BrownoutVolts` | `system/SystemCoreStatus.java` | The brownout threshold the battery is drawn against |
| `Systemcore/CanUtilization` | `system/SystemCoreStatus.java` | CAN bus utilisation, 0-1: one array with an entry per bus, `can_s0` first; the handheld shows the busiest |
| `Systemcore/CanDown` | `system/SystemCoreStatus.java` | A CAN bus that has gone down |
| `Systemcore/CanDownCount` | `system/SystemCoreStatus.java` | How many have |
| `Systemcore/CpuPercent` | `system/SystemCoreStatus.java` | Processor load |
| `Systemcore/TempCelsius` | `system/SystemCoreStatus.java` | Processor temperature |
| `Systemcore/RamFraction` | `system/SystemCoreStatus.java` | Memory use |
| `Loop/Robot/LastMs` | `util/LoopMonitor.java` | The Loop page |
| `Loop/Robot/AverageMs` | `util/LoopMonitor.java` | The Loop page |
| `Loop/Robot/MaxMs` | `util/LoopMonitor.java` | The Loop page |
| `Loop/Robot/OverBudget` | `util/LoopMonitor.java` | Loop overruns, flagged amber |
| `OpMode/Running` | `opmode/CatalystOpMode.java` | Whether logs may be pulled now, and the robot drawn as running |
| `OpMode/Active` | `opmode/CatalystOpMode.java` | The opmode named on the Robot page |
| `Health/ErrorCount` | `util/HealthMonitor.java` | Health tile count, in red |
| `Health/WarnCount` | `util/HealthMonitor.java` | Health tile count, in amber |
| `Health/History` | `util/HealthHistory.java` | The Health page's recent events |
| `Health/<subsystem>/<check>/firing` | `util/HealthMonitor.java` | Which checks are firing, and which part of the 3D robot glows |
| `Devices/Motors/Expected` | `identity/DeviceRoster.java` | Motors present against motors expected |
| `Devices/Motors/Connected` | `identity/DeviceRoster.java` | Motors present against motors expected |
| `Devices/Motors/Rows` | `identity/DeviceRoster.java` | The Motors page |
| `Match/TimeLeft` | `util/RobotSummary.java` | The match timer, in place of its own count when the robot publishes one |
| `Preflight/Ready` | `util/Preflight.java` | The pit checklist's code row |
| `Alerts/Errors` | `util/AlertManager.java` | Notifications |

Besides these it reads, by pattern rather than name, any key ending in `TemperatureC` (the hottest
mechanism), and `FMSInfo/` and `/SmartDashboard/Field/Robot` from WPILib itself.

## Published for it, not yet read

Names this library publishes for the handheld that its current release does not read yet. They are
held to the same rule, and checked the same way.

| Key | Published by | What it is for |
|---|---|---|
| `Possession/<mechanism>/State` | `placement/possession/PossessionCore.java` | `EMPTY`, `ACQUIRING`, `HELD`, `RELEASING` or `LOST`, from `PossessionCore.publishAs("<mechanism>")` |
| `Possession/<mechanism>/Holding` | `placement/possession/PossessionCore.java` | Whether a piece is in it as far as anyone knows |
| `Possession/<mechanism>/Reason` | `placement/possession/PossessionCore.java` | Why, in words: "dropped at t=…" names the sensor that saw it go |
| `Possession/<mechanism>/Drops` | `placement/possession/PossessionCore.java` | Pieces lost without a commanded release, since the program started |

`Confidence`, `Degraded`, `SecondsInState` and `Acquisitions` sit beside them. A mechanism publishes
only when its code calls `publishAs`, so the handheld finds them by listing `Possession/`. Why a
superstructure move was refused is already published: a `ReachGroup` refusal is the state machine's
`Blocker`, under the prefix the team gave its `CatalystStateMachineLog`.

## Changing one of these

Add the new name next to the old one, publish both for a full season, and say so in the CHANGELOG
under Changed. Then change the handheld, and only then take the old name away. The same goes for an
Agent route: list the new shape under a new number in `/api/health` before the old one goes.
