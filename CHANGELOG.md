# Changelog

All notable changes to FrcCatalyst are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/).

## [Unreleased] — 2.5.0 — Catalyst Horizon

Horizon is the name of the line from 2.5.0 on. It continues the 2.x line rather than forking it: every
2.0.x commit is in it, and it has been `main` since 8 December 2026; 2.0.1's source is the `v2.0.1` tag. Work in progress toward 2.5.0. Everything here is additive: no existing class, method or telemetry
key changes. All three packages are pure logic with the clock and every measurement passed in, so
they are exercised by unit tests with simulated joints and sensors; none of it has run on a robot.

### Added

- **Catalyst Ghost** (`frc.lib.catalyst.ghost`): drive the robot once, in simulation or on a practice
  field, and run that drive as the autonomous. Original idea: Louis Sheng, FRC team 5805. The driver's buttons
  run actions through `CatalystGhost.button(...)`, `record(name)` saves the drive as
  `src/main/deploy/ghosts/<name>.ghost`, and `addTo(autoSelector)` offers every saved drive as `Ghost: <name>`;
  `auto(name)` turns it around on the Red Alliance and `autoMirrored(name)` runs it left for right. Path and
  actions share one clock that waits for the robot, so a shove or a slow climb over the bump delays the route
  and an action still starts where the driver did it. The drive is slowed to the robot's acceleration limit
  (6 m/s^2 unless set) and never sped up. A shot can carry `onlyIf`, `whenReady`, `aligned`, `facing`,
  `liningUpWith`, `mustFinish` and `patience`; a condition that is not met skips the action and reports it, and
  `lastResult()` says `finished` only when the robot reached the end and every recorded action ran. An action
  that needs the drivetrain is refused when it is registered. A bad recording is not saved and the old drive
  is kept as `<name>.ghost.bak`. Catalyst Sim (MO) writes the same file from its F8 key, and
  `CatalystSimGhostTest` runs one. Covered by desktop tests (`CatalystGhostTest`, `GhostPlanTest`); it has never
  run on a robot, and it is only as accurate as the robot's pose.

- **Catalyst Ghost: Arc assist** (`CatalystGhost.Builder.arcAssist()`, `frc.lib.catalyst.ghost.ArcAssist`).
  *Added 2026-12-27 for the Catalyst Arc (CatalystLinux 1.7.0).* The ghost drives by a Catalyst Arc's fused pose
  (gyro, vision and the Arc's optical-flow sensor, from `ghostd run` under `/Catalyst/Ghost/Rebuilt/`) while the
  Arc's `Health` beat is fresh and it is sure of itself, and by the robot's own pose, from the last good
  correction, when it is not: an Arc that dies mid-match slows correction but never stops the autonomous.
  Corrections slew at most 1 m/s and 90°/s; a reading more than 1.5 m off is refused. Desktop tests only
  (`ArcAssistTest`, and two runs in `CatalystGhostTest`); not yet run on a robot.

- **Arc jobs** (`frc.lib.catalyst.arc.ArcJobs`). *Added 2026-12-28 for the Catalyst Arc (CatalystLinux 1.8.0).*
  A client for the Arc's background job service under `/Catalyst/Arc/Jobs` (`Request`, `Response`, `Status`,
  `Jobs`): `planPath` (`path.plan`, 0.3 s timeout), `canHealth`, `startLog`/`stopLog`/`listLogs`, `sysStatus`,
  `echo` and `call(job, args)`, each returning a `CompletableFuture` completed on the robot thread in `poll()`,
  which `CatalystOpMode` now calls through `ArcJobs.pollAll()` at the start of every loop. A call while the Arc's
  beat is stale or it does not list the job fails at once and sends nothing; every call sent ends in its result,
  the Arc's error, a timeout (0.5 s default), a malformed-answer failure, or eviction when more than 32 wait.
  Requests are published `SEND_ALL`, answers queued and matched by id in any order. Telemetry under
  `/CatalystArc/Jobs/`, and a Driver Station warning when the Arc is lost. Ghost's `REPLAN` does not use it.
  Desktop tests only (`ArcJobsTest`, against a fake Arc on loopback NetworkTables); not yet run on a robot.

- **Catalyst Ghost: what to do when the robot is hit** (`CatalystGhost.Builder.recovery(GhostRecovery)`).
  *Added 2026-12-27.* `GhostRecovery.RETURN`, the default and the behaviour until now, drives back to where the
  robot was knocked off. `GhostRecovery.REPLAN` plans a short route from where the robot is to a point up to 2 s
  further along, when that is back on schedule at least 0.25 s sooner: never past the next action or the end of a
  running one (it returns instead), within the robot's speed, acceleration and turn limits, no quicker than the
  recorded route, and within 0.15 m of the robot's own distance from it, since nothing on the field is sensed. A hit
  on the way back is replanned. `GhostResult.replans()`, the `REJOINING` state, and `Recovery`, `Replans` and
  `Rejoin` under `/Catalyst/CatalystGhost/` report it. Desktop tests only (`GhostRejoinTest`, and eight runs in
  `CatalystGhostTest`); never run on a robot.

- **`Hysteresis`, a Schmitt trigger for noisy analog values** (`frc.lib.catalyst.util`). Several
  classes (`IntentCore`, `SharedControl`, `PieceSignal`, `TargetSelector`) carry their own
  two-threshold checks; robot code had no general one. The output turns on at or above an upper
  threshold, off at or below a lower one, and holds in between. Each direction can require a debounce
  time, timed from when that change began, so a value that jumps straight across the band right after
  a switch still waits its full debounce. Time is an explicit input (with a robot-clock overload) and
  `reset()` clears it. Covered by 13 unit tests; not run on a robot.

- **Five small additions for calls agents (and people) reached for and did not find.**
  `CatalystMotor.setBrakeMode(boolean)` switches the motor and its followers between brake and coast
  after construction; it writes configuration and blocks, so call it on a change, never every loop,
  and it has not been run on hardware. `SysIdRoutine.Config.withStateCallback(...)` lets a units-typed
  ramp rate carry a state callback. `SimulatedGamePiece.reset(position, velocity)` launches a piece
  instead of only placing it. `RumbleEvents.of(driver.getHID(), operator.getHID())` takes command
  controllers. `DECISIONS.md` records what was decided about every reported API problem, including
  the ones left alone.

- **`AimingSolverVector.builder()`**, so it is built the same way as `AimingSolver`. The public
  `Builder` constructor still works.
- **Collision-free superstructure motion** (`placement.reach`). The order mechanisms move in used to
  be written by hand per transition, and a forgotten edge was found by the robot. `ReachModel`
  describes the mechanism in side view - sliding and rotating joints carrying bars and discs, the
  boxes it must not touch, and the rectangle it must stay inside - and `ReachPlanner` searches the
  joint space for a route. Between consecutive waypoints every grid cell in the box they span is
  free, not just the straight line, because Catalyst mechanisms each run their own motion profile
  and do not move in proportion. `ReachFollower` heads for the furthest waypoint that is safe from
  where the joints actually are, so the arm is released the moment the elevator clears instead of
  waiting at each corner, and `ReachRunner` binds it to position getters and replans when the
  mechanism is knocked off its path. In the test that carries an arm past an intake, the closest
  approach stays above the requested 2 cm margin at every simulated loop, in both directions, at
  three elevator-to-arm speed ratios spanning 200:1.
- **Scoring-target selection** (`placement.target`). `ScoringMap` holds the places a robot can score
  (with a generator for ring-shaped structures) and `TargetOccupancy` which are filled, blocked or
  reserved. `TargetSelector` chooses one by travel distance, heading change, direction of travel,
  level and operator preference, and holds the choice: a different target replaces it only when it
  has been better by a margin for a dwell time, or when the current one stops being legal.
  `PlacementGate` answers "may I release now?" with separate along-approach and lateral tolerances
  and names the first unmet condition; `ApproachPlanner` backs the robot off to a pre-align pose so
  it does not scrape sideways along a scoring structure.
- **Possession sensing and handoff** (`placement.possession`). `PieceSignal` wraps a beam break, a
  distance sensor, a stall flag or the sensorless current-and-speed-dip signal, each with its own
  debounce and an "unknown" state for a sensor that is stale or unhealthy. `PossessionCore` fuses
  them into EMPTY / ACQUIRING / HELD / RELEASING / LOST. A sensorless signal can confirm a pickup
  but cannot un-confirm one, because current falls once the piece is seated; a piece that vanishes
  without a commanded release is latched as LOST and counted as a drop. `HandoffCore` sequences a
  transfer between two mechanisms with per-phase timeouts, a bounded re-seat retry, and distinct
  outcomes for timed out, jammed and lost. `PieceInventory` counts pieces across stations.
- **A collision-free move as one command.** `ReachCommands.moveTo(runner, goal, trackers...)` plans
  when the command starts, runs each mechanism's tracking command against the runner's setpoints,
  and ends when the move arrives or is refused; `moveToOrElse` runs a follow-up only if it arrived.
  `LinearMechanism.track(DoubleSupplier)` is new so an elevator can follow a computed setpoint the
  way `RotationalMechanism.track` already lets an arm.
- **The reach planner inside `Superstructure`** (`statemachine.mech.ReachGroup`). A state still says
  where the elevator and the arm end up; the group plans the way there and feeds each mechanism the
  waypoint to chase, so the `edge(...).stage(...)` written only to keep the arm out of the chassis is
  no longer needed. Bind the joints with `reach.linear("elevator", mech)` and
  `reach.rotational("arm", mech)` in place of `Mechanisms.linear` and `Mechanisms.rotational`;
  nothing else in the builder changes, and `Superstructure` steps the group by itself. A move the
  planner refuses is not made: the joints hold where they are, the reason shows as the state
  machine's blocker, and the plan is tried again every half second. It never falls back to the
  straight line. A joint a driver has taken over is treated as an obstacle where it is, and the rest
  plan again when it has moved. Arrival is still each mechanism's own measurement against the
  state's goal. Tested with stand-in joints and a wall between them, not on a robot.
- **`RollerMechanism.getVelocity()`**, the measured roller speed. `getSpeed()` is the voltage being
  applied, which does not drop when a piece loads the roller, so the sensorless pickup signal had
  nothing to read.
- **A robot bundle plugin** (`gradle/catalyst-bundle.gradle`). A robot program could only be built
  and deployed through GradleRIO's deploy, which ties both to a laptop with the WPILib installer.
  A robot project now applies the file with one `apply from:` line and gets `catalystBundle`, which
  writes `build/catalyst-bundle/` (`robot.jar`, `deploy/`, `natives/` and a `bundle.json` listing the
  SHA-256 of every file); `catalystPublish`, which force-pushes the bundle as one parentless commit to
  `catalyst-bundle/<current branch>` through a throwaway index, so the working tree, index and current
  branch are untouched; and `catalystInstallWorkflow`, which writes a GitHub Actions workflow that
  builds the bundle on every push. Catalyst Code on the iPad fetches the bundle, verifies it and
  deploys it, so a robot can be built anywhere Gradle runs. The plugin only builds and publishes;
  nothing in the library talks to the robot. In `example/` the bundle is about 29 MB with 10 native
  zips and 16 aarch64 libraries, and `robot.jar` had the same SHA-256 across a clean rebuild. The
  path through GradleRIO's own `jar` and `systemcoreRelease` configuration has never been run,
  because GradleRIO 2027 ships only in the WPILib installer.

- **Catalyst Core, first piece: the loop kernel** (`frc.lib.catalyst.core.CatalystCore`). It knows
  which robot loop is running, and `CatalystMotor` now reads through it: the first read of a motor
  in a loop refreshes its six signals in one call and every later read in that loop answers from
  the same snapshot. Reading the code put the old path at roughly 20 refreshes per motor per loop,
  each a map lookup and a native call, with telemetry, health checks and the mechanism each
  re-reading the same numbers; that figure is an estimate, not a measurement, and nothing here has
  run on a robot. `CatalystOpMode` ticks the kernel before the scheduler. If nothing ticks it
  within 50 ms - a robot program with its own loop, a stalled loop, code outside the loop - every
  read goes to the device exactly as before, and `CatalystCore.setEnabled(false)` forces that.
  Zeroing or setting an encoder discards the motor's snapshot. A program with its own main loop
  opts in with `CatalystCore.beginLoop()` at the top of it.
  `SwerveSubsystem` reads the drivetrain state through it too: one Phoenix `getState()` a loop
  where pose, heading, chassis velocity and the module arrays each made their own (eight to twelve
  a loop by the same code reading). Resetting the pose discards the loop's copy.
- **Catalyst Core, second piece: fault isolation** (`frc.lib.catalyst.core.CatalystFaults`). One
  part of the robot program throwing no longer stops the rest. Measured on the alpha-7 scheduler
  first: an exception from a command's body came straight out of `Scheduler.run()`, every command
  that had not yet run that loop was skipped, and uncaught in the robot loop it restarted the robot
  program. Now a `CatalystCommand` that throws is cancelled together with the group it is part of,
  so a sequence does not carry on to "score" past an arm move that failed, its mechanisms go back
  to their default commands, and the other commands run that same loop as usual. `CatalystOpMode`
  guards each step of its loop separately (the scheduler, status, health, and your `onPeriodic`),
  so a throw from one does not skip the others. Every failure is counted per unit and readable
  through `CatalystFaults.faults()` and `total()`, and under `Catalyst/Core/Faults/` in telemetry.
  `CatalystFaults.guard("Vision", vision::update)` isolates code of your own. An opmode's
  `onStart` and `onEnd` are guarded as well: a setup that threw used to restart the program into
  the same opmode, which threw again. The driver board's periodic was not guarded at all, and an
  exception escaping a scheduler periodic leaves the scheduler throwing on every later loop.
  Isolated: every `RuntimeException`, a `StackOverflowError` and a `LinkageError` (a class missing
  on a path nobody ran before the match). Not isolated: an `AssertionError`, so a failed assertion
  still fails its test, and the JVM's own failures such as running out of memory. A background
  thread that dies of an uncaught exception is recorded as a bug. Tested against the real
  scheduler on a desktop, not on a robot.
- **Alarm on fault, for testing.** There is no switch that makes the library crash on purpose.
  What a test session needs is for a fault to be impossible to overlook:
  `CatalystFaults.alarmOnFault(true)`, or `-Dcatalyst.alarmOnFault=true`. With it on, the first
  fault raises an alarm that stays raised: a Driver Station error naming every bug so far, every
  5 seconds, and `Catalyst/Core/Faults/Alarm` true, until `clearAlarm()`. The robot keeps running
  exactly as it does with the alarm off. `CatalystFaults.onFault(bug -> ...)` runs your own code
  the first time each bug appears, for lights or a rumble.
- **Commands that are not Catalyst's are guarded too.** A command written against WPILib
  directly, or scheduled by another library, has nothing around it to isolate a throw. Two things
  now do. Every Catalyst factory and decorator that is handed a command (`sequence`, `parallel`,
  `race`, `either`, `defer`, `repeatingSequence`, `then`, `together`, `racing`, and the state
  machine's pursue and hold commands) wraps it, so inside a Catalyst group a raw command fails
  like one of Catalyst's own: only its group is cancelled and nothing else misses a loop. And
  `SchedulerGuard.run(scheduler)`, which `CatalystOpMode` now uses, is the net for a raw command
  scheduled on its own: the bug is filed under that command's name instead of "Scheduler", and a
  raw default command that throws is registered again guarded, because unguarded it would cost
  the commands after it a loop on every loop. What remains: the first throw of a raw command
  scheduled directly still costs the commands after it that one loop (20 ms).
- **A step that fails on its first loop now stops its group.** A command started by a group
  runs its first loop at once, on top of the group. When it threw there, the group was cancelled
  but its body carried on from the middle of that call: a sequence ran its next step that same
  loop (in the test, "score" ran after "extend" had failed), and a parallel group started its
  remaining members, which nothing ever cancelled. The failing command now records the failure
  and unwinds the group out of the call. A failure on any later loop was already handled.
- **A survived failure is logged as a bug, and every run leaves a report.** Not crashing makes a
  failure easy to miss, so each unit that fails keeps a bug record (`CatalystFaults.bugs()`): what
  was thrown, the stack frames, when it first and last happened, how often, whether the robot was
  enabled, and what the robot did instead. Code that already has a safe answer can file one
  without throwing: `CatalystFaults.report("Shooter", "distance was NaN", "used the last good
  shot")`. `CatalystRunReport` writes one JSON file per run with the opmodes that ran, loop timing
  (`CatalystCore.loopStats()`: average, worst, overruns past 30 ms), the bugs and the health
  events. `CatalystOpMode` starts it; the file is rewritten when an opmode ends, a few seconds
  after a bug appears, and at shutdown, from a background thread so the loop never waits on the
  disk. It goes to `/home/systemcore/catalyst/runs/` on a Systemcore and `catalyst-runs/`
  elsewhere, newest 30 kept. `python tools/catalyst-run-report.py` reads one run or all of them,
  groups the same bug across runs, prints the first stack frame in the team's own code, and exits
  1 when there are bugs, so a script or an agent can ask "did anything go wrong?" without reading
  a log; `--json` gives the same as data. Not yet run on a Systemcore, so the path and the write
  timing there are untested.

- **The Systemcore agent serves match logs and run reports (catalyst-agent 2.1.0).** Catalyst Linux
  on the handheld pulls every `.wpilog` between matches and reads trends from them, but it asked for
  `/api/logs`, which the agent did not have, so its Logs page said the agent was too old. The routes
  are written from the handheld's own client: `/api/logs` lists each log's name and size, and
  `/api/logs/<name>` serves one whole or from a byte on (`Range: bytes=N-`, `206`, `416` when the
  copy is already whole), so a cable pulled mid-copy resumes instead of starting over. It looks on
  a USB stick and then in `/home/systemcore/logs`, and serves only a plain `.wpilog` name in those
  folders. `/api/runs` and `/api/runs/<name>` (and `latest`) serve this release's run reports with
  their verdict, and `/api/system` carries the newest as `lastRun`. `/api/health` now lists every
  route with the version of its reply, so a client can stop reading a 404 as "too old". Still
  read-only: `do_GET` is the only handler. `test_agent.py` replays the handheld's exact requests
  against a real server, including a resume from byte 100,001 of a 307,200-byte log and seven
  attempts to reach a file outside the log folders. Tested on a desktop against fixtures, not
  installed on a Systemcore, so the log folder there is the one WPILib documents, not one observed.

- **Catalyst React: reflexes (`frc.lib.catalyst.react`).** Catalyst notices a motor running hot, a
  sagging battery, a stale reading, a lost piece and a part of the program that threw, and left what
  to do about it to an `if` in each team's `periodic()`: engaged on one noisy sample, never undone,
  fighting the other code that sets the same thing, and absent from the log. A `Reflex` is that `if`
  done once: a condition that must hold `after` seconds to engage and be gone `clearsAfter` seconds to
  release, a `cooldown`, an `atMost` limit after which it gives up, and a group in which only the
  highest priority is in effect, released before its replacement engages in the same loop. `Reflexes`
  runs them with the clock passed in; a throwing condition counts as false and a throwing response is
  recorded under `React.<name>` in `CatalystFaults`, and one whose engage threw still gets its
  release. After `publish()`, `React/<name>/{State,Engaged,Engagements,Reason}` and `React/Engaged`
  are published and each engagement is noted in the run report. `Conditions` has thresholds, a stale
  reading, a lost piece and a new fault. 15 tests in `ReflexesTest`; not run on a robot.

- **A scoring attempt as one command.** `Scorer` is the loop the pick-and-place guide sketched and left
  to each team: choose a target, line up at the standoff, drive in, wait for the release gate, release,
  and call the target filled only when the piece is seen to leave. A new target resets the approach and
  the gate; from the moment of release the target is locked, so an operator changing the preferred face
  mid-release does not drive the robot off it. It ends `SCORED`, `NO_PIECE`, `NO_TARGET`, `JAMMED` (still
  holding 1 s after releasing) or `TIMED_OUT` (8 s), each with a reason. `PlacementCommands.score` binds
  it to the drivetrain and the mechanism, and tells the release to stop however the command ends. In
  the tests a simulated robot 2 m off and facing the wrong way scores with every release within 2 cm of
  the target. Not run on a robot.

- **The documentation, brought up to date.** Every page was checked against the code on this branch.
  Pages that still called 2.0.0 the final release, or said the vendordep installs it, now say 2.0.1;
  examples that named methods which do not exist (`getModuleStates`, a four-argument SysId config, a
  system check that built a command every loop) are fixed; the agent port in the motor-history page is
  9010; and every page that describes Horizon work says it is not released. `docs/assets/banner.svg`
  is Horizon's: the word rising over a planet's rim. Its version chip still says 2.0.1, the version the
  vendordep installs, which `versions.test.mjs` checks; the line under it says Horizon 2.5.0 is in
  development. `docs/assets/release-horizon.svg` replaces the 2.0 release card in the README, and the
  README leads with Horizon; its per-version history (0.3.0-beta to 2.0.0-beta.2) now lives only in
  this file and on the Releases page, where it already was.

- **What a mechanism holds is published, when asked.** `PossessionCore.publishAs("Intake")` writes
  each decision under `/Catalyst/Possession/Intake/`: `State`, `Holding`, `Confidence`, `Degraded`,
  `Reason`, `SecondsInState`, `Acquisitions` and `Drops`. `Possession.reason` was documented as
  published telemetry and nothing published it. A dropped piece is the thing a pit crew most wants
  to see between matches, on a dashboard or the Catalyst Linux handheld, which lists every child of
  `Possession/`. A core not asked to publish writes nothing, so the package stays pure logic in
  tests. The keys are built once, and written on every `update`.

- **What the Catalyst Linux handheld reads is written down and checked.** The handheld reads 30
  NetworkTables names under `/Catalyst/` and five Agent routes, and a rename on this side showed up
  there only as an empty row. `docs/advanced/catalyst-linux.md` lists each name, the file that
  publishes it and what the handheld does with it, and how to change one without stranding a
  handheld. `tools/check-handheld-contract.py` reads that table and fails when a file stops
  publishing a listed name; CI runs it, with the agent's tests, on every line, since neither needs
  the JDK. The names were taken from the handheld's source and each was found on this branch.

### Changed

- **A request blocked by an edge guard on its route is rejected as `GUARD_BLOCKED`, not `NO_ROUTE`.**
  With `SHORTEST_PATH` routing, a closed guard on the only way out used to read "no legal route", and
  the guard's reason was lost. The rejection now carries the reason and the edge, for example
  `armClear (MID->HIGH)`. `NO_ROUTE` means no guard is the cause. Code that matched on `NO_ROUTE` for
  a guarded edge sees `GUARD_BLOCKED` instead; nothing about which requests are accepted changes.

- **A mechanism whose `periodic()` keeps throwing is reported every five seconds, not fifty times a
  second.** The throw was already caught, but each one wrote a full stack trace to the Driver
  Station, which is a loop overrun of its own. The first failure is still reported at once with its
  stack trace; after that the report carries the count.
- **Less work in every loop.** Four per-loop costs found by reading the publish path, none of them
  measured on a robot yet. A health check's detail text is now built only while its condition
  holds; it used to be built every loop for every check, about 45 `String.format` calls a loop on a
  twelve-motor robot describing motors with nothing wrong. A mechanism's log keys
  (`<name>/<key>`) are built once instead of concatenated on every call. `CatalystLog.getSink()` is
  a volatile read instead of a lock taken a few hundred times a loop. `NetworkTablesSink` looks its
  entry up without allocating. No telemetry key or published value changes; `HealthCheck.currentDetail()`
  on a check that is not firing now holds the last detail it had while its condition held.
- **The state machine does a tenth of the work when it has nothing to do.** A tick while holding a
  state allocated 1,449 bytes on a five-state, two-binding machine and now allocates 139, measured
  by `StateMachineLoopCostTest`, which fails if it climbs back past 500. The list of legal targets
  is for the dashboard only, yet computing it planned a route to every state on every tick; it is
  now recomputed when the machine's state, phase, enabled, fault or confirmation changes and
  otherwise at 10 Hz, so a guard that flips reaches the dashboard within a tenth of a second.
  `request()` still evaluates its own target afresh, so no decision changes. Edge keys are built
  once, the summary reuses the blocker already computed, and a binding's label is asked once per
  goal instead of every tick. A user guard or interlock is therefore called less often by
  telemetry than before.

### Fixed

- **Javadoc and docs that taught calls which do not compile.** Found by agents writing 286 robot files
  against this branch and following the examples literally. `Action`'s example used `.untilTrue` on its
  builder (the method is `until`); `HealthCheck.builder` was shown taking `this`; `LoopMonitor` and nine
  binding comments named `CommandScheduler`; `homeOnCurrent` and the `SuperstructureCoordinator` example
  told readers to use the deprecated `timeoutAfter`; `AimingSolver`'s example passed rpm to
  `FlywheelMechanism.spinUp`, which takes rps, and called commands as if they were setters;
  `SimDashboard`'s example used three methods no mechanism has; `PoseHistory` and `IntentCore.held()`
  were described as returning an `Optional`; `AutoSelector` showed `auto.schedule()`; two pages linked
  `Rotation2d#kZero`, which alpha-7 spells `ZERO`; `RollerGoal.idle()` said a state that omits the roller
  inherits the previous state's goal, when it falls back to the defaults; and the `io` interfaces still
  promised default implementations "in v0.4". The site said five decorators were renamed in 2.x: it is
  four, and `withTimeout(seconds)` kept its name.
- **`GoalDirector.Builder.defaultGoal` had no javadoc** because its comment sat above `name(...)`.
  `coordinator(...)` is now marked deprecated in favour of `superstructure(...)`, which the docs already
  recommended.
- **A mechanism's `periodic()` hid a failed assertion and an out-of-memory error.** Its guard caught
  every `Error`, wider than the rule the rest of fault isolation follows, so an `AssertionError` thrown
  inside `periodic()` was logged as a bug and the test that raised it passed. It now uses
  `CatalystFaults.shouldIsolate` like every other guard.
- **A source build never found the WPILib install on macOS or Linux**
  ([#39](https://github.com/TomAs-1226/FrcCatalyst/issues/39)). The probe for the installer's local
  Maven repository only knew the Windows layout, and `example/` did not list the alpha-7 folder on
  any platform, so offline builds fell back to the network. Both builds now share
  `gradle/wpilib-home.gradle`, which looks where WPILib's own template does on each platform and
  takes every `2027*` install it finds. Checked on Windows, where both projects now resolve the
  alpha-7 and alpha-6 installs; the macOS and Linux paths are from WPILib's template and were not
  run.
- **The installation guide's JVM-flags snippet did not configure on GradleRIO alpha-7**
  ([#38](https://github.com/TomAs-1226/FrcCatalyst/issues/38)). It used the `frc { }` extension,
  which alpha-7 renamed; the guide and the example's recorded deploy block now use the deploy
  artifact, as working alpha-7 robot projects do. The stated Gradle floor for robot projects is
  9.4.1, the wrapper WPILib's template ships, where the docs said 9.7.
- **`RotationalMechanism.track` passed a NaN target to the motor.** `Math.clamp` returns NaN for a
  NaN input, so a supplier that briefly had no answer sent a NaN Motion Magic target. The loop is
  now skipped and the previous target stands.

## [2.0.1] — 2026-11-19 — Ready for new teams

A vetting pass before teams arrive in numbers: a fresh install from the published vendordep, the
quickstart compiled as written, and a read of every package for bugs a team would hit in its first
week. Each fix below has a regression test.

### Fixed

- **A fresh robot project could not build.** The vendordep listed LimelightLib's Maven repository
  but not LimelightLib, and WPILib applies a vendordep's repositories only to that vendordep's own
  artifacts, so `com.limelightvision:limelightlib-java` resolved nowhere. Limelight publishes no 2027
  vendordep to install instead. The Catalyst vendordep now carries it.
- **PathPlanner paths fought the default drive command.** Catalyst wrapped PathPlanner's commands
  with no requirements, so a path never displaced the drivetrain's default command and both drove
  every loop: an auto stood still or stuttered. `SwerveSubsystem` now registers itself
  (`LegacyCommands.setPathPlannerDrivetrain`) and every path helper, `AutoSelector` and
  `DynamicAutoBuilder` wrap with the new `LegacyCommands.fromPathPlanner`.
- **Red-alliance start poses.** `AutoSelector.selectedStartingPose()` returned PathPlanner's
  Blue-frame pose unflipped, so `AutoStartCheck` put a Red robot standing on its mark about 10 m off.
  `DynamicAutoBuilder.alliancePose` mirrored on the rotational 2026 field, putting Red poses on the
  wrong side with the wrong heading; it now follows `AllianceFlipUtil`'s symmetry.
- **An aborted staged transition swung later stages anyway.** After a timeout or abort the hold gave
  every mechanism the target's goal, so an edge staged "elevator, then arm" swung the arm out below
  clearance. Handles a stage had not released stay where they were.
- **`Superstructure.goTo` never ended after an abort or a non-strict timeout,** so
  `goTo(A).then(next)` waited forever holding the requirement.
- **A route skipped a waypoint's exit action;** a latched fault read HOLDING after a re-enable.
- **Supply current limits above 40 A became 40 A after a second.** Phoenix's default lower limit
  applied; the limit you ask for is now the limit the motor keeps.
- **`homeOnCurrent` could not pass the mechanism's own soft limit,** so a mechanism that booted away
  from its stop read 0, sat on the limit and never homed. Homing now ignores soft limits
  (`CatalystMotor.setVoltageIgnoringSoftLimits`).
- **`goToAndWait` to a target outside the range never ended;** it now waits for the clamped target.
- **A TalonFX, CANcoder and Pigeon on the same id threw a CAN conflict at boot.** CTRE numbers each
  class separately; the registry now does too. An unknown device type still conflicts with all.
- **A dual winch's second motor had no soft limits.**
- **Simulation:** inverted mechanisms ran mirrored (the sim rotor now follows the motor's inversion),
  and a multi-stage elevator ran at half speed.
- **Follower configuration failures were silent;** they are reported like the leader's.
- **Vision:** an off-field or motion-blurred multi-tag pose could re-anchor the drivetrain, because
  the too-far check ran before the off-field and spin checks; it now runs last. A camera that only
  lost sight of its tags was reported STALE, a fault. After an enabled seed the loop compared
  against the heading the drivetrain did not take.
- **`LimelightTriggers` stayed true after a camera dropped off,** so
  `tagInView(7).whileTrue(drive...)` kept driving; every trigger now needs a live heartbeat.
- **Two LED strips mirrored each other** at the default offset; WPILib 2027 shares one pixel buffer
  across pins. `LEDSubsystem` warns on overlapping ranges; `chase` rejects a width below 1.
- **`RobotSafety`:** a manual trip with `autoReset` cleared on the next loop.
- **INFO health alerts never cleared** (`AlertManager.clearInfo`, `getInfos`).
- **`PoseHistory`** reported metres per second from its first sample; **`MovingAverage`** stayed NaN
  forever after one NaN; **`ChaseCore`** chased a target with a NaN value; **`TaskArbiter`** threw on
  a candidate with null requirements.
- **`MotorHistory`** printed several errors every 100 ms for a motor that left the bus, or whose
  signals `optimizeCanBus` switched off, and wrote `catalyst/motor-history.json` into the project on
  every simulation run and unit test (now opt-in: `Config.inSimulation`).
- **`SimDashboard`** killed the simulation when port 5805 was still held by the last run.
- **`CampaignRunner`** reused a previous run's measurements.

### Changed

- The quickstart, examples and driver docs used 2026 controller names that do not compile on 2027
  (`org.wpilib2...`, `start()`/`back()` for `menu()`/`view()`, `pov*` for `dpad*`,
  `SmartDashboard.putData`). The quickstart was compiled against the published jar.
- The example project's vendordeps were 2026's; they are the 2027 set now.
- Issue forms, a pull-request template and a 2.x `CONTRIBUTING.md`.

## [2.0.0] — 2026-11-05 — The 2027 line, final

Catalyst 2.0.0 is the final release of the 2.x line, and from today it is what `main` carries. It
targets Java 25, WPILib `2027.0.0-alpha-7`, Phoenix `26.70.0-alpha-2` (26.70.x device firmware),
LimelightLib `2.0.0-beta9-alpha7` and Systemcore OS beta 14, with optional PathPlanner
`2027.0.0-alpha-4.1`. The library is final; the platform under it is still prerelease, and desktop
tests are not on-robot qualification. RC1 ran on team 5805's robot through CAMIS 2026 and the event
before it.

The roboRIO / WPILib 2026 line, 1.12.0, moves to the `1.x` branch and its docs to `/v1/`. No
dependency URL changes: a 2026 project's vendordep still resolves to 1.12.0, and every 2.x robot's
vendordep (`/beta/vendordep/FrcCatalyst.json`) now offers 2.0.0. The 2.x docs move to the site root
and stay at `/beta/` too.

What proved itself on team 5805's robot "Numbers" through CAMIS 2026 and the event before it, on
RC1, as Catalyst's own code. Every team constant stays in their repository: tag ids, speeds, field
routes and start-zone rules are arguments here.

### Added

- **`VisionShotGate`: a shot only from camera evidence the wheels agree with.** The fused pose is
  the one input a shot's readiness check never checked; after a hit or a spell without tags it can
  be tens of centimetres off while the flywheel, hood and heading all read ready. The gate needs
  three or more camera fixes over at least 0.2 s that land where the measured wheel velocity, paired
  at each frame's capture time, says they should; then it may carry on the wheels alone for at most
  1.5 s and 1.0 m of path length. Its limits are an aim error, not a length: 2 degrees of bearing,
  10-20 cm with range. Held to a fixed 10 cm, Numbers refused every shot past 3.2 m in CAMIS Q63.
  Two cameras that report the same capture time and disagree revoke the evidence. Pure, with every
  reason it says no as a string. It gated every Numbers scoring shot at CAMIS; the range-scaled
  limits came after the event and have run in simulation only.
- **`TargetTagPriority` and `LimelightTagPriority`: one camera on the target's tags while scoring.**
  The CAMIS logs had each camera steady to 1.5-3.5 cm on its own and the fused pose jumping 30 cm
  (p90) whenever cameras on different tags were mixed. Once a camera has seen a target tag for 0.1 s,
  the first such camera in the list leads and solves from the target's tags alone and the others are
  paused through Limelight's `fiducial_id_filters_set`. A lost leader is held 0.3 s, then every
  camera searches on target tags for 1.0 s before all tags return - with a 0.75 s hold and an
  immediate return, none of 39 leader losses recovered and the pose stepped up to 108 cm. Raw frames
  older than 0.25 s by their NetworkTables timestamp are not sightings. Catalyst had no tag filter.
- **`AutoStartPose`: start an auto from the vision pose or from the mark.** A recent vision fix
  stands when the gyro heading is within 20 degrees of the routine's start heading; otherwise, or
  with no fix and no trusted pose, it resets to the mark. A fix made with a heading a quarter turn
  out lands somewhere else on the field. Pure; the caller applies it.

### Changed

- **A vision seed or re-anchor keeps the gyro heading while the robot is enabled.**
  `SwerveSubsystem.resetPose(pose, timestamp)`, the `VisionPoseSink` path, now takes only the
  position when enabled: a heading that jumped under a driving robot swings field-centric forward
  under the driver's thumbs. Disabled, the seed takes the vision pose whole, as before.
  `setVisionResetsHeadingWhileEnabled(true)` restores RC1's behaviour. `resetPose(Pose2d)` is
  unchanged.
- **`Preflight.run()` never throws.** A check that throws, or whose native library is missing,
  becomes a WARN finding naming it, and the others still run. Advice must never be the reason a
  robot program does not start; Numbers had wrapped every call in its own try/catch.

### Fixed

- **The full build was red on a passing library.** `TunableGainsFanoutTest` read back motor configs
  with a one-second timeout, which a simulated Phoenix device missed under the full suite (1 of 1109
  tests on 2026-11-01; it passed alone three times out of three). It now retries the read until a
  five-second deadline: it checks the values, not the latency.

## [2.0.0-rc.1] - 2026-10-16 - Alpha-7 release candidate 1

This prerelease targets Java 25, WPILib `2027.0.0-alpha-7`, Phoenix
`26.70.0-alpha-2` (26.70.x device firmware), LimelightLib `2.0.0-beta9-alpha7`,
and Systemcore OS beta 14. Optional PathPlanner support targets
`2027.0.0-alpha-4.1`. It is not a WPILib 2026/roboRIO drop-in.
The launch poster spells the label `2.0.0-rc-1`; the source version is
`2.0.0-rc.1` and the dependency tag is `v2.0.0-rc.1`.

ARES 1.1 remains incremental multicamera work. The deferred ARES 2.0 localization
prototype is excluded. Experimental physics and odometry paths are advisory or
default-off and require hardware qualification. SoCal Showdown tested the team's
prior competition build; it did not validate every new RC1 feature. Desktop tests
do not establish physical shot accuracy, sensor mounting, or autonomous readiness.

At RC1 preparation, native CAN configuration-read flakes and an intermittent downstream
`NumbersShootingSimTest` failure were recorded. **17 October validation update:** the
Numbers failure was diagnosed and repaired in an isolated team-repository test fixture
and desktop plant. Its full build passed 623 tests, followed by a fresh 4-test repeat,
with all 32 original shooting assertions unchanged. This is not a new library binary
or a deployed robot change. See [the validation evidence](docs/advanced/shooting-simulation-validation.md).
The earlier native configuration-read observations and physical qualification limits
remain recorded; the downstream simulation repair does not establish robot readiness.

Autonomy 2.1 (shared control), and two drive fixes a robot on the Red alliance needs.

### Fixed

- RC1 preparation carries the October 15 current-library regression repairs: reused motor requests
  clear obsolete additive feedforward; shared live gains reach every motor; adopted actions keep
  their prerequisites during dwell; finite acceleration limits hold on invalid loop periods; and
  NaN task scores cannot acquire resources. IMU fusion excludes unavailable yaw-rate sources,
  rejects nonfinite noise and computes stable weights; vertical Systemcore raw vectors remain
  unavailable without a measured 3D mapping. Velocity uncertainty resets across observation gaps,
  and identification rejects invalid samples and seeds without partially changing the fit.
  These are ARES 1.1/current-library fixes, not integration of the ARES 2.0 prototype.

- Added default-off camera-trajectory recovery for latched native/IMU motion faults. Held-out
  endpoint-velocity evidence, fresh native consistency and persistent event cutoffs prevent
  wheelspin, stale frames or position-only fixes from automatically clearing uncertainty.
- Corrected diagnostic gyro-wheel integration during steering changes with signed finite arc
  chords and exact rotational displacement. Consensus gates remain unchanged; timing/reversal
  aliases and physical mounting still require qualification before control opt-in.

- Added diagnostic-by-default gyro-constrained cumulative-wheel shadow odometry with unique three-module consensus,
  SE(2) integration and bounded capture-time weighted translation corrections. Corrected position
  persists through wheel recovery. Native pose and legacy clients retain their contracts; common
  wheelspin still requires the separate IMU guard, and correction noise requires hardware validation.
  Control needs a separate explicit opt-in; changing-steering/native timing qualification remains open.

- Added an opt-in bounded wheel/IMU motion observer for the alpha-7 source line. Persistent
  disagreement no longer regains trust merely because wheelspin becomes constant; position-only
  resets preserve motion faults, and independent velocity observations have freshness/finite guards.
  Native pose remains read-only. CatalystGyro now offers fresh gravity-removed and tilt-leveled
  acceleration without changing its raw acceleration interface. Hardware thresholds remain unverified.

- **Physics Core called every hard launch wheel slip, and every start of one an impact.** The
  disturbance residual is the IMU's acceleration minus the wheels'. The wheels' was smoothed (it is a
  derivative) and the IMU's was not, so the two were never compared at the same lag: when a launch
  ended the wheels still "claimed" acceleration the IMU no longer saw - the signature of slip - and
  when it began the IMU saw acceleration the wheels had not yet claimed - the signature of an impact.
  A robot rolling perfectly, with an IMU that agreed with its wheels exactly, read "wheel slip 67%" and
  lost a quarter of its localisation confidence at the end of a 7 m/s^2 launch. This is what took
  Catalyst X1's confidence down on 151 hard stick pushes on 2026-09-19; rc.2 stopped that from reaching
  the driver's speed, and this removes the false reading itself. Both accelerations now pass through
  the same filter on the same loops (`CleanAccelerationTest`).
- **Vision measurements reached Phoenix stamped on the wrong clock.** Catalyst's cameras stamp frames
  on WPILib's clock (`Timer.getTimestamp()`); Phoenix's pose estimator matches a measurement to its
  odometry history on its own (`Utils.getCurrentTimeSeconds()`) and documents that it requires that
  epoch. Phoenix's 2027 alpha no longer ships the conversion helper, and
  `SwerveSubsystem.addVisionMeasurement` passed the timestamp through. Where the two clocks share an
  epoch that was harmless; where they do not, a fix is matched to the wrong moment or to none.
  `addVisionMeasurement` now converts, the new `SwerveSubsystem.samplePoseAt(timestamp)` does the same
  for "where was the robot when this frame was taken", and `Swerve/PhoenixClockOffsetMs` publishes the
  difference so a log says which case a robot is in. An offset of zero changes nothing.
- **`VelocityLimiter` braked softer when the driver reversed the stick than when they let go.** Braking
  meant "the speed asked is lower than the speed now", which a full reversal never is, so it used the
  launch limit all the way down. Braking is now a change of velocity against the robot's motion: a
  reversal brakes at the braking limit until the robot has stopped and launches from there, and a change
  of direction at speed takes a blend of the two limits by how much of it opposes the motion, so the
  rate never jumps.
- **`driveToPose` and `driveToPiece` drove away from their target on the Red alliance.** Both compute a
  velocity from the field pose error - a velocity on the field - and sent it through
  `driveFieldCentric`, whose request Phoenix turns half a turn for a Red driver. The correction pointed
  away from the target, the loop ran away at its clamp, and only a timeout stopped it: in simulation on
  Red, a 1 m move ended 3.9 m the wrong side of its start. On Blue it was correct, so a shop with no
  Driver Station (which defaults to Red 1) or a test that never sets an alliance never saw it. Both now
  send a Blue-Alliance-perspective request through the new `driveFieldAbsolute(vx, vy, omega)`, which
  is also what any code computing a field velocity should call. `driveToPose` additionally stands
  still on a null target instead of throwing, and stops the robot when it ends.
- **A heading reset while driving turned the robot.** `advancedDrive`'s heading hold kept its locked
  heading across `resetPose` / `resetHeading()`. The lock was a number in the old frame, so after the
  reset the robot was "off" it by the whole change and turned back at up to the full stick rate.
  `resetPose` now drops the lock; the hold takes a fresh one.
- **The heading hold undid the end of the driver's turn.** It locked the heading the instant the turn
  stick came back to rest, while the robot was still rotating; the robot coasted past and the loop drove
  it back. `advancedDrive` now takes a lock only once the measured yaw rate is under 0.3 rad/s.

### Added

- **Autonomy 2.1: shared control.** `frc.lib.catalyst.autonomy.SharedControl` blends the driver's
  command with assists' *proposals* and returns one decision - the velocity to send, who owns the
  heading, with how much authority, and why. Like every Autonomy core it commands nothing. It enforces
  what "not intrusive" means: the driver's turn stick wins the same loop; a hold comes back only after
  the stick has rested and the robot has stopped rotating; an assist never makes the robot faster than
  the driver asked or sends it against their direction; a new heading owner ramps in from nothing; one
  owner at a time, in the order the proposals are given; every assist's turn rate is capped. A proposal
  can also name an *external* owner (an aim with its own controller), which the robot's code then drives.
- **`VelocityLimiter`** limits how fast a commanded field velocity may change, as a vector: the size of
  the change, not each axis. `enableSlewRateLimiting`'s per-axis limiters let a diagonal accelerate at
  1.4 times the limit and call speeding up in -x "deceleration"; this does neither. Give it
  `PhysicsConstraints.maxAccelerationMpsSq()` and a slammed stick becomes the hardest launch the
  carpet and the robot's stability allow, and no harder.

### Earlier RC1 preparation

### Added

- **`frc.lib.catalyst.fieldlab`: a planned, checkpointed measurement campaign for the afternoon a
  team actually gets a real field.** Field time is rare enough that most of what only carpet can
  tell you — odometry drift over twelve metres, a shot from the far side, whether a slip-current
  guess holds — has always been taken ad hoc, into a notebook, in whatever order the day allowed, or
  not taken at all. A `TestCampaign` is that afternoon written down and run by the robot instead: it
  orders `Procedures.wheelRadius`, `slipCurrent`, `driveFeedforward`, `odometryDrift`,
  `Procedures.sweep` (a shot map, or anything shaped like one) and `thermalSoak`, banks each finished
  procedure to a `CampaignCheckpoint` so a disable, a brownout or a battery swap costs only the
  procedure that was in flight, and refuses to go on below a set battery voltage rather than collect
  characterisation data that is wrong in a direction that looks right — kV comes out high, a
  flywheel never reaches its setpoint, a slip sweep slips early. A `TestStep.Measure` or `Confirm`
  waits indefinitely for a person, over the same `/Catalyst/Tuning/FieldLab/` keys the dashboards
  already write, with the operator's "go on" edge-triggered rather than level-triggered — a level a
  step forgot to clear would run the whole campaign in one 20 ms loop. It runs as a Driver Station
  Utility op mode (`FieldLabOpMode`), the same place every other Catalyst diagnostic lives, and fits
  nothing itself: `tools/fieldlab.py` reads the resulting `.wpilog` afterwards, fits kS/kV/kA by
  least squares and reports the residual (kA is the weakest of the three, being differentiated
  twice), summarises drift and a sweep's scores, and refuses to guess a model for anything it does
  not recognise. Framework-tested only — 939 tests pass with no HAL — and not yet run on a real
  field.

### Changed

- **Phoenix 6 26.70.0-alpha-2, so this line can drive a CTRE robot.** Since it was cut, the alpha-7
  line has been port-and-compile-only for anything on a CTRE drivetrain: there was no Phoenix built
  for WPILib 2027 alpha-7. CTRE published one on 2026-09-18 and this line moved to it. **It requires
  26.70.x device firmware** — every TalonFX, CANcoder and Pigeon has to be re-flashed, so moving a
  robot between the two 2.x lines is an afternoon, not a `git checkout`. Three API changes came with
  it, none of them in CTRE's changelog: `CANBus.systemcore(int)`/`motioncore(int)` are gone, because
  naming a bus is WPILib's job now through `org.wpilib.hardware.bus.CANPort`;
  `setOperatorPerspectiveForward` is `setOperatorForwardDirection`; and `CANBusStatus.BusOffCount`
  and `TxFullCount` widened to `long`, which `CANBusHealth.BusStatus` widens with rather than casting
  — a narrowing cast compiles and then reports a negative bus-off count after a long day.
- **`systemcore-alpha6` is merged in, and the two 2.x lines are one again.** They forked on
  2026-09-07 and were kept in step by cherry-picking, which put the docs tooling on one side and the
  WPILib upgrade on the other; 45 commits existed only on alpha-6 and 33 only here. This line carries
  both now — including the port-aware wiring tool and the shared tool chrome — and is the line 2.0.0
  ships from, because it is the only one a team can install: WPILib alpha-6 is on no public Maven.
  `systemcore-alpha6` stays readable for a robot still on Systemcore image 13; nothing new lands there.
- **PathPlanner is `compileOnly`.** It is still at 2027.0.0-alpha-3 and built against commands v2, so
  on this line it resolves but does not link — `AutoBuilder.configure()` throws
  `NoClassDefFoundError`, which `SwerveSubsystem` has caught as a `Throwable` ever since a Systemcore
  crash-looped at boot over it. As an `api` dependency it also leaked into the published pom, which is
  why every Catalyst robot project has had to hand-add 3015's Maven repository for a library Catalyst
  does not use: Catalyst follows its own paths. A team that wants PathPlanner adds its vendordep,
  which brings the repository with it, plus WPILibNewCommands.

- **The wiring tool plans ports, not a picture.** It drew a schematic: boxes joined by curves,
  correct about what connects to what and not much use at the robot, because it never said which
  channel anything went in — it auto-numbered them and showed you a diagram. It now draws the
  boards. Every channel of the PDH or PDP appears in the board's own numbering; you pick a device
  up and put it in one; and what comes out is a run list with **both ends of every run named**
  (`PDH 7 → BR Steer`, `MPM F0 → LEDs`), its gauge, its length and its voltage drop. The schematic
  is still there, as one card among several rather than the whole answer.
- **Breakouts are first-class**, which is what makes the port model worth having: an MPM, VRM, RPM
  or Servo Hub takes a channel on the main board and provides its own, and a device is placed into
  one exactly the way it is placed into the board. A device that needs a regulated supply will only
  go where regulated power exists, and everything else dims while you hold it. Auto-assign fills
  breakouts before the main board, because filling the bays first leaves the MPM empty and the
  board full, which is the problem the MPM was bought to solve.
- **CAN is drawn as a chain.** The old diagram drew a rail with taps; the wiring is a daisy chain,
  and showing it as a bus is the most common way a diagram misleads someone who has not wired one.
  Each bus now prints in order, `Systemcore can_s0 → FL Drive → … → 120 Ω`, and the check that used
  to count buses now knows the SPI pairing: two buses that share a controller read as a split that
  buys much less than one across `can_s2`.
- **The device catalogue is about six times larger** — brushed motors and the controllers they
  need, Talon FXS and SRX, Thrifty Nova, CANrange, CANifier, Limelight cameras, network switches,
  servos, limit switches, analog and quadrature inputs — and each entry says how it wants to be
  fed rather than only what breaker it takes.
- **Systemcore's own ports are on the sheet**: the five CAN buses with their controller groups,
  the power inlet, Ethernet, the USB ports the Hailo accelerator sits on, the SmartIO header at
  3.3 V, and the I²C port on GPIO 10/11 with its SCL/SDA swap.

### Fixed

- **The wiring tool stated several things it had no source for.** It attributed a recommendation
  about regulators, a connector name and a wire gauge to Limelight, and none of them could be found
  in any Limelight or WPILib document. The advice is kept, because a controller that browns out
  mid-match is not a mistake worth inheriting from a diagram — but it now reads as what it is,
  something to confirm against the hardware, in the same voice the docs already use for CAN
  termination. The channel counts and running currents say plainly that they are the usual figures
  and not values read off a datasheet.
- **A breakout's feed run sized its voltage drop from its breaker rather than its load**, so a
  lightly loaded MPM reported a 0.76 V problem it did not have. It uses what its tenants actually
  draw. The run table also split its one ambiguous amps column into the breaker and the typical
  running current, which were being shown and calculated from separately.

- **`StateSpaceController.Position.correct(position)` taught the filter a velocity nothing had measured.**
  For a mechanism with no velocity sensor it passed the filter's own velocity estimate back as a
  measurement, at the real sensor's noise. A Kalman covariance update does not look at the value, only
  at the noise it is claimed to have, so every loop shrank the filter's uncertainty in velocity as
  though a fresh, precise reading had arrived; it ended up certain of a velocity nothing measured and
  under-weighted the next real disturbance. It now corrects with the noise of a sensor that does not
  exist, so that channel contributes nothing, and the class has tests.

## [2.0.0-beta.2] — 2026-09-19 — The alpha-6 line's aiming and slip current, on the line teams can install

2.0.0-alpha.4's changes, ported from the alpha-6 line. Phoenix 6 has no WPILib alpha-7 release, so
on this line everything here that runs on a CTRE drivetrain is compiled, not run:
`SlipCurrentCalibration`, the Pigeon's yaw rate, and the facing request the shoot-on-the-move pieces
feed. A CTRE robot gets them from 2.0.0-alpha.4 on the alpha-6 line.

The alpha-6 line's 2.0.0-alpha.5 as well, measured on team 5805's Catalyst X1 on 2026-09-19:
its aim error fell from 4.2° RMS to 1.3°, with 94% of turret-mode time on target.

### Added

- **`AimSpeedGovernor` takes a flat top speed while aiming** (`Config.topSpeedMps`, 0 = off). The
  governor's other caps are worked out from the geometry and move as the robot moves, and on a real
  robot that turned out to be the problem: every change of geometry changed the robot's speed, and
  each change knocked the aim. In the harness, tightening the geometry cap made a 2 m/s strafe aim
  *worse*, 3.6° against 2.5°. A flat cap does not move. X1 holds 1.3° RMS at 1.0 m/s where it broke
  above 1.3 m/s uncapped; team 581 cap their own robot at 1.5 m/s while it scores. Pick the number
  from where the aim breaks, not from taste — the setter's javadoc shows the arithmetic.

### Changed

- **The slip-current measurement tells a light wheel from a rolling robot.** A wheel carrying little
  of the robot's weight spins in place on a few amps while the others still hold: X1's front right
  broke loose at 2 A against a wall while its back right held past 25 A. The old rule stopped the
  whole measurement as "rolling" the moment any wheel turned on under 15 A, which on that robot meant
  it never measured anything. Now such a wheel is noted as light and the ramp goes on to the first
  wheel that breaks loose under load; only *every* wheel turning that way is the robot rolling.
  Currents are read through the median of three loops and a break current is the highest of the last
  0.3 s, so neither a one-loop spike nor a transient at the start passes for a slip.
- **`SlipCurrentCalibration` publishes what a recording needs to judge it:** `WheelAmps` and
  `WheelMps` every loop, `BreakAmps` at the end, and a result line that names the wheels that spun
  early, so a jammed or unloaded corner is visible instead of being averaged away.
- **`CatalystMath.mirrorPose` is deprecated.** It mirrors across the field's centre line, which is not
  the alliance flip on a rotationally symmetric field like REBUILT — a pose flipped with it lands at
  the wrong y with a heading up to 180° out. `AllianceFlipUtil.flip(Pose2d)` knows the field and its
  symmetry. The method still mirrors, for the fields that really are mirrored.

### Fixed

- **`InterpolatingTable.get` answered a key that is not a number with the table's last value.** Java
  orders NaN above every real number, so a corrupt distance found the top of a shot table and came
  back as a plausible RPM, and the caller's `isFinite` guard never fired. It returns NaN now.
- **`SlewRateLimiter` turned its own limit around when the clock stepped back.** It took the loop
  period straight from the clock; a negative one made the rising ceiling negative, so the output fell
  while the input climbed. Replay and simulation reach that. The period is now floored and capped the
  way `SwerveSetpointGenerator` does.
- The legacy Limelight reader's latency test measures from the publish rather than from a later read,
  and the reader names its time unit, so the alpha-6 line's microseconds and the alpha-7 line's
  nanoseconds cannot be confused again.
- Two doc comments that a merge had orphaned are back on their methods, `VisionConfig`'s field
  dimensions document their default, and the motor-history tests ignore what they do not set.

## [2.0.0-alpha.4] — 2026-09-19 — Shoot on the move, the slip current, and three fixes

### Added

- **`SlipCurrentCalibration`** measures the drive's slip current, the stator limit Phoenix calls
  `kSlipCurrent`, the way CTRE describes: bumper against a wall, modules straight, the drive
  voltage ramped until a wheel spins up. It stops itself at the slip, at 6 V, or when a wheel turns
  on a few amps (rolling, not held), leaves the drive at 0 V however it ends, and publishes the
  result and a snippet under `/Catalyst/Calibration/SlipCurrent/`. Ported from team 5805's X1.
- **`HeadingTracker`: shoot on the move for a swerve drivetrain that aims itself.** The Catalyst X1's
  turret-mode controller, which the X1 calls V8. It says where to face and how fast that direction is
  turning, as a reference for Phoenix's `FieldCentricFacingAngle`.
  - The shot is solved from the shooter's exit, carrying the exit's own velocity round a turning
    robot. The solve is a fixed-point iteration, so a measured time-of-flight table need not be
    monotonic, and a `converged` flag says when it could not settle.
  - The heading follows a second-order reference with a noise band, never the raw aim. Its feedforward
    is led by the drivetrain's delay, and a disturbance observer takes out the turn the gyro sees but
    the requests do not explain.
  - `onTargetIn(lookahead, tolerance)` is the ready-to-shoot answer for a feeder that takes that long.
  - On a model of the X1 fitted to its recordings, 0.5-1.5 m/s strafes held 0.8-1.9° RMS of aim error,
    where Phoenix's facing request on its own held 2.4-7.1°. The modules steered a third to two thirds
    as much. Not yet driven.
  - Plain doubles with no WPILib imports, so the same source builds for WPILib 2026 and 2027.
- **`AimSpeedGovernor`: the speed cap for aiming at speed.** It caps the driver's speed where the
  target's swing would outrun the turn the drivetrain has left.
  - The limit is the facing request's rate cap or the modules' headroom, less a reserve, and there is
    an optional cap on closing speed. The smaller scale wins, the direction is kept, and the cap eases
    rather than steps. That is team 581's radial and tangential structure, with the tangential cap
    worked out rather than set by hand.
  - `movingBeyondSafeSpeed(...)` gates the shot on the velocity actually measured.
  - On the X1's model it took a 3 m/s arc round the target from 44° RMS to 8.7°, for 15-28% of the
    mean speed there.
- **`SwerveSetpointGenerator.Priority.ROTATION`.** When translation and rotation together would take a
  module past its top speed, the translation alone gives way. It is shrunk along its direction by the
  largest factor that fits every module, solved per module.
  - Opt-in: `Priority.PROPORTIONAL` stays the default, and the existing constructors and `generate`
    overloads behave exactly as before.
  - New: a constructor taking the priority and the module positions, a field-relative
    `generate(desired, dt, robotHeading)`, and `getTranslationScale()`.
  - On the X1's model, in a 5 m/s pass, Phoenix's desaturation went from acting 25-35% of the time
    to never.
  - `allocationMargin(double)`, default 0.97, is the room it keeps for the heading loop's own
    correction: the turn is budgeted as 1/0.97 of itself, so the room grows with the turn and none is
    kept driving straight. (The docs' earlier workaround, passing 0.97 of the top speed, cut
    straight-line speed by 3%.)
- **`CatalystMotor.getSupplyCurrentLimit()` and `getStatorCurrentLimit()`.** The limits last
  written: the builder's, or the last runtime change.
- **`VisionPoseSink.getYawRateRadPerSec()`.** The gyro's own turn rate. The default method returns
  the wheels' `getChassisSpeeds().omega`, so existing sinks compile and behave as before.
  `SwerveSubsystem` overrides it with its Pigeon 2's `AngularVelocityZWorld`, and uses the wheels'
  rate in simulation.
- **Docs: [Shoot on the Move](docs/advanced/shoot-on-the-move.md).** The three pieces above, a wiring
  example adapted from the X1's turret mode, every knob with its range, the `/Catalyst/Aim` contract
  (`State`, `Target`, `AimPoint`, `HeadingErrorDeg`, `DistanceMeters`, `TimeOfFlightSeconds`, `Ready`,
  `SpeedCapMps`, `Mode`), what to watch on the robot, and the X1 harness's evidence. On this line it
  says which of that is compiled but not run.
  - There is no skew or discretization term, on purpose. Phoenix's `FieldCentric` requests discretize
    already, and the page says what the X1's own term measured.

### Changed

- **Vision's spin gate and MegaTag2's yaw rate come from the gyro.** Both used to read
  `getChassisSpeeds().omega`, the rotation the wheel kinematics report.
  - In the X1's 2026-09-17 recordings that rate disagreed with the gyro in 13 of 41 turning seconds,
    some of them in sign. At every turn onset it led the gyro by 100-200 ms while the modules fought
    and slipped.
  - As a result the gate rejected sharp frames at every turn onset, before the chassis had turned, and
    could pass blurred ones.
  - Both now read `VisionPoseSink.getYawRateRadPerSec()`, once a loop, and fall back to the wheels'
    rate when the gyro has no number to give.
- **`SwerveSubsystem` raises its Pigeon 2's yaw rate to at least 100 Hz.** The Pigeon sends
  `AngularVelocityZWorld` at 10 Hz by default on CAN 2.0, every Systemcore bus and the roboRIO's, so
  `getYawRateRadPerSec()` could read a rate 100 ms old: the lag it exists to avoid. `CatalystGyro`
  raised it for its own reads; a drivetrain built without one did not. A rate already set higher is
  never lowered.
- **The field defaults are REBUILT's exact size.** `AllianceFlipUtil`, `VisionConfig`'s field bounds
  and `CatalystMath.FIELD_LENGTH` and `FIELD_WIDTH` are now 16.541 x 8.069 m, the field in WPILib's
  2026-rebuilt-welded AprilTag layout, where 2.0.0-beta.1 had rounded it to 16.54 x 8.07. A robot
  that relies on the default flips red poses about a millimetre differently; one that calls
  `AllianceFlipUtil.configure(...)` is unaffected. (On the alpha-6 line this entry is 2.0.0-alpha.4's
  fix of 2024's 8.21 m width, which beta.1 had already made here.)

### Fixed

- **The older Limelight API's times were a thousand times too long on WPILib alpha-7.** NetworkTables
  keeps time in nanoseconds on alpha-7, where alpha-6 used microseconds, and `LegacyLimelightReader`
  (written on alpha-6) divided by a million. A frame 20 ms old was stamped 20 s in the past, so its
  pose reached the estimator at the wrong time or not at all, and a live camera's heartbeat read as
  dead. Measured: `NetworkTablesJNI.now()` read 2.4062e13 with `Timer.getTimestamp()` at 24,062 s. It
  affects cameras on the per-key API (Limelight OS 2026) only. It came to light when the latency test
  was changed to check the capture time against the publish itself; it had compared two estimates,
  and the error, the same in both, cancelled.
- **Runtime current limits reach a motor's followers.** `setSupplyCurrentLimit`,
  `setStatorCurrentLimit` and `setCurrentLimits` wrote the leader alone, though the builder gives
  every follower the leader's limits. A follower kept its boot limit through every state, so a
  state-based power budget that cut a roller pair to 5 A cut one motor of the two. Every follower is
  written now. Each write waits for the motor to acknowledge it: switch limits often from a
  background thread, not the main loop.
- **`DifferentialWristMechanism`'s roll gains publish where the docs say.** Since 0.3.5-beta
  the six Slot 1 tunables (`kP`, `kI`, `kD`, `kS`, `kV`, `kA`) were created with `Catalyst/Tuning/`
  already in their key, and `TunableNumber` files every key under that table itself, so they went
  out at `/Catalyst/Tuning/Catalyst/Tuning/<Name>/Diff/kP` and so on. The mechanisms page and the
  0.3.5-beta notes both say `/Catalyst/Tuning/<Name>/Diff/...`. The gains still hot-reloaded, but
  only from the doubled key: editing the documented one did nothing, and nothing said why. They now
  publish beside the Slot 0 (pitch) gains, and a test that builds a real mechanism against the
  simulated HAL holds them there. This moves a published NT key: a dashboard layout saved against
  the doubled path needs repointing. The AdvantageScope bundle's Tuning tab now lists all six.

## [2.0.0-beta.1] — 2026-09-09

The 2027 port, on the WPILib and Systemcore OS pair that actually run together.

**Beta rather than 2.0.0, deliberately.** This is pinned to WPILib `2027.0.0-alpha-7`, and an alpha
is not a foundation you can call stable — that one has already changed `Mechanism` from interface to
class and back across three builds. Nothing here has been driven on a competition robot either. The
API is what 2.0.0 will be; the version says what it is standing on. 2.0.0 follows when WPILib 2027
does.

### Requires

| | |
|---|---|
| WPILib | `2027.0.0-alpha-7` |
| Systemcore OS | **beta 14** (`limelightosr-2027.0.0-beta14-210`) |
| Java | 25 |
| Phoenix 6 | `26.50.0-alpha-1` |
| LimelightLib | `2.0.0-beta8-alpha7` |

The OS pairing is not advice. The beta 14 release is titled "(REQUIRES WPILIB ALPHA 7)", and a
mismatch does not degrade — on alpha-6 against beta 13 the program aborted before any robot code ran
with `MRC API version mismatch`, and systemd restarted it 22 times in two minutes.

### Fixed

- **The default field was a season out of date.** `CatalystMath.FIELD_WIDTH`, `AllianceFlipUtil` and
  `VisionConfig` all defaulted to 8.21 m — the REEFSCAPE width — while the rest of the library used
  8.07 m. A team that never called `configure(...)` had every red-alliance Y flipped about an axis
  7 cm off centre: 14 cm of error on every mirrored waypoint, on one alliance only, with nothing
  reporting a fault. Now 8.07 m everywhere, pinned by a test against WPILib's own 2026-REBUILT
  layout so the two cannot drift together and still agree.
- **An unsolved MegaTag2 no longer discards the MegaTag1 fix beside it.** Measured on a Limelight 4
  over 1,540 frames in four IMU configurations: MegaTag1 solved every frame, MegaTag2 none. An
  unsolved MegaTag2 does not leave its topic empty — it publishes six zeros, and the blue-origin
  copy of that is the exact centre of the field, full length and finite. The reader preferred it
  forever and fell back only when the array was *missing*, so a good pose in the same frame was
  never read. Frame de-duplication is now per source; one shared marker meant rejecting the MegaTag2
  frame also consumed the MegaTag1 one.
- **`org.wpilib.tunables` needs avaje-jsonb at runtime**, and 2027's poms are flat. Constructing an
  `AutoSelector` threw `NoClassDefFoundError` on a robot at startup. Declared `runtimeOnly`.
- **The published vendordep declared `wpilibYear: 2027_alpha5`.** GradleRIO alpha-7 refuses to apply
  on a year mismatch, so installing it failed before a team wrote a line.

### Changed

- Five classes are back in the build — `WpiTelemetrySink`, `TelemetryUtil`, `MechanismVisualizer`,
  `DriverBoard` — excluded on alpha-6 only because `org.wpilib.telemetry` and `DriverStationDisplay`
  existed nowhere but a development snapshot. Only `PhotonSource` remains excluded.
- **Tags are installable again.** Alpha-6's release was on no public maven, so JitPack could not
  build this library and every tag after `v2.0.0-alpha.1` needed a source build on a machine with
  the WPILib installer. Alpha-7 is on `frcmaven/release`; that cost is paid.
- `Rotation2d.kZero` and friends are `ZERO`; the commands artifact is `commandsv3-java`;
  `HAL.initialize()` takes no arguments; `RobotBase.startRobot` takes a supplier.

### Breaking

- **`AutoSelector.getChooser()` returns `Selectable<String>`**, not `SendableChooser<String>`.
  Alpha-7 deleted `SendableChooser`, `SmartDashboard`, `Sendable` and `SendableBuilder` outright, so
  there is no type left to return. Callers rename two methods — `setDefaultOption` → `addDefault`,
  `addOption` → `add`. `getSelected()` is unchanged, as is every other member of `AutoSelector`.
  This is the only signature in the library that 2027 forced to change.
- The auto-chooser widget moves from `/SmartDashboard/<key>` to `/<key>`. A dashboard layout
  hardcoding the old path needs repointing.

### Autonomy 2.0 - the decision cores

A new `frc.lib.catalyst.autonomy` package. Every decision in it is a pure function of its inputs
returning a record, so a season of scoring rules can be exercised at a desk with no HAL, no
scheduler and no robot. Nothing in it is required: a team that ignores the package keeps exactly the
Catalyst they had.

### Added — the decision cores

- **`Situation`** and **`SituationSource`** — one physics snapshot per loop, with a validity flag on
  every facet. Nothing invents a number: a robot with no power measurement reports
  `power().valid() == false`, not `headroomAmps() == 0`. `cachedPerLoop()` makes every consumer in a
  loop see the same snapshot, so they cannot disagree with each other inside one 20 ms window.
  Measured at well under a microsecond per sample.
- **`CycleCore`** — which phase of a repeating cycle to run, with dwell (a chattering sensor no
  longer thrashes the cycle), stall detection, and a voluntary handback so an impossible phase is a
  pause rather than a lockout. Generalises `Autopilot` to N phases.
- **`StepCore`** — the reactive sequence's run / substitute / skip / abort decision, lifted out of a
  deferred lambda inside a builder where nothing could reach it.
- **`TaskArbiter`** — picks as many non-conflicting tasks as will fit, best first. The primitive the
  library did not have: everything else chooses exactly one thing, so two behaviours sharing no
  mechanisms still ran one at a time for no reason. Greedy by score, deterministic, and it says what
  it held back and why.
- **`ChaseCore`** — which target to pursue, ranked by value per second rather than by value or by
  distance, refusing anything the match will not let you finish.
- **`AuthorityCore`** — combines every limiter into one number and names the binding one. A limiter
  can only ever slow the robot, which is what makes adding one safe without auditing the others.
- **`ShedCore`** — who gives up current when there is not enough. Shed only, never boost, and every
  claim carries a floor: an elevator holding its height is never shed below the current that holds
  it, because the obvious implementation drops the load at the moment the robot is already in
  trouble.
- **`IntentCore`** — guesses what the driver is about to do and keeps score of how often it was
  right. It has no way to command anything, and a test asserts that. The hit rate is the deliverable:
  it is the evidence that decides whether inference is ever worth wiring to something.
- **`AutonomyBoard`** — publishes all of the above under `/Catalyst/Autonomy/` on a fixed schema,
  only when values change. Kept separate so the cores stay pure.

### Changed

- **`Autopilot`** runs on `CycleCore`: dwell and handback are opt-in (`dwellSeconds`,
  `handBackAfterStalled`), an N-phase form is available via `phases(...)`, and the two-phase
  `acquire`/`score` sugar and its build-time check are untouched.
- **`Strategist.yieldWhen(...)`** — stand down while the driver wants the robot. Without it, a driver
  who interrupted the selector's command got that command rescheduled on the very next loop and had
  to fight for their own robot; the only thing keeping that out of teleop was a javadoc. A yield
  condition that throws is read as "yes, yield", because a selector that is off can be turned back on
  and one that fights the driver cannot be.
- **`BehaviorEngine`** delegates to `StepCore` and guards the preconditions it evaluates. One that
  threw used to take the whole autonomous sequence down at the step that needed it most.

### Not built, deliberately

- **Motor powerboost** — raising a limit above its configured value. The measurement half is solved
  by a power distribution hub, but the other half is not: it is the exact shape of two bugs this
  library shipped this week, with more energy behind it. `ShedCore` can only ever reduce.
- **Battery allocation as remaining energy.** A hub integrates joules *out*; nothing knows the
  battery's true state of charge going in. Energy spent per match is honest and is available;
  "energy remaining" is not.
- **A mode-switching core.** `CycleCore` already selects among N named states with hysteresis. A
  second class doing that under a different noun would be a fifth near-synonym on the driver's
  dashboard beside phase, goal, state and fire mode.

### Autonomy 2.0, Phase 0: the truth pass

The first increment of the Autonomy 2.0 track. No new concepts and no new package: this is the
defects the autonomy and power code already had, and making three things that were silently inert
say so. Everything here is independently useful whatever the rest of the track turns into.

#### Fixed

- **`Autopilot` ignored `Action.canStart()`**, alone among everything that consumes a precondition.
  An acquire that could not succeed - no piece in view, a camera down - was scheduled anyway and the
  repeating cycle ran it forever, so the driver was locked out of the drivetrain until they noticed
  and released the button, with nothing on the dashboard saying why. It now checks, publishes
  `Stalled: <action> cannot start`, and holds its requirements in a wait rather than letting the
  repeating sequence re-defer at loop rate. It resumes the moment the precondition clears or the
  piece state flips.
- **A team's readiness lambda could take down the command that called it.** `GoalDirector` invoked
  `Goal.readyNow()` and `SuperstructureCoordinator.isAtState(...)` unguarded from inside the pursue
  command's monitor. Both are now guarded: a goal that cannot say whether it is ready is not ready,
  and `WhyNotReady` names the cause.
- **Two `GoalDirector`s on one robot overwrote each other.** Both wrote `Goal/Active` every loop and
  the dashboard showed whichever ran last. `GoalDirector.Builder.name(...)` namespaces one as
  `Goal/<name>/...`; leave it unset and every key is exactly what it was.
- **`BrownoutMonitor` was inert by default and did not say so.** Its current supplier defaulted to
  `() -> 0`, and the prediction is `v - I*R`, so the "predicted" voltage was just the present voltage
  and the look-ahead the class exists for never happened. There is no default any more: unset means
  unarmed, `isArmed()` and `Power/Brownout/Armed` report it, and the reflex is honest about being a
  voltmeter until it is given a current source.

#### Added

- **`PowerPredictor.breakerBudgetAmps(...)`.** `headroomAmps()` answered a battery question and was
  being reached for as a power budget: at 12.4 V it reports 245 A of room, which is true of the
  battery and false of a 120 A main breaker. With a budget set it returns the smaller of the two,
  `sagHeadroomAmps()` keeps the battery answer, and `bindingLimit()` says which one is holding.
  Unset, the number is unchanged. The class had no tests; it has seven.
- **`RecordingSink`** (test scope) - a `LogSink` that keeps what was written, so telemetry is an
  assertion target with no NT server, no HAL and no robot.

#### Changed

- `behavior/` and `goal/` publish through `CatalystLog` instead of writing straight at
  NetworkTables. The key paths are byte-identical, so no dashboard moves, but their reasoning now
  reaches every installed sink - it lands in the WPILOG beside the match - and can be tested. It is
  also marginally cheaper: the sink caches entries where the raw calls re-resolved a path each time.
  Values that are stable for seconds at a time (`Phase`, `Active`, `Ready`, `WhyNotReady`,
  `LastSwitchReason`) publish only when they change.
- The `goal` package had no tests. It has five.

## [2.0.0-alpha.2] — 2026-09-06 — Vetting pass: the governor, the heading loop, the history file

> **Install note.** This tag cannot be installed through the published vendordep. The library is
> pinned to the *released* WPILib 2027 alpha-6, the build Systemcore OS beta 13 runs, and that
> version is not on any public maven - so JitPack cannot build it. Build from source on a machine
> with the WPILib 2027 installer, or stay on `v2.0.0-alpha.1`, which was cut against the public
> development snapshot and is on JitPack. Re-pinning to alpha-7 resolves this. See the header of
> `build.gradle`.

A read of the library rather than a robot bug report. Three defects, all of the same shape: a bound
that was documented, or applied next door, and not applied here.

### Fixed

- **`setSpeedMultiplier` was ignored by six of the eight drive commands.** It is the one governor
  between the sticks and the wheels - slow mode goes through it, and so does Physics Core's slip
  and tipping scale - and only `advancedDrive` and `autoAlignDrive` honoured it. A driver who
  engaged slow mode and then held the heading-lock, point-at or nudge button got full speed, and a
  robot whose slip detector had cut it to 60% went back to 100% for as long as that button was
  held. Now applied to translation and rotation in every driver-facing command. Autonomous moves
  (`driveToPose`) deliberately keep their own speed, so an auto does not change because a teleop
  flag was left set. `getSpeedMultiplier()` added.
- **The heading loop's output reached the drivetrain unbounded** in `driveWithHeading`,
  `pointAtTarget`, `autoAlignDrive` and `driveToPose`. It is a rate in rad/s with no relation to
  the drivetrain: at the default kP of 5, half a turn of error asks for 15.7 rad/s, so a target
  behind the robot produced a full-rate spin rather than a turn. `driveToPose` clamped its
  translation and not its rotation, in the same method. All four now go through one bounded helper
  that also stops chasing an error inside the loop's own tolerance.
- **The motor-history file could be written by two threads at once.** The timed flush and the
  one every disable triggers both wrote the same temporary file and both renamed it into place, so
  the history could be replaced by half of itself - and it is the file that is never re-derived.
  Writes are serialised and each carries its own temporary name. `lastFailure` is volatile.
- **`RobotSafety.tripped` and `.reason` were not volatile.** Every writer holds the lock and every
  reader deliberately does not, so a poller was free to keep observing "not tripped" after the
  trip - the one state the class exists to publish.

- **Wheel radius calibration could not finish on a test bench.** It turned the drivetrain until the
  gyro had accumulated the requested rotations, with no other way out - and a robot on blocks never
  rotates however long its wheels spin, so the command drove the drivetrain until somebody
  disabled it. It now stops on a timeout derived from the commanded rate, and sooner if the heading
  has not moved for three seconds, and says which happened instead of publishing a radius computed
  from an arc that never occurred.

- **Runtime motor configuration failures were silent.** `setPIDGains`, `setSlot1Gains`,
  `setCurrentLimits` and `setMotionMagic` - the setters live tuning and runtime power budgeting go
  through - discarded the status code. A rejected write is not rare on a real robot: an unlicensed
  device refuses a Pro feature and rejects the whole group, and a device briefly off the bus answers
  `RxTimeout`. A team moved a slider, saw no change, and had nothing to look at. Each now reports the
  refusal to the driver station, rate-limited per motor so a device off the bus cannot flood it.

### Changed

- The example project no longer calls the deprecated `timeoutAfter`; the library builds with no
  compiler warnings and no broken javadoc references.

### Documentation

- **`CatalystLog.getSink()` documented a default the code does not use.** It said the default sink
  became a wrapper over `org.wpilib.telemetry` in 2.0.0; that class is excluded from the source set
  because the package is not in a WPILib release the Systemcore image accepts, and the code has
  always fallen back to `NetworkTablesSink`. A team reading it would believe its data reached
  Elastic and AdvantageScope through WPILib's facade when it went to plain NetworkTables.
  `Superstructure.addToDashboard` carried the same claim, contradicted by the comment three lines
  below it.
- Stale 2026 API names in javadoc references: `Command#getRequirements()`, `Alliance#Blue`.

## [2.0.0-alpha.2-a10] — 2026-09-06 — A parked robot is not asked to turn

The Catalyst X1's first two enables: nobody touching the sticks, every module tangential, wheels
spinning. Read as a steer-direction runaway, because that is what module runaway usually is. It was
`advancedDrive`: with the rotation stick at rest it locked the heading to the nearest cardinal and
ran the heading loop against it, always - on a robot on blocks, that is a robot that cannot turn
being told to turn, from the moment of enable.

### Fixed

- **`advancedDrive` holds heading only while translating.** Parked, the rotation channel is zero
  and no lock is taken. While translating, the hold engages on the current heading (snapped to a
  preset within tolerance, as before), an error inside the loop's tolerance is ignored rather than
  chased, and the correction is clamped to the rate the stick could ask for, scaled by the speed
  multiplier - it was unclamped and ignored slow mode. `headingLockDrive` (an explicit button)
  keeps holding while parked, with the same deadband and clamp. The decision is
  `HeadingHold.decide(...)`, tested without a drivetrain.

## [2.0.0-alpha.2-a9] — 2026-09-05 — Motor history

Asked for after a day of finding out that the X1's motors were not what their names said. A
motor's id and name change; its serial number does not.

### Added

- **`identity.MotorHistory`.** Every device the Phoenix diagnostic server lists (so every CTRE
  device on every bus, whether or not the team's code constructs it) gets a record keyed by serial
  number: each id / name / bus / firmware it has been seen with and when, and for motors the
  powered, turning, loaded and hot seconds, revolutions, energy, peak stator current and
  temperature, sticky faults, and a bounded log of recent boots. Read from the status frames the
  motors already send, at 10 Hz, through Phoenix objects it makes for itself. Kept in
  `catalyst/motor-history.json` beside the program - loaded at boot, never re-derived, written when
  it changes and on every disable - so it can be copied off the robot as it is. Rides on
  `HealthMonitor.update()` like the device roster; configure with `MotorHistory.configure(...)`.
  Publishes a live summary under `/Catalyst/MotorHistory/` (`Rows`, `Count`, `Summary`, `File`) for
  the Console; the Systemcore agent 2.0.3 serves the whole file on `/api/motor-history` and
  `/api/motor-history.csv` for the App.
- **`util.MiniJson`.** A page of JSON writer and parser, so the file above needs no dependency
  that would have to be listed in every team's vendordep.

## [2.0.0-alpha.2-a8] — 2026-09-05 — A tag the camera cannot place is not the field's centre

Found minutes after a7 went on the X1, by decoding the pose it had seeded to: (8.2705, 4.0345, 0)
to the millimetre, the centre of the field. A Limelight that sees a tag but cannot solve it
(MegaTag2 with no heading, or a tag not in its map) publishes a zero centre-origin pose, and its
blue-origin copy is that plus half a field, with `tv` = 1 and a tag counted.

### Fixed

- `LegacyLimelightReader` reads the centre-origin `botpose` / `botpose_orb` too and refuses a
  frame whose solve is zero. On the per-key API this was the only way to tell.
- `VisionSubsystem` now tells every camera the robot yaw individually as well as through the
  2027 shared table: a Limelight on the 2026 per-key API reads only its own
  `robot_orientation_set`, so four MegaTag2 cameras were solving with no heading at all.

### Added

- `VisionConfig.addLimelight(name, robotToCamera, useMegaTag2)`.

## [2.0.0-alpha.2-a7] — 2026-09-05 — Vision seeds the pose

Found on the Catalyst X1: four cameras seeing tags from close range, every estimate rejected as
`TooFar`. The gate measures against the drivetrain's pose, and a drivetrain boots believing it is at
the origin - wherever the robot was switched on - so a robot carried onto the field could never be
told where it was. Additive; no existing call changes.

### Added

- **Seeding.** The first estimate good enough to trust (two or more tags, or one within 3 m) now
  *replaces* the pose through `VisionPoseSink.resetPose(...)` instead of being fused into it, and the
  distance and heading gates measure against the pose only from then on. `VisionConfig.seedFromVision`
  (default on) turns it off. `VisionSubsystem.isSeeded()`, `reseed()`; `Vision/Seeded`, `Vision/Seed/*`.
- **Re-anchoring.** When every camera that sees tags is rejected as too far, none is accepted, and
  what they see holds still relative to itself for `reanchorAfterSeconds` (default 1 s, 0 disables),
  the pose is reset to it, counted on `Vision/Reanchor/Count` and alerted - because it means
  odometry had gone wrong. `getReanchorCount()`.
- **MegaTag1 until seeded.** A `LimelightSource` configured for MegaTag2 is read with MegaTag1 while
  seeding (`setSeeding`): MegaTag2 resolves tags against a heading, and before the seed the heading
  it would be given is the gyro's boot zero.
- `VisionPoseSink.resetPose(Pose2d, double)`, defaulting to a measurement the estimator cannot
  argue with; `SwerveSubsystem` and `StandaloneVisionPose` reset outright.

## [2.0.0-alpha.2-a6] — 2026-09-04 — Four cameras on a Systemcore

Built against four Limelight 4s on a Systemcore, which is where most of it came from. Additive:
every existing call is unchanged, and the one validation that was removed only ever threw.

### Added

- **`VisionPoseSink`** — the three things vision fusion needs from a drivetrain, as an interface.
  `SwerveSubsystem` implements it unchanged; `VisionConfig.builder().poseSink(...)` accepts
  anything else. **`StandaloneVisionPose`** is the no-drivetrain case: the pose is the cameras'
  latest accepted estimate, for a tank drive, a team's own swerve, or a bench. `hasPose()` lets the
  two pose-relative filter gates stand down until the sink has a pose, so the first estimate is not
  rejected for being far from an origin nobody is at.
- **`VisionHealth`** — a state per camera (`OK`, `NO_TARGETS`, `DISCONNECTED`, `STALE`, `HOT`,
  `LOW_FPS`, `REJECTING`) and a level for vision as a whole (`OK`, `DEGRADED`, `BLIND`), published
  under `/Catalyst/Vision/Health/`, with alerts debounced by a second in both directions. Thresholds
  on `VisionConfig.builder()`: `cameraHotCelsius` (80), `cameraMinFps` (10),
  `staleFrameSeconds` (1). `VisionSubsystem.health()` returns the current picture.
- **`LimelightSource.isConnected()`** now reads the camera's heartbeat when LimelightLib's own
  answer is no, so it is true for a shipping camera. New: `secondsSinceHeartbeat()`,
  `cameraFps()`, `cameraTemperatureC()`, `isUsingMegaTag2()`. `CameraSource.isConnected()` is a
  new default method (true).
- **`DeviceRoster`** — cameras, motors and the controller as *expected* and *connected* counts
  with a row per device, under `/Catalyst/Devices/`. `CatalystMotor` (and its followers) and
  `VisionSubsystem`'s cameras register themselves; `CatalystMotor.isConnected()` is new. Published
  from `HealthMonitor.update()` at 4 Hz.
- **`AutoStartCheck`** — distance and heading from the selected auto's starting pose while
  disabled, under `/Catalyst/Auto/StartCheck/`, warning when out of tolerance.
  `AutoSelector.selectedStartingPose()` and `AutoSelector.startCheck(poseSupplier)` wire it to
  PathPlanner autos.
- **catalyst-agent 2.0.2** — `/api/cameras`: the Systemcore vision aggregator's camera list
  joined with each camera's own status (temperature, CPU, frame rate, pipeline), so the pit sees
  a hot or unplugged camera with no robot code running.
- **`VisionSubsystem` with no sink** now still polls the cameras, publishes their telemetry and
  their health, and says at construction that nothing is being fused.

### Fixed

- **A robot with a `SwerveSubsystem` and a PathPlanner config crash-looped at boot on Systemcore.**
  PathPlannerLib 2027 is compiled against commands v2, and GradleRIO drops every `org.wpilib.*`
  transitive dependency of a vendordep, so `commandsv2-java` never reached the robot even though
  Catalyst's POM lists it. `AutoBuilder.configure()` then threw a `NoClassDefFoundError` — an
  Error, which `configurePathPlanner`'s `catch (Exception)` let straight through. Two fixes: the
  catch is now `Throwable` and names the missing jar, so a robot without it boots and says
  "autos will not path"; and the vendordep now declares `org.wpilib.commandsv2:commandsv2-java`
  in its own `javaDependencies`, the way `CommandsV3.json` declares commands3, so the jar arrives.
  `AutoSelector` catches `Throwable` at its two PathPlanner call sites for the same reason. Found
  by deploying the Catalyst X1 project to a Systemcore.

### Changed

- `VisionConfig.build()` no longer throws without a drive subsystem. It only ever threw; the
  warning it was guarding was unreachable.
- `docs/advanced/systemcore.md` — the camera section said a Limelight 4 plugs into a Systemcore
  USB port. It does not: LL4s are Ethernet cameras to the OS, and the section now describes the
  addressing that was measured to work and the OS's alias NAT that makes the cameras reachable from
  the Driver Station laptop.

## [2.0.0-alpha.1-a6] — 2026-09-02 — Different computer, same library

WPILib 2027 and Limelight Systemcore. Not a version bump: the package root moved from
`edu.wpi.first` to `org.wpilib`, the hardware layer was reorganised, the command framework was
replaced with one built on JDK continuations, and the robot controller went from one CAN bus to
five.

The constraint this whole release was built under is that **none of that is a team's problem**.
Nobody should have to relearn Catalyst because WPILib reorganised itself, so every builder, every
mechanism signature and every binding call is where it was, and 2027 is absorbed behind that line.
Where WPILib now ships something Catalyst already had, Catalyst kept its own class and delegates
inwards rather than deleting it and making everyone migrate.

Four things could not be kept, and they are listed under *Changed* rather than buried. Five
decorator names is the painful one.

**Read the pairing before flashing anything.** This build targets the *released* WPILib
`2027.0.0-alpha-6`, which is what Systemcore OS beta 13 runs. The development snapshot of the same
alpha is a materially different API — it has `org.wpilib.telemetry`, `tunables` and `fields`, which
the release does not — and a robot program built against one aborts on the other with a version
mismatch the daemon reports rather than a compile error. Match the two.

### Added — the machine underneath

For the first time there is something to ask. A roboRIO could not tell you why it was unhappy;
Systemcore measures itself and publishes it.

- **`SystemCoreStatus`** — battery, brownout state, CPU, RAM, storage and team number, read from the
  system server the OS runs alongside the robot program. Topic names were read out of the
  `MrcCommDaemon` binary in the OS image rather than taken from documentation. Every reader returns
  an empty `Optional` when a topic is absent, so a call is safe on a desktop.

  `SystemCoreSim` and `SystemCoreSource` sit behind it so all of the above is testable without a
  board — and so a test can install an absent machine without resolving the real one, which loads
  HAL natives and, if they are missing, terminates the JVM rather than throwing.

- **`Preflight`** — one call at boot that answers whether the robot is fit to enable. Findings are
  levelled, and only a `BLOCKER` means no. It reports the things that are invisible until they are
  expensive: a filling disk, eMMC nearing its write life, a hot Systemcore (the cores throttle
  silently, so the symptom is a loop overrun and not a temperature), and the two JVM flags Commands
  v3 needs.

- **`CatalystCANBus`, `CANBusPlanner`, `CANBusHealth`** — one bus meant there was no decision to
  make. Five means there is, and it is not the obvious one: **the buses are not five independent
  lanes.** `can_s0`/`can_s1` share an SPI controller and `can_s3`/`can_s4` share another, with
  `can_s2` alone — read off the OS image. Splitting a heavy load across a *paired* bus buys much
  less than splitting across unpaired ones, and `CANBusPlanner` knows the difference.
  `CANRegistry.contentionWarnings()` flags both that and everything-on-one-bus from the plan alone,
  before the robot is ever enabled. Advisory; nothing throws.

- **`SystemCoreIMU`, `DualIMU`, `CatalystIMU`** — Systemcore has an IMU built in, costing no CAN id,
  no wiring and no bus bandwidth, and most robots already carry a Pigeon. `DualIMU` reads the two as
  one and can tell you when they disagree, which is the only cheap way to catch a gyro that has
  started lying.

  `SystemCoreIMU` will not report acceleration until it has been told how the board is mounted. That
  is deliberate: the board's frame and the robot's are only the same if it was installed flat and
  square, and an acceleration in the wrong frame is a plausible number pointing the wrong way.

- **`SmartIO` and `CatalystI2C`** — Systemcore's IO pins are typed, and the type is set *on the
  device* in its web UI, not in robot code. `SmartIO` makes robot code declare what it expects, so a
  mismatch is a message instead of a pin that reads zero forever.

- **`opmode/CatalystOpMode`, `CommandOpMode`** — 2027 robots are OpModes. A program with no
  registered OpMode connects, looks healthy, and cannot be enabled, with nothing on any dashboard
  saying why.

- **`sysid/SysIdRoutine`** — WPILib kept `SysIdRoutineLog`, the half that writes what the desktop
  tool reads, and deleted the half that drove the mechanism, because that half was Commands v2.
  Characterisation is not optional here — feedforward gains, `MotionConstraintCalculator` and Physics
  Core's identifiers all assume a team can measure kS/kV/kA — so Catalyst supplies the driving half
  on v3 coroutines and keeps writing through `SysIdRoutineLog`. **The desktop tool sees exactly the
  same data as before.**

- **`GamePieceDetector`** — Systemcore has a Hailo accelerator on USB ports 0 and 1, so neural object
  detection is available to any team rather than to whoever had a spare coprocessor.

- **`command/`** — `CatalystCommand`, `Commands`, `CatalystSubsystem`, `CommandRuntime`. Commands v3
  ships a deliberately small surface: no `withName`, no `finallyDo`, no `beforeStarting`, no
  `Commands` class, and `Mechanism.run` takes a `Consumer<Coroutine>` where `SubsystemBase.run` took
  a `Runnable`. Catalyst used those shapes about four hundred times. Rather than rewrite every call
  site, these restore them on top of v3 — most call sites changed an import and nothing else.

### Changed — the four things a team actually has to edit

- **Five command decorators were renamed.** `until` → `untilTrue`, `andThen` → `then`, `alongWith` →
  `together`, `raceWith` → `racing`, `withTimeout` → `timeoutAfter`.

  This is the one place the no-migration rule could not be honoured, and it is worth being straight
  about why: v3 declares those five names returning group *builders*, and Java will not allow an
  override that narrows a builder to a finished command. Keeping the names would not have compiled.
  v3's own versions stay inherited and reachable under the original names, so both are available —
  they just do different things.

- **`ServoMechanism.getServo()` is now `getPwm()`**, because `Servo` was removed from WPILib, and
  deliberately. Two hardware facts came with that and matter more than the rename: Systemcore's IO
  pins output **3.3 V** at nowhere near a servo's current, so a servo wired straight to the board
  will not work and the rules are not expected to permit it; and **Systemcore returns every PWM
  output to centre when the robot is disabled** — IO-chip firmware, no override. A mechanism that
  must hold position through a disable cannot hold it on PWM. Design around that well beyond servos.
  The supported path for servos is a CAN servo hub.

- **The default CAN bus is now `can_s0`**, where it was `""` — the rio bus, which no longer exists.
  Code that never named a bus keeps working and keeps its devices together.

- **`periodic()` is no longer automatic.** `SubsystemBase` registered itself; v3's `Mechanism` is an
  interface with no constructor to hook. A subsystem that defines `periodic()` and never calls
  `registerPeriodic()` compiles and silently never ticks. Every Catalyst subsystem and mechanism now
  registers itself, so this only bites a team's own classes — but it bites silently, which is why it
  is here rather than in a footnote.

### Removed — and what to use instead

- **`DriverBoard`, `WpiTelemetrySink`, `TelemetryUtil`, `MechanismVisualizer`** are not in this
  build. The released alpha-6 ships no `org.wpilib.telemetry` and no `org.wpilib.tunables` —
  verified by searching every jar in the installer — so there is no `Telemetry` and no
  `DriverStationDisplay` for them to sit on.

  **`AutoSelector` was on this list and should not have been**, which is worth stating plainly
  because the mistake was mine and it cost teams their auto chooser. It was ported to
  `org.wpilib.tunable.Selectable` on the belief that `SendableChooser` had been removed in 2027,
  and dropped from the build when that package proved absent. Only the second half was true:
  `SendableChooser`, `SmartDashboard`, `Sendable` and `SendableBuilder` are all present in the
  released `wpilibj-java`. The removal claim came from the development snapshot. `AutoSelector` is
  back, unchanged from 1.x, and the "one forced API break" recorded below was not a break.

  They are *excluded from the source set, not deleted*: they are the better implementations and they
  return the moment a release ships those packages. Nothing is lost meanwhile. `CatalystLog` falls
  back to `NetworkTablesSink`, which is the sink this library used before 2027 and is still fully
  tested, and published key paths are unchanged — Console, the health dashboard and any existing
  AdvantageScope layout resolve the same names.

- **PhotonVision** has no 2027 vendordep, so `PhotonSource` is excluded. Catalyst is Limelight-first,
  and this is a stated direction rather than a temporary gap.

- **ChoreoLib** has no build past alpha-2, but nothing is lost: `followChoreoPath()` reads Choreo
  `.traj` files through PathPlanner's `fromChoreoTrajectory`, so it never depended on the ChoreoLib
  vendordep and still works.

### Fixed

- **`LimelightSource` was rewritten, and had to be.** Catalyst read Limelight NT keys directly —
  `botpose_wpiblue`, `tx`, `ta` — to avoid a vendordep. Limelight OS 2027.0 publishes results as a
  single MessagePack topic and **disables the classic per-key API by default**. The old code compiles
  perfectly and silently sees nothing, which is the worst way for vision to fail. Taking LimelightLib
  2 also brought the camera's own rejection rules, real distance- and tag-count-scaled standard
  deviations instead of Catalyst approximating from tag count, and every queued frame between loops
  rather than only the newest.

  **The consequence, which was not written down until a real camera was tested: Catalyst 2.x
  requires Limelight OS 2027.** On a 2026 camera the mirror failure happens — the camera publishes
  only the classic keys, LimelightLib reads none of them, and vision contributes nothing while
  `isConnected()` reads false despite a live NT4 connection. Catalyst now reports that state and
  names the version as the cause.

- **A single non-finite reading permanently wedged a `SignalBuffer`.** Every guard in that class is a
  comparison and NaN compares false to all of them, so each was one bad sample away from being
  switched off for the rest of the match. Measured: after one `add(+Infinity, …)`, **zero of ten
  thousand** following good samples were stored, and `latest()` went on answering the pre-fault value
  as though it were current. A vision frame with no target, or a latency computed by dividing by a
  zero frame count, is all it took, and a pose estimator had no way to tell the frozen value from a
  live one.

- **`SystemCoreStatus.isAvailable()` answered true in simulation.** It tested `resolved != null`,
  which looks right and is not — `getSystemServer()` returns a non-null instance wrapping handle 0
  when there is no board. Nothing crashed, because the readings were all empty anyway; what broke was
  the diagnosis. Preflight told a student running in simulation `Systemcore: reporting`, and the
  health dashboard registered checks whose detail line read `battery NaN V`.

- **A NaN contact normal disabled all four of `ContactResolver`'s guards at once** — the
  degenerate-normal check, both early returns and the friction branch — and handed back NaN
  velocities that propagated into every later position and collision, without throwing and without
  even counting as a contact.

### Known limits — stated, not hidden

- **`ignoringDisable(boolean)` is a no-op.** v3's disabled-mode semantics could not be confirmed
  against the alpha-6 jars, and guessing at what runs while disabled is not acceptable. The method is
  kept so call sites compile and intent stays readable. Verify on hardware before depending on it.
- **`Models.createDCMotorSystem` has no same-named successor** and is mapped to
  `singleJointedArmFromPhysicalConstants`, which builds the same rotational double-integrator. That
  equivalence is reasoned rather than read off a jar, and it feeds five mechanism sim models.
- **`SystemCoreStatus` works on hardware; the handle value itself was never printed there.** Live
  `/diagnostics/canbusutil` readings came back through this class on a real board, and every reader
  returns empty unless availability resolved true — so it does resolve true on hardware. What was
  not done is reading the raw handle on a board to confirm *why*, so the reasoning that a real
  instance carries a non-zero typed handle remains reasoning.
- The example project builds as a plain Java project, not a GradleRIO one: GradleRIO 2027 stops at
  alpha-2 on the plugin portal and the alpha-6 plugin ships only inside the 2.6 GB installer. The
  deploy configuration is recorded in `example/build.gradle` ready to paste back.

## [1.12.0] — 2026-08-07 — The devices, not the count

### Added

- **`Hardware/Devices`** — every CAN device with the bus it is on, its id and its type, as
  `bus|id|type` rows sorted by bus and then numerically by id.

  The map this is built from has always held all three; the sheet was reducing it to
  `Hardware/CanDevices: 11` and `Hardware/Inventory: Kraken X60|8`, which answers a question nobody
  has. At two in the morning in a pit the question is which id is on which wire, and whether the
  device that stopped answering is on the rio bus or the CANivore. A tally cannot say.

  `CanDevices` and `Inventory` are unchanged and still published — a count is the right shape for a
  glance, and this is the right shape for a diagnosis.

## [1.11.0] — 2026-08-07 — What the robot is made to do

1.10.0 published what a robot is made of. Two robots with the same drivetrain, the same mass and the
same fourteen motors can still be completely different machines, because one of them scores on its
own and the other does not, and nothing on that sheet said so.

### Added

- **`CatalystFeatures`** — the parts of Catalyst a robot actually runs, published under
  `/Catalyst/Robot/Catalyst/`. `Autopilot`, `Strategist`, `Sequence`, `Goal Director` and
  `Physics Core` each record themselves as they are built, with the name they were built under, so a
  sheet reads `Strategist · CoPilot` and `Physics Core · BALANCED` rather than a count.

  Nothing is declared. `Autopilot.build()` records an autopilot because an autopilot was just built,
  which matters more than it looks: a feature list a team maintains by hand is a list of what they
  meant to use, and this is a list of what came up. When the two differ, the second is the one worth
  putting on a driver station.

  Registration almost always happens *after* `RobotIdentity.declare()`, because teams declare at the
  top of `RobotContainer` and build their behaviours further down. Each record therefore refreshes
  the sheet, exactly as a drivetrain coming up already did, and NT4's retained values mean a
  dashboard sees the finished list whether it connected before the robot woke up or an hour into a
  match.

  A part of the library the robot does not run is absent rather than published as a false flag. "No
  autopilot" and "an autopilot that threw while building" would otherwise look identical, and only
  one of those deserves a driver's attention — which is why `PhysicsCore` records itself after its
  last argument check rather than before.

### Changed

- The `Goal Director` constant is capitalised on both words. The published key is the feature name
  with its spaces removed, so `Goal director` went out as `Goaldirector`, and a dashboard asking for
  the obvious `GoalDirector` quietly found nothing at all.

## [1.10.0] — 2026-08-06 — The robot says who it is

A dashboard could read everything a Catalyst robot was doing and nothing about what it was. No name,
no team number, no drivetrain geometry, not even which build of the library was running — the version
lived in `build.gradle` and never reached the artifact.

### Added

- **`RobotIdentity`** — a spec sheet published under `/Catalyst/Robot/`, from one line:

  ```java
  RobotIdentity.declare("Ratchet");
  ```

  That publishes the team number, the season, which roboRIO this is with its serial and image, the
  Catalyst and WPILib versions, the brownout threshold, the CAN inventory by type, the gyro, and —
  as soon as a `SwerveSubsystem` exists — drivetrain type, module count and positions, track width,
  wheelbase, odometry rate, CAN FD, and top speed. Nothing on that list is a parameter, because a
  parameter can drift: regear the drive, forget to edit the identity block, and the robot publishes
  last month's numbers with this month's confidence.

  `RobotIdentity.named(...)` takes what nothing can measure — frame perimeter, bumper thickness,
  height, your own code version, what each power distribution channel feeds, and the Tuner X module
  constants. Those last are worth passing because they are the only route to the gear ratios:
  Phoenix builds a `SwerveDrivetrain` from them and does not hand them back, so a constructed
  drivetrain can be asked its module positions but not its reduction. Passing the same objects the
  drivetrain was built from cannot fall out of step with it, which typing the ratios in would.

  **A fact Catalyst does not know is absent from the wire** — not zero, not `-1`, not an empty
  string. A robot with no swerve publishes no drivetrain group; a project with no PathPlanner
  settings publishes no mass; a diamond module layout publishes its module positions and no track
  width, because `2*max|y|` by `2*max|x|` would describe a rectangle those modules do not sit on.
  `SpecSheet` is what enforces it: every setter takes an `Optional`, and there is deliberately no
  overload that accepts a bare `double`, so writing the placeholder takes more effort than writing
  the truth rather than less.

  Written once at boot, and that is enough. An NT4 server keeps the last value of every topic and
  sends it to each subscriber the moment it subscribes, so a dashboard connecting mid-match or
  reconnecting after the radio drops receives the sheet without the robot repeating itself. Nothing
  is marked persistent, and that is a decision rather than an omission: a persistent topic is saved
  to the rio and republished by the *next* boot, so a build that threw before declaring itself would
  serve last week's mass with a fresh timestamp and no way to tell.

- **`CatalystVersion`** — which build of Catalyst is actually running.
  `CatalystVersion.describe()` returns `1.10.0 (6e02513, dirty)`. The build generates the constants
  into a source file rather than stamping the jar manifest, because a robot project shades Catalyst
  into its `FRCUserProgram` fat jar, manifests merge there, and
  `Package.getImplementationVersion()` came back null on exactly the machine a team wants the number
  on. A build made from a source archive with no repository in it reports no git stamp at all.

### Changed

- The hardware inventory merges two sources, because neither was complete. `CANRegistry` holds what
  the mechanisms claimed as they were built and misses the drivetrain entirely — Phoenix constructs
  the module motors and encoders inside `SwerveDrivetrain` and nothing tells the registry — so a
  registry-only count reported a swerve robot's twelve largest motors as none. Devices are merged on
  `(bus, id)`, and the rio bus spelled `rio` by Phoenix and `""` by the registry is the same bus.
- `CatalystGyro` claims its CAN id like every motor does. A Pigeon sharing an id with a TalonFX was a
  wiring fault that went unreported because nothing registered the gyro.

### Known gaps

- Phoenix, PathPlanner and PhotonVision versions are not published. They are pinned in Catalyst's
  own `build.gradle` and nowhere else — none of the three exposes a runtime constant — and a robot
  resolves its own copies. Reporting the pins would be reporting what Catalyst was compiled against
  as though it were what is running.
- The robot code's own version and build stamp are declared, not derived. GradleRIO writes no deploy
  metadata, so there is nothing to read; wire `robotCodeVersion(...)` to a constant your build
  generates rather than typing a string that is wrong the first time anyone forgets to edit it.

Verified against a running simulation: 37 keys on the wire, identical on a fresh connect and on a
reconnect by a brand new client, with the drivetrain and mass groups genuinely absent on a robot that
has neither. 427 tests.

---

## [1.9.2] — 2026-08-06 — Registration and contact response

Two things you could see on screen: the CAD and the collision geometry did not line up, and the robot
buzzed against walls like a game engine with a bad solver.

### Fixed

- **The CAD was drawn 0.825&nbsp;m off the collision map.** The console placed the model by centring
  its bounding box, and that box includes the **scoring table** — a 240 x 30 x 36&nbsp;in block
  standing off the +y wall with nothing matching it on -y. It dragged the centre by 0.8376&nbsp;m, so
  a robot stopped against an invisible barrier 0.8&nbsp;m short of the wall it appeared to be touching.
  The extractor now emits `modelToField` — where field (0,0,carpet) sits in model space — and the
  console places the CAD with it. Residual is 2.6&nbsp;mm on both axes, about 5% of one cell.

  The CAD's own origin was the field centre all along, and the flood fill finds it to within
  2.6&nbsp;mm. Measuring a bounding box is what threw the right answer away.

- **The robot oscillated against geometry and visibly sat inside it.** Driving into a wall with the
  throttle held, the velocity changed sign 58 times over 136 steps and the pose buzzed in a
  33.8&nbsp;mm band; recovering from a 20&nbsp;cm overlap took 7 timesteps of visible clipping. Two
  causes: {@code FieldHeightmap} returned a fixed one-cell penetration — over-correcting 45x on a
  1&nbsp;mm contact and under-correcting to a quarter on a 12&nbsp;cm one — and a single timestep
  could apply up to three impulses.

  Penetration is measured now, and exactly one impulse is applied per step with position correction
  separated from it. Exit speed matches the pair restitution to five decimal places, which is the
  measurement that proves a single impulse: two would give e squared.

- **Pose mapping used the tile's configured field size while the map declared its own.** 16.54 x 8.07
  against 16.55 x 8.05 — a further 5&nbsp;mm and 10&nbsp;mm. Poses map through the loaded map's
  dimensions now, with the configured size kept as the no-map fallback.

398 tests.

---

## [1.9.1] — 2026-08-06 — Ramps, trenches and loose fuel

Three things the field collision got wrong, all found by driving it rather than reading it.

### Fixed

- **Ramps were unclimbable because the ramp's own deck was recorded as a ceiling.** The clearance
  layer logged any surface more than 60&nbsp;mm above the carpet as something overhead, with no test
  of which way that surface faced. A ramp deck is above the carpet band, so the deck — and in 14 of
  16 sampled cells, specifically *the blue gaff tape stuck to it* — was written into the map as a bar
  7&nbsp;cm off the floor. The robot climbed 63&nbsp;mm of a 165&nbsp;mm ramp and was told it would
  not fit. Only a downward-facing triangle can be a ceiling now, and edges never write one, because an
  edge carries no facing and a wall's silhouette is a side face rather than an underside.

  Worth recording that the height layer was never at fault: the ramps were always a clean gradient
  with a 26&nbsp;mm worst step against a 60&nbsp;mm limit. The earlier measurement that the field
  needed a 170&nbsp;mm step tolerance was this same bug re-projected, not evidence about the terrain.

- **Loose fuel was baked into the terrain.** The game piece is one 150&nbsp;mm sphere instanced 456
  times; 360 of them are heaped across the centre of the field, which rasterised into a solid slab
  roughly 2&nbsp;m by 6.9&nbsp;m standing 130-155&nbsp;mm proud of the carpet. No robot could cross
  the middle of the field. Loose game pieces are excluded from the heightmap — they are handled by
  {@code SimulatedGamePiece}, which is where contact with them belongs.

- **Clearance now means what it says.** Before this, of the cells carrying a clearance value, zero had
  clearance above their own floor and 9021 had it below: every entry was a ground surface mislabelled
  as a roof. The map now carries 1820 genuine drive-under cells.

### Changed

- The example robot is 0.52&nbsp;m tall rather than 0.85&nbsp;m. The trench rails in the field CAD have
  their underside at 565&nbsp;mm, so an 850&nbsp;mm robot could never use the trench and the map looked
  broken when it was telling the truth. Teams that intend to run the trench build to fit under it.

Verified by driving the simulation the length of a perimeter lane, under a trench rail and back across
both ramps. 388 tests pass.

---

## [1.9.0] — 2026-08-05 — Field collision from the CAD

Collision geometry stopped being something somebody typed in and started being something read off the
season's field model. Hand-placed boxes never match: you measure the hub, forget the trench,
approximate the ramp as a wall, and the simulation quietly disagrees with the field it represents.

### Added

- **`FieldHeightmap`** — loads a heightmap generated from the season CAD by `npm run field-collision`
  in the Catalyst Console repo, and answers whether a robot of a given size can stand somewhere and
  which way is out if not. Two grids: **height** is the highest surface per cell, **clearance** is the
  underside of the lowest thing overhead. Together they resolve carpet, ramps, trenches and walls in
  one loop.

  The choice that makes ramps work: *blocked* is decided by a **step**, not a height. A robot at the
  top of a ramp is two metres above the carpet and perfectly happy; a robot against a six-centimetre
  lip is stuck. Every sampled cell is compared against the ground under the robot's centre.

  The clearance grid is what makes trenches work, and a height-only model gets them backwards: an FRC
  trench is not dug into the floor, it is carpet with a bar above it. Max-height sees the bar, calls
  the cell solid, and refuses passage. Now a short robot goes through and a tall one does not.

- **`SimulatedRobot.Builder.heightmap(...)`** — drive against it. Takes precedence over
  `collisionField`, and `groundHeightMeters()` reports how far up a ramp the robot has ridden.

### Changed

- The example's cockpit serves the same heightmap at `/collision` and draws the field from it, so
  what you see and what you hit are one source instead of two drawings that drift apart.
- Example compilation pinned to UTF-8; javac was reading the cockpit's em-dashes as cp1252.

### Known gaps

- Clearance counts geometry standing more than 6 cm clear of the carpet. On the current model that
  finds 2379 low-overhead cells; whether REBUILT has a true drive-under trench is unconfirmed against
  the field drawings.
- Penetration depth is one cell rather than measured, because a heightmap does not carry one.
  Resolution relies on repeated passes converging.

381 tests, all HAL-free.

---

## [1.8.0] — 2026-08-05 — Contact physics, and a driver station console

Simulated robots used to drive through walls. Game pieces did not exist. Both are now solid, and what
happens when they meet depends on what they are made of.

This release also has a companion application.

### Catalyst Console

**[Catalyst Console](https://github.com/TomAs-1226/CatalystConsole)** is a driver station dashboard for
teams running Catalyst. It sits next to the NI Driver Station and shows what the robot is doing: live
telemetry, alerts straight from `AlertManager`, live tuning of whatever the robot declares tunable,
Physics Core state, the REBUILT field in 3D with your robot on it, and Driver Station logs laid out so
they can actually be read.

It ships inside the **Catalyst desktop app** — install that and the console is there, with a *Driver
Console* entry that launches it. It is also available on its own.

Three rules shape it, and they are worth stating because they constrain what it will ever do:

- **It never controls the robot.** FRC requires the official NI Driver Station and only one DS may hold
  the robot connection. There is no code path in the console that opens that socket.
- **Nothing it does may impede driving.** No modal blocks the dashboard, no check gates anything. Every
  failure degrades to a dimmed number and a quiet chip in a corner.
- **It never invents a number.** An unpublished topic shows a dash. The `.dslog` parser refuses
  versions it does not recognise rather than decoding them into nonsense.

Most of what it displays, Catalyst already publishes — alerts, loop time, Physics Core state — so for
most teams there is nothing to wire up. The full contract, including the tunable manifest schema, is in
the console's README.

### Added — `frc.lib.catalyst.physics.contact`

- **`ContactMaterial`** — restitution, friction and rolling resistance, with presets for carpet,
  polycarbonate, aluminium, foam game pieces, bumpers and tread. Pairs combine by geometric mean, the
  rule Box2D and Bullet use. The point is that the same foam ball dies on carpet and comes back off the
  wall; model both with one global bounciness and you get one of them wrong, usually the one that
  matters.
- **`ContactResolver`** — impulse resolution. The normal impulse sets the bounce; the tangential
  impulse is clamped to the Coulomb cone, so a glancing hit differs by surface rather than only in how
  high it bounces. Two details carry more weight than they look: restitution is suppressed below a
  resting speed, or a ball on carpet bounces microscopically forever, and separating contacts are
  skipped, or resolving them glues bodies together.
- **`CollisionField`** — the solid parts of the field: a rectangle plus static obstacles, each with its
  own material. The robot is treated as an oriented box, because a robot at 45° needs noticeably more
  room than one square to the wall. Obstacle tests use the separating axis theorem and report the axis
  of least overlap, which is the shortest way out and therefore the contact normal.
- **`SimulatedGamePiece`** — a sphere with gravity, drag, floor and perimeter contact, rolling
  resistance, and a bumper interaction that pushes out along the shallowest face, so a corner and a
  flat shove a ball in visibly different directions.
- **`SimulatedRobot.Builder.collisionField(...)`** — makes the field solid. Opt-in, so every simulation
  written before this behaves exactly as it did. The velocity change is deliberately left out of the
  wheel velocity: a swerve wheel measures rolling along its own axis, so a robot stopped dead by a wall
  has encoders still claiming forward motion, and that gap is precisely what `DisturbanceEstimator`
  decomposes. The collision is only detectable because the simulation reproduces it.
- **`SimulatedRobot.Builder.startingPose(...)`** — where the robot starts and where `reset()` returns
  it. The origin was fine when nothing was solid; it is the inside of the corner once it is.

### Testing

- **`ContactTest`**, **`RobotCollisionTest`**, **`AutoPathPhysicsTest`** — 44 new tests. The last is a
  test autonomous routine driven through the simulator against ground truth: it accelerates, turns
  while translating, then stops, and asserts distance covered, that rotation follows the commanded
  sign, repeatability, that Physics Core tracks true speed within 0.75 m/s and its path within 1.5 m,
  and that a game piece in the way ends up somewhere legal. A path that only drives straight would not
  catch a rotation sign error, which is the mistake that actually ruins autos.

369 tests, all HAL-free.

### Fixed

- **`LoopMonitor` churned its over-budget alert.** The edge-triggering was right but there was no
  hysteresis, so a robot averaging exactly its budget — the common case, because that is what the loop
  is tuned to — crossed the threshold in both directions every few loops and flooded the Driver Station
  console with the same line. It now clears only once the average falls back to 90% of budget.

---

## [1.7.1] — 2026-08-05

Found while wiring [Catalyst Console](https://github.com/TomAs-1226/CatalystConsole), a driver station
companion dashboard, to a real robot: the telemetry it was written against was not at the path the docs
said it was.

### Fixed

- **Physics Core and `LoopMonitor` telemetry was landing one table too deep.** `CatalystLog` keys are
  relative — the sink supplies the `Catalyst` root table, which is why every other caller writes
  `"Vision/…"`, `"Safety/…"`, `"Health/…"`. These two prefixed it again, so everything documented as
  `Catalyst/Physics/…` and `Catalyst/Loop/…` was actually published at `/Catalyst/Catalyst/…` and no
  dashboard found it. The keys now match what the documentation has always claimed, so no docs changed
  — only the code that disagreed with them.

### Added

- **`PhysicsCore` publishes the fused pose.** It is the headline output of a state estimator and it was
  the one thing missing from the telemetry. It goes out twice on purpose: `Physics/Pose` as a `Pose2d`
  struct for AdvantageScope, and `Physics/PoseArray` as a plain `[x, y, theta]` array for the many
  dashboards that cannot read struct topics.

## [1.7.0] — 2026-08-05 — Physics Core validated in simulation

Physics Core shipped feature-complete in 1.6.0 and had never been run against a known truth. This
release builds a simulator that provides one, marks Physics Core against the RFC's acceptance criteria,
and fixes the three real defects that exercise found. It also documents how to measure the robot the
whole thing depends on.

**The headline number: fused velocity error through a slip went from 0.08% better than raw encoders to
48% better.** The first figure was what a silently-disabled fusion looks like.

### Fixed — found by the validation, not by unit tests

- **Fusion was silently disabled for anyone calling `update(PhysicsSample)` directly.** `PhysicsCore`
  inferred "this robot has no accelerometer" from whether a *builder supplier* had been configured, so
  replay, tests, and any team doing their own sampling got wheel-only estimation while supplying
  perfectly good IMU data in the sample. Availability is now decided per sample.
  `withoutAccelerometer()` still works as an explicit veto.
- **The collision detector fired every time the robot accelerated hard off the line.** It thresholded
  on the raw wheels-versus-IMU residual, and hard acceleration that breaks traction produces exactly as
  large a residual as being hit. `DisturbanceEstimator` now decomposes the residual into the part slip
  can explain and the part it cannot — slip can only ever make the robot accelerate *less* than the
  wheels claim, along the direction they are pushing, so anything outside that range is external.
  `impactEvidence()` drives collisions; `slipEvidence()` drives wheel distrust.
- **The wheel-trust floor was too high for a first-order filter.** A complementary filter settles onto
  whatever it is weighted toward, so the old 0.15 floor meant the estimate re-joined the wheels within
  about seven loops — part way through a slip, which is exactly the wrong moment. The floor is now
  0.005, bounded by a new **slip budget**: the estimate may ride the IMU for a configurable window
  (2 s by default, floor held flat for the first 60%) after which wheel trust climbs back, because
  dead reckoning that never ends is drift.
- **`MechanismModel.fixed(...)`** and two smaller fixes carried from 1.6.0 testing.

### Added — simulation validation

- **`SimulatedRobot`** (`physics.sim`). A robot that knows the truth: traction-limited dynamics, slip
  that makes the wheels over-report, odometry that drifts through it, and per-module bias for
  differential slip. Deliberately includes effects Physics Core does **not** model — wheel radius
  error, accelerometer bias and noise, encoder noise, and wheels that skid through a sideways impact
  without the encoders seeing it — because a simulator built from the estimator's own assumptions
  proves nothing. Deterministic from a seed.
- **`PhysicsValidator`** (`physics.sim`). Nine scenarios scored against the RFC's acceptance criteria,
  with the metrics behind every verdict so a near-miss is visible rather than just "fail". Run it
  against **your** `RobotModel` — the thresholds suit a typical mid-weight swerve and a robot far from
  that may need different ones.

Current results on a 55 kg reference robot: 48% less velocity error than encoders through a slip;
differential slip detected on the correct module; zero false positives in 200 loops of clean driving;
uniform slip correctly surfacing as disturbance rather than module slip; one collision event 40 ms
after impact; confidence 0.97 → 0.59 → 0.99 across a five-second vision dropout; release-state
prediction 96% better than aiming from the present.

### Added — measuring the robot

- **`ModelUncertainty`** (`physics.model`). Propagates measurement error through to the limits, in
  quadrature, and names which measurement is limiting you. It exists because the sensitivities are
  genuinely counter-intuitive: **mass does not affect the traction limit at all** — a heavier robot
  needs more force and gets proportionally more grip, and the two cancel exactly — while
  centre-of-mass height maps one-for-one onto the tipping limit and is the hardest thing to measure.
- **[Measuring Your Robot](docs/advanced/physics-measurement.md)** — a new guide. What each number
  drives, how to measure it with pit tools (tilt test and pull test for friction, tilt-and-weigh for
  centre of mass, high-speed video for release delay), the accuracy each one actually needs, a worked
  example, a checklist, and a table of what goes wrong if you get each one wrong.

The last of those is the part worth reading: the errors that make Physics Core **cautious** announce
themselves in telemetry, and the errors that make it **optimistic** — friction too high, centre of mass
too low, footprint measured from the frame rather than the contact patches — stay quiet until the robot
tips. When unsure, round toward caution.

### Changed

- **`DrivetrainModel.maxAngularAccelerationRadPerSecSq()`** and **`wheelForceFromTorque(...)`** — added
  because `RobotModel`'s `momentOfInertiaKgM2` and `wheelRadiusMeters` were stored and consumed by
  nothing. Rather than tell teams to measure values that no calculation used, they now have real uses,
  and the measurement guide says plainly that moment of inertia is worth skipping unless you need the
  angular limit.
- **`PhysicsAnalysis.disturbanceFraction()`** added, and `isDisturbed()` now consults it. Uniform slip
  leaves no per-module residual *and* pulls the fused acceleration down toward the truth once the
  estimator distrusts the wheels, so a robot sliding across the carpet could show a modest traction
  usage while the wheels and the IMU were shouting at each other.

### Testing

325 tests total, all passing, still entirely HAL-free. The validation scenarios are themselves tested
for determinism and re-run across three different noise seeds, because a single lucky seed proves
nothing.

## [1.6.0] — 2026-08-05 — Physics Core, completed

Completes the Physics Core RFC ([#33](https://github.com/TomAs-1226/FrcCatalyst/issues/33)): the
articulated mass model, closed-form ballistics, online parameter identification, fault isolation,
predictive capability evaluation, whole-robot power planning, counterfactual replay, and the opt-in
bounded-intervention layer.

**Still additive, still not intrusive, still not mandatory.** Robot code written against 1.5.0 works
identically on 1.6.0. Physics Core continues to write no pose and schedule no command, and the one new
piece that *could* change how the robot drives — `PhysicsConstraints` — has no installer and no
periodic hook: it computes limits and hands them to you. A team that never calls it gets exactly the
robot they had before.

### Added — a live centre of mass

- **`MechanismModel` / `ArticulatedRobotModel`** (`physics.model`). The robot as a transform tree of
  masses, so the centre of mass moves when the mechanisms do. Raising a 10 kg carriage 1.2 m on a
  60 kg robot moves the CoM 20 cm; a static `centerOfMassHeightMeters` cannot see that. Links compose
  through `childOf`, which also yields the **field-relative end-effector pose** placement games want
  (`fieldPoseOf`). Linear, rotational, custom, and fixed links; `build()` rejects duplicate names and
  parent cycles, and a link naming an unknown parent falls back to the chassis rather than silently
  dropping its mass.
- **`StabilityModel`**. Tipping from the **zero-moment point**: `zmp = com − (h/g)·a`, with the margin
  reported in metres, plus per-wheel normal loads and a worst-direction acceleration limit. It agrees
  exactly with `DrivetrainModel`'s closed-form `g·halfWidth/comHeight` when the mass is centred — the
  tests assert that cross-check — and diverges correctly as soon as the robot extends or carries mass
  off-centre.

### Added — ballistics, so shot gates stop guessing

- **`ProjectileModel`**. Closed-form time of flight, height at distance, apex, max range, and the two
  launch angles that reach a target, with an optional exact linear-drag model. Gives
  `LaunchState.missRadiusMeters(...)` a real flight time instead of a constant that is wrong at every
  distance but one. Quadratic drag and spin are deliberately absent — neither has a closed form, and
  fitting them needs measurements, which is what the aiming solvers' interpolating tables already are.
  Below a negligible-drag threshold the drag path falls back to the exact parabola, because the drag
  solution is a difference of two terms that both blow up like `1/k` and loses all precision there.

### Added — learning the constants the robot actually has

- **`RecursiveLeastSquares`**. Constant-time, constant-memory linear fitting with a forgetting factor.
  Convergence is judged on **mean per-parameter variance** rather than the raw covariance trace, so
  the same threshold means the same thing regardless of how many coefficients are being fitted.
- **`FeedforwardIdentifier`**. Recovers `kS`/`kV`/`kA` (and an elevator or arm gravity term) from
  normal operation. **`recommendation()` stays empty until the fit has genuinely converged** — a
  mechanism run at one speed forever cannot separate `kS` from `kV`, and no quantity of samples fixes
  that.
- **`BatteryResistanceIdentifier`**. Measures this battery's internal resistance from voltage sag —
  the number every brownout prediction rests on and nobody measures. Refuses to report under a steady
  load, where resistance is unidentifiable.
- Neither has any way to write a gain. They report; you review and apply.

### Added — diagnostics that name a cause

- **`ModelResidualMonitor`**. Separates noise from bias statistically instead of by threshold: a
  residual that averages to zero is a noisy sensor, one that sits to one side is a wrong model. Calls
  bias only when the offset beats both a tolerance and its own standard error, so a 12 cm offset
  buried in 40 cm of scatter is still caught.
- **`FaultIsolator`**. Ranks candidate causes by the residual pattern they predict, including
  `expectsQuiet` — the residual a cause should *not* disturb, which is what separates wheel slip from
  a wheel-radius calibration error. Scores are documented as **diagnostic scores, not probabilities**,
  and deliberately do not inflate with severity.
- **`JamDetector`**. Tells a jam from a successful intake the only honest way — by asking whether the
  piece is there. With no piece sensor it reports `STALLED` rather than guessing.

### Added — deciding before committing

- **`CapabilityEvaluator`**. "Is this action worth attempting, and what will it cost", answered before
  it is scheduled. Duration from an exact trapezoidal profile, position error from the estimate's own
  uncertainty compounded over that duration, tip margin from the live CoM, voltage from the power
  predictor. Anything not configured is absent rather than invented, and a robot already too fast to
  stop in the distance available is reported infeasible with the reason.
- **`PowerPredictor`**. Complements `BrownoutMonitor` rather than duplicating it: the monitor watches
  the present and backs off, this is asked about the future and sequences demands into waves that fit.
  Open-circuit voltage is inferred from the present reading, so it follows the battery down a match.

### Added — replay, injection, and the opt-in limits

- **`PhysicsConstraints`** (`physics.constraints`). Phase 3, built so it cannot engage by accident.
  Four independent limits — traction/tipping from the live CoM, confidence, slip, electrical headroom
  — with `explain()` naming whichever binds, so every recommended slowdown is attributable to a
  sentence. Conditions are exposed as plain predicates as well as WPILib `Trigger`s, which keeps the
  logic HAL-free and testable.
- **`PhysicsReplay`** (`physics.replay`). Counterfactual analysis over recorded samples: run the same
  twelve seconds against two configurations and compare. Exact and deterministic. A transform can
  remove a sensor to ask what it was worth.
- **`DisturbanceInjector`** (`physics.sim`). Injects slip and impacts on purpose, so detectors can be
  tested a hundred times in a unit test instead of once on a slick patch of carpet.

### Added — the rest of the observation contract

- **`RangeObservation`**, **`BearingObservation`**, **`ContactObservation`**, each with a residual
  helper. A bearing that is too oblique for a trustworthy 3D solve is often still a perfectly good
  angle; contact with a known wall is the most accurate absolute measurement on the field and almost
  nobody uses it.

### Changed

- **`VelocityObservation` is now genuinely fused** rather than logged. It is the one measurement that
  can settle a wheels-versus-IMU disagreement, because it is the only one that sees the robot's motion
  without going through either. Fusion is inverse-variance weighting, and the tightened variance grows
  back at a configured process noise so the benefit fades rather than being claimed forever.
  `PhysicsCore.observe(...)` now returns `false` for a velocity observation arriving before the first
  update, when there is no estimate to fuse with.
- Range, bearing, and contact observations reset the staleness clock — an independent absolute
  measurement agreeing with the estimate is exactly what staleness tracks — but are **not** fused into
  the pose, which stays out of scope.
- `MechanismModel.fixed(...)` puts the position in the link transform rather than the centre-of-mass
  offset, so `poseOf(name)` reports where the link actually is. It previously gave the right centre of
  mass and a link that appeared to sit at the robot origin.

### Documented

- The [Physics Core guide](docs/advanced/physics.md) roughly triples in length: the mass tree and its
  rotation-sign trap, the zero-moment-point derivation, ballistics scope, when to believe a parameter
  fit, fault-isolation patterns, the power planning distinction, and a seven-step adoption order.
- A **Known limits** section states plainly what it cannot do — most importantly that **uniform slip
  is invisible to per-module scoring** (all four wheels reading fast leaves no residual), so a robot
  with no accelerometer cannot detect it at all. `SlipEstimator`'s javadoc says the same.

### Testing

120 new tests (**214 physics, 299 total, all passing**), still entirely HAL-free. The parameter fits
are verified by generating data from known coefficients and checking they come back; the ballistics by
round-trip — solve for a launch angle, fly the shot, confirm it lands on the target; the stability
model by cross-checking against an independent closed-form derivation.

## [1.5.0] — 2026-08-05 — Catalyst Physics Core (Phase 1, shadow mode)

Introduces **Catalyst Physics Core**, an optional, game-independent physical-intelligence layer.
Additive and strictly advisory: it writes no pose, schedules no command, blocks no transition, and
changes no setpoint. Robot code written against 1.4.0 works identically on 1.5.0, and a team that
never configures a robot model loses nothing. Implements Phases 0 and 1 of the RFC in
[#33](https://github.com/TomAs-1226/FrcCatalyst/issues/33).

### Added

- **`frc.lib.catalyst.physics`** — the new package. `PhysicsCore` is the one object a robot project
  touches; call `update()` once per loop and ask it five questions: `state()`, `predict(h)`,
  `predictLaunchState(delay)`, `analyze()`, `health()`. Everything publishes under
  `Catalyst/Physics/...`.
  - **Fused state estimation** (`PhysicalStateEstimator`). Wheel odometry is exact at steady state
    and wrong the instant a tyre slips; integrated IMU acceleration is traction-blind but drifts. A
    weighted complementary observer blends them, with the wheels' weight falling from 0.98 to 0.15 as
    slip rises — never to zero, because an estimate running purely on integrated acceleration walks
    away within seconds. Reported acceleration is the derivative of the fused velocity, so the output
    is self-consistent at either extreme.
  - **Honest confidence** (`LocalizationQuality`). Time since the last absolute fix, wheel slip, and
    wheels-versus-IMU disagreement each subtract from confidence, capped so no single factor can zero
    it alone. Carries per-axis standard deviations, a `HIGH`/`MODERATE`/`LOW`/`LOST` band, and short
    stable text naming the dominant limit ("vision stale 4.1 s"). Every weight is documented and
    tunable.
  - **Per-module slip scoring** (`SlipEstimator`). Runs the believed chassis velocity back through
    inverse kinematics and compares each wheel against its prediction, counting only the component
    along the module's predicted direction so a module still rotating toward its setpoint is not
    mistaken for one that is slipping. `slipFactor()` (mean) drives the fusion weight;
    `peakSlip()` (max) is what to alert on. Suppressed below 0.25 m/s.
  - **Disturbance residuals and collision detection** (`DisturbanceEstimator`, `CollisionDetector`).
    The acceleration the wheels imply versus the acceleration the IMU measured. Wheels accelerate and
    the robot does not → the tyres are spinning; the robot accelerates and the wheels did not command
    it → something hit it. An event needs 70% of the traction limit for two consecutive loops, with a
    0.5 s refractory period so one collision is reported once, and reports the peak of the impact
    rather than whichever loop crossed first.
  - **Shot-release prediction** (`StatePredictor`, `LaunchStatePredictor`, `LaunchState`). A shot
    leaves ~120 ms after the trigger; at 3 m/s that is 36 cm of error before the piece is out.
    `LaunchState` exposes `pose()` and `fieldVelocity()`, so it drops into `AimingSolver` and
    `AimingSolverVector` with **no new overload and no API change**. `missRadiusMeters(flightTime)`
    compounds position and velocity uncertainty into a shot gate. The predictor integrates a
    decaying-acceleration model in closed form (a robot cannot accelerate forever), and
    `constantAcceleration()` recovers the textbook form for short horizons.
  - **Physical model** (`RobotModel`, `DrivetrainModel`). Four measurements — mass, footprint, wheel
    radius, centre-of-mass height — yield the traction limit (`mu*g`), the tipping limit
    (`g*halfWidth/comHeight`), stopping distances, and their inverse
    (`maxSpeedForStoppingDistance`). Every default is stated on the builder method that sets it.
  - **Timestamp handling** (`SignalBuffer`, `SignalSnapshot`, `TimestampSynchronizer`). Allocation-free
    ring buffers with interpolated lookup, and per-signal latency so measurements are stamped at
    capture time. Residuals computed across signals read at different instants include that skew;
    this removes it. Refuses to extrapolate outside what it holds.
  - **Observations** (`PoseObservation`, `VelocityObservation`). Timestamped, uncertainty-carrying
    evidence from outside the drivetrain. A pose observation landing more than a metre from the
    current estimate is rejected and counted — one bad frame should not convince the robot it
    teleported.
  - **Compute profiles** (`PhysicsProfile`). `MINIMAL` / `BALANCED` / `ADVANCED` / `SYSTEMCORE`, so
    behaviour is gated on a stated budget rather than a controller name. `ADVANCED` and `SYSTEMCORE`
    behave as `BALANCED` today and deliberately do not silently enable anything unvalidated.
- **`RobotStateSource` / `UncertainRobotStateSource`** — the contract for "where is the robot and how
  fast". Both `SwerveSubsystem` and `PhysicsCore` implement it, so consumers depend on neither and
  keep working whether or not a team adopts Physics Core. `UncertainRobotStateSource` adds
  `quality()` and derives a diagonal `poseCovariance()` from it by default.
- **`SwerveSubsystem.pose()` / `fieldVelocity()` / `timestampSeconds()`** — the three contract methods,
  delegating to the existing `getPose()` and `getFieldRelativeSpeeds()`. Purely additive.
- **[Physics Core guide](docs/advanced/physics.md)** — what it is for, how the fusion and the
  confidence model work, how to wire it into state-machine guards and `BehaviorEngine` preconditions,
  what deliberately did not ship, and a six-step procedure for validating it on a real robot before
  trusting it.

### Notes on scope

Phase 1 is **shadow mode**. Deliberately not in this release, and staged behind validation on a real
robot: pose fusion (your drivetrain estimator stays the single writer of `Pose2d`), dynamic
constraints, and online parameter identification. Power modelling is intentionally absent —
`BrownoutMonitor` already predicts sag from `Sum(I) * R`, and a second path would conflict with it.
Physics Core is not a rigid-body engine; there is no collision solver or contact model, and
simulation with game pieces stays with the maple-sim seam.

### Testing

94 new unit tests (179 total, all passing), every one HAL-free — no NetworkTables, no Driver Station,
no robot. Clocks are injectable and `PhysicsCore.update(PhysicsSample)` takes every measurement as an
argument, so the whole pipeline is drivable from a test or a log.

### Docs

- **[Roadmap](docs/ROADMAP.md) rewritten** ([#31](https://github.com/TomAs-1226/FrcCatalyst/issues/31),
  reported by [avrahamavraham](https://github.com/avrahamavraham)). The 2026 plan was complete — every
  Tier 1 and Tier 2 item shipped or declined — so the page had gone stale. It now closes out the old
  plan as a record, states the Physics Core phase plan with its kill criteria, and names what is
  actually next: validating Phase 1 on a robot, the QuestNav pose source, and finishing the Phase 2
  advisory integrations.

### Build

- `org.ejml:ejml-simple` added as a **test-only** runtime dependency. `SwerveDriveKinematics` builds a
  `SimpleMatrix`, which the test runtime did not otherwise resolve. No change to the published
  library's dependencies.

## [1.4.0] — 2026-07-30 — Catalyst Desktop (optional companion app)

Introduces the **optional** Catalyst desktop app. **No library API changes** — the version bump
aligns the library with the first app release; robot code written against 1.3.3 works identically on
1.4.0, and teams that never touch the app lose nothing.

### Added

- **Catalyst Desktop** — an optional, cross-platform companion app (Tauri; Windows now, macOS via CI).
  Every Catalyst browser tool in one native window; a one-click *install into your robot project* that
  drops the vendordep in from a bundled copy (works offline); offline-graceful auto-update for both the
  app and the library; and an **AI-agent connector** — a dependency-free MCP server that exposes the
  tools and a distilled knowledge graph to agents (Claude, Cursor, …). The app is entirely optional and
  ships separately from the library JAR.

## [1.3.3] — 2026-07-28 — LoopMonitor

A small, additive measurement tool for the loop-overrun problem team 3211 reported.

### Added

- **`LoopMonitor`** (`frc.lib.catalyst.util`). Call `record()` once per `robotPeriodic()` and it
  measures the real loop time, tracks the last / rolling-average / peak in milliseconds, publishes
  them under `Catalyst/Loop/<name>/...`, and raises a single `AlertManager` warning when the rolling
  average sits over the budget (20 ms by default). It alerts on the average rather than one-off
  spikes, and warns/clears only on the transition so the alert list never churns. The clock is
  injectable, so the statistics are unit-tested with no HAL, no NetworkTables, and no robot
  (`LoopMonitorTest`, 7 tests). Pairs with the "Keeping the loop under 20 ms" logging guide added in
  1.3.2: measure first, then reach for the levers.

## [1.3.2] — 2026-07-25 — Field-centric red flip & loop-cost guidance

Two fixes prompted by team 3211's competition report. Additive and backward compatible.

### Fixed

- **Field-centric drive now sets the operator perspective explicitly on the request** (reported by
  team 3211). `SwerveSubsystem.periodic()` already calls `setOperatorPerspectiveForward(...)` from
  the alliance each loop (red → `Rotation2d.k180deg`), and CTRE's `FieldCentric` request defaults
  its `ForwardPerspective` to `OperatorPerspective` — so the red-alliance flip was intended to work
  already. To make it robust and self-documenting rather than reliant on the CTRE default, the reused
  request now sets `.withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective)` explicitly.
  A team whose forward direction did not flip on red should confirm they are on 1.3.2 and that their
  `SwerveSubsystem` is running (its `periodic()` is what publishes the perspective each loop).

### Docs

- **"Keeping the loop under 20 ms"** — a new section on the [logging & telemetry page](docs/advanced/logging.md)
  laying out the loop-cost levers in impact order (disable tunables at competition, profile vision,
  halve telemetry with `enableLoggingInputs(false)`, prefer a CANivore bus). Prompted by team 3211's
  loop-overrun report; the library's own per-loop cost was audited and found already optimized
  (Phoenix signal-frequency tuning, throttled health checks, change-detected tunables).

## [1.3.1] — 2026-07-24 — Audit fixes

A full adversarial audit of the library. Ten issues were raised and verified; nine are fixed here
(the tenth is reported for review, see below). Additive and backward compatible.

### Fixed

- **A throwing `zeroed()` could crash the robot loop from a rejected request** (high). Inside
  `StateMachineCore`, `describeRejection()` re-checked `Binding.zeroed()` unguarded while every other
  call on the decision path used the fail-closed `safeZeroed(...)`. A binding whose `zeroed()` threw
  (a CANcoder off the CAN bus) would throw a second time out of `request()` — documented never to
  throw — and out of `CommandScheduler.run()`. Now guarded.
- **`Action.run(Command)` could crash the robot loop on reuse** (high). The overload stores one
  command instance, and `Action.toCommand()` composes it via `until(...)`; a second `toCommand()`
  (an `Autopilot` cycle, a `Strategist` re-selection) threw "command already composed" out of the
  scheduler. `toCommand()` now fails closed to a no-op instead of throwing, and the overload is
  documented as single-use — use `run(Supplier<Command>)` for anything run more than once.
- **Disabling mid-transition then re-enabling silently dropped the transition** (medium). The state
  machine went to `HOLDING` on re-enable even with a transition still in flight, so it stopped
  advancing and the mechanisms fell back to the origin state's goals. It now resumes the transition.
- **`FlywheelBinding.atGoal` ignored the second wheel** (medium). Two dual-speed goals that shared a
  primary speed but differed in spin (backspin/topspin) were indistinguishable to `isAt`. The
  secondary setpoint is now corroborated too.
- **`FlywheelMechanism.spinUpAndWait` stopped the wheel the instant it reached speed** (medium). It
  was built on `spinUp`, whose `finallyDo` stops the motors; the `.until(atSpeed)` therefore cut the
  wheel just before a shot. It now reaches speed and ends with the velocity latched.
- **`AimingSolverVector` could emit `Infinity`/`NaN` RPS** (low). A 90-degree hood limit made the
  clamp re-derivation divide by `sin(0)`; a zero efficiency or wheel diameter divided by zero. The
  divisions are guarded and `efficiency`/`wheelDiameter` are validated at build.
- **`GhostReplay` CSV round-trip broke under comma-decimal locales** (low). `save()` now formats with
  `Locale.ROOT` to match `load()`'s `Double.parseDouble`.
- **`AlertManager`'s own javadoc example grew alerts without bound** (low). It showed a message with a
  live value; alerts de-duplicate by exact text, so that pattern never clears and grows the NT array.
  The example and contract now make clear that alert text must be invariant.
- **Corrected the `Actuator.pursueCommand` / `Superstructure` docs** (low) that claimed a build-time
  requirements-subset probe which is not performed — it is a contract the binding must honour.

### Reported, not changed

- The `advancedDrive` skew correction rotates the command by `+omega*dt/2` while its own javadoc and
  the standard pose-exponential correction say `-omega*dt/2`. The sign looks inverted, but it is a
  subtle, convention-dependent, second-order effect; it is flagged for a combined translate-plus-rotate
  simulation check rather than flipped blind.

## [1.3.0] — 2026-07-24 — Understandable state machine, servos, and live debugging

Focused on making the state machine easy to read and debug (issue
[#29](https://github.com/TomAs-1226/FrcCatalyst/issues/29)) and adding a few lean, self-contained
components. Additive and backward compatible.

### Added — understandability & debugging (issue #29)

- **`docs/advanced/statemachine-internals.md`** — a "how it works under the hood" page: why the
  package is 44 files across four layers (only `StateMachineCore` holds real logic), one 20 ms
  scheduler tick walked end to end with diagrams, the proven-arrival invariant, and a
  **symptom → log-key debug map** ("a button does nothing" → read `Blocker`/`Rejected/Last`, etc.).
- **`Superstructure.explain()` / `StateMachineCore.explain()`** — a one-call, plain-language dump of
  what you built (states, legal edges, guards, bindings) and why it is stuck right now. Print it from
  a button, a test, or a breakpoint. The direct answer to "it's impossible to debug".
- **Browser state-graph tool** (`docs/tools/statemachine/`, the 11th tool) — paste the machine's
  `Graph/Dot` or `Graph/States`+`Graph/Edges` from the log and see the graph drawn: states, legal
  edges, guards, and — flagged — dead-end and unreachable states, so "what's missing" is obvious.
  Single-file, offline, no dependencies.
- **`package-info.java` for all four state-machine subpackages** — each package now shows a short map
  of its types in Javadoc and IDE package views.

### Added — components

- **`ServoMechanism`** — a lean PWM-servo mechanism (hoods, ratchet releases, funnel flappers). Open-
  loop with the usual Catalyst ergonomics: builder with validation, named positions
  (`goTo("FAR")`), angle clamping, telemetry, and a `describe()` view. Plus a first-class state-
  machine binding (`ServoGoal` + `Mechanisms.servo(...)`), so a servo is a full superstructure member.
- **`SimDashboard.statusPanel(title, lines)`** — a live text card in the browser sim cockpit,
  decoupled from mechanisms. Feed it anything: `dash.statusPanel("Superstructure", () ->
  List.of(sm.explain().split("\n")))` shows the running state machine live in sim.

### Docs

- The `SimDashboard` example now drives a servo with a tiny state machine and shows its `explain()`
  output live, exercising all of the above under `./gradlew simulateJava`.

## [1.2.1] — 2026-07-23 — Logging plumbing, shooter + sim seams, second SOTF solver

A maintenance release folding in the open issue backlog and the ready pull requests.
Backward compatible: additive, plus one internal telemetry-routing change that preserves
every existing NetworkTables key and type.

### Added

- **Torque-current FOC velocity control** ([#20](https://github.com/TomAs-1226/FrcCatalyst/pull/20),
  closes the last [#17](https://github.com/TomAs-1226/FrcCatalyst/issues/17) gap).
  `CatalystMotor.setVelocityTorqueCurrent(rps[, ffAmps])` +
  `Builder.torqueCurrentLimits(...)`; `FlywheelMechanism` gains a torque-current mode and a
  per-loop amps-feedforward `track(velocity, feedforwardAmps)` overload for shooters that
  compensate for the piece being fed in. Slot 0 gains are **amps** in this mode (documented);
  `track(vel, ffAmps)` throws at wiring time if torque-current wasn't enabled. Requires Phoenix
  Pro. Defaults preserve voltage-mode behaviour.
- **Swerve internal-sim opt-out** ([#19](https://github.com/TomAs-1226/FrcCatalyst/pull/19),
  fixes [#18](https://github.com/TomAs-1226/FrcCatalyst/issues/18)). The 200 Hz `updateSimState()`
  thread now stands down the first time `setSimPose()` is called, so an external physics engine
  (maple-sim) is no longer silently overwritten. Explicit `disableInternalSim()` /
  `isInternalSimRunning()` controls. Adds the first swerve tests.
- **`SwerveSubsystem.getModuleTargets()` / `getModuleStates()`** — the clean "speeds-out" seam for
  bridging maple-sim at the **mechanism level** (hand it the commanded module states) instead of
  reproducing device sim state by hand. `docs/advanced/simulation.md` now recommends this path with
  a worked example.
- **`AimingSolverVector`** ([#27](https://github.com/TomAs-1226/FrcCatalyst/pull/27)) — a second,
  hardware-independent shoot-on-the-fly solver alongside the time-of-flight `AimingSolver`. It solves
  the shot as a 3D velocity vector and returns hood pitch, yaw *and* flywheel RPS. Pure math; unit
  tested. (The existing `AimingSolver` is unchanged — the contributed rename to `AimingSolverTOF` was
  intentionally not taken, as it would break existing code.)

### Changed

- **All remaining raw NetworkTables telemetry now routes through `CatalystLog`**
  ([#24](https://github.com/TomAs-1226/FrcCatalyst/issues/24)): `CatalystMotor`, `CANRegistry`,
  `GhostReplay`, `HealthHistory`, `RobotSafety`, `SimGamePieces`, `VisionSubsystem`, and
  `SwerveSubsystem`. Every published key path and NT type is unchanged — dashboards and
  AdvantageScope layouts keep working — but a team can now swap the sink once (WPILOG, AdvantageKit,
  a 2027 backend) and every telemetry stream follows. NT *inputs* (Limelight reads, `TunableNumber`,
  camera orientation) are untouched.

### Fixed

- **The v1.2.0 GitHub Release was missing** ([#28](https://github.com/TomAs-1226/FrcCatalyst/issues/28),
  [#25](https://github.com/TomAs-1226/FrcCatalyst/issues/25)) — the tag and docs referenced v1.2.0 but
  no Release object existed, so the Releases page lagged at v1.1.0. The v1.2.0 release is now
  published, and v1.2.0/v1.2.1 build cleanly on JitPack (v1.1.0 remains uninstallable there after a
  transient DNS failure at build time cached a 404 — use v1.2.1).

### Credits

Thanks to [@avrahamavraham](https://github.com/avrahamavraham) for issue #24 and the ideas behind
PRs #21 (swerve logging) and #27 (vector SOTF solver).

## [1.2.0] — 2026-07-21 — A real state machine, for the whole robot

Resolves [#22](https://github.com/TomAs-1226/FrcCatalyst/issues/22). The old
`SuperstructureCoordinator` only understood `LinearMechanism` and `RotationalMechanism`
positions, so you could not put a whole robot in it — and it kept no log worth reading
when something went wrong. The new `frc.lib.catalyst.statemachine` package takes every
mechanism type, is an actual guarded state machine, and logs enough to debug a stuck
superstructure from the driver station with no laptop attached.

Backward compatible: purely additive, plus one deprecation that removes nothing.

### Added — `frc.lib.catalyst.statemachine`

- **`Superstructure<S>`** — the entry point. Enum-typed states, a builder in the Catalyst
  house style, and `Command`/`Trigger` factories: `goTo`, `goToAndHold`, `requestOnly`,
  `waitUntilSettled`, `onlyIfSettled`, `seed`, `abort`, `clearFault`; `in`, `settledIn`,
  `arrivedAt`, `transitioning`, `faulted`, `rejected`, `overridden`.
- **Every mechanism type, plus yours.** `Mechanisms` binds all nine Catalyst mechanisms
  — linear, rotational, differential wrist, flywheel, turret, claw, roller, winch,
  pneumatic — each with a typed goal record so the compiler catches sending an elevator
  to 90 degrees. Any other subsystem plugs in through four escape hatches: `instant` for
  fire-and-forget output, `custom` for plain method calls with an arrival test, `commands`
  for a subsystem that exposes `Command` factories, and `build` for full control. The nine
  built-in bindings are ordinary implementations of the same public interface — nothing is
  reserved for library mechanisms.
- **A legal-transition graph.** `allow`, `allowBoth`, `hub`, `edge`, `via`. An edge you did
  not declare is a hard `NO_EDGE` refusal, so the graph is a real safety constraint rather
  than a hint. `Routing.SHORTEST_PATH` opts into automatic multi-hop routing, off by default.
- **Guards, entry guards and interlocks**, each carrying a reason string that appears in the
  log when it blocks something — so a button that "does nothing" says why.
- **Staged actuation per edge.** `.stage(elevator).stage(arm, wrist)` raises the elevator
  before the arm swings out, declaratively, instead of in a hand-built command group whose
  sequencing nothing can inspect.
- **Arrival is proven, not assumed.** `current()` is only ever a state whose every gating
  mechanism was measured at its goal. Deadlines are per-edge, per-state or global, and always
  finite. `FaultPolicy` decides what a blown deadline does — the default holds position and
  reports rather than cutting anything.
- **The log.** A full schema under `/Catalyst/<prefix>/`, routed through `CatalystLog` so it
  reaches every sink: state and phase timelines, `StateConfirmed`, a `Blocker` string naming
  which mechanism is holding things up, a 5 Hz-throttled `BlockerDetail` with the actual
  numbers, `WaitingOn`, `LegalTargets`, per-binding goal/measured/error/tolerance/owned, a
  50-entry `Transition/History` with outcomes and per-mechanism arrival times, counters, and a
  heartbeat. Plus one-shot Driver Station warnings and a `Sendable` pit widget, both of which
  work with no dashboard configured at all.
- **Build-time validation.** `validate()` returns every problem at once — undeclared states,
  unreachable states, out-of-range setpoints, unknown named-position presets, a roller that
  can never detect a piece — with no hardware involved. A pit deploy cycle costs the better
  part of a minute; six typos in one message beats six crashes.
- **Unit-testable without a roboRIO.** The engine imports nothing from WPILib, so a test fakes
  a mechanism in ten lines. 46 new tests ship with it, covering the graph and validation, the
  truth invariants, transitions and staging, log cadence, and robustness (throwing guards, recovery
  after a timeout). Suite is now 62 tests.

### Added — elsewhere

- `LinearMechanism.getNamedPositions()` / `getPositionTolerance()` and
  `RotationalMechanism.getNamedPositions()` / `getTolerance()`, so a named-position preset can
  be resolved and range-checked at build time instead of throwing from inside a command factory
  during a match.
- `GoalDirector.Builder.superstructure(SuperstructureLike)` — point an existing goal layer at
  either the new state machine or the old coordinator. `coordinator(...)` is unchanged.

### Changed

- `CatalystLog`'s sink is now created lazily. Previously the eager field initialiser meant that
  merely touching the class constructed a `NetworkTablesSink`, which throws with no HAL present
  and made even `setSink(fake)` unusable from a unit test.

### Deprecated

- **`SuperstructureCoordinator`** — superseded by `statemachine.robot.Superstructure`. Not
  scheduled for removal, and its behaviour is deliberately **frozen**: four known defects are
  documented in its javadoc rather than fixed, because changing them would silently alter what a
  robot already built on it physically does, mid-season. Existing code keeps working unchanged.
  It now also implements `SuperstructureLike`, which is a source- and binary-compatible addition.

## [1.1.0] — 2026-07-16 — Audit fixes from a full robot port

Resolves the 15-finding v1.0.0 audit ([#17](https://github.com/TomAs-1226/FrcCatalyst/issues/17))
from porting a full robot codebase (Team 5805's clone of team581's 2026 comp-bot)
onto Catalyst. Backward compatible: bug fixes plus additive API.

### Fixed
- **Swerve now simulates.** `SwerveSubsystem` starts a 200 Hz sim thread
  (`updateSimState`) in the constructor, so the drivetrain actually moves in the
  simulator instead of freezing with stale signals.
- **`CatalystGyro` no longer wipes the Pigeon 2 config.** The default constructors
  stopped applying a blank `Pigeon2Configuration`, which was silently erasing the
  Tuner X mount pose. A new `CatalystGyro(canId, canBus, Pigeon2Configuration)`
  constructor opts in to Catalyst-owned config.
- **`LinearMechanism.zero()` now sets `hasBeenZeroed`**, so the zeroed interlock
  and the public getter stop lying after an explicit zero.
- **`pathfindToPose()` is lazy.** It defers so the target pose is read when the
  command is scheduled, not once at construction, so both legs track a moving target.
- **`xBrake()` and `idle()` hold their requirement** (`run` instead of `runOnce`);
  `idle()` again honors the `Subsystem.idle()` run-forever contract.
- **PathPlanner path following is closed-loop and keeps its feedforwards.** The
  drive callback now uses `ApplyRobotSpeeds` (velocity control) with the wheel
  force feedforwards instead of dropping them onto an open-loop request.
- **`configurePathPlanner()` fails loudly** (stack trace + a persistent
  `AlertManager` error) instead of a quiet `reportError`.

### Added
- **Runtime current limits on `CatalystMotor`**: `setSupplyCurrentLimit`,
  `setStatorCurrentLimit`, `setCurrentLimits` (re-send the whole group so thermal
  protection is never dropped) — enables state-based power budgeting.
- **Current-spike homing**: `LinearMechanism.homeOnCurrent(...)` and
  `RotationalMechanism.homeOnCurrent(...)` drive into a hard stop until the stator
  current spikes, then seed the encoder and mark zeroed. For robots with no limit switch.
- **`RotationalMechanism.hasBeenZeroed()`** getter (parity with `LinearMechanism`).
- **`SwerveSubsystem.setMaxAngularRate(double)`** for asymmetric module layouts.

### Docs / packaging
- The vendordep now lists the **PhotonVision, PathPlanner, and Phoenix maven
  repositories**, so its transitive dependencies resolve without extra repo setup.
- `goTo(...)` javadoc now points to `goToAndWait(...)` for waiting transitions;
  documented that drive feature flags apply only to `advancedDrive()` and that one
  heading PID backs every heading drive mode.
- Corrected the advertised install coordinate (JitPack `com.github.TomAs-1226:FrcCatalyst`,
  not `com.frccatalyst`) and the test-coverage wording (16 tests cover the aiming
  solver, alliance flip, and turret math; mechanisms and swerve are verified in the
  simulator, not yet unit-tested).

## [1.0.0] — 2026-07-15 — Out of beta 🎉

**FrcCatalyst 1.0.0.** After a long beta (v0.3 through v0.10) and four release
candidates, the library is stable and ready for the 2026 season.

This is the same code as `1.0.0-rc4`, promoted after the release-candidate series
held up. Nothing changes in the API; this release marks the milestone:

- **Stable, versioned public API.** Semantic versioning starts here. Breaking
  changes are reserved for 2.0.0.
- **Proven.** Mechanisms, swerve, Shoot-On-The-Fly aiming, the behavior
  framework, logging, and the generic `SimDashboard` are covered by a real unit
  test suite (`./gradlew test`) and verified in the simulator and on a robot.
- **Documented.** Full docs at
  [tomas-1226.github.io/FrcCatalyst](https://tomas-1226.github.io/FrcCatalyst/),
  plus browser tools and per-mechanism guides.

Thank you to everyone who filed issues and PRs through the beta, especially
**@avrahamavraham** and the teams on Chief Delphi. Go build something awesome.

Everything shipped in the `1.0.0-rc1` through `1.0.0-rc4` candidates below is part
of 1.0.0.

## [1.0.0-rc4] — 2026-07-15 — Community PRs + telemetry, swerve, sim, vision

Seven community PRs merged, plus four additive feature areas. Backward compatible.

### Merged community contributions (thanks @avrahamavraham)
- Red-alliance operator-perspective fix so field-centric drive is correct on red.
- `maxAngularRate` now derives from the real module radius instead of a magic constant.
- Swerve `idle()` command and a ChassisSpeeds NT publisher.
- Struct logging on the `LogSink` chain (hardened on merge to a non-breaking default).
- `CatalystLog.enableLoggingInputs(boolean)` to cut NT traffic under loop overrun.
- Custom `WpilogSink(LogSink alsoTo)` destinations.
- A cross-platform UTF-8 Javadoc build fix.

### Added — struct + struct-array logging, end to end
- `CatalystLog.log(key, Struct, value)` and `log(key, Struct, value[])` publish any
  WPILib struct-serializable type (poses, `SwerveModuleState`, ...) as real objects
  in AdvantageScope, through both the NetworkTables (`StructArrayPublisher`) and
  WPILOG (`StructArrayLogEntry`) sinks, forwarded through `CompoundSink`.

### Added — swerve module-state telemetry
- Measured and target `SwerveModuleState[]` publish to `/Catalyst/Swerve/ModuleStates`
  and `/ModuleTargets` for the AdvantageScope swerve view. Also fixes the broken
  `WheelRadiusCalibration` javadoc link.

### Added — SimDashboard v2
- Per-mechanism **sparkline** history with a setpoint guide, a global **pause/resume**
  toggle, and **CSV export** of the live snapshot. Frontend only.

### Added — simulated vision
- `SimCameraSource`, a `CameraSource` that emits noisy, latency-delayed pose
  estimates from a supplied simulated pose, so the multi-camera fusion pipeline
  runs in the WPILib simulator with no hardware.

### WPILib 2027
- New `wpilib-2027` branch with a grounded migration plan (`MIGRATION_2027.md`):
  the dominant cost is the `edu.wpi.first` -> `org.wpilib` package rename, Catalyst
  uses none of the removed 2027 classes, and it is blocked on 2027 vendor builds.
  Main stays on WPILib 2026.

## [1.0.0-rc3] — 2026-06-28 — Configurable simulation

The simulation is no longer tied to one robot. A new generic dashboard renders
and drives **any** mechanism you register, and the four mechanisms that used to
sit motionless in sim now run real physics. **Backward compatible** — only
additions, with sensible defaults for the new sim-only config fields.

### Added — `SimDashboard`, a configurable mechanism cockpit
- New `frc.lib.catalyst.sim.SimDashboard`: register any `CatalystMechanism` with
  `dash.add(mechanism)` and it auto-discovers the mechanism's shape and renders a
  fitting live widget — a travel bar for a linear actuator, a speed readout for a
  flywheel, a state chip for a claw, an angle gauge for a turret. Works against a
  team's own `CatalystMechanism` subclass too, with no dashboard changes.
- Opt-in driving per mechanism: `.button(...)`, `.command(...)`, `.slider(...)`
  and `.toggle(...)`. Browser input is **never** run on the HTTP thread — it is
  queued and executed inside `update()` on the main/scheduler thread, so it is
  always safe to schedule Commands or mutate robot state from a control.
- **Real-robot safe**: `start()` and `update()` no-op off simulation, so the
  same calls can live in shared robot code unguarded. Default port 5805,
  configurable.

### Added — every mechanism describes itself
- New `CatalystMechanism.describe()` returns a uniform `MechanismView` snapshot
  (value, unit, setpoint, range, velocity, current, plus kind-specific extras).
  A base default is provided, and all nine built-in mechanisms override it, so
  the generic dashboard can render and drive them without knowing their type.

### Added — physics for the mechanisms that used to be inert in sim
- `RollerMechanism`, `ClawMechanism`, `WinchMechanism` and
  `DifferentialWristMechanism` now have real `simulationPeriodic()` models
  (`FlywheelSim` / `DCMotorSim` / `ElevatorSim`), so they actually move, track
  setpoints and draw current in simulation like the other mechanisms already did.
- `RollerMechanism.setSimHasPiece(boolean)` and `ClawMechanism.setSimHasPiece(boolean)`
  let you force the simulated game-piece state to exercise handoff logic without
  a physical sensor (sim only — ignored on a real robot).
- New **sim-only** config fields, additive with defaults: `WinchMechanism`
  `loadMass(kg)` and `DifferentialWristMechanism` `momentOfInertia(kg·m²)`.

### Added — `MechanismShowcase` example
- The example now serves a second cockpit at
  [localhost:5806](http://localhost:5806) that builds one of **every** mechanism
  kind and drives each through `SimDashboard` — a working template for wiring the
  dashboard to your own robot, alongside the existing game cockpit on 5805.

## [1.0.0-rc2] — 2026-06-19

### Added — `AllianceFlipUtil`
- Author field coordinates once in the **blue-origin** frame; call
  `AllianceFlipUtil.apply(...)` at runtime to get the right pose/translation/
  heading for the current alliance — no more duplicate red/blue constants.
  Configurable field size (defaults to REBUILT) and symmetry
  (`ROTATIONAL` / `MIRRORED`). Unit-tested both ways.

### Added — Shoot-On-The-Fly browser tool
- A new interactive [SOTF Visualizer](https://tomas-1226.github.io/FrcCatalyst/tools/aiming/):
  drag the robot, set a velocity, and watch the **virtual goal**, lead, turret
  bearing and feedforward rate update live — running the exact corrected
  virtual-goal math from `AimingSolver`. Copies the `track(...)` wiring.

## [1.0.0-rc1] — 2026-06-19 — Preseason Release Candidate 1

Hardening pass on the Shoot-On-The-Fly stack ahead of the season, with a real
test suite to keep it honest. **Backward compatible** — only additions and fixes.

### Fixed — SOTF solver was never exact (off-by-one in the virtual-goal iterate)
- `AimingSolver.solve(...)` reported a `virtualGoal` that lagged the reported
  `timeOfFlight` by one iteration, so even a perfectly aimed, perfectly sped
  shot landed `v · Δtof` off the target — a **velocity-dependent error that
  could never reach zero**, even in a perfect simulation. The solve now iterates
  to a true **fixed point** (tof, distance and virtual goal mutually consistent),
  so an ideal shot is exact by construction. A new closed-loop unit test sweeps
  4,459 pose/velocity cases and confirms max landing error ≈ **1.3 × 10⁻¹⁴ m**.
- `solve(...)` now **guards non-finite velocity** (a momentary pose-estimator
  glitch falls back to a stationary solve instead of producing `NaN` aim).

### Added — continuous tracking for the rest of the shooter
- **`FlywheelMechanism.track(DoubleSupplier rps)`** and
  **`RotationalMechanism.track(DoubleSupplier deg)`** — re-read the setpoint
  every loop, so flywheel RPM and hood angle follow the live distance during
  SOTF (the turret already had `track`). Closes the radial-motion gap: distance
  is now compensated, not just bearing.
- **`TurretMechanism.track(solution, headingDeg, yawRateDps)`** — a 3-arg
  overload that applies the solver's **exact analytic bearing rate** (minus yaw
  rate) as velocity feedforward, so the turret leads a moving goal even while
  the chassis is rotating.
- **`TurretMechanism.aimErrorDeg(solution, headingDeg)`** and
  **`isOnTarget(solution, headingDeg, tolDeg)`** — the "barrel on target" half
  of a shoot-while-moving readiness gate, plus a live aim error for dashboards.

### Added — turret simulation
- **`TurretMechanism` now self-simulates** (`DCMotorSim`), with optional
  `.motorType(...)` and `.simMOI(...)` config. Turret/SOTF code now moves in the
  WPILib simulator with no hardware — the one headline mechanism that didn't.

### Added — optional goal / intent layer
- **`frc.lib.catalyst.goal`** — `Goal` + `GoalDirector`: a thin, *completely
  optional* "software-defined robot" layer. The driver gives an intent
  (`director.pursue(SCORE_HIGH)`); the director drives the
  `SuperstructureCoordinator` to the right state, runs the goal's setup work,
  reports readiness, and hands control back to the driver via the standard
  command-requirement model. Publishes to `/Catalyst/Goal/*`. Skip the package
  entirely and the rest of the library is unchanged.

### Added — runnable example + browser sim cockpit
- **`example/`** — a runnable REBUILT (2026) example robot wired on the real
  library (swerve-style drive, intake, turret, flywheel, hood, the goal layer),
  plus a dependency-free **browser Sim Cockpit** (`localhost:5805`) that
  visualizes the field, the live code path, the SOTF math, telemetry, and the
  safety stack. A teaching/demo harness, not shipped robot code.

### Added — test suite
- First JUnit tests ship with the library: the SOTF closed-loop proof, solver
  self-consistency, radial/tangential lead, NaN fallback, max-range/degenerate
  cases, and the turret continuous-wrap resolver. Run with `./gradlew test`.

## [0.10.1-beta] — 2026-06-09

### Fixed — swerve helper commands no longer steal the drivetrain
- **`SwerveSubsystem.slowModeWhileHeld(...)` required the drivetrain**, so holding it interrupted the default drive command and the robot stopped moving (teams worked around it with `.proxy()`, which misbehaved in simulation). Slow mode is a *state modifier*, not a drive command — it now requires **no subsystem** and just sets the speed multiplier the drive command reads, so you keep driving while it's held. No `.proxy()` needed, correct in sim. Thanks to **tcrvo (3211)** for the report.
- `resetHeading()` and `resetPoseCommand(...)` were also momentarily reserving the drivetrain (one-tick interrupt of the default command). They're pure odometry ops now requiring no subsystem, and run while disabled.

## [0.10.0-beta] — 2026-06-09

### Added — reactive autonomous architecture (path + reactive blending)
The hard part of modern FRC auto: a PathPlanner path is a time-parameterized plan, but chasing a piece or auto-aligning takes you off it. PathPlanner removed replanning in 2025, so the right approach is three deliberate tools — now first-class in Catalyst.
- **`PathCorrection`** (`subsystems.swerve`) — bend a path toward a live target *without leaving it*, using PathPlanner 2026's feedback-override API with safe lifecycle (override set on command start, **always cleared on end** — never leaks into the next path):
  - `facingPoint(goal, poseSupplier, follow)` / `facing(headingSupplier, follow)` — face a goal while following the path's XY (shoot-on-the-move). Clean: PathPlanner still does its own rotation feedback, toward your target.
  - `nudgingXY(xCorr, yCorr, follow)` — bias X/Y toward a target while pathing (⚠️ replaces PP's XY feedback; documented sharp edge).
- **`SwerveSubsystem.followPath(name)`** — follow a pre-made path exactly (segment between known waypoints).
- **`SwerveSubsystem.pathfindThenFollowPath(name [, constraints])`** — the "rejoin the plan" primitive: pathfind from the *current* pose to the next path's start, then follow. Use this right after a reactive deviation instead of `followPath` (which assumes you start at the path's beginning).
- **Auto Builder** gains command templates mapping one-to-one onto these (Follow path / Pathfind→rejoin / Follow+face goal / Chase piece / Pathfind→pose), plus an inline architecture note.
- Docs: [Autonomous Architecture](https://tomas-1226.github.io/FrcCatalyst/advanced/autonomous.html) — the full plan-as-feedforward / reaction-as-feedback / pathfind-to-reconnect writeup, researched against current PathPlanner.

## [0.9.0-beta] — 2026-06-09

### Changed — BrownoutMonitor is now passive by default
- `BrownoutMonitor` no longer takes any action unless you opt in. `outputScale()` stays at `1.0` and nothing trips until you call `.enableThrottling()` and/or `.tripsRobotSafety(true)`. Prominent warnings added — these behaviours are aggressive (throttling cuts robot power mid-match; a too-high warn threshold can throttle a healthy robot). The passive monitor still estimates and publishes to `/Catalyst/Brownout/` so you can watch the prediction before deciding to act.

### Added — Auto Builder tool
- New [Auto Builder](https://tomas-1226.github.io/FrcCatalyst/tools/auto/) browser tool — generates a behavior-framework auto (resilient `BehaviorEngine` sequence or utility `Strategist`) as copy-paste Java. Add actions, set fallbacks / deadline / bail (sequence) or score expressions (utility), optionally scaffold `Action` stubs. **Path-following stays with PathPlanner / Choreo** — the tool generates the autonomy *wiring*, you reference your paths inside the action commands. localStorage persistence, copy, `.java` download. (PathPlanner is the general pather; this builds the reactive strategy layer on top.)

### Added — maple-sim support (dependency-free)
- `SimGamePieces` — streams simulated game-piece `Pose3d[]` to `/Catalyst/Sim/<name>` for AdvantageScope rendering. Works with any sim engine.
- `SwerveSubsystem.setSimPose(Pose2d)` — feed a physics-sim pose (e.g. maple-sim's) into Catalyst's odometry; no-op on a real robot.
- [Simulation guide](https://tomas-1226.github.io/FrcCatalyst/advanced/simulation.html) — wires maple-sim to the Catalyst autonomy stack. Catalyst provides the seam; you add maple-sim to your own robot project (not bundled — it's an unstable, fast-moving, sim-only package, and Catalyst is a consumed library).

## [0.8.0-beta] — 2026-06-09

### Added — Tier 2 batch (drive, power, logging)
- **Choreo paths** — `SwerveSubsystem.followChoreoPath(name)` follows Choreo's time-optimal `.traj` files through PathPlanner (no extra vendordep). Loads from `src/main/deploy/choreo/`; reports to the DS and no-ops if missing.
- **`SwerveSubsystem.driveToPiece(Supplier<Optional<Translation2d>>)`** — vision-pursuit primitive the `Autopilot` "acquire" action wanted. Drives onto a detected piece, stops on arrival or when it disappears.
- **`WheelRadiusCalibration`** — spins the robot and back-solves the actual wheel radius from gyro arc vs measured module arc, correcting the CAD value (a documented source of auto inaccuracy). Publishes the corrected radius + a copy-paste constant. Adds `SwerveSubsystem.getModuleDistances()`.
- **`BrownoutMonitor`** — predicts sag voltage from `Σ current × R_internal`, exposes a graceful `outputScale()`, and preemptively trips `RobotSafety` before the radio drops.
- **`CatalystMotor.Builder.optimizeCanBus()`** — raises only the status signals Catalyst reads and silences the rest, cutting CAN-bus load on high-device-count robots. Opt-in (default off) so it never starves a signal you depend on.
- **`WpilogSink`** — records all Catalyst logging to a standard `.wpilog` (opens in AdvantageScope / DataLogTool; no extra vendordep). The "record" half of replay-style debugging; full deterministic replay still routes through AdvantageKit via the existing `CatalystInputs` bridge.

### Notes
- Tier 3 evaluated: the Auto Builder and log-scrubber browser tools were **declined** (PathPlanner's GUI and AdvantageScope already do those well — building inferior versions isn't worth it); WPILib Epilog is **documented as opt-in** (it works alongside `WpilogSink` without bundling a conflicting logging path). QuestNav and maple-sim are saved for later with integration notes in the [Roadmap](https://tomas-1226.github.io/FrcCatalyst/ROADMAP.html).

## [0.7.0-beta] — 2026-06-09

### Added — `SystemCheck` pre-match self-test
- New `frc.lib.catalyst.util.SystemCheck` — run every subsystem through a verification routine from one button and get a go/no-go board before queueing. Catches the failures that actually lose matches: a loose connector, an inverted motor after a swap, a dead follower, an encoder stuck at zero.
  - `check(name, BooleanSupplier)` — instant pass/fail (battery, gyro, sensor sanity).
  - `timed(name, action, seconds, pass, cleanup)` — apply an action for a duration, confirm a result, always clean up. The classic use is "drive the motor, confirm the encoder moves and current is sane" — catching dead motors, disconnected encoders, and backwards followers.
  - Publishes per-test `PASS`/`FAIL: reason`, a `Ready` boolean, and a copy-paste `Report` to `/Catalyst/SystemCheck/<name>/`. Check lambdas are exception-guarded.
- Docs: [System Check](https://tomas-1226.github.io/FrcCatalyst/advanced/system-check.html).

### Added — Roadmap + competitive analysis
- New [docs/ROADMAP.md](https://tomas-1226.github.io/FrcCatalyst/ROADMAP.html) — researched analysis of where Catalyst stands vs YAGSL / AdvantageKit / maple-sim / QuestNav / Choreo, and a prioritized feature plan. SystemCheck is the first Tier-1 item shipped; QuestNav pose source and maple-sim physics simulation are next.

## [0.6.1-beta] — 2026-06-09

### Cleanup pass — API additions + doc/tool correctness
A full audit of every code example against the source turned up methods that were documented but never built, and two browser tools generating code that wouldn't compile. All fixed.

**Source additions (real gaps the docs assumed):**
- `SwerveSubsystem.getFieldRelativeSpeeds()` — robot-relative speeds rotated into the field frame. **This is what `AimingSolver` needs for SOTF** — the prior docs told you to pass `getChassisSpeeds()`, which is robot-relative and would mis-aim once the robot wasn't facing +X.
- `SwerveSubsystem.getMaxSpeedMPS()` / `getMaxAngularRate()` — getters the `SwerveSetpointGenerator` examples needed.
- `RobotSafety.trip(String)` + `RobotSafety.tripCommand(String)` — manual trip for conditions outside the health system (brownout / low-battery triggers).

**Tool fixes (were generating non-compiling code):**
- MotorType Browser emitted `.motorCount(n)` — no such builder method. Now emits a `// + n follower(s)` note.
- Catalyst Tuner emitted `.gravity(kG)` — the method is `.gravityGain(kG)`.

**Doc corrections:** fixed `leds.setPattern → setSolidColor`, `leds.greenCommand → solid(Color.kGreen)`, `alignmentIndicator` signature, `rumble.driver(...) → fire(..., Channel.DRIVER)`, the `VisionSubsystem` constructor example (real form is single-arg with `.driveSubsystem(drive)`), `.motorCount → .follower`, and added an explicit **PathPlanner support** section confirming the `AutoBuilder` wiring.

**Verified:** every other documented Catalyst call now resolves against the source.

## [0.6.0-beta] — 2026-06-09

### Added — Behavior framework (`frc.lib.catalyst.behavior`)
Game-agnostic autonomous + assisted-driving orchestration. The framework sequences and reacts; your `Action`s hold the game-specific work, so it carries forward to future games unchanged.
- **`Action`** — atomic capability: a `Supplier<Command>` plus a precondition (`when`), success test (`until`), estimated cost, and subsystem `requires`. Buggy lambdas are caught so one bad precondition can't crash a strategy.
- **`BehaviorEngine`** — reactive sequencer for resilient autos. Checks each action's precondition *when reached* and falls back (`orElse` substitute / `orElseSkip` / `orElseAbort`). `deadline(s)` (measured from schedule time) or `bailWhen(...)` stops the sequence and runs an `onBail(...)` action — "give up chasing, go align and shoot." Publishes `Step / Action / FellBack / Bailed` to NT.
- **`Strategist`** — utility selector. Register behaviors with score functions; the highest scorer that can start runs, switching the instant another wins. Expresses "chase scattered pieces until the goal is met or time runs short, then bail to a guaranteed score" as two crossing score curves. Publishes per-behavior scores + `Active` to NT.
- **`Autopilot`** — teleop cycle co-pilot. Hold a button → acquire → score → repeat, releases to the driver instantly. Built from an acquire action, a score action, and a `hasPiece` supplier.
- **`BehaviorContext`** — lightweight match-time / mode snapshot passed to scorers.

### Changed — multi-camera vision robustness
- `VisionSubsystem.periodic()` now fuses cameras deterministically for 4+ camera setups: each camera is snapshotted once and filtered independently, NaN/Inf poses are rejected up front, and accepted estimates are added to the pose estimator in **timestamp order** (out-of-order adds cause estimator jitter) with **quality → camera-index tiebreaks**. The published vision pose is now the single highest-quality accepted estimate rather than "whichever camera was processed last," so vision-driven behavior decisions are reproducible run-to-run.

## [0.5.1-beta] — 2026-06-09

### Added / Changed — SOTF hardening
- **`ShotCompensation`** (`util/`) — live operator aim bias + defense robustness. Turret / distance / RPM / hood bias offsets (nudge methods for D-pad binding), a `velocityScale` SOTF-aggressiveness knob, plus a **velocity deadband and clamp** so a defender's hit can't spike the measured chassis speed and fling the aim. Values publish to `/Catalyst/Aiming/<name>/...`.
- **`AimingSolver` upgrades**:
  - Accepts an optional `ShotCompensation` (`.compensation(...)`) and applies bias + conditioned velocity on every solve.
  - `.maxRange(m)` — shots beyond your tested effective range are marked infeasible.
  - `Solution` now carries `turretFieldRateDps()` — the analytic field-bearing rate (`(rᵧ·vₓ − rₓ·vᵧ)/|r|²`) for turret velocity feedforward.
  - Shooter / hood lookups now use the distance-biased lookup distance.
- **`TurretMechanism` velocity feedforward** — `track(...)` differentiates the resolved command and applies a `kV` voltage feedforward so the turret leads a moving goal rather than lagging it. Skips the unwrap-jump loop, clamps to ±2 V.

## [0.5.0-beta] — 2026-06-09

### Added — Turret + Shoot-On-The-Fly
- **`TurretMechanism`** (`mechanisms/`) — single-axis turret with continuous-angle resolution. The wrap / soft-limit "unwrap" logic picks the reachable `desired + 360·k` representation closest to the current position and only takes the long way around when the short way is blocked; clamps to a limit when the target is unreachable. Field-relative aim, vision-error lock, Motion Magic moving-goal tracking, health checks, live tuning, optional fused CANcoder for boot-time absolute homing.
  - `resolveTurretAngle(desired, current, min, max)` is exposed `static` and pure for unit testing.
  - Commands: `goToAngle`, `lockForward`, `holdAngle`, `aimAtFieldAngle`, `aimAtTarget`, `track`, `aimWithVision`, `zero`.
- **`AimingSolver`** (`util/`) — hardware-independent Shoot-On-The-Fly math using the virtual-goal method: `virtualGoal = target − v_field · timeOfFlight`, iterated to converge. Returns a `Solution` record (field aim bearing, distance, flight time, shooter RPM, hood angle, virtual goal, feasibility). Builder takes `InterpolatingTable` lookups for shot time / RPM / hood. Static and SOTF modes; no motors or NT, so it's unit-testable.
- **`TurretMechanismInputs`** (`io/`) — IO logging snapshot matching the other mechanisms.
- Docs: [Turret & Shoot-On-The-Fly](https://tomas-1226.github.io/FrcCatalyst/advanced/aiming.html) with the full SOTF derivation and a tuning checklist.

## [0.4.1-beta] — 2026-06-07

### Added — driver experience
- **`GhostReplay`** — record the live robot pose during teleop, replay it later as a ghost pose for a new driver to chase. Stores trajectories as plain CSV under the deploy directory (`ghosts/<name>.csv`), so a recording follows the codebase across deploys. Publishes the ghost pose to `/Catalyst/Ghost/Pose` for AdvantageScope field overlay.
- **Per-mechanism `bindRumble(events, pattern, channel)`** — one-line ergonomic path that pre-picks each mechanism's "obvious" event:
  - `ClawMechanism` + `RollerMechanism` → `hasPieceTrigger()`
  - `FlywheelMechanism` → `atSpeedTrigger()`
  - `DifferentialWristMechanism` → `atSetpointTrigger()`
  - The four-arg form `bindRumble(events, trigger, pattern, channel)` is still there for everything else.

## [0.4.0-beta] — 2026-06-07

### Added — driver experience
- **`RumbleEvents`** — bind any `Trigger` to an Xbox-controller rumble pattern (`SHORT`, `LONG`, `DOUBLE_TAP`, `TRIPLE_TAP`, `RAMP`). Targets driver, operator, or both. A scheduler updates the rumble state every loop so back-to-back events don't fight.
- **`DriverProfile`** — per-driver feel: radial deadband, response curve (`LINEAR` / `QUADRATIC` / `CUBIC` / `EXPO`), max-speed cap, slow-mode multiplier. Wrap a joystick `DoubleSupplier` once and the swerve drive gets a shaped supplier in return. Swap profiles to swap drivers.

### Added — library
- **`RobotState`** — singleton view of "what's the robot doing right now": mode (`isAutonomous`, `isTeleop`, `isDisabled`, …), alliance, match time, station, battery voltage, `timeSinceEnable`. Cached for 5 ms so re-reading from multiple subsystems is cheap. Exposes ready-to-bind triggers: `RobotState.lateMatch(20)`, `.lowBattery(11.0)`, `.autonomous()`, `.disabled()`.
- **SysId for every motor** — `CatalystMotor.sysIdQuasistatic(Direction)` / `.sysIdDynamic(Direction)` produce ready-to-bind Commands using WPILib's `SysIdRoutine` and Phoenix-6's `SignalLogger`. `CatalystMechanism` adds zero-arg variants that target the mechanism's primary motor — no per-mechanism boilerplate. Teams need to call `SignalLogger.start()` once in `robotInit()`.
- **`LimelightTriggers`** — `Trigger` wrappers around the Limelight NT keys: `hasTarget()`, `tagInView(int)`, `detectorClass(String)`, `targetWithinArea(double)`, `horizontalErrorBelow(double)`. Plus diagnostic readers (`tx()`, `ty()`, `ta()`, `tid()`, `latencyMs()`). Works with any Limelight on the bus — point it at the NT table name and bind.
- **`SwerveSetpointGenerator`** — light-weight chassis-aware accel/skid clamp. Wraps a requested `ChassisSpeeds` and returns one limited by max wheel speed, max angular rate, and max translational accel (per-second delta-v cap). Cheaper than a full feasibility solver, handles the common driver-induced skid case.

### Added — tools
- **Health Dashboard timeline** — `HealthHistory` events now render as a swim-lane timeline at the bottom of the dashboard. One lane per `subsystem/id`, severity-colored dots (filled = fired, hollow = cleared), hover to see the live detail string and "X.X s ago". Auto-rescales to the current event window.

## [0.3.6.1-beta] — 2026-05-18

### Fixed — silent follower loss in Linear / Rotational
- `LinearMechanism.Config.follower(canId, oppose)` and
  `RotationalMechanism.Config.follower(canId, oppose)` were **overwriting**
  the previous follower on every call. Anyone calling
  `.follower(11, true).follower(12, false)` silently lost the first
  follower. Both are now additive (matching the v0.3.5 fix to Claw and
  Flywheel). Same `(canId, oppose)` API; just call once per follower for
  3+ motor setups.
- The old workaround `additionalFollower(canId, oppose)` is now a
  `@Deprecated` shim that forwards to `follower(...)`. Existing code
  keeps compiling.

### Added
- `RollerMechanism` now supports followers — `.follower(canId, oppose)`
  is additive, same pattern as the other mechanisms. Two-motor intakes
  (master + mirrored follower) need only one builder call per follower.
  Per-follower `OverCurrent` / `HighTemp` health checks register
  automatically.

### Builder UI fixes
- The Roller schema previously emitted `.intakeVoltage(6.0)` /
  `.outtakeVoltage(-4.0)` / `.holdVoltage(...)` — none of those methods
  exist on `RollerMechanism`. Schema now generates the correct
  `.intakeSpeed(...)` / `.ejectSpeed(...)` / `.stallDetection(...)`.
- The schema also emitted `.gravity(0.35)` for Linear/Rotational kG —
  the Java method is `.gravityGain(0.35)`. Fixed.
- The Rotational tolerance emitted `.toleranceDegrees(1.0)` — Java
  method is `.tolerance(1.0)`. Fixed.
- The **Intake** preset now wires a follower at id 41 (mirrored) so the
  generated code matches the "Roller · 2-motor + beam-break" subtitle.

## [0.3.6-beta] — 2026-05-18

### Added — `CANRegistry`
- New `frc.lib.catalyst.hardware.CANRegistry` — a process-wide registry of every CAN device the robot has claimed.
- Every `CatalystMotor` (primary, followers, and any attached CANcoder) **auto-registers** at builder time. Duplicate `(bus, id)` with a different name throws `CANConflictException` with both sides named. Identical re-registrations are idempotent.
- Lookup, snapshot, and per-bus views: `CANRegistry.lookup(id, bus)`, `.all()`, `.byBus()`.
- Plan is published to `/Catalyst/CAN/Devices` as a pipe-delimited string array for the Health Dashboard and other NT viewers.

### Added — CAN ID Planner "Generate Catalyst Java"
- New output mode in the [CAN ID Planner](https://tomas-1226.github.io/FrcCatalyst/tools/canids/) emits a complete `CANIds.java`:
  - `public static final int` constants in `SCREAMING_SNAKE_CASE` per device
  - Static block that pre-registers every planned device with `CANRegistry`
  - Configurable Java package, copy-to-clipboard, download as `.java`
- Calling `CANIds.init()` once from `Robot.robotInit()` surfaces wiring mistakes — missing device, wrong name, duplicate id — at boot instead of mid-match.

## [0.3.5.1-beta] — 2026-05-18

### Tools (hosted on GitHub Pages)
- **`docs/tools/` landing page** — clean overview that links to all three live tools (Builder, Tuner, Health Dashboard). The same pages are served directly from the Pages site at `tomas-1226.github.io/FrcCatalyst/tools/...` so teams don't have to clone anything to use them.
- **Catalyst Builder enhancements**:
  - **localStorage persistence.** Form state survives page reloads.
  - **Download as `.java`** — one click writes the generated code to a properly-named file ready to drop into `src/main/java/`.
  - **Full subsystem class mode** — toggle wraps the config in a complete `public class FooSubsystem extends SubsystemBase` skeleton with `get()` accessor and `periodic()` hook.
  - **Import existing config** — paste any `Foo.Config.builder()...build()` snippet and the form populates itself.
  - **Clear all saved data** link in the footer.
- **Tuner: Download gains JSON** — saves a snapshot of every tuned value (including Motion Magic constants) to a timestamped `.json` file. Useful for archiving working tunes between events.
- **Health Dashboard: Download report** — plain-text snapshot of every check's current state. Drop into a team chat when triaging.

### Lib additions
- **`RobotSafety.trippedTrigger()`** — returns a WPILib `Trigger` for direct binding in `RobotContainer.configureBindings()`:
  ```java
  RobotSafety.trippedTrigger().onTrue(drive.stopCommand());
  ```
- **`HealthHistory`** — fixed-capacity ring buffer (default 100) of recent fire / clear events. Automatically fed by `HealthMonitor` on every transition and published as a string array at `/Catalyst/Health/History`. Queryable from team code via `HealthHistory.snapshot()` for post-match triage.

## [0.3.5-beta] — 2026-05-18

### Fixed
- **`ClawMechanism` followers are no longer capped at one.** The Config builder now appends rather than overwriting, so calling `.follower(canId, oppose)` repeatedly attaches multiple followers as advertised. Per-follower OverCurrent / HighTemp health checks register automatically.
- **`FlywheelMechanism` gained follower paths.** Use `.primaryFollower(canId, oppose)` for single-wheel shooters with two or more motors ganged on one shaft, and `.secondaryFollower(...)` when running independent top/bottom wheels each with their own followers. The independent `.secondMotor(...)` API is unchanged.
- Both fixes credited to **avrahamavraham** for opening the issue on Chief Delphi.

### Changed
- **`DifferentialWristMechanism` now uses Phoenix-6 native differential control.** Internally the left motor is the master and runs `DifferentialMotionMagicVoltage`; the right motor is in `DifferentialFollower` mode and is wired via `DifferentialSensors.RemoteTalonFX_HalfDiff`. Both targets ship in one CAN frame and the firmware keeps them coordinated — replaces the previous "two independent Motion Magic loops" pattern. Thanks to **tcrvo** for the suggestion.
  - Pitch axis tunes through the existing `.pid(...) / .feedforward(...)` builder methods (Slot 0).
  - Roll axis can now be tuned independently via `.differentialPid(...) / .differentialFeedforward(...)` (Slot 1) — defaults to the same gains as pitch when not specified.
  - Slot 1 gains are live-tunable under `/Catalyst/Tuning/<Name>/Diff/...` alongside the existing Slot 0 tunables.

### Added
- **`RobotSafety` watchdog** in `frc.lib.catalyst.util` — opt-in cross-mechanism trip. Configure with `RobotSafety.configure(...)`, supplies `isTripped()`, `reason()`, manual `reset()`, optional auto-reset, and `onTrip` / `onReset` callbacks. Driven each loop by `HealthMonitor.tick(errorCount, warnCount)`; when no config is installed it's a zero-cost no-op. Publishes to `/Catalyst/Safety/{Tripped,Reason,ErrorCount,WarnCount}`.
- **Catalyst Builder UI** at `docs/tools/builder/index.html` — single-file dark-themed form that generates ready-to-paste mechanism config code (`LinearMechanism.Config.builder()...build()` snippets) for every Catalyst mechanism. Multi-follower fields, motor-type dropdown, copy-to-clipboard. Credits tcrvo / yteam3211's original [FRC Catalyst Subsystem Generator](https://yteam3211.github.io/frc-catalyst-subsystem-generator) for the design idea.
- **More `MotorType` presets**:
  - `KRAKEN_X44`, `KRAKEN_X44_FOC` (shipped earlier in 0.3.3 but worth restating)
  - `NEO`, `NEO_VORTEX`, `NEO_550` — REV motors for teams running a mixed stack (sim + physics only; not Phoenix-controllable)
  - `MINION` — the WCP Minion
- **Hot-reload for Slot 1** — `CatalystMotor.updateSlot1(kP, kI, kD, kS, kV, kA)` for any mechanism using a differential control mode.

### Docs
- Added an **Acknowledgements** section to the README crediting outside contributors (currently tcrvo / yteam3211 and avrahamavraham). Removed scattered team-name name-drops elsewhere in the docs and source comments in favour of generic "successful teams" / "in-house" language.
- Bumped install snippets and the AdvantageScope tab bundle versions to 0.3.5.

## [0.3.3-beta] — 2026-05-14

### Fixed — IMPORTANT, READ THIS
- **`MotorType` FOC variants had the same stall torque as their non-FOC counterparts.** Phoenix 6 FOC delivers about 30% more stall torque, so any team using `MotorType.KRAKEN_X60_FOC` or `MotorType.FALCON_500_FOC` was getting wrong numbers out of `holdingVoltage(...)`, `maxMechanismTorque(...)`, `getDCMotor(...)`, and `MotionConstraintCalculator`. Concrete effect: gravity feedforward voltages were over-stated by ~30%, and sim models under-reported torque. Re-check any hand-tuned `kG` values after upgrading.
  - `KRAKEN_X60_FOC`: stall torque 7.09 → **9.37 Nm**, free speed 6000 → **5800 RPM**, stall current 366 → **483 A**
  - `FALCON_500_FOC`: stall torque 4.69 → **5.84 Nm**, stall current 257 → **304 A**, free speed → **6080 RPM**
  - Values now match CTRE's published specs and WPILib 2026's `DCMotor.getKrakenX60Foc()` / `DCMotor.getFalcon500Foc()`.

### Changed
- **`MotorType` is no longer an `enum`** — it's a regular `final class` with the same `public static final` constants (`MotorType.KRAKEN_X60` etc.) so existing code keeps compiling unchanged. The change unlocks user-declared motor specs, which teams running NEO, NEO Vortex, Minion, or anything else Catalyst doesn't ship a preset for can now use directly: `new MotorType("NEO 550", 0.97, 11000, 100, 1.4)`.

### Added
- **`MotorType.KRAKEN_X44`** and **`MotorType.KRAKEN_X44_FOC`** presets — previously missing. Specs sourced from CTRE: 4.05 / 5.45 Nm stall torque, 7530 / 7200 RPM free, 275 / 366 A stall current.
- **`CatalystMath`** gained FOC and X44 constants (`KRAKEN_X60_FOC_STALL_TORQUE`, `KRAKEN_X44_STALL_TORQUE`, `FALCON_FOC_STALL_TORQUE`, etc.). The existing non-FOC constants are unchanged.
- **Health Kit** under `frc.lib.catalyst.util`:
  - `HealthCheck` — a single debounced fault condition with `Severity` (INFO/WARN/ERROR), a `BooleanSupplier` predicate, optional live `detail` string, `debounce(seconds)`, `clearAfter(seconds)`, and `onFire`/`onClear` hooks. Built via a fluent `HealthCheck.builder(subsystem, id)` and registered with one `.register()` call.
  - `HealthMonitor` — singleton registry that ticks every check once per loop (throttled to 5 ms, so all eight built-in mechanisms calling it cost one evaluation per scheduler tick). Publishes per-check state to `Catalyst/Health/<subsystem>/<id>/{firing,severity,description,detail,firedAt}` and rollup counts to `Catalyst/Health/{ErrorCount,WarnCount,InfoCount,Healthy}`. Every fire/clear edge is relayed to the existing `AlertManager` so dashboards already wired against it keep working.
  - `HealthMonitor.standardMotorChecks(...)` — one call registers OverCurrent (WARN at 90% of stator limit, debounce 0.5 s), HighTemp (WARN, debounce 1.0 s, clearAfter 5.0 s), and OverTemp (ERROR at warn+10 °C, immediate fire, auto-calls `motor.stop()`).
- **Health checks wired into every built-in mechanism** — Linear/Rotational add Stall + NotZeroed, Flywheel adds NotSpinningUp, Pneumatic adds LowPressure (with `requirePressureAbove(psi)` gating actuation). Multi-motor mechanisms (Flywheel, Winch, Claw follower, DifferentialWrist) register per-motor checks with collision-free id suffixes.
- **Health Dashboard** at `docs/tools/health/index.html` — single-file dark-themed web viewer that connects to NT4 read-only, shows per-subsystem cards with severity-colored firing checks, filter buttons (All / Firing only / Errors only), and a search box.

### Notes
- HealthCheck predicates and detail suppliers are wrapped in try/catch — a buggy lambda from team code won't take down the whole monitor.
- All thresholds use honest seconds-based debounce/clearAfter semantics rather than loop-cycle counts, so behavior is unaffected by scheduler period.
- Backward-compatible: existing `AlertManager.error/warning/info` calls in team code keep working; the built-in mechanisms just go through HealthCheck now.

## [0.3.2-beta] — 2026-05-14

### Added
- **Live-tunable PID + Motion Magic gains by default** on every closed-loop mechanism (`LinearMechanism`, `RotationalMechanism`, `FlywheelMechanism`, `DifferentialWristMechanism`). All Slot-0 gains (`kP`, `kI`, `kD`, `kS`, `kV`, `kA`, `kG`) and Motion Magic profile constants (`CruiseVelocity`, `Acceleration`, `Jerk`) are published under `Catalyst/Tuning/<MechanismName>/...` on NetworkTables. Edit from any dashboard, change applies on the next loop. Zero user code required.
- `CatalystMotor.updateSlot0(p, i, d, s, v, a, g)` and `CatalystMotor.updateMotionMagic(cruise, accel, jerk)` — public hot-reload methods used by the new tunable wiring. Gravity model from initial builder config is preserved.
- `frc.lib.catalyst.util.TunableGains` — bundles every gain into one helper and only re-applies when a value has actually changed (cheap to call every periodic).
- `docs/advanced/tuning.md` — full guide including the recommended competition lock-down pattern.

### Notes
- Default behavior is unchanged at robot init: gains start at whatever you put in the Config builder.
- Call `TunableNumber.disableTuning()` once in `robotInit()` for competition builds. After that, `hasChanged()` always returns false, no NT reads happen, and the motor configurator is never touched. Tuning is essentially free at runtime once disabled.
- No new dependencies. No API breaks.

## [0.3.1-beta] — 2026-05-14

### Fixed
- `ClawMechanism.hasPiece()` now OR-combines beam-break and stall detection. Previously, configuring a beam-break sensor would short-circuit the method and make the stall-current latch unreachable, even though the builder docstring describes beam-break as an "alternative / additional" signal.

### Added
- `PneumaticMechanism.timeInState()` — seconds since the last forward/reverse/off transition. Lets teams sequence actions with `Commands.waitUntil(() -> piston.timeInState() > 0.25)` instead of hand-rolling timers.
- `PneumaticMechanism.getTransitionCount()` — public getter for the transition counter already tracked internally.

## [0.3.0-beta] — 2026-05-14

### Added
- **Multi-follower support** on `CatalystMotor` and `LinearMechanism`. Each `withFollower(canId, oppose)` call now appends a follower instead of overwriting the previous one. New `FollowerSpec` record + `withFollowers(FollowerSpec...)` varargs convenience.
- **In-house logging core** under `frc.lib.catalyst.logging`:
  - `CatalystLog` — static facade routing all mechanism telemetry through a single pluggable sink.
  - `LogSink` — interface with typed `log(...)` overloads plus `processInputs(...)`.
  - `NetworkTablesSink` — default sink. Preserves the v0.2 `/Catalyst/<name>/...` NetworkTables layout.
  - `CompoundSink` — fan-out to multiple sinks (e.g., NT + AK during a competition).
  - `CatalystInputs` — symmetric `toLog`/`fromLog` contract for Inputs POJOs.
  - `LogTable` — typed key/value table used for serialization.
- **AdvantageKit bridge documentation** at `docs/advanced/logging.md`. Catalyst itself takes no AK dependency; teams write a ~10-line `LogSink` to bridge.
- **IO + Inputs contract** under `frc.lib.catalyst.io`:
  - `LinearMechanismInputs` / `LinearMechanismIO`
  - `RotationalMechanismInputs` / `RotationalMechanismIO`
  - `RollerMechanismInputs` / `RollerMechanismIO`
  - `FlywheelMechanismInputs` / `FlywheelMechanismIO`
  - `WinchMechanismInputs` / `WinchMechanismIO`
  - `ClawMechanismInputs` / `ClawMechanismIO`
  - `DifferentialWristMechanismInputs` / `DifferentialWristMechanismIO`
  - `PneumaticMechanismInputs` / `PneumaticMechanismIO`
  - All five built-in mechanisms (plus the three new ones) populate their Inputs POJO each loop and ship it via `CatalystMechanism#processInputs`.
- **`ClawMechanism`** — motor-driven gripper with stall-current grip detection and a low passive hold voltage. Supports optional beam-break and follower motor.
- **`DifferentialWristMechanism`** — two-motor diffy wrist. Resolves `(pitch, roll) ↔ (left, right)` and commands both axes via Motion Magic with software pitch/roll limits and named presets.
- **`PneumaticMechanism`** — single/double solenoid wrapper with `extend()` / `retract()` / `toggle()` / `pulse(duration)` commands, optional pressure-aware actuation guard (`requirePressureAbove(psi)`), and cycle counting.
- **Forward-limit auto-zero** on `LinearMechanism` (mirrors the existing reverse-limit support).
- **Configurable tolerances** on `RotationalMechanism` via `tolerance(degrees)`; new tolerance support on `DifferentialWristMechanism`.

### Changed
- `CatalystMechanism` now routes all telemetry through `CatalystLog` instead of writing directly to NetworkTables. The `telemetryTable` field is preserved for backwards compatibility with v0.2 user code.
- `VisionSubsystem` now raises an `AlertManager` warning when constructed without a drive subsystem, instead of silently no-op'ing.

### Fixed
- `RotationalMechanism.atPosition(String)` no longer ignores the configured angular tolerance (used a hardcoded `2.0` degrees regardless of config).
- `LinearMechanism` reverse-limit auto-zero now seeds the encoder to `config.minPosition` instead of zero (was incorrect when `minPosition != 0`).
- `LinearMechanism` simulation motor count is now derived from the live follower count, so it can no longer drift out of sync when followers are added.

### Migration notes
- The default behavior is unchanged. Existing v0.2 robot code keeps working without modification.
- Teams wanting AdvantageKit telemetry can install a `LogSink` at robot init — no mechanism code changes required.

## [0.2.0-beta] — 2026 season

Initial public beta. See git history.
