# API decisions

A log of reported API problems and what was decided about each. One entry per report, newest first.
`CHANGELOG.md` records what changed; this file also records what was deliberately left alone, and why,
so the same report does not have to be argued twice.

Each line is one of:

- **Fixed**: changed on this branch; the CHANGELOG has the entry.
- **Kept**: works as designed. The reason is given, and the docs say so where they did not.
- **Not a bug**: the report did not match the code.
- **Deferred**: a real gap, not closed in 2.5.0. The reason says what it is waiting for.

## 2026-12-12 — agents writing robots against 2.5.0 (Horizon)

Source: the list "API that is unusable or inconsistent" and "Build and classpath" from the Ribosome
round-2 training run, where agents wrote 286 robot files against this branch. Decided by Claude at
Thomas's instruction ("you make the decision and tell me what decision you made, and then record it").
Checked against `next/2.x-major` at `2aaf958`.

### Fixed

| Report | Decision |
|---|---|
| `AimingSolverVector` has a public `Builder` but no static `builder()` | Added `AimingSolverVector.builder()` (commit `2aaf958`). |
| `coordinator(...)` is not marked deprecated | `GoalDirector.Builder.coordinator(...)` is `@Deprecated` in favour of `superstructure(...)` (commit `2aaf958`). |
| A guarded edge that is the only way out reports `NO_ROUTE`, and the guard's reason is lost | With `SHORTEST_PATH` routing, a request that has no route only because an edge guard is closed is now rejected as `GUARD_BLOCKED`, and the detail is the guard's reason with the edge, e.g. `armClear (MID->HIGH)`. `NO_ROUTE` now means no guard is the cause. A caller that matched on `NO_ROUTE` for this case sees `GUARD_BLOCKED` instead. |
| `SysIdRoutine.Config`: a units ramp with a state callback does not compile | Added `Config.withStateCallback(callback)`. A fourth constructor taking both was rejected: `new Config(null, ...)`, which Catalyst's own motor wrapper relies on, would become ambiguous. |
| `SimulatedGamePiece` has no velocity setter | Added `reset(position, velocity)`. |
| `RumbleEvents` needs `getHID().getHID()` | Added `RumbleEvents.of(CommandGenericHID, CommandGenericHID)`, so robot code writes `driver.getHID()` once. Overloading the constructor was rejected: `new RumbleEvents(driver, null)` would become ambiguous. |
| `CatalystMotor` has no brake/coast setter | Added `CatalystMotor.setBrakeMode(boolean)`, which applies to the motor and its followers. It writes configuration and blocks, so its javadoc says to call it on a change, never every loop. **Not run on hardware.** |
| `ChaseCore`: `rejected()` semantics are unclear | Javadoc corrected: `rejected` holds the targets ranked above the choice that were passed over; there is no per-target reason. No behaviour change. |

### Not a bug

| Report | What the code does |
|---|---|
| `driveFieldCentric` / `driveFieldAbsolute` ignore `setSpeedMultiplier` | They do, on purpose: they take a velocity in m/s and send that velocity. The multiplier scales a driver's sticks, so the teleop command factories (`fieldCentricDrive`, `headingLockDrive`, ...) apply it. Scaling the raw methods would slow an autonomous because a teleop flag was left set. (Corrected 2026-12-15: this entry first said both methods apply it.) |
| `ChaseCore`: a NaN rate can slip through | A non-finite `value` is rejected before ranking decides anything, and a NaN or non-positive `seconds` ranks on value alone, so `rate()` is never NaN for a target that can be chosen. |
| `ChaseCore`: an error string says "in NaNs" | No such string in the source. The reason string prints `seconds` with `%.1f`, so an unknown time reads `NaNs`; left as it is. |
| `getDrivetrain` returns `CommonTalon`, which needs a cast | `SwerveSubsystem.getDrivetrain()` returns CTRE's `SwerveDrivetrain`. The cast is on CTRE's own generic module API, which Catalyst does not wrap. |
| `SpecSheet.publish`, `BehaviorArbiter` and the `Situation` facet factories are presented as API | No page under `docs/` names them. See "Kept" for why they stay internal. |

### Kept

| Report | Why |
|---|---|
| `SpecSheet.publish`, `BehaviorArbiter`, `Situation` facet factories are not public | Internal on purpose. `RobotIdentity` publishes the sheet, `Strategist` owns the arbiter, and `Situation.blind()` is the public way to get an empty situation. Opening them would freeze internals that are still moving in 2.5.0. |
| `HeadingHold` and `HeadingHold.Decision` have no public members | Package-private helper of `SwerveSubsystem`, never meant as API. The new `catalyst_resolve_import` MCP tool reports it as "exists but is not public", which is what an agent needs to know. |
| Package-private nested records appear in public method signatures | No change in 2.5.0. Making them public freezes their shape; narrowing the methods breaks callers. Revisit per record when one is actually needed from outside its package. |
| `StateMachineCore.Builder.build()` fails without `.clock(...)` | The core is deliberately free of WPILib and of time: every test drives it with a fake clock, and a default would hide a missing clock in exactly those tests. Robot code builds through `Superstructure`, which supplies the clock. The error message names the call. |
| `CatalystSubsystem` does not tick `periodic()` unless `registerPeriodic()` is called | Commands v3 gives a mechanism no constructor hook, so registration is explicit and documented on the method. Stock Catalyst mechanisms call it themselves. |
| `CommandOpMode(supplier, false)` uses an independent scheduler | That is what the flag is for (tests). Its javadoc now says mechanism periodics and default commands do not run there, and that a robot passes `true`. |
| `SystemCoreStatus.useSource(...)` replaces the singleton | Kept: clearing has to stay lazy so a test JVM never constructs the real source. The javadoc now says not to hold a `getInstance()` reference across the call. |
| `LEDConfig.Builder` has both `ioPin` and `pwmPort` | `ioPin` is the name to use; `pwmPort` stays, undeprecated, so 2.0.x robot code compiles without warnings. |
| A mechanism subclass method named `idle()` collides with WPILib's `Mechanism.idle()` | WPILib's method, not ours to rename. Name the subclass method something else (`rest()`, `stop()`); the goal factories `RollerGoal.idle()` and `FlywheelGoal.idle()` are unaffected. |
| `hub()` creates edges to and from every state, so routes can skip intermediate states | That is the definition of a hub. Where a route must pass through a state, declare the edges explicitly instead of a hub, or guard the direct edge. |
| `EdgeSpec.cost` is advisory only | Kept for 2.5.0: routing is fewest-hops, and `cost` is carried for telemetry. Weighted routing changes which path a robot takes, so it waits for on-robot qualification. |
| `frc.lib.catalyst.io.*MechanismIO` are accepted by no stock mechanism; `TurretMechanismInputs` has no `TurretMechanismIO` | The interfaces are contracts for a team's own mechanisms; the javadoc now says no stock mechanism takes them (commit `2aaf958`). No `TurretMechanismIO` is added until something would accept it. |
| `com.pathplanner.lib.path.PathConstraints` is missing from the compile classpath | PathPlanner stays `compileOnly`: it is still built against Commands v2, and making it a hard dependency would put v2 on every robot. It is on the library's own compile classpath (checked with `catalyst_resolve_import`), and on a robot's as soon as the robot installs the PathPlannerLib vendordep. The MCP tools now read the project's real Gradle classpath, which is what was missing. |

### Deferred

| Report | Waiting for |
|---|---|
| `SwerveSubsystem` has no facing-angle drive with rate feedforward, so `HeadingTracker`'s documented wiring cannot be done through the drive API | A real gap. It is new closed-loop drive behaviour, so it is designed and tested on a robot, not added blind before 2.5.0. Until then the wiring goes through `getDrivetrain()` and a CTRE `FieldCentricFacingAngle` request. |
| Re-declaring an edge silently replaces it, stages included | Should be a build error. Deferred because existing robots may rely on a later declaration overriding an earlier one; needs a pass over the example robots first. |
| `ReachModel` supports one kinematic chain only | Two-arm robots are out of scope for 2.5.0. |
| `AutonomyBoard.publish` has no sink override | It always logs through `CatalystLog`. An override is a small addition, deferred until a second sink exists to test against. |
