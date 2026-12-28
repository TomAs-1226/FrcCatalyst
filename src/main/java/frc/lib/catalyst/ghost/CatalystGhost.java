package frc.lib.catalyst.ghost;

import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.lib.catalyst.util.AllianceFlipUtil;
import frc.lib.catalyst.util.AutoSelector;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import java.util.function.UnaryOperator;
import java.util.stream.Stream;

/**
 * Catalyst Ghost: drive the robot once, in simulation or on a practice field, and run that drive as
 * the autonomous. The same curve, the same lineup, and every action where the driver did it.
 *
 * <p>Original idea: Louis Sheng, FRC team 5805.
 *
 * <pre>{@code
 * CatalystGhost ghost = CatalystGhost.on(swerve)
 *         .acceleration(6.0)
 *         .action("intake", intake.run())
 *         .action("spinUp", shooter.spinUp(70))
 *         .action("shoot", shooter.feed(), shot -> shot
 *                 .onlyIf("has a piece", intake::hasPiece)
 *                 .whenReady("shooter at speed", shooter::atSpeed)
 *                 .aligned(0.05, 1.5)
 *                 .mustFinish())
 *         .build();
 *
 * // The driver's buttons run the same actions, through the ghost, so it sees them.
 * driver.rightBumper().whileTrue(ghost.button("intake"));
 * driver.leftBumper().whileTrue(ghost.button("spinUp"));
 * driver.faceDown().onTrue(ghost.button("shoot"));
 * driver.start().toggleOnTrue(ghost.record("trench left"));   // press, drive, press
 *
 * ghost.addTo(autoSelector);                                  // every saved drive is an auto
 * }</pre>
 *
 * <p>Drives are saved in the deploy directory under {@code ghosts/}, so one made in simulation
 * reaches the robot with the next deploy.
 *
 * @since 2.5.0
 */
public final class CatalystGhost {

    /** Sends a field-frame velocity to a drivetrain. */
    @FunctionalInterface
    public interface FieldDrive {
        void drive(double vx, double vy, double omega);
    }

    private static final String EXTENSION = ".ghost";
    private static final String LOG = "CatalystGhost/";
    /** RECOVERY (2026-12-27): poses published for the short route back. */
    private static final int REJOIN_POINTS = 20;

    private record Registered(Command command, GhostRule rule) {}

    /** A recording in progress. Times are seconds since it began. */
    private static final class Recording {
        final double began;
        final List<GhostRun.Sample> samples = new ArrayList<>();
        final List<GhostRun.Action> actions = new ArrayList<>();
        /** Actions running now, and when they started. */
        final Map<String, Double> open = new LinkedHashMap<>();

        Recording(double began) {
            this.began = began;
        }

        void close(String name, double now, boolean finished) {
            Double start = open.remove(name);
            if (start != null) {
                actions.add(new GhostRun.Action(name, start, now, finished));
            }
        }
    }

    private final Mechanism mechanism;
    /** The pose driven by: the robot's own, or the Arc assist over it. */
    private final Supplier<Pose2d> pose;
    /** ARC ASSIST (2026-12-27): set when the builder asked for it. */
    private final ArcAssist arc;
    private final FieldDrive drive;
    private final GhostLimits limits;
    private final double translationKp;
    private final double headingKp;
    private final double autoSeconds;
    private final double startMeters;
    private final double startDegrees;
    private final Path directory;
    private final DoubleSupplier clock;
    private final Map<String, Registered> actions;
    /** RECOVERY (2026-12-27): what a hit is answered with. */
    private final GhostRecovery recovery;

    private Recording recording;
    private GhostResult lastResult;

    private CatalystGhost(Builder b) {
        this.mechanism = b.mechanism;
        // ARC ASSIST (2026-12-27): the Arc corrects the robot's pose while it is alive.
        this.arc = b.arcBase == null ? null : ArcAssist.over(b.pose,
                b.arcNt != null ? b.arcNt : org.wpilib.networktables.NetworkTableInstance.getDefault(),
                b.arcBase, b.clock);
        this.pose = arc != null ? arc : b.pose;
        this.drive = b.drive;
        this.limits = new GhostLimits(b.maxSpeed, b.acceleration, b.maxAngularSpeed);
        this.translationKp = b.translationKp;
        this.headingKp = b.headingKp;
        this.autoSeconds = b.autoSeconds;
        this.startMeters = b.startMeters;
        this.startDegrees = b.startDegrees;
        this.directory = b.directory != null ? b.directory
                : Filesystem.getDeployDirectory().toPath().resolve("ghosts");
        this.clock = b.clock;
        this.actions = new LinkedHashMap<>(b.actions);
        this.recovery = b.recovery;
    }

    /** For a swerve drive, with its speeds taken from it. */
    public static Builder on(SwerveSubsystem swerve) {
        return new Builder(swerve, swerve::getPose, swerve::driveFieldAbsolute,
                swerve.getMaxSpeedMPS(), swerve.getMaxAngularRate());
    }

    /**
     * For any other holonomic drive.
     *
     * @param mechanism       what driving it requires
     * @param pose            the robot's pose on the field, Blue Alliance origin
     * @param drive           takes a velocity in the same frame, whichever alliance the robot is on
     * @param maxSpeed        metres per second
     * @param maxAngularSpeed radians per second
     */
    public static Builder on(Mechanism mechanism, Supplier<Pose2d> pose, FieldDrive drive,
                             double maxSpeed, double maxAngularSpeed) {
        return new Builder(mechanism, pose, drive, maxSpeed, maxAngularSpeed);
    }

    // ---------------------------------------------------------------- recording

    /**
     * The command to put on the driver's button for an action. It is the action itself; while a
     * recording runs, it is also written down.
     */
    public CatalystCommand button(String action) {
        Registered r = actions.get(action);
        if (r == null) {
            throw new IllegalArgumentException("no action \"" + action + "\" was registered; there are "
                    + actions.keySet());
        }
        return CatalystCommand.of(r.command())
                .beforeStarting(() -> {
                    if (recording != null) {
                        recording.open.put(action, clock.getAsDouble() - recording.began);
                    }
                })
                .finallyDo(interrupted -> {
                    if (recording != null) {
                        recording.close(action, clock.getAsDouble() - recording.began, !interrupted);
                    }
                })
                .withName("Ghost.Button(" + action + ")");
    }

    /**
     * Record until cancelled, then save: bind it with {@code toggleOnTrue}. Requires nothing, so the
     * driver drives as usual. Stops by itself when the autonomous period would be over.
     *
     * <p>Saving over an older drive keeps that one as {@code <name>.ghost.bak}. A recording that
     * cannot be an autonomous is reported and not saved, so a bad take never replaces a good one.
     */
    public CatalystCommand record(String name) {
        checkName(name);
        return Commands.of("Ghost.Record(" + name + ")", co -> {
            recording = new Recording(clock.getAsDouble());
            status("recording " + name);
            double now = 0;
            while (now <= autoSeconds) {
                recording.samples.add(new GhostRun.Sample(now, pose.get()));
                co.yield();
                now = clock.getAsDouble() - recording.began;
            }
        }).finallyDo(stoppedByDriver -> save(name, stoppedByDriver));
    }

    /** True while a recording is running. */
    public boolean isRecording() {
        return recording != null;
    }

    private void save(String name, boolean stoppedByDriver) {
        Recording done = recording;
        recording = null;
        if (done == null) {
            return;
        }
        double now = clock.getAsDouble() - done.began;
        for (String action : List.copyOf(done.open.keySet())) {
            done.close(action, now, false);
        }
        done.actions.sort(Comparator.comparingDouble(GhostRun.Action::start));
        GhostRun run = new GhostRun(done.samples, done.actions);
        GhostPlan plan;
        try {
            if (AllianceFlipUtil.shouldFlip()) {
                run = run.flipped();
            }
            plan = GhostPlan.of(run, limits);
            Files.createDirectories(directory);
            Path file = file(name);
            // Written beside the old one and moved over it, so a full disk cannot leave half a drive.
            Path fresh = directory.resolve(name + ".tmp");
            Files.writeString(fresh, run.format(), StandardCharsets.UTF_8);
            if (Files.exists(file)) {
                Files.copy(file, directory.resolve(name + EXTENSION + ".bak"), StandardCopyOption.REPLACE_EXISTING);
            }
            Files.move(fresh, file, StandardCopyOption.REPLACE_EXISTING);
        } catch (IllegalArgumentException | IOException bad) {
            warn(name + " was NOT saved: " + bad.getMessage());
            return;
        }
        StringBuilder said = new StringBuilder(String.format(Locale.ROOT, "saved %s: %.1f s, %d actions",
                name, plan.duration(), plan.actions().size()));
        if (plan.addedSeconds() > 0.05) {
            said.append(String.format(Locale.ROOT, "; %.1f s slower than driven, to stay within %.1f m/s^2",
                    plan.addedSeconds(), limits.maxAcceleration()));
        }
        if (!stoppedByDriver) {
            said.append(String.format(Locale.ROOT, "; recording stopped at the %.0f s limit", autoSeconds));
        }
        status(said.toString());
        for (String problem : check(name)) {
            warn(name + ": " + problem);
        }
    }

    // ---------------------------------------------------------------- running

    /** The autonomous for a saved drive, turned around on the Red Alliance. */
    public CatalystCommand auto(String name) {
        return auto(name, UnaryOperator.identity(), "Ghost.Auto(" + name + ")");
    }

    /**
     * The autonomous for a saved drive on the other side of the field, left for right. The actions
     * stay the same, so it suits a robot that intakes and shoots along its centre line.
     */
    public CatalystCommand autoMirrored(String name) {
        return auto(name, run -> run.mirrored(AllianceFlipUtil.fieldWidth()), "Ghost.AutoMirrored(" + name + ")");
    }

    private CatalystCommand auto(String name, UnaryOperator<GhostRun> change, String commandName) {
        checkName(name);
        GhostPlayback[] active = {null};
        return Commands.of(commandName, co -> {
            active[0] = null;
            GhostPlan plan;
            try {
                // Read when it starts, so a drive recorded since the program started is the one used.
                GhostRun run = change.apply(load(name));
                plan = GhostPlan.of(AllianceFlipUtil.shouldFlip() ? run.flipped() : run, limits);
            } catch (IllegalArgumentException | IOException bad) {
                refuse(0, name + " cannot run: " + bad.getMessage());
                return;
            }
            Pose2d here = pose.get();
            double away = plan.start().getTranslation().getDistance(here.getTranslation());
            double turned = Math.abs(plan.start().getRotation().minus(here.getRotation()).getDegrees());
            // Written so that a NaN pose refuses too.
            if (!(away <= startMeters && turned <= startDegrees)) {
                refuse(plan.duration(), String.format(Locale.ROOT, "%s not started: the robot is %.2f m and "
                        + "%.0f degrees from where the drive began", name, away, turned));
                return;
            }
            CatalystLog.log(LOG + "Route", Pose2d.struct, plan.route(100));
            // RECOVERY (2026-12-27): the playback answers a hit as the builder chose.
            CatalystLog.log(LOG + "Recovery", recovery.name());
            active[0] = new GhostPlayback(plan, limits, translationKp, headingKp, rules(), recovery);
            follow(co, active[0]);
        }, mechanism).finallyDo(interrupted -> {
            drive.drive(0, 0, 0);
            if (active[0] != null) {
                finish(name, active[0].result());
                active[0] = null;
            }
        });
    }

    private void follow(Coroutine co, GhostPlayback playback) {
        // An action the scheduler refuses must not take the drive down with it.
        co.setCancelOnForkFailure(false);
        Scheduler scheduler = co.scheduler();
        double before = clock.getAsDouble();
        while (true) {
            double now = clock.getAsDouble();
            GhostPlayback.Output out = playback.step(Math.clamp(now - before, 0.0, 0.1), pose.get(),
                    action -> isRunning(scheduler, action));
            before = now;
            for (String action : out.stops()) {
                Registered r = actions.get(action);
                if (r != null && scheduler.isScheduledOrRunning(r.command())) {
                    scheduler.cancel(r.command());
                }
            }
            for (String action : out.starts()) {
                Registered r = actions.get(action);
                if (r == null) {
                    playback.problem("this robot program has no action \"" + action + "\"");
                } else if (!co.fork(r.command()).successful()) {
                    playback.problem(action + " was refused: something else is using its mechanism");
                }
            }
            drive.drive(out.vx(), out.vy(), out.omega());
            CatalystLog.log(LOG + "Target", Pose2d.struct, out.target());
            CatalystLog.log(LOG + "ErrorMeters", out.errorMeters());
            CatalystLog.log(LOG + "Clock", playback.clock());
            CatalystLog.log(LOG + "State", out.status().name());
            CatalystLog.log(LOG + "WaitingFor", out.why());
            // RECOVERY (2026-12-27): how many short routes back so far, and the one being driven.
            CatalystLog.log(LOG + "Replans", (long) playback.replans());
            CatalystLog.log(LOG + "Rejoin", Pose2d.struct, playback.rejoinRoute(REJOIN_POINTS));
            if (out.status() == GhostPlayback.Status.DONE || out.status() == GhostPlayback.Status.STUCK) {
                return;
            }
            co.yield();
        }
    }

    private boolean isRunning(Scheduler scheduler, String action) {
        Registered r = actions.get(action);
        return r != null && scheduler.isScheduledOrRunning(r.command());
    }

    private Map<String, GhostRule> rules() {
        Map<String, GhostRule> rules = new LinkedHashMap<>();
        actions.forEach((name, r) -> rules.put(name, r.rule()));
        return rules;
    }

    private void refuse(double planSeconds, String why) {
        lastResult = new GhostResult(false, 0, planSeconds, 0, 0, List.of(), List.of(why));
        CatalystLog.log(LOG + "Finished", false);
        warn(why);
    }

    private void finish(String name, GhostResult result) {
        lastResult = result;
        CatalystLog.log(LOG + "Finished", result.finished());
        if (result.finished()) {
            status(name + " " + result.summary());
        } else {
            warn(name + " " + result.summary());
        }
    }

    /**
     * ARC ASSIST (2026-12-27): the Arc assist, when {@link Builder#arcAssist()} asked for one, to show
     * on a dashboard whether the ghost is on the Arc's pose or the robot's own.
     */
    public Optional<ArcAssist> arcAssist() {
        return Optional.ofNullable(arc);
    }

    /** RECOVERY (2026-12-27): what a hit is answered with, as {@link Builder#recovery} set it. */
    public GhostRecovery recovery() {
        return recovery;
    }

    /** How the last run went, or empty before the first. */
    public Optional<GhostResult> lastResult() {
        return Optional.ofNullable(lastResult);
    }

    // ---------------------------------------------------------------- saved drives

    /** The saved drives, by name. */
    public List<String> names() {
        if (!Files.isDirectory(directory)) {
            return List.of();
        }
        try (Stream<Path> files = Files.list(directory)) {
            return files.map(f -> f.getFileName().toString())
                    .filter(f -> f.endsWith(EXTENSION))
                    .map(f -> f.substring(0, f.length() - EXTENSION.length()))
                    .sorted().toList();
        } catch (IOException unreadable) {
            warn("the saved drives cannot be listed: " + unreadable.getMessage());
            return List.of();
        }
    }

    /**
     * Offer every drive saved so far in a selector, as {@code Ghost: <name>}. A new take under one of
     * those names is used at once; a new name appears when the program next starts. The first auto added to a
     * selector is its default, so add the one to fall back on before calling this.
     */
    public void addTo(AutoSelector selector) {
        for (String name : names()) {
            for (String problem : check(name)) {
                warn(name + ": " + problem);
            }
            selector.addCustom("Ghost: " + name, () -> auto(name));
        }
    }

    /** What would stop a saved drive from running as it was driven. Empty when nothing would. */
    public List<String> check(String name) {
        List<String> problems = new ArrayList<>();
        try {
            GhostPlan plan = GhostPlan.of(load(name), limits);
            if (plan.duration() > autoSeconds) {
                problems.add(String.format(Locale.ROOT, "takes %.1f s and the autonomous is %.1f s",
                        plan.duration(), autoSeconds));
            }
            plan.actions().stream().map(GhostRun.Action::name).distinct()
                    .filter(action -> !actions.containsKey(action))
                    .forEach(action -> problems.add("uses the action \"" + action
                            + "\", which this robot program does not have"));
        } catch (IllegalArgumentException | IOException bad) {
            problems.add(bad.getMessage());
        }
        return problems;
    }

    /** Where the robot has to be placed for a saved drive, on the current alliance. */
    public Optional<Pose2d> startOf(String name) {
        try {
            Pose2d blue = GhostPlan.of(load(name), limits).start();
            return Optional.of(AllianceFlipUtil.shouldFlip() ? AllianceFlipUtil.flip(blue) : blue);
        } catch (IllegalArgumentException | IOException bad) {
            return Optional.empty();
        }
    }

    private GhostRun load(String name) throws IOException {
        Path file = file(name);
        if (!Files.exists(file)) {
            throw new IOException("there is no " + file);
        }
        return GhostRun.parse(Files.readString(file, StandardCharsets.UTF_8));
    }

    private Path file(String name) {
        return directory.resolve(name + EXTENSION);
    }

    private static void checkName(String name) {
        if (!name.matches("[A-Za-z0-9][A-Za-z0-9 _-]{0,63}")) {
            throw new IllegalArgumentException("a ghost's name becomes a file name: letters, digits, spaces, "
                    + "- and _ only, not \"" + name + "\"");
        }
    }

    private static void status(String text) {
        CatalystLog.log(LOG + "Status", text);
    }

    private static void warn(String text) {
        status(text);
        DriverStationErrors.reportWarning("[CatalystGhost] " + text, false);
    }

    // ---------------------------------------------------------------- builder

    /** Configures a {@link CatalystGhost}. */
    public static final class Builder {
        private final Mechanism mechanism;
        private final Supplier<Pose2d> pose;
        private final FieldDrive drive;
        private final double maxAngularSpeed;
        private final Map<String, Registered> actions = new LinkedHashMap<>();
        private double maxSpeed;
        private double acceleration = GhostLimits.DEFAULT_ACCELERATION;
        private double translationKp = 4.0;
        private double headingKp = 5.0;
        private double autoSeconds = 20.0;
        private double startMeters = 0.5;
        private double startDegrees = 20;
        private Path directory;
        private DoubleSupplier clock = Timer::getTimestamp;
        private String arcBase;
        private org.wpilib.networktables.NetworkTableInstance arcNt;
        private GhostRecovery recovery = GhostRecovery.RETURN;

        private Builder(Mechanism mechanism, Supplier<Pose2d> pose, FieldDrive drive, double maxSpeed,
                        double maxAngularSpeed) {
            this.mechanism = Objects.requireNonNull(mechanism);
            this.pose = Objects.requireNonNull(pose);
            this.drive = Objects.requireNonNull(drive);
            this.maxSpeed = maxSpeed;
            this.maxAngularSpeed = maxAngularSpeed;
        }

        /** Something the driver does, that should happen again in the same place. */
        public Builder action(String name, Command command) {
            return action(name, command, UnaryOperator.identity());
        }

        /**
         * As {@link #action(String, Command)}, with conditions on running it again.
         *
         * @throws IllegalArgumentException when the command needs the drivetrain: the ghost is
         *     driving. Where an aiming command turned the robot is already in the recording; to aim
         *     live as well, use {@link GhostRule#facing}
         */
        public Builder action(String name, Command command, UnaryOperator<GhostRule> rule) {
            if (name.isBlank() || name.contains("\n") || name.contains("\r") || !name.equals(name.trim())) {
                throw new IllegalArgumentException("not an action name: \"" + name + "\"");
            }
            if (command.requirements().contains(mechanism)) {
                throw new IllegalArgumentException("the action \"" + name + "\" needs the drivetrain, which the "
                        + "ghost drives. Its turning is recorded with the path; to aim live, use facing(...)");
            }
            if (actions.putIfAbsent(name, new Registered(command, GhostRule.of(rule))) != null) {
                throw new IllegalArgumentException("the action \"" + name + "\" is registered twice");
            }
            return this;
        }

        /** What the real robot holds, metres per second squared. 6 unless set. See {@link GhostLimits}. */
        public Builder acceleration(double metersPerSecondSquared) {
            this.acceleration = metersPerSecondSquared;
            return this;
        }

        /** Run slower than the drivetrain's top speed. */
        public Builder maxSpeed(double metersPerSecond) {
            this.maxSpeed = metersPerSecond;
            return this;
        }

        /** Correction per metre and per radian of error. 4 and 5 unless set. */
        public Builder gains(double translationKp, double headingKp) {
            this.translationKp = translationKp;
            this.headingKp = headingKp;
            return this;
        }

        /** The length of the autonomous period: where a recording stops, and what a drive is checked against. */
        public Builder autoSeconds(double seconds) {
            this.autoSeconds = seconds;
            return this;
        }

        /** How far from the start the robot may be placed and still run. 0.5 m and 20 degrees unless set. */
        public Builder startTolerance(double meters, double degrees) {
            this.startMeters = meters;
            this.startDegrees = degrees;
            return this;
        }

        /** Where drives are saved, in place of {@code ghosts/} in the deploy directory. */
        public Builder directory(Path directory) {
            this.directory = directory;
            return this;
        }

        /**
         * ARC ASSIST (2026-12-27): drive by a Catalyst Arc's fused pose while the Arc is alive and sure
         * of itself, and by the robot's own pose (from the last good correction) when it is not, so
         * a dead Arc slows correction but never stops the ghost. Needs {@code ghostd run} on the Arc.
         * See {@link ArcAssist}.
         */
        public Builder arcAssist() {
            this.arcBase = ArcAssist.DEFAULT_BASE;
            this.arcNt = null;
            return this;
        }

        /** As {@link #arcAssist()}, with the Arc's topics under {@code base} on {@code nt}. */
        public Builder arcAssist(org.wpilib.networktables.NetworkTableInstance nt, String base) {
            this.arcBase = Objects.requireNonNull(base);
            this.arcNt = Objects.requireNonNull(nt);
            return this;
        }

        /**
         * RECOVERY (2026-12-27): what to do when the robot is knocked off its route.
         * {@link GhostRecovery#RETURN}, unless set, drives back to where it was knocked off;
         * {@link GhostRecovery#REPLAN} plans a short way to a point further along when that is clearly
         * sooner, never past the next action.
         */
        public Builder recovery(GhostRecovery recovery) {
            this.recovery = Objects.requireNonNull(recovery);
            return this;
        }

        /** The clock, in seconds, for a test. */
        public Builder clock(DoubleSupplier clock) {
            this.clock = clock;
            return this;
        }

        public CatalystGhost build() {
            return new CatalystGhost(this);
        }
    }
}
