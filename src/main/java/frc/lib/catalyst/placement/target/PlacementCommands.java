package frc.lib.catalyst.placement.target;

import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Timer;

/**
 * Turns a {@link Scorer} attempt into a command: one button that chooses a target, drives to it,
 * releases when the gate opens, and ends when the piece has left or the attempt cannot succeed.
 *
 * <pre>{@code
 * Scorer scorer = new Scorer(selector, occupancy, new PlacementGate(), ApproachPlanner.Limits.of(0.45));
 *
 * controller.rightBumper().onTrue(PlacementCommands.score(PlacementCommands.Wiring.of(scorer)
 *         .pose(drive::getPose)
 *         .velocity(() -> { var v = drive.getFieldRelativeSpeeds(); return new Translation2d(v.vx, v.vy); })
 *         .yawRate(drive::getYawRateRadPerSec)
 *         .query(() -> TargetSelector.Query.any().onlyLevel(level))
 *         .mechanismReady(() -> elevator.atSetpoint(0.02))
 *         .holding(() -> held.holding())
 *         .driveTo(goal -> drive.driveTo(goal)).release(claw::setEjecting)
 *         .requiring(drive, claw)));
 * }</pre>
 *
 * <p>{@code drive.driveTo} and {@code claw.setEjecting} stand for the team's own code: whatever sends
 * the drivetrain to a pose and runs the placing roller. {@code held} is the {@code Possession} the
 * mechanism's {@code PossessionCore.update(now)} last returned; {@code holding()} stays true while it
 * is releasing, until the piece is seen to leave.
 *
 * <p>{@code release} is called every loop with whether the mechanism should be releasing, and with
 * {@code false} when the command ends however it ends, so an interrupted attempt never leaves a roller
 * ejecting. {@link Scorer#outcome()} says how it ended.
 *
 * @since 2.5.0
 */
public final class PlacementCommands {

    private PlacementCommands() {}

    /** Everything a scoring command reads from and writes to. Built with {@link #of}. */
    public static final class Wiring {
        private final Scorer scorer;
        private Supplier<Pose2d> pose;
        private Supplier<Translation2d> velocity = () -> Translation2d.ZERO;
        private DoubleSupplier yawRate = () -> 0.0;
        private Supplier<TargetSelector.Query> query = TargetSelector.Query::any;
        private BooleanSupplier mechanismReady = () -> true;
        private BooleanSupplier holding;
        private Consumer<Pose2d> driveTo;
        private Consumer<Boolean> release;
        private DoubleSupplier clock = Timer::getTimestamp;
        private Mechanism[] requirements = new Mechanism[0];

        private Wiring(Scorer scorer) {
            this.scorer = scorer;
        }

        /** Start wiring a command around {@code scorer}. */
        public static Wiring of(Scorer scorer) {
            if (scorer == null) {
                throw new IllegalArgumentException("a scoring command needs a scorer");
            }
            return new Wiring(scorer);
        }

        /** Where the robot is. Required. */
        public Wiring pose(Supplier<Pose2d> pose) { this.pose = pose; return this; }
        /** Its field-relative linear velocity, m/s. Defaults to zero, which leaves the gate's speed check to the pose. */
        public Wiring velocity(Supplier<Translation2d> velocity) { this.velocity = velocity; return this; }
        /** Its yaw rate, rad/s. Defaults to zero. */
        public Wiring yawRate(DoubleSupplier yawRate) { this.yawRate = yawRate; return this; }
        /** Which targets are allowed and preferred, asked every loop. Defaults to any. */
        public Wiring query(Supplier<TargetSelector.Query> query) { this.query = query; return this; }
        /** Whether the placing mechanism is at its goal. Defaults to always. */
        public Wiring mechanismReady(BooleanSupplier ready) { this.mechanismReady = ready; return this; }
        /** Whether a piece is held, as {@code Possession.holding()} says. Required. */
        public Wiring holding(BooleanSupplier holding) { this.holding = holding; return this; }
        /** Sends the drivetrain to a pose. Required. */
        public Wiring driveTo(Consumer<Pose2d> driveTo) { this.driveTo = driveTo; return this; }
        /** Sets whether the mechanism is releasing. Required. */
        public Wiring release(Consumer<Boolean> release) { this.release = release; return this; }
        /** The clock, s. Defaults to {@code Timer.getTimestamp()}; a test gives its own. */
        public Wiring clock(DoubleSupplier clock) { this.clock = clock; return this; }
        /** The mechanisms the command takes: the drivetrain and the placing mechanism. */
        public Wiring requiring(Mechanism... requirements) {
            this.requirements = requirements == null ? new Mechanism[0] : requirements.clone();
            return this;
        }

        private void check() {
            StringBuilder missing = new StringBuilder();
            if (pose == null) missing.append(" pose");
            if (holding == null) missing.append(" holding");
            if (driveTo == null) missing.append(" driveTo");
            if (release == null) missing.append(" release");
            if (velocity == null || yawRate == null || query == null || mechanismReady == null || clock == null) {
                missing.append(" (a supplier was set to null)");
            }
            if (missing.length() > 0) {
                throw new IllegalArgumentException("a scoring command needs:" + missing);
            }
        }
    }

    /**
     * One scoring attempt. Starts the scorer when the command starts, so the same command can be
     * bound to a button and run again; ends when {@link Scorer#outcome()} is anything but
     * {@code RUNNING}.
     */
    public static CatalystCommand score(Wiring w) {
        if (w == null) {
            throw new IllegalArgumentException("score needs its wiring");
        }
        w.check();
        Scorer scorer = w.scorer;
        Runnable loop = () -> {
            Scorer.Step step = scorer.update(w.clock.getAsDouble(), w.pose.get(), w.velocity.get(),
                    w.yawRate.getAsDouble(), w.query.get(), w.mechanismReady.getAsBoolean(),
                    w.holding.getAsBoolean());
            step.driveGoal().ifPresent(w.driveTo);
            w.release.accept(step.release());
        };
        return Commands.run(loop, w.requirements)
                .untilTrue(() -> scorer.outcome().finished())
                .beforeStarting(() -> scorer.start(w.clock.getAsDouble()))
                .finallyDo(() -> w.release.accept(false))
                .withName("Placement.Score");
    }
}
