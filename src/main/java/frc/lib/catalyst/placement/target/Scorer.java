package frc.lib.catalyst.placement.target;

import java.util.Locale;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * One scoring attempt, loop by loop: choose a target, approach it without scraping the structure,
 * wait for the release gate, release, and confirm the piece left before calling the target filled.
 *
 * <p>This is the loop the package's own sketch leaves to every team to write, with the parts that
 * are easy to get nearly right done once: a target switch resets the approach and the gate; from the
 * moment of release the target is locked, so the selector cannot move the robot off a target it is
 * releasing on; a target is marked filled only when the piece is seen to leave, not when the release
 * was asked for; and every way it ends is a distinct {@link Outcome}.
 *
 * <p>Pure logic like the rest of the package: the clock, the pose, the velocities and the two
 * booleans are arguments. {@link PlacementCommands#score} turns it into a command.
 *
 * <pre>{@code
 * Scorer scorer = new Scorer(selector, occupancy, gate, ApproachPlanner.Limits.of(0.45));
 *
 * scorer.start(now);                                   // once, when the attempt begins
 * Scorer.Step step = scorer.update(now, pose, fieldVelocity, yawRate,
 *         TargetSelector.Query.any().onlyLevel(level), elevator.atGoal(), intake.holding());
 * step.driveGoal().ifPresent(drive::driveTo);
 * if (step.release()) claw.eject();
 * if (step.outcome().finished()) ...                    // SCORED, or why not
 * }</pre>
 *
 * @since 2.5.0
 */
public final class Scorer {

    /** How an attempt stands. Everything but {@link #RUNNING} ends it. */
    public enum Outcome {
        /** Still approaching, waiting on the gate, or releasing. */
        RUNNING,
        /** The piece left on the chosen target, which is now marked filled. */
        SCORED,
        /** There was no piece to score when the attempt started or before it released. */
        NO_PIECE,
        /** No target was legal for the query, so there was nowhere to go. */
        NO_TARGET,
        /** The release was asked for and the piece was still held when it timed out. */
        JAMMED,
        /** The attempt ran past its time limit before releasing. */
        TIMED_OUT;

        /** True for every outcome that ends the attempt. */
        public boolean finished() {
            return this != RUNNING;
        }
    }

    /**
     * What to do this loop.
     *
     * @param outcome   how the attempt stands after this loop
     * @param driveGoal where the drivetrain should go, or empty to hold where it is
     * @param release   true while the mechanism should be releasing the piece
     * @param targetId  the target being scored on, or "" when there is none
     * @param phase     the approach phase: {@code PRE_ALIGN} until the robot is lined up
     * @param reason    one line for the log and the driver: the gate's blocker while it is closed
     */
    public record Step(Outcome outcome, Optional<Pose2d> driveGoal, boolean release, String targetId,
            ApproachPlanner.Phase phase, String reason) {}

    /** Time limits for an attempt. */
    public record Limits(double attemptSeconds, double releaseSeconds) {
        /** 8 s for the whole attempt, 1 s for the piece to leave once released. */
        public static Limits defaults() {
            return new Limits(8.0, 1.0);
        }

        public Limits {
            if (!(attemptSeconds > 0) || !(releaseSeconds > 0)) {
                throw new IllegalArgumentException("scoring time limits must be positive, got "
                        + attemptSeconds + " and " + releaseSeconds);
            }
        }
    }

    private final TargetSelector selector;
    private final TargetOccupancy occupancy;
    private final PlacementGate gate;
    private final ApproachPlanner.Limits approach;
    private final Limits limits;

    private double startedAt = Double.NaN;
    private ApproachPlanner.Phase phase = ApproachPlanner.Phase.PRE_ALIGN;
    private String releasingId = "";
    private Pose2d releasingPose;
    private double releasedAt = Double.NaN;
    private Outcome outcome = Outcome.RUNNING;
    private Step last;

    /** An attempt with {@link Limits#defaults()}. */
    public Scorer(TargetSelector selector, TargetOccupancy occupancy, PlacementGate gate,
            ApproachPlanner.Limits approach) {
        this(selector, occupancy, gate, approach, Limits.defaults());
    }

    /**
     * @param selector  chooses the target; this locks it while releasing and unlocks it after
     * @param occupancy where a scored target is marked filled; the selector's own
     * @param gate      decides when to release; reset on every new target
     * @param approach  the standoff and thresholds for {@link ApproachPlanner}
     * @param limits    how long the attempt and the release may take
     */
    public Scorer(TargetSelector selector, TargetOccupancy occupancy, PlacementGate gate,
            ApproachPlanner.Limits approach, Limits limits) {
        if (selector == null || occupancy == null || gate == null || approach == null || limits == null) {
            throw new IllegalArgumentException("a scorer needs a selector, occupancy, gate, approach limits and limits");
        }
        this.selector = selector;
        this.occupancy = occupancy;
        this.gate = gate;
        this.approach = approach;
        this.limits = limits;
    }

    /** Begin an attempt. Call once before the first {@link #update}; calling it again starts over. */
    public void start(double nowSeconds) {
        startedAt = nowSeconds;
        phase = ApproachPlanner.Phase.PRE_ALIGN;
        releasingId = "";
        releasingPose = null;
        releasedAt = Double.NaN;
        outcome = Outcome.RUNNING;
        last = null;
        gate.reset();
        selector.unlock();
    }

    /**
     * Decide this loop. Once the outcome is finished every later call returns the same step.
     *
     * @param nowSeconds     the same monotonic clock {@link #start} was given
     * @param robotPose      where the robot is
     * @param fieldVelocity  its linear velocity, m/s
     * @param yawRate        its angular velocity, rad/s
     * @param query          which targets are allowed and preferred
     * @param mechanismReady the mechanism that places the piece is at its goal
     * @param holding        a piece is in the mechanism, as {@code Possession.holding()} says
     */
    public Step update(double nowSeconds, Pose2d robotPose, Translation2d fieldVelocity, double yawRate,
            TargetSelector.Query query, boolean mechanismReady, boolean holding) {
        if (Double.isNaN(startedAt)) {
            throw new IllegalStateException("call start(now) before the first update");
        }
        if (outcome.finished()) {
            return last;
        }
        if (!releasingId.isEmpty()) {
            return releasing(nowSeconds, holding);
        }
        if (!holding) {
            return finish(Outcome.NO_PIECE, Optional.empty(), false, "", "no piece to score");
        }
        if (nowSeconds - startedAt > limits.attemptSeconds()) {
            return finish(Outcome.TIMED_OUT, Optional.empty(), false, selector.current().map(ScoringTarget::id).orElse(""),
                    String.format(Locale.ROOT, "no release in %.1f s: %s", limits.attemptSeconds(),
                            last == null ? "never had a target" : last.reason()));
        }

        TargetSelector.Selection pick = selector.select(nowSeconds, robotPose, fieldVelocity, query);
        if (!pick.hasTarget()) {
            return finish(Outcome.NO_TARGET, Optional.empty(), false, "", "no target: " + pick.reason());
        }
        if (pick.changed()) {
            phase = ApproachPlanner.Phase.PRE_ALIGN;
            gate.reset();
        }
        Pose2d goal = pick.target().robotPose();
        ApproachPlanner.Step step = ApproachPlanner.plan(phase, robotPose, goal, approach);
        phase = step.phase();
        PlacementGate.Verdict verdict = gate.update(nowSeconds, robotPose, fieldVelocity, yawRate, goal,
                mechanismReady, true);
        if (verdict.ready() && phase == ApproachPlanner.Phase.FINAL) {
            // From here the robot stays on this target whatever the selector would rather do.
            selector.lock(pick.target().id());
            releasingId = pick.target().id();
            releasingPose = goal;
            releasedAt = nowSeconds;
            return record(Outcome.RUNNING, Optional.of(goal), true, releasingId, "releasing on " + releasingId);
        }
        String why = phase == ApproachPlanner.Phase.PRE_ALIGN ? "lining up: " + step.reason() : verdict.reason();
        return record(Outcome.RUNNING, Optional.of(step.goal()), false, pick.target().id(), why);
    }

    private Step releasing(double now, boolean holding) {
        if (!holding) {
            occupancy.markFilled(releasingId, now);
            selector.unlock();
            return finish(Outcome.SCORED, Optional.of(releasingPose), false, releasingId,
                    String.format(Locale.ROOT, "scored on %s in %.2f s", releasingId, now - startedAt));
        }
        if (now - releasedAt > limits.releaseSeconds()) {
            selector.unlock();
            return finish(Outcome.JAMMED, Optional.of(releasingPose), false, releasingId,
                    String.format(Locale.ROOT, "still holding %.1f s after releasing on %s",
                            now - releasedAt, releasingId));
        }
        return record(Outcome.RUNNING, Optional.of(releasingPose), true, releasingId, "releasing on " + releasingId);
    }

    private Step finish(Outcome done, Optional<Pose2d> goal, boolean release, String id, String reason) {
        outcome = done;
        return record(done, goal, release, id, reason);
    }

    private Step record(Outcome now, Optional<Pose2d> goal, boolean release, String id, String reason) {
        last = new Step(now, goal, release, id, phase, reason);
        return last;
    }

    /** How the attempt stands: {@link Outcome#RUNNING} until it ends. */
    public Outcome outcome() {
        return outcome;
    }

    /** The last step returned, or null before the first update. */
    public Step last() {
        return last;
    }
}
