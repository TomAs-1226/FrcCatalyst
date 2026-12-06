package frc.lib.catalyst.placement.target;

import java.util.Locale;
import org.wpilib.math.geometry.Pose2d;

/**
 * Which pose the drivetrain should be chasing on the way in to a scoring target.
 *
 * <p>A holonomic robot sent straight at a scoring pose from the side arrives sideways: it reaches
 * the structure while still half a robot off line and then scrapes along it, bumpers against the
 * face, with the piece dragging across whatever it was meant to land on. The fix every team
 * rediscovers is a two-step approach: line up at a pose backed off from the target, and only then
 * drive in along the target's own heading.
 *
 * <p>The two steps need hysteresis between them. With one threshold, a robot that is exactly on it
 * is told to go in, back out, and in again on alternate loops. So going in takes a tight lateral
 * error and being about at the standoff; backing out again takes a clearly worse lateral error or
 * being clearly further away.
 *
 * <pre>{@code
 * ApproachPlanner.Limits limits = ApproachPlanner.Limits.of(0.45);
 * ApproachPlanner.Phase phase = ApproachPlanner.Phase.PRE_ALIGN;   // a field; reset on a new target
 *
 * // every loop
 * ApproachPlanner.Step step = ApproachPlanner.plan(phase, pose, target.robotPose(), limits);
 * phase = step.phase();
 * driveTo(step.goal());
 * }</pre>
 *
 * <p>Static and pure: the only state is the phase, and the caller holds it.
 *
 * @since 2.5.0
 */
public final class ApproachPlanner {

    /** Which of the two poses to chase. */
    public enum Phase {
        /** Line up at the pose backed off from the target. */
        PRE_ALIGN,
        /** Drive in to the target itself. */
        FINAL
    }

    /**
     * When to go in and when to back out again.
     *
     * @param standoffMeters     how far the pre-align pose is backed off from the target, m
     * @param enterLateralMeters go in only when within this of the approach axis, m
     * @param exitLateralMeters  back out when further than this from it, m; at least the enter value
     * @param enterSlackMeters   go in only when within the standoff plus this of the target, m
     * @param exitSlackMeters    back out when beyond the standoff plus this, m; at least the enter value
     */
    public record Limits(double standoffMeters, double enterLateralMeters, double exitLateralMeters,
            double enterSlackMeters, double exitSlackMeters) {

        public Limits {
            requireNotNegative("standoff", standoffMeters);
            requirePositive("enter lateral", enterLateralMeters);
            requirePositive("exit lateral", exitLateralMeters);
            requirePositive("enter slack", enterSlackMeters);
            requirePositive("exit slack", exitSlackMeters);
            if (exitLateralMeters < enterLateralMeters) {
                throw new IllegalArgumentException("exit lateral must be at least enter lateral ("
                        + enterLateralMeters + " m), got " + exitLateralMeters);
            }
            if (exitSlackMeters < enterSlackMeters) {
                throw new IllegalArgumentException("exit slack must be at least enter slack ("
                        + enterSlackMeters + " m), got " + exitSlackMeters);
            }
        }

        /**
         * The usual limits for a standoff: go in within 5 cm of the axis and 10 cm of the standoff,
         * back out beyond 15 cm of the axis or 30 cm past the standoff.
         */
        public static Limits of(double standoffMeters) {
            return new Limits(standoffMeters, 0.05, 0.15, 0.10, 0.30);
        }

        private static void requirePositive(String name, double v) {
            if (!(v > 0) || !Double.isFinite(v)) {
                throw new IllegalArgumentException(name + " must be positive and finite metres, got " + v);
            }
        }

        private static void requireNotNegative(String name, double v) {
            if (!(v >= 0) || !Double.isFinite(v)) {
                throw new IllegalArgumentException(name + " must be finite and not negative metres, got " + v);
            }
        }
    }

    /**
     * One loop's answer.
     *
     * @param phase              which pose to chase; feed it back in as {@code previous} next loop
     * @param goal               that pose: the pre-align pose or the target
     * @param lateralErrorMeters the robot's offset across the approach axis, signed, positive left;
     *                           NaN when a pose was unusable
     * @param distanceMeters     straight-line distance from the robot to the target; NaN likewise
     * @param reason             one line for the log
     */
    public record Step(Phase phase, Pose2d goal, double lateralErrorMeters, double distanceMeters,
            String reason) {}

    private ApproachPlanner() {}

    /**
     * The target pose moved straight back by {@code standoffMeters} against its own heading, with
     * the heading unchanged: from here the robot reaches the target by driving forward only.
     *
     * @throws IllegalArgumentException when the standoff is negative or not finite
     */
    public static Pose2d preAlignPose(Pose2d targetPose, double standoffMeters) {
        if (!(standoffMeters >= 0) || !Double.isFinite(standoffMeters)) {
            throw new IllegalArgumentException("standoff must be finite and not negative metres, got "
                    + standoffMeters);
        }
        return new Pose2d(
                targetPose.getX() - standoffMeters * targetPose.getRotation().getCos(),
                targetPose.getY() - standoffMeters * targetPose.getRotation().getSin(),
                targetPose.getRotation());
    }

    /**
     * Decide which pose to chase this loop.
     *
     * @param previous   the phase from the last loop; null or {@link Phase#PRE_ALIGN} when starting
     *                   on a new target
     * @param robotPose  where the robot is
     * @param targetPose where it must end up, facing the way it scores
     * @param limits     the thresholds
     */
    public static Step plan(Phase previous, Pose2d robotPose, Pose2d targetPose, Limits limits) {
        if (limits == null) {
            throw new IllegalArgumentException("the approach planner needs limits, got null");
        }
        if (!ScoringTarget.isFinite(targetPose)) {
            throw new IllegalArgumentException("the approach planner needs a finite target pose, got "
                    + targetPose);
        }
        Pose2d preAlign = preAlignPose(targetPose, limits.standoffMeters());
        if (!ScoringTarget.isFinite(robotPose)) {
            // Backed off is the safe place to aim a robot that does not know where it is.
            return new Step(Phase.PRE_ALIGN, preAlign, Double.NaN, Double.NaN,
                    "robot pose is not finite; pre-aligning");
        }

        double dx = robotPose.getX() - targetPose.getX();
        double dy = robotPose.getY() - targetPose.getY();
        double lateral = -dx * targetPose.getRotation().getSin() + dy * targetPose.getRotation().getCos();
        double distance = Math.hypot(dx, dy);
        double off = Math.abs(lateral);

        if (previous == Phase.FINAL) {
            if (off > limits.exitLateralMeters()) {
                return new Step(Phase.PRE_ALIGN, preAlign, lateral, distance, String.format(Locale.ROOT,
                        "backing out: %.3f m off the axis, limit %.3f", off, limits.exitLateralMeters()));
            }
            double far = limits.standoffMeters() + limits.exitSlackMeters();
            if (distance > far) {
                return new Step(Phase.PRE_ALIGN, preAlign, lateral, distance, String.format(Locale.ROOT,
                        "backing out: %.3f m from the target, limit %.3f", distance, far));
            }
            return new Step(Phase.FINAL, targetPose, lateral, distance, "driving in");
        }

        if (off > limits.enterLateralMeters()) {
            return new Step(Phase.PRE_ALIGN, preAlign, lateral, distance, String.format(Locale.ROOT,
                    "pre-aligning: %.3f m off the axis, needs %.3f", off, limits.enterLateralMeters()));
        }
        double near = limits.standoffMeters() + limits.enterSlackMeters();
        if (distance > near) {
            return new Step(Phase.PRE_ALIGN, preAlign, lateral, distance, String.format(Locale.ROOT,
                    "pre-aligning: %.3f m from the target, needs %.3f", distance, near));
        }
        return new Step(Phase.FINAL, targetPose, lateral, distance, "lined up; driving in");
    }
}
