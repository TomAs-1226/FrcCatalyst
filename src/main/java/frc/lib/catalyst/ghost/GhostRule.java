package frc.lib.catalyst.ghost;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Function;
import java.util.function.Supplier;
import java.util.function.UnaryOperator;

/**
 * What has to be true before a recorded action runs again, and what the robot does meanwhile.
 *
 * <p>A recording says where the driver shot. It cannot say that the flywheel is at speed today, so a
 * shot asks:
 * <pre>{@code
 * .action("shoot", shooter.feed(), shot -> shot
 *         .onlyIf("has a piece", intake::hasPiece)
 *         .whenReady("shooter at speed", shooter::atSpeed)
 *         .aligned(0.05, 1.5)
 *         .facing(() -> vision.headingToGoal())
 *         .mustFinish())
 * }</pre>
 *
 * <p>A rule with a condition holds the robot where the action was recorded until the condition is
 * met, and until an action the driver held has run for as long as they held it. When the robot was
 * still moving or turning as the action began, it is held where it came to rest during it. Leave the conditions off an action that is meant to start on the move.
 *
 * @since 2.5.0
 */
public final class GhostRule {

    /** The furthest a live target may move the robot from where it was driven, metres. */
    static final double MAX_CORRECTION_METERS = 0.5;
    /** The furthest a live target may turn the robot from how it was driven, degrees. */
    static final double MAX_CORRECTION_DEGREES = 25;

    final Map<String, BooleanSupplier> needs = new LinkedHashMap<>();
    final Map<String, BooleanSupplier> ready = new LinkedHashMap<>();
    double alignMeters = Double.NaN;
    double alignDegrees = Double.NaN;
    double patienceSeconds = 2.0;
    boolean mustFinish = false;
    /** The live target for a recorded pose, empty to keep the recorded one. Null when there is none. */
    Function<Pose2d, Optional<Pose2d>> live;

    GhostRule() {}

    /**
     * Skip the action when this is false, after a short look, for something waiting cannot fix: a
     * shot without a game piece.
     */
    public GhostRule onlyIf(String what, BooleanSupplier condition) {
        needs.put(Objects.requireNonNull(what), Objects.requireNonNull(condition));
        return this;
    }

    /**
     * Wait for this before starting the action, for something that is on its way: a flywheel spinning
     * up. The action is skipped, never forced, when the wait runs out; see {@link #patience}.
     */
    public GhostRule whenReady(String what, BooleanSupplier condition) {
        ready.put(Objects.requireNonNull(what), Objects.requireNonNull(condition));
        return this;
    }

    /** Wait until the robot is this close to its target pose before starting the action. */
    public GhostRule aligned(double meters, double degrees) {
        if (!(meters > 0) || !(degrees > 0)) {
            throw new IllegalArgumentException("an alignment tolerance must be positive");
        }
        alignMeters = meters;
        alignDegrees = degrees;
        return this;
    }

    /** The longest to wait for {@link #whenReady} and {@link #aligned}, seconds. 2 unless set. */
    public GhostRule patience(double seconds) {
        if (!(seconds >= 0)) {
            throw new IllegalArgumentException("patience cannot be negative");
        }
        patienceSeconds = seconds;
        return this;
    }

    /**
     * Turn to this field heading around the action instead of the recorded one: usually the heading
     * to the goal from a vision-corrected pose. Empty keeps the recorded heading, and so does an
     * answer more than 25 degrees from it.
     */
    public GhostRule facing(Supplier<Optional<Rotation2d>> heading) {
        Objects.requireNonNull(heading);
        live = recorded -> heading.get().map(h -> new Pose2d(recorded.getTranslation(), h));
        return this;
    }

    /**
     * Line up with this field pose around the action instead of the recorded one. Empty keeps the
     * recorded pose, and so does an answer more than 0.5 m or 25 degrees from it: the recording is
     * the plan, and vision finishes it.
     */
    public GhostRule liningUpWith(Supplier<Optional<Pose2d>> pose) {
        Objects.requireNonNull(pose);
        live = recorded -> pose.get();
        return this;
    }

    /**
     * Do not drive on before the action has ended by itself. Without this the robot leaves at the
     * moment the driver did, and a shot that takes longer than it did in simulation is still
     * happening when it goes.
     */
    public GhostRule mustFinish() {
        mustFinish = true;
        return this;
    }

    /** Whether the action waits for anything. */
    boolean gated() {
        return !needs.isEmpty() || !ready.isEmpty() || !Double.isNaN(alignMeters);
    }

    static GhostRule of(UnaryOperator<GhostRule> rule) {
        return Objects.requireNonNull(rule.apply(new GhostRule()));
    }

    /** The first of {@code conditions} that is not met, or null. */
    static String unmet(Map<String, BooleanSupplier> conditions) {
        for (Map.Entry<String, BooleanSupplier> c : conditions.entrySet()) {
            if (!c.getValue().getAsBoolean()) {
                return c.getKey();
            }
        }
        return null;
    }
}
