package frc.lib.catalyst.placement.target;

import java.util.List;
import java.util.Locale;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;

/**
 * May the robot let go of the piece now?
 *
 * <p>The usual answer is {@code distance < 3 cm}, checked once, and it drops pieces in three ways.
 * A single radius is either too loose across the scoring structure, where a peg is a few
 * centimetres wide, or too tight along the approach, where the bumpers stop the robot wherever
 * they touch. One sample inside the tolerance is also true of a robot sliding through it at speed.
 * And a "ready" computed once and kept in a field is still true after the loop that computed it
 * has stalled. This gate is the same check done properly:
 *
 * <ul>
 *   <li>The position error is split along the target pose's heading (the approach axis) and across
 *       it, each with its own tolerance; the lateral one is usually much the tighter.</li>
 *   <li>Every condition has to hold continuously for a dwell before the gate opens, and any one of
 *       them failing starts the dwell again.</li>
 *   <li>{@link #isReady(double)} stops being true once updates stop arriving.</li>
 *   <li>The answer names the <b>first</b> unmet condition, in a fixed order, so the driver and the
 *       log see one clear reason rather than a row of red lights.</li>
 * </ul>
 *
 * <h2>Blocker order</h2>
 *
 * <p>Conditions are checked in the order of {@link #BLOCKER_ORDER}, and {@link Verdict#blocker()}
 * is the first that fails: bad numbers first because nothing after them can be trusted, then the
 * piece, then where the robot is (across before along, since the lateral error is the one that
 * misses), then how it is moving, then the mechanism, and the dwell last because it is only
 * meaningful once everything else holds.
 *
 * <pre>{@code
 * PlacementGate gate = new PlacementGate();
 *
 * // every loop while scoring
 * PlacementGate.Verdict v = gate.update(now, pose, fieldVelocity, yawRate,
 *         target.robotPose(), elevator.atGoal(), claw.hasPiece());
 * if (v.ready()) {
 *     claw.release();
 * }
 * dashboard.put("Placement/Blocker", v.blocker());
 * }</pre>
 *
 * <p>Pure: no hardware, no clock. It qualifies a release; it never moves anything.
 *
 * @since 2.5.0
 */
public final class PlacementGate {

    /** A time, pose, velocity or yaw rate is NaN or infinite, or the time went backwards. */
    public static final String BLOCKER_BAD_INPUT = "bad input";
    /** {@code pieceHeld} is false: there is nothing to release. */
    public static final String BLOCKER_NO_PIECE = "no piece";
    /** Too far left or right of the target, across the approach axis. */
    public static final String BLOCKER_LATERAL = "lateral error";
    /** Too far short of or past the target, along the approach axis. */
    public static final String BLOCKER_ALONG = "along error";
    /** Not facing the way the target pose faces. */
    public static final String BLOCKER_HEADING = "heading error";
    /** Translating too fast. */
    public static final String BLOCKER_LINEAR_SPEED = "linear speed";
    /** Rotating too fast. */
    public static final String BLOCKER_ANGULAR_SPEED = "angular speed";
    /** {@code mechanismReady} is false. */
    public static final String BLOCKER_MECHANISM = "mechanism not ready";
    /** Everything holds, but not yet for the whole dwell. */
    public static final String BLOCKER_SETTLING = "settling";

    /** Every blocker, in the order the conditions are checked. */
    public static final List<String> BLOCKER_ORDER = List.of(
            BLOCKER_BAD_INPUT, BLOCKER_NO_PIECE, BLOCKER_LATERAL, BLOCKER_ALONG, BLOCKER_HEADING,
            BLOCKER_LINEAR_SPEED, BLOCKER_ANGULAR_SPEED, BLOCKER_MECHANISM, BLOCKER_SETTLING);

    private static final double EPS = 1e-9;

    /** Tunable limits. Every setter returns the config, and the gate copies it when built. */
    public static final class Config {
        double alongToleranceMeters = 0.05;
        double lateralToleranceMeters = 0.02;
        double headingToleranceRad = Math.toRadians(2.0);
        double maxLinearSpeed = 0.15;
        double maxAngularSpeed = 0.30;
        double dwellSeconds = 0.10;
        double maxAgeSeconds = 0.10;

        /**
         * How far the robot may be from the target along the approach axis and across it, m.
         * Defaults 0.05 along and 0.02 lateral.
         */
        public Config positionTolerance(double alongMeters, double lateralMeters) {
            alongToleranceMeters = positive("along tolerance, m", alongMeters);
            lateralToleranceMeters = positive("lateral tolerance, m", lateralMeters);
            return this;
        }

        /** How far the heading may be off, rad. Default 2 degrees (0.035). */
        public Config headingTolerance(double radians) {
            headingToleranceRad = positive("heading tolerance, rad", radians);
            return this;
        }

        /** The fastest the robot may be moving, m/s and rad/s. Defaults 0.15 and 0.30. */
        public Config maxSpeed(double linearMetersPerSecond, double angularRadPerSecond) {
            maxLinearSpeed = positive("max linear speed, m/s", linearMetersPerSecond);
            maxAngularSpeed = positive("max angular speed, rad/s", angularRadPerSecond);
            return this;
        }

        /** How long every condition must hold before the gate opens, s. Default 0.10; 0 opens at once. */
        public Config dwell(double seconds) {
            if (!(seconds >= 0) || !Double.isFinite(seconds)) {
                throw new IllegalArgumentException("dwell must be finite and not negative seconds, got "
                        + seconds);
            }
            dwellSeconds = seconds;
            return this;
        }

        /**
         * How old the last update may be before a "ready" stops counting, s. Default 0.10, five
         * loops. A gap longer than this between two updates also restarts the dwell, since nothing
         * is known about the time in between.
         */
        public Config maxAge(double seconds) {
            maxAgeSeconds = positive("max age, s", seconds);
            return this;
        }

        private Config copy() {
            Config c = new Config();
            c.alongToleranceMeters = alongToleranceMeters;
            c.lateralToleranceMeters = lateralToleranceMeters;
            c.headingToleranceRad = headingToleranceRad;
            c.maxLinearSpeed = maxLinearSpeed;
            c.maxAngularSpeed = maxAngularSpeed;
            c.dwellSeconds = dwellSeconds;
            c.maxAgeSeconds = maxAgeSeconds;
            return c;
        }

        private static double positive(String name, double v) {
            if (!(v > 0) || !Double.isFinite(v)) {
                throw new IllegalArgumentException(name + " must be positive and finite, got " + v);
            }
            return v;
        }
    }

    /**
     * One update's answer. The errors are signed and are reported whether or not they are within
     * tolerance, so a dashboard can show how close the robot is; they are NaN when the inputs were
     * unusable.
     *
     * @param ready               release now
     * @param blocker             "" when ready, otherwise one of {@link PlacementGate#BLOCKER_ORDER}
     * @param reason              the blocker with its numbers, for the log; "ready" when ready
     * @param alongErrorMeters    robot minus target along the approach axis; negative is short
     * @param lateralErrorMeters  robot minus target across it; positive is left of the target
     * @param headingErrorRad     robot minus target heading, wrapped to -pi..pi
     * @param linearSpeed         m/s
     * @param angularSpeed        rad/s, not negative
     * @param stableSeconds       how long every condition has held; 0 when one does not
     */
    public record Verdict(boolean ready, String blocker, String reason, double alongErrorMeters,
            double lateralErrorMeters, double headingErrorRad, double linearSpeed, double angularSpeed,
            double stableSeconds) {}

    private static final Verdict NEVER_UPDATED = new Verdict(false, BLOCKER_BAD_INPUT, "no update yet",
            Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, 0.0);

    private final Config config;
    private double stableSince = Double.NaN;
    private double lastUpdate = Double.NaN;
    private Verdict last = NEVER_UPDATED;

    /** A gate with the default limits. */
    public PlacementGate() {
        this(new Config());
    }

    /** @param config the limits; copied, so later changes to it do not reach this gate */
    public PlacementGate(Config config) {
        if (config == null) {
            throw new IllegalArgumentException("a placement gate needs a config, got null");
        }
        this.config = config.copy();
    }

    /**
     * {@link #update(double, Pose2d, Translation2d, double, Pose2d, boolean, boolean)} for a robot
     * with no piece sensor: the piece is taken to be held.
     */
    public Verdict update(double nowSeconds, Pose2d robotPose, Translation2d fieldVelocity,
            double angularVelocityRadPerSec, Pose2d targetPose, boolean mechanismReady) {
        return update(nowSeconds, robotPose, fieldVelocity, angularVelocityRadPerSec, targetPose,
                mechanismReady, true);
    }

    /**
     * Judge this loop. Call it every loop while scoring; a loop that is skipped counts against
     * {@link Config#maxAge}.
     *
     * @param nowSeconds               any monotonic clock, s
     * @param robotPose                where the robot is
     * @param fieldVelocity            linear velocity, m/s; only its magnitude is used
     * @param angularVelocityRadPerSec yaw rate, rad/s
     * @param targetPose               where the robot must be, heading included; its heading is
     *                                 the approach axis, as in {@link ScoringTarget#robotPose()}
     * @param mechanismReady           the elevator, arm or whatever places the piece is at its goal
     * @param pieceHeld                there is a piece to release
     */
    public Verdict update(double nowSeconds, Pose2d robotPose, Translation2d fieldVelocity,
            double angularVelocityRadPerSec, Pose2d targetPose, boolean mechanismReady, boolean pieceHeld) {
        String bad = badInput(nowSeconds, robotPose, fieldVelocity, angularVelocityRadPerSec, targetPose);
        if (bad != null) {
            stableSince = Double.NaN;
            if (Double.isFinite(nowSeconds)) {
                lastUpdate = nowSeconds;
            }
            last = new Verdict(false, BLOCKER_BAD_INPUT, BLOCKER_BAD_INPUT + ": " + bad,
                    Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, 0.0);
            return last;
        }

        // A gap in the updates is a stretch nothing is known about, so stability cannot span it.
        if (nowSeconds - lastUpdate > config.maxAgeSeconds + EPS) {
            stableSince = Double.NaN;
        }
        lastUpdate = nowSeconds;

        double dx = robotPose.getX() - targetPose.getX();
        double dy = robotPose.getY() - targetPose.getY();
        double cos = targetPose.getRotation().getCos();
        double sin = targetPose.getRotation().getSin();
        double along = dx * cos + dy * sin;
        double lateral = -dx * sin + dy * cos;
        double heading = MathUtil.angleModulus(
                robotPose.getRotation().getRadians() - targetPose.getRotation().getRadians());
        double speed = Math.hypot(fieldVelocity.getX(), fieldVelocity.getY());
        double spin = Math.abs(angularVelocityRadPerSec);

        String blocker = null;
        String reason = null;
        if (!pieceHeld) {
            blocker = BLOCKER_NO_PIECE;
            reason = BLOCKER_NO_PIECE;
        } else if (Math.abs(lateral) > config.lateralToleranceMeters) {
            blocker = BLOCKER_LATERAL;
            reason = over(blocker, Math.abs(lateral), config.lateralToleranceMeters, "m");
        } else if (Math.abs(along) > config.alongToleranceMeters) {
            blocker = BLOCKER_ALONG;
            reason = over(blocker, Math.abs(along), config.alongToleranceMeters, "m");
        } else if (Math.abs(heading) > config.headingToleranceRad) {
            blocker = BLOCKER_HEADING;
            reason = over(blocker, Math.abs(heading), config.headingToleranceRad, "rad");
        } else if (speed > config.maxLinearSpeed) {
            blocker = BLOCKER_LINEAR_SPEED;
            reason = over(blocker, speed, config.maxLinearSpeed, "m/s");
        } else if (spin > config.maxAngularSpeed) {
            blocker = BLOCKER_ANGULAR_SPEED;
            reason = over(blocker, spin, config.maxAngularSpeed, "rad/s");
        } else if (!mechanismReady) {
            blocker = BLOCKER_MECHANISM;
            reason = BLOCKER_MECHANISM;
        }

        double stable = 0.0;
        if (blocker != null) {
            stableSince = Double.NaN;
        } else {
            if (Double.isNaN(stableSince)) {
                stableSince = nowSeconds;
            }
            stable = nowSeconds - stableSince;
            if (stable < config.dwellSeconds - EPS) {
                blocker = BLOCKER_SETTLING;
                reason = String.format(Locale.ROOT, "%s: stable for %.2f of %.2f s", BLOCKER_SETTLING, stable,
                        config.dwellSeconds);
            }
        }

        last = blocker == null
                ? new Verdict(true, "", "ready", along, lateral, heading, speed, spin, stable)
                : new Verdict(false, blocker, reason, along, lateral, heading, speed, spin, stable);
        return last;
    }

    /**
     * True when the last update said ready <b>and</b> it is recent enough to act on. Use this
     * rather than a stored {@link Verdict#ready()} anywhere the release is triggered from code that
     * does not itself call {@link #update} in the same loop.
     */
    public boolean isReady(double nowSeconds) {
        if (!last.ready() || !Double.isFinite(nowSeconds)) {
            return false;
        }
        double age = nowSeconds - lastUpdate;
        return age >= -EPS && age <= config.maxAgeSeconds + EPS;
    }

    /** The answer from the last {@link #update}; not ready before the first one. */
    public Verdict last() {
        return last;
    }

    /** Forget everything, for when the target changes or the piece has been released. */
    public void reset() {
        stableSince = Double.NaN;
        lastUpdate = Double.NaN;
        last = NEVER_UPDATED;
    }

    private String badInput(double nowSeconds, Pose2d robotPose, Translation2d fieldVelocity,
            double angularVelocityRadPerSec, Pose2d targetPose) {
        if (!Double.isFinite(nowSeconds)) {
            return "time is " + nowSeconds;
        }
        if (nowSeconds < lastUpdate) {
            return "time went backwards, " + lastUpdate + " to " + nowSeconds;
        }
        if (!ScoringTarget.isFinite(robotPose)) {
            return "robot pose is " + robotPose;
        }
        if (!ScoringTarget.isFinite(targetPose)) {
            return "target pose is " + targetPose;
        }
        if (fieldVelocity == null || !Double.isFinite(fieldVelocity.getX())
                || !Double.isFinite(fieldVelocity.getY())) {
            return "velocity is " + fieldVelocity;
        }
        if (!Double.isFinite(angularVelocityRadPerSec)) {
            return "angular velocity is " + angularVelocityRadPerSec;
        }
        return null;
    }

    private static String over(String what, double value, double limit, String unit) {
        return String.format(Locale.ROOT, "%s %.3f %s, limit %.3f", what, value, unit, limit);
    }
}
