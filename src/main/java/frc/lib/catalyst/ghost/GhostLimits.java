package frc.lib.catalyst.ghost;

/**
 * What the real robot can do. A simulation without tyre slip accelerates harder than carpet allows,
 * so a recorded drive is slowed down wherever it asks for more than this.
 *
 * @param maxSpeed        metres per second
 * @param maxAcceleration metres per second squared, braking and cornering included. Use a number the
 *                        robot holds with a tired battery, not its best one
 * @param maxAngularSpeed radians per second
 * @since 2.5.0
 */
public record GhostLimits(double maxSpeed, double maxAcceleration, double maxAngularSpeed) {

    /** A cautious acceleration for a robot that has not been measured. */
    public static final double DEFAULT_ACCELERATION = 6.0;

    public GhostLimits {
        if (!(maxSpeed > 0) || !(maxAcceleration > 0) || !(maxAngularSpeed > 0)
                || Double.isInfinite(maxSpeed + maxAcceleration + maxAngularSpeed)) {
            throw new IllegalArgumentException("every ghost limit must be positive and finite, got "
                    + maxSpeed + " m/s, " + maxAcceleration + " m/s^2, " + maxAngularSpeed + " rad/s");
        }
    }
}
