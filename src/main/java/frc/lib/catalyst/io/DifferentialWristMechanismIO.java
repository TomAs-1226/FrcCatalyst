package frc.lib.catalyst.io;

/**
 * Hardware contract for a two-motor differential wrist.
 *
 * <p>Commands are expressed in per-motor mechanism rotations (after gearing).
 * Pitch and roll resolution is the mechanism's responsibility; the IO layer
 * just deals with the two physical motors.
 *
 * <p>Catalyst ships the interface and {@link DifferentialWristMechanismInputs} only. There is no default
 * implementation, and no stock mechanism accepts this interface yet: {@code DifferentialWristMechanism}
 * talks to its motors directly.
 */
public interface DifferentialWristMechanismIO {

    /** Fill {@code inputs} with the latest sensor state. */
    void updateInputs(DifferentialWristMechanismInputs inputs);

    /** Command Motion Magic position targets for the left and right motors, in mechanism rotations. */
    void setMotionMagicPositions(double leftRotations, double rightRotations);

    /** Command open-loop voltages for the left and right motors. */
    void setVoltages(double leftVolts, double rightVolts);

    /** Seed the encoder positions for both motors, in mechanism rotations. */
    void setEncoderPositions(double leftRotations, double rightRotations);

    /** Stop both motors. */
    void stop();
}
