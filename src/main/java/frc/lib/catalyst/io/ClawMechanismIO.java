package frc.lib.catalyst.io;

/**
 * Hardware contract for a motor-driven claw / gripper.
 *
 * <p>Catalyst ships the interface and {@link ClawMechanismInputs} only. There is no default
 * implementation, and no stock mechanism accepts this interface yet: {@code ClawMechanism}
 * talks to its motors directly.
 */
public interface ClawMechanismIO {

    /** Fill {@code inputs} with the latest sensor state. */
    void updateInputs(ClawMechanismInputs inputs);

    /** Command an open-loop duty cycle in [-1, 1]. Positive = close, negative = open by convention. */
    void setPercent(double percent);

    /** Command an open-loop voltage. Positive = close, negative = open by convention. */
    void setVoltage(double volts);

    /** Neutral / coast / brake — the mechanism's current configuration determines which. */
    void stop();
}
