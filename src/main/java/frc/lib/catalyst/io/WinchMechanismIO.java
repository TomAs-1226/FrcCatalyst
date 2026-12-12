package frc.lib.catalyst.io;

/**
 * Hardware contract for a winch / climbing mechanism.
 *
 * <p>Catalyst ships the interface and {@link WinchMechanismInputs} only. There is no default
 * implementation, and no stock mechanism accepts this interface yet: {@code WinchMechanism}
 * talks to its motors directly.
 */
public interface WinchMechanismIO {

    /** Fill {@code inputs} with the latest sensor state. */
    void updateInputs(WinchMechanismInputs inputs);

    /** Command an open-loop duty cycle in [-1, 1]. Positive = extend. */
    void setPercent(double percent);

    /** Command an open-loop voltage. */
    void setVoltage(double volts);

    /** Seed the winch's extension reading to {@code meters} on the next loop. */
    void setExtension(double meters);

    /** Neutral / coast / brake — the mechanism's current configuration determines which. */
    void stop();
}
