package frc.lib.catalyst.io;

/**
 * Hardware contract for a roller mechanism (intake, conveyor, indexer).
 *
 * <p>Catalyst ships the interface and {@link RollerMechanismInputs} only. There is no default
 * implementation, and no stock mechanism accepts this interface yet: {@code RollerMechanism}
 * talks to its motors directly.
 */
public interface RollerMechanismIO {

    /** Fill {@code inputs} with the latest sensor state. */
    void updateInputs(RollerMechanismInputs inputs);

    /** Command an open-loop duty cycle in [-1, 1]. */
    void setPercent(double percent);

    /** Command an open-loop voltage. */
    void setVoltage(double volts);

    /** Neutral / coast / brake — the mechanism's current configuration determines which. */
    void stop();
}
