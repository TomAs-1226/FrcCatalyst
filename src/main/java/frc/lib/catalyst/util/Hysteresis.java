package frc.lib.catalyst.util;

import org.wpilib.system.Timer;

/**
 * A Schmitt trigger for a noisy analog value: the output turns on when the value rises to or
 * above an upper threshold, turns off when the value falls to or below a lower threshold,
 * and holds its state while the value is between the two. Like {@link TimedBoolean}, a change
 * can be required to hold for a debounce time in its direction before the output believes it.
 *
 * <p>Example usage:
 * <pre>{@code
 * // A piece is present above 25 A of stator current, and gone again below 10 A
 * Hysteresis hasPiece = new Hysteresis(25.0, 10.0);
 *
 * // In periodic:
 * boolean present = hasPiece.update(motor.getStatorCurrent());
 *
 * // The same, but a spike must last 0.1 s, and a dip 0.2 s, before the output switches
 * Hysteresis debounced = new Hysteresis(25.0, 10.0, 0.1, 0.2);
 * }</pre>
 */
public class Hysteresis {

    private final double upperThreshold;
    private final double lowerThreshold;
    private final double riseDebounceSeconds;
    private final double fallDebounceSeconds;

    private boolean output = false;
    /** When the value last reached the upper threshold while the output was off, or NaN. */
    private double risingSince = Double.NaN;
    /** When the value last reached the lower threshold while the output was on, or NaN. */
    private double fallingSince = Double.NaN;

    /**
     * Create a hysteresis with no debounce: the output turns on as soon as the value reaches
     * the upper threshold and off as soon as it falls to or below the lower threshold.
     *
     * @param upperThreshold the value at or above which the output turns on
     * @param lowerThreshold the value at or below which the output turns off
     * @throws IllegalArgumentException if a threshold is not finite, or the upper threshold is
     *     not above the lower one
     */
    public Hysteresis(double upperThreshold, double lowerThreshold) {
        this(upperThreshold, lowerThreshold, 0.0, 0.0);
    }

    /**
     * Create a hysteresis with a debounce time in each direction.
     *
     * @param upperThreshold the value at or above which the output turns on
     * @param lowerThreshold the value at or below which the output turns off
     * @param riseDebounceSeconds how long the value must stay at or above the upper threshold
     *     before the output turns on
     * @param fallDebounceSeconds how long the value must stay at or below the lower threshold
     *     before the output turns off
     * @throws IllegalArgumentException if a threshold is not finite, the upper threshold is not
     *     above the lower one, or a debounce time is negative or not finite
     */
    public Hysteresis(double upperThreshold, double lowerThreshold, double riseDebounceSeconds,
            double fallDebounceSeconds) {
        requireFinite("upperThreshold", upperThreshold);
        requireFinite("lowerThreshold", lowerThreshold);
        if (!(upperThreshold > lowerThreshold)) {
            throw new IllegalArgumentException(
                    "upperThreshold must be above lowerThreshold, got upper=" + upperThreshold
                            + " lower=" + lowerThreshold);
        }
        this.upperThreshold = upperThreshold;
        this.lowerThreshold = lowerThreshold;
        this.riseDebounceSeconds = requireNonNegative("riseDebounceSeconds", riseDebounceSeconds);
        this.fallDebounceSeconds = requireNonNegative("fallDebounceSeconds", fallDebounceSeconds);
    }

    /**
     * Update with a new value at an explicit time.
     *
     * @param value the raw analog value
     * @param nowSeconds the current time in seconds
     * @return the output after this update
     */
    public boolean update(double value, double nowSeconds) {
        if (!output) {
            if (value < upperThreshold) {
                risingSince = Double.NaN; // the rise broke before it was held: wait for a new one
            } else {
                if (Double.isNaN(risingSince)) {
                    risingSince = nowSeconds;
                }
                if (nowSeconds - risingSince >= riseDebounceSeconds) {
                    switchTo(true);
                }
            }
        } else {
            if (value > lowerThreshold) {
                fallingSince = Double.NaN; // the fall broke before it was held: stay on
            } else {
                if (Double.isNaN(fallingSince)) {
                    fallingSince = nowSeconds;
                }
                if (nowSeconds - fallingSince >= fallDebounceSeconds) {
                    switchTo(false);
                }
            }
        }
        return output;
    }

    /**
     * Update with a new value, timed by the robot clock.
     *
     * @param value the raw analog value
     * @return the output after this update
     */
    public boolean update(double value) {
        return update(value, Timer.getTimestamp());
    }

    /** @return the output as of the last update */
    public boolean get() {
        return output;
    }

    /** Turn the output off and forget any change that was being debounced. */
    public void reset() {
        switchTo(false);
    }

    /**
     * Set the output and clear both debounce watches, so the next change in either direction
     * has to be held for its own debounce time from when it starts.
     */
    private void switchTo(boolean on) {
        output = on;
        risingSince = Double.NaN;
        fallingSince = Double.NaN;
    }

    private static void requireFinite(String what, double value) {
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException(what + " must be finite, got " + value);
        }
    }

    private static double requireNonNegative(String what, double value) {
        if (!(value >= 0.0) || Double.isInfinite(value)) {
            throw new IllegalArgumentException(what + " must be finite and >= 0, got " + value);
        }
        return value;
    }
}
