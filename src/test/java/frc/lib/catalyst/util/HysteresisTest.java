package frc.lib.catalyst.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Tests for Hysteresis on an explicit clock. */
class HysteresisTest {

    // --- argument validation ----------------------------------------------

    @Test
    void theUpperThresholdMustBeAboveTheLowerOne() {
        assertThrows(IllegalArgumentException.class, () -> new Hysteresis(0.5, 0.5));
        assertThrows(IllegalArgumentException.class, () -> new Hysteresis(0.0, 0.5));
        assertThrows(IllegalArgumentException.class, () -> new Hysteresis(Double.NaN, 0.0));
        assertThrows(IllegalArgumentException.class, () -> new Hysteresis(1.0, Double.NaN));
        assertThrows(IllegalArgumentException.class,
                () -> new Hysteresis(Double.POSITIVE_INFINITY, 0.0));
    }

    @Test
    void debounceTimesMustBeFiniteAndNotNegative() {
        assertThrows(IllegalArgumentException.class, () -> new Hysteresis(1.0, 0.0, -0.1, 0.0));
        assertThrows(IllegalArgumentException.class, () -> new Hysteresis(1.0, 0.0, 0.0, -0.1));
        assertThrows(IllegalArgumentException.class,
                () -> new Hysteresis(1.0, 0.0, Double.NaN, 0.0));
        assertThrows(IllegalArgumentException.class,
                () -> new Hysteresis(1.0, 0.0, 0.0, Double.POSITIVE_INFINITY));
    }

    // --- thresholds, no debounce ------------------------------------------

    @Test
    void itTurnsOnWhenTheValueRisesToTheUpperThreshold() {
        Hysteresis h = new Hysteresis(1.0, 0.0);
        assertFalse(h.update(0.5, 0.0));
        assertTrue(h.update(1.0, 0.1), "reaching the threshold exactly counts");
        assertTrue(h.get());
    }

    @Test
    void itTurnsOffWhenTheValueFallsToTheLowerThreshold() {
        Hysteresis h = new Hysteresis(1.0, 0.0);
        assertTrue(h.update(1.5, 0.0));
        assertTrue(h.update(0.5, 0.1), "between the thresholds the state holds");
        assertFalse(h.update(0.0, 0.2), "reaching the threshold exactly counts");
    }

    @Test
    void itHoldsStateBetweenTheThresholds() {
        Hysteresis h = new Hysteresis(1.0, 0.0);
        assertFalse(h.update(0.7, 0.0), "starts off, and the band does not turn it on");
        assertTrue(h.update(1.5, 0.1));
        assertTrue(h.update(0.7, 0.2));
        assertTrue(h.update(0.3, 0.3));
        assertFalse(h.update(0.0, 0.4));
        assertFalse(h.update(0.7, 0.5), "and once off, the band does not turn it back on");
    }

    // --- debounce, per direction -------------------------------------------

    @Test
    void aRiseMustHoldForTheRiseDebounce() {
        Hysteresis h = new Hysteresis(1.0, 0.0, 0.5, 0.0);
        assertFalse(h.update(1.5, 0.5), "0 s since the rise");
        assertFalse(h.update(1.5, 0.9), "0.4 s since the rise");
        assertTrue(h.update(1.5, 1.0), "0.5 s since the rise");
    }

    @Test
    void aRiseThatBreaksBeforeTheDebounceStartsOver() {
        Hysteresis h = new Hysteresis(1.0, 0.0, 0.5, 0.0);
        assertFalse(h.update(1.5, 0.0));
        assertFalse(h.update(0.5, 0.3), "the rise broke before it was held");
        assertFalse(h.update(1.5, 0.6), "a new rise starts its own timer");
        assertFalse(h.update(1.5, 1.0), "0.4 s into the new rise");
        assertTrue(h.update(1.5, 1.1), "0.5 s into the new rise");
    }

    @Test
    void aFallMustHoldForTheFallDebounce() {
        Hysteresis h = new Hysteresis(1.0, 0.0, 0.0, 0.5);
        assertTrue(h.update(1.5, 0.0));
        assertTrue(h.update(0.0, 0.5), "0 s at or below the lower threshold");
        assertTrue(h.update(0.0, 0.9), "0.4 s");
        assertFalse(h.update(0.0, 1.0), "0.5 s");
    }

    @Test
    void aFallThatBreaksBeforeTheDebounceKeepsTheOutputOn() {
        Hysteresis h = new Hysteresis(1.0, 0.0, 0.0, 0.5);
        assertTrue(h.update(1.5, 0.0));
        assertTrue(h.update(0.0, 0.5));
        assertTrue(h.update(0.5, 0.8), "the fall broke before it was held");
        assertTrue(h.update(0.0, 1.0), "a new fall starts its own timer");
        assertFalse(h.update(0.0, 1.5));
    }

    // --- debounce across switches -----------------------------------------

    @Test
    void aRiseRightAfterTurningOffWaitsForItsOwnDebounce() {
        // The value crosses the whole band in one step right after the output turned off. The
        // rise that turned it on earlier is over; this one must be held for the full debounce.
        Hysteresis h = new Hysteresis(0.5, 0.0, 1.0, 0.0);
        assertFalse(h.update(1.0, 0.0));
        assertTrue(h.update(1.0, 1.0));
        assertFalse(h.update(-1.0, 2.0));
        assertFalse(h.update(1.0, 3.0), "this rise only just began");
        assertFalse(h.update(1.0, 3.9));
        assertTrue(h.update(1.0, 4.0));
    }

    @Test
    void aFallRightAfterTurningOnWaitsForItsOwnDebounce() {
        Hysteresis h = new Hysteresis(0.5, 0.0, 0.0, 1.0);
        assertTrue(h.update(1.0, 0.0));
        assertTrue(h.update(-1.0, 1.0));
        assertFalse(h.update(-1.0, 2.0));
        assertTrue(h.update(1.0, 3.0));
        assertTrue(h.update(-1.0, 4.0), "this fall only just began");
        assertTrue(h.update(-1.0, 4.9));
        assertFalse(h.update(-1.0, 5.0));
    }

    // --- reset -------------------------------------------------------------

    @Test
    void resetTurnsTheOutputOff() {
        Hysteresis h = new Hysteresis(1.0, 0.0);
        assertTrue(h.update(1.5, 0.0));
        h.reset();
        assertFalse(h.get());
        assertFalse(h.update(0.5, 1.0), "the band does not turn it back on");
    }

    @Test
    void resetForgetsARiseThatWasBeingDebounced() {
        Hysteresis h = new Hysteresis(1.0, 0.0, 0.5, 0.0);
        assertFalse(h.update(1.5, 0.0));
        h.reset();
        assertFalse(h.update(1.5, 0.5), "the rise starts over after the reset");
        assertTrue(h.update(1.5, 1.0));
    }
}
