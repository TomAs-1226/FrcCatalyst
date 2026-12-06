package frc.lib.catalyst.placement.possession;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.placement.possession.PieceSignal.Presence;
import frc.lib.catalyst.placement.possession.PieceSignal.Role;
import org.junit.jupiter.api.Test;

/**
 * Each kind of signal fed loop by loop at 20 ms with the readings a real sensor produces when it
 * misbehaves: chatter, dropouts, frozen frames and a motor's inrush.
 */
class PieceSignalTest {

    private static final double DT = 0.02;

    private double t;

    // ------------------------------------------------------------------ beam break

    @Test
    void aBeamBreakIsUnknownUntilItHasHeldAValue() {
        // At boot nothing is known. Reporting "clear" from the first sample would let a sensor that
        // powers up low throw away a preload.
        PieceSignal.Binary beam = PieceSignal.beamBreak("beam", 0.04, 0.10);

        assertEquals(Presence.UNKNOWN, beam.presence(0.0), "never updated");
        beam.update(0.0, false);
        assertEquals(Presence.UNKNOWN, beam.presence(0.0), "one sample is not 0.10 s of clear");
        beam.update(0.08, false);
        assertEquals(Presence.UNKNOWN, beam.presence(0.08));
        beam.update(0.10, false);
        assertEquals(Presence.ABSENT, beam.presence(0.10), "clear for the whole fall debounce");
    }

    @Test
    void aChatteringBeamBreakNeverReportsPresent() {
        PieceSignal.Binary beam = PieceSignal.beamBreak("beam", 0.04, 0.10);
        feed(beam, 10, false);
        assertEquals(Presence.ABSENT, beam.presence(t));

        for (int i = 0; i < 100; i++) {
            t += DT;
            beam.update(t, i % 2 == 0);
            assertEquals(Presence.ABSENT, beam.presence(t),
                    "flipping every loop never lasts the 0.04 s rise debounce, loop " + i);
        }
    }

    @Test
    void aBeamBreakRisesAndFallsAfterItsOwnDebounceTimes() {
        PieceSignal.Binary beam = PieceSignal.beamBreak("beam", 0.04, 0.10);
        feed(beam, 10, false);

        feed(beam, 2, true);
        assertEquals(Presence.ABSENT, beam.presence(t), "blocked for 0.02 s only");
        feed(beam, 1, true);
        assertEquals(Presence.PRESENT, beam.presence(t), "blocked for 0.04 s");

        feed(beam, 5, false);
        assertEquals(Presence.PRESENT, beam.presence(t), "clear for 0.08 s, fall debounce is 0.10 s");
        feed(beam, 1, false);
        assertEquals(Presence.ABSENT, beam.presence(t), "clear for 0.10 s");
    }

    @Test
    void anUnhealthyBeamBreakIsUnknownAndMustSettleAgain() {
        PieceSignal.Binary beam = PieceSignal.beamBreak("beam", 0.04, 0.10);
        feed(beam, 10, true);
        assertEquals(Presence.PRESENT, beam.presence(t));

        t += DT;
        beam.update(t, true, false);
        assertEquals(Presence.UNKNOWN, beam.presence(t), "a disconnected sensor's value means nothing");

        t += DT;
        beam.update(t, true, true);
        assertEquals(Presence.UNKNOWN, beam.presence(t),
                "back for one loop: it has to hold the value before it is believed again");
        feed(beam, 2, true);
        assertEquals(Presence.PRESENT, beam.presence(t));
    }

    @Test
    void aSignalNobodyUpdatesGoesStale() {
        // The update call got dropped from the loop in a refactor. Without this the core would go
        // on reading "present" for the rest of the match.
        PieceSignal.Binary beam = PieceSignal.beamBreak("beam", 0.0, 0.0);
        beam.update(1.0, true);
        assertEquals(Presence.PRESENT, beam.presence(1.0));
        assertEquals(Presence.PRESENT, beam.presence(1.0 + PieceSignal.STALE_AFTER_SECONDS));
        assertEquals(Presence.UNKNOWN, beam.presence(1.0 + PieceSignal.STALE_AFTER_SECONDS + 0.02),
                "not updated for longer than the staleness limit");
    }

    @Test
    void aStallFlagMustPersistAndIsAcquireOnly() {
        PieceSignal.Binary stall = PieceSignal.stall("claw stall", 0.10);
        assertEquals(Role.ACQUIRE_ONLY, stall.role(), "a stall proves arrival, not continued presence");
        assertEquals(0.6, stall.weight(), 1e-12);

        feed(stall, 1, false);
        assertEquals(Presence.ABSENT, stall.presence(t), "no fall debounce: not stalled is immediate");
        feed(stall, 5, true);
        assertEquals(Presence.ABSENT, stall.presence(t), "stalled for 0.08 s of the 0.10 s required");
        feed(stall, 1, true);
        assertEquals(Presence.PRESENT, stall.presence(t));
    }

    // ------------------------------------------------------------------ distance

    @Test
    void aDistanceSensorUsesAThresholdWithHysteresis() {
        PieceSignal.Range tof = PieceSignal.distance("tof", 0.05, 0.02).debounce(0.0, 0.0);

        tof.update(0.00, 0.30);
        assertEquals(Presence.ABSENT, tof.presence(0.00));
        tof.update(0.02, 0.04);
        assertEquals(Presence.PRESENT, tof.presence(0.02), "below 0.05 m");
        tof.update(0.04, 0.06);
        assertEquals(Presence.PRESENT, tof.presence(0.04),
                "0.06 m is inside the hysteresis band, so a piece sitting on the threshold holds");
        tof.update(0.06, 0.08);
        assertEquals(Presence.ABSENT, tof.presence(0.06), "above 0.05 + 0.02 m");
        tof.update(0.08, 0.06);
        assertEquals(Presence.ABSENT, tof.presence(0.08), "and the band holds the other way too");
    }

    @Test
    void aDistanceSensorDebouncesLikeAnyOther() {
        PieceSignal.Range tof = PieceSignal.distance("tof", 0.05, 0.02);
        for (int i = 0; i < 10; i++) {
            t += DT;
            tof.update(t, 0.30);
        }
        assertEquals(Presence.ABSENT, tof.presence(t));

        t += DT;
        tof.update(t, 0.03);
        assertEquals(Presence.ABSENT, tof.presence(t), "one near frame is not 0.04 s");
        t += DT;
        tof.update(t, 0.03);
        t += DT;
        tof.update(t, 0.03);
        assertEquals(Presence.PRESENT, tof.presence(t));
    }

    @Test
    void oneBadDistanceFrameChangesNothing() {
        PieceSignal.Range tof = PieceSignal.distance("tof", 0.05, 0.02).debounce(0.0, 0.0);
        tof.update(0.00, 0.03);
        assertEquals(Presence.PRESENT, tof.presence(0.00));

        tof.update(0.02, Double.NaN);
        assertEquals(Presence.PRESENT, tof.presence(0.02), "NaN is not a reading; the last one stands");
        tof.update(0.04, 9.0);
        assertEquals(Presence.PRESENT, tof.presence(0.04),
                "9 m is outside the valid range, so it is a bad frame and not 'far away'");
        tof.update(0.06, -0.01);
        assertEquals(Presence.PRESENT, tof.presence(0.06), "negative distance is a bad frame");
        tof.update(0.08, Double.POSITIVE_INFINITY);
        assertEquals(Presence.PRESENT, tof.presence(0.08));
    }

    @Test
    void badDistanceFramesInARowMakeItUnknown() {
        PieceSignal.Range tof = PieceSignal.distance("tof", 0.05, 0.02).debounce(0.0, 0.0);
        tof.update(0.00, 0.03);

        for (t = 0.02; t < 0.11; t += DT) {
            tof.update(t, Double.NaN);
            assertEquals(Presence.PRESENT, tof.presence(t), "newest valid reading is still young, t=" + t);
        }
        tof.update(0.12, Double.NaN);
        assertEquals(Presence.UNKNOWN, tof.presence(0.12), "nothing valid for longer than 0.1 s");

        tof.update(0.14, 0.03);
        assertEquals(Presence.PRESENT, tof.presence(0.14), "a valid frame brings it back");
    }

    @Test
    void aStaleDistanceReadingBecomesUnknownEvenThoughItsValueLooksFine() {
        // The CAN device dropped off the bus and the API keeps returning the last frame. The value
        // is plausible; only its timestamp says it is old.
        PieceSignal.Range tof = PieceSignal.distance("tof", 0.05, 0.02).debounce(0.0, 0.0);
        tof.update(1.00, 0.03, 1.00);
        assertEquals(Presence.PRESENT, tof.presence(1.00));

        tof.update(1.06, 0.03, 1.00);
        assertEquals(Presence.PRESENT, tof.presence(1.06), "0.06 s old, limit is 0.1 s");
        tof.update(1.12, 0.03, 1.00);
        assertEquals(Presence.UNKNOWN, tof.presence(1.12), "the same frame, now 0.12 s old");
    }

    @Test
    void anOldFrameCannotOverwriteANewerOne() {
        PieceSignal.Range tof = PieceSignal.distance("tof", 0.05, 0.02).debounce(0.0, 0.0);
        tof.update(1.00, 0.03, 1.00);
        tof.update(1.02, 0.50, 0.90);
        assertEquals(Presence.PRESENT, tof.presence(1.02),
                "a late-arriving frame from before the newest one says nothing about now");
    }

    @Test
    void aDistanceSensorThatNeverGaveAValidReadingIsUnknown() {
        PieceSignal.Range tof = PieceSignal.distance("tof", 0.05, 0.02).debounce(0.0, 0.0);
        tof.update(0.0, Double.NaN);
        assertEquals(Presence.UNKNOWN, tof.presence(0.0));
    }

    // ------------------------------------------------------------------ current spike

    /** 25 A threshold, 80 rps free, loaded below half of that, 0.08 s debounce, 0.20 s blanking. */
    private static PieceSignal.Current spike(double blankingSeconds) {
        return PieceSignal.currentSpike("roller", 25.0, 80.0, 0.5, 0.08, blankingSeconds);
    }

    /** A motor starting from rest: 60 A for 0.2 s while the speed climbs to free speed in 0.25 s. */
    private boolean startMotorAndWatch(PieceSignal.Current signal) {
        boolean everPresent = false;
        double start = t;
        for (int i = 0; i < 25; i++) {
            double elapsed = t - start;
            double amps = elapsed < 0.2 ? 60.0 : 8.0;
            double speed = 80.0 * Math.min(1.0, elapsed / 0.25);
            signal.update(t, 1.0, amps, speed);
            everPresent |= signal.presence(t) == Presence.PRESENT;
            t += DT;
        }
        return everPresent;
    }

    @Test
    void theInrushSpikeAtMotorStartIsNotAPiece() {
        PieceSignal.Current blanked = spike(0.20);
        blanked.update(t, 0.0, 0.0, 0.0);
        t += DT;
        assertFalse(startMotorAndWatch(blanked),
                "60 A at low speed for the first 0.2 s is the motor spinning up, not a piece");
    }

    @Test
    void withoutBlankingTheSameInrushWouldHaveCounted() {
        // The control for the test above: the trace really does look like a piece.
        PieceSignal.Current unblanked = spike(0.0);
        unblanked.update(t, 0.0, 0.0, 0.0);
        t += DT;
        assertTrue(startMotorAndWatch(unblanked),
                "high current and low speed for over 0.08 s: indistinguishable without blanking");
    }

    @Test
    void currentAboveThresholdWithASpeedDipSustainedIsAPiece() {
        PieceSignal.Current signal = spike(0.20);
        runFree(signal, 25);
        assertEquals(Presence.ABSENT, signal.presence(t));

        for (int i = 0; i < 4; i++) {
            t += DT;
            signal.update(t, 1.0, 45.0, 20.0);
            assertEquals(Presence.ABSENT, signal.presence(t), "loaded for less than 0.08 s");
        }
        t += DT;
        signal.update(t, 1.0, 45.0, 20.0);
        assertEquals(Presence.PRESENT, signal.presence(t), "45 A at a quarter of free speed for 0.08 s");
    }

    @Test
    void highCurrentAtFullSpeedIsNotAPiece() {
        // Accelerating the robot sags the battery and rollers under load draw more; without a
        // speed dip that is not a piece.
        PieceSignal.Current signal = spike(0.20);
        runFree(signal, 25);
        for (int i = 0; i < 25; i++) {
            t += DT;
            signal.update(t, 1.0, 45.0, 78.0);
            assertEquals(Presence.ABSENT, signal.presence(t));
        }
    }

    @Test
    void aSpeedDipWithoutCurrentIsNotAPiece() {
        PieceSignal.Current signal = spike(0.20);
        runFree(signal, 25);
        for (int i = 0; i < 25; i++) {
            t += DT;
            signal.update(t, 1.0, 10.0, 20.0);
            assertEquals(Presence.ABSENT, signal.presence(t), "a brownout slows the roller too");
        }
    }

    @Test
    void aBumpShorterThanTheDebounceIsIgnored() {
        PieceSignal.Current signal = spike(0.20);
        runFree(signal, 25);
        for (int i = 0; i < 3; i++) {
            t += DT;
            signal.update(t, 1.0, 45.0, 20.0);
        }
        runFree(signal, 10);
        assertEquals(Presence.ABSENT, signal.presence(t), "a piece that bounced off the roller");
    }

    @Test
    void aStoppedMotorSeesNoPieceAndReversingBlanksAgain() {
        PieceSignal.Current signal = spike(0.20);
        runFree(signal, 25);
        for (int i = 0; i < 6; i++) {
            t += DT;
            signal.update(t, 1.0, 45.0, 20.0);
        }
        assertEquals(Presence.PRESENT, signal.presence(t));

        t += DT;
        signal.update(t, 0.0, 45.0, 0.0);
        assertEquals(Presence.ABSENT, signal.presence(t), "commanded off: whatever the current, no claim");

        // Reversed to eject: the reversal draws stall current at low speed, exactly like inrush.
        for (int i = 0; i < 9; i++) {
            t += DT;
            signal.update(t, -1.0, 60.0, 5.0);
            assertEquals(Presence.ABSENT, signal.presence(t), "inside the blanking after a reversal");
        }
    }

    @Test
    void aNonFiniteMotorReadingIsUnknown() {
        PieceSignal.Current signal = spike(0.20);
        runFree(signal, 5);
        t += DT;
        signal.update(t, 1.0, Double.NaN, 80.0);
        assertEquals(Presence.UNKNOWN, signal.presence(t));
        t += DT;
        signal.update(t, 1.0, 8.0, 80.0);
        assertNotEquals(Presence.PRESENT, signal.presence(t));
    }

    // ------------------------------------------------------------------ roles and arguments

    @Test
    void directSensorsAreTrustedAndSensorlessOnesAreAcquireOnlyByDefault() {
        assertEquals(Role.TRUSTED, PieceSignal.beamBreak("b", 0, 0).role());
        assertEquals(Role.TRUSTED, PieceSignal.distance("d", 0.05, 0.01).role());
        assertEquals(Role.ACQUIRE_ONLY, spike(0.2).role());

        PieceSignal.Binary demoted = PieceSignal.beamBreak("entry beam", 0, 0).as(Role.SUPPORTING, 0.4);
        assertEquals(Role.SUPPORTING, demoted.role());
        assertEquals(0.4, demoted.weight(), 1e-12);
        assertEquals("entry beam", demoted.name());
    }

    @Test
    void badArgumentsAreRefusedWithTheValueInTheMessage() {
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> PieceSignal.beamBreak("beam", -0.5, 0.1)).getMessage().contains("-0.5"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> PieceSignal.beamBreak(" ", 0.0, 0.1)).getMessage().contains("name"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> PieceSignal.distance("tof", 0.0, 0.01)).getMessage().contains("0.0"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> PieceSignal.distance("tof", 0.05, 0.01).validRange(2.0, 1.0))
                .getMessage().contains("2.0 to 1.0"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> PieceSignal.currentSpike("r", 25, 80, 1.5, 0.08, 0.2))
                .getMessage().contains("1.5"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> PieceSignal.currentSpike("r", Double.NaN, 80, 0.5, 0.08, 0.2))
                .getMessage().contains("NaN"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> PieceSignal.beamBreak("beam", 0, 0).as(Role.TRUSTED, 0.0))
                .getMessage().contains("0.0"));
    }

    // ------------------------------------------------------------------ helpers

    private void feed(PieceSignal.Binary signal, int loops, boolean active) {
        for (int i = 0; i < loops; i++) {
            t += DT;
            signal.update(t, active);
        }
    }

    /** The roller spinning freely at full speed, long enough to be past any blanking. */
    private void runFree(PieceSignal.Current signal, int loops) {
        for (int i = 0; i < loops; i++) {
            t += DT;
            signal.update(t, 1.0, 8.0, 80.0);
        }
    }
}
