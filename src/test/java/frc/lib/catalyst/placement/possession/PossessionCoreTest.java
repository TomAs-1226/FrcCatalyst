package frc.lib.catalyst.placement.possession;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.placement.possession.PieceSignal.Role;
import frc.lib.catalyst.placement.possession.Possession.State;
import org.junit.jupiter.api.Test;

/**
 * Whole pick-up, carry, drop and release sequences, loop by loop at 20 ms with a made-up clock.
 * Each test is a way a single-boolean "has piece" has cost a match.
 */
class PossessionCoreTest {

    private static final double DT = 0.02;

    private double t;

    // A beam-break mechanism.
    private final PieceSignal.Binary beam = PieceSignal.beamBreak("beam", 0.04, 0.10);
    private final PossessionCore withBeam = new PossessionCore(beam);

    // A sensorless roller: 25 A, 80 rps free, loaded below 40 rps, 0.08 s debounce, 0.2 s blanking.
    private final PieceSignal.Current spike =
            PieceSignal.currentSpike("roller current", 25.0, 80.0, 0.5, 0.08, 0.20);
    private final PossessionCore sensorless = new PossessionCore(spike);

    // ------------------------------------------------------------------ beam break

    @Test
    void itStartsEmptyAndABlockedBeamConfirmsThePiece() {
        Possession p = beamLoops(10, false);
        assertEquals(State.EMPTY, p.state());
        assertFalse(p.degraded());
        assertEquals(0, p.acquisitions());

        p = beamLoops(2, true);
        assertEquals(State.EMPTY, p.state(), "the beam has not passed its own 0.04 s debounce yet");
        p = beamLoops(1, true);
        assertEquals(State.HELD, p.state(), "a trusted sensor confirms by itself, with no further dwell");
        assertTrue(p.holding());
        assertEquals(1, p.acquisitions());
        assertEquals(1.0, p.confidence(), 1e-12, "the only evidence says present");
        assertTrue(p.reason().contains("beam"), p.reason());
    }

    @Test
    void aChatteringBeamBreakDoesNotThrashPossession() {
        beamLoops(10, false);
        for (int i = 0; i < 100; i++) {
            Possession p = beamLoops(1, i % 2 == 0);
            assertEquals(State.EMPTY, p.state(), "a piece rattling past the beam is not possession, loop " + i);
        }
        assertEquals(0, withBeam.update(t).acquisitions(), "and it was never counted as a pickup");
    }

    @Test
    void aDropIsDetectedLatchedAndExplained() {
        beamLoops(10, false);
        beamLoops(5, true);
        assertEquals(State.HELD, withBeam.state());

        // Knocked out by a defender. Nobody commanded a release.
        Possession p = beamLoops(8, false);
        assertEquals(State.HELD, p.state(),
                "0.16 s clear: still inside the beam's debounce plus the absent dwell");
        p = beamLoops(4, false);
        assertEquals(State.LOST, p.state());
        assertFalse(p.holding());
        assertEquals(1, p.drops());
        assertTrue(p.reason().startsWith("dropped at t="), p.reason());
        assertTrue(p.reason().contains("beam"), p.reason());
        double droppedAt = withBeam.lastDropSeconds();
        assertTrue(droppedAt > t - 0.05 && droppedAt <= t, "the time of the drop is kept: " + droppedAt);

        p = beamLoops(100, false);
        assertEquals(State.LOST, p.state(), "latched: two seconds later it still says so");
        assertTrue(p.reason().startsWith("dropped at t="), "and still says when and why");
        assertEquals(1, p.drops(), "one drop, counted once");

        withBeam.acknowledgeLoss();
        assertEquals(State.EMPTY, beamLoops(1, false).state());
        assertEquals(droppedAt, withBeam.lastDropSeconds(), 0.0, "acknowledging keeps the record");
    }

    @Test
    void aBriefBeamDropoutIsNotADrop() {
        beamLoops(10, false);
        beamLoops(5, true);

        // The piece shifts in the rollers and uncovers the beam for 0.14 s.
        Possession p = beamLoops(7, false);
        assertEquals(State.HELD, p.state());
        p = beamLoops(20, true);
        assertEquals(State.HELD, p.state());
        assertEquals(0, p.drops());
        assertEquals(1, p.acquisitions(), "and it is the same piece, not a second pickup");
    }

    @Test
    void aLostPieceThatIsPickedUpAgainIsReacquired() {
        beamLoops(10, false);
        beamLoops(5, true);
        beamLoops(12, false);
        assertEquals(State.LOST, withBeam.state());

        Possession p = beamLoops(2, true);
        assertEquals(State.LOST, p.state(), "an unconfirmed glimpse does not clear the latch");
        p = beamLoops(1, true);
        assertEquals(State.HELD, p.state());
        assertEquals(2, p.acquisitions());
        assertEquals(1, p.drops());
        assertTrue(p.reason().startsWith("re-acquired"), p.reason());
    }

    @Test
    void releaseThenReacquireCountsNoDrop() {
        beamLoops(10, false);
        beamLoops(5, true);

        withBeam.commandRelease();
        Possession p = beamLoops(1, true);
        assertEquals(State.RELEASING, p.state(), "the caller said so, and the piece is still there");
        assertTrue(p.holding(), "an ejecting piece is still in the mechanism until it is seen to leave");

        p = beamLoops(9, false);
        assertEquals(State.RELEASING, p.state(), "clear for 0.16 s: not yet certain it is gone");
        p = beamLoops(2, false);
        assertEquals(State.EMPTY, p.state(), "clear for the beam's debounce and then the absent dwell");
        assertEquals(0, p.drops(), "a commanded release is not a drop");
        assertTrue(p.reason().startsWith("released"), p.reason());

        p = beamLoops(10, false);
        assertEquals(State.EMPTY, p.state(), "still ejecting with nothing held: stays empty");

        withBeam.commandIntake();
        p = beamLoops(5, true);
        assertEquals(State.HELD, p.state());
        assertEquals(2, p.acquisitions());
        assertEquals(0, p.drops());
    }

    @Test
    void aPieceThatWillNotLeaveStaysReleasing() {
        beamLoops(10, false);
        beamLoops(5, true);
        withBeam.commandRelease();

        Possession p = beamLoops(150, true);
        assertEquals(State.RELEASING, p.state(), "three seconds of ejecting and the beam still sees it");
        assertTrue(p.reason().contains("still seen by beam"), p.reason());
        assertTrue(p.secondsInState() > 2.9, "long enough for the caller to notice: " + p.secondsInState());

        withBeam.commandIdle();
        p = beamLoops(1, true);
        assertEquals(State.HELD, p.state(), "giving up on the release leaves the piece where it is");
        assertEquals(1, p.acquisitions(), "and it is not a new pickup");
    }

    @Test
    void commandingAReleaseWhileEmptyStaysEmpty() {
        beamLoops(10, false);
        withBeam.commandRelease();
        Possession p = beamLoops(20, false);
        assertEquals(State.EMPTY, p.state());
        assertEquals("release commanded, nothing held", p.reason());
    }

    // ------------------------------------------------------------------ sensorless

    @Test
    void theInrushSpikeAtMotorStartIsNotCountedAsAPiece() {
        sensorless.commandIntake();
        double start = t;
        for (int i = 0; i < 50; i++) {
            double elapsed = t - start;
            // 60 A for 0.2 s while the roller climbs to free speed in 0.25 s.
            spike.update(t, 1.0, elapsed < 0.2 ? 60.0 : 8.0, 80.0 * Math.min(1.0, elapsed / 0.25));
            Possession p = sensorless.update(t);
            assertEquals(State.EMPTY, p.state(), "spinning up is not a pickup, t=" + t);
            t += DT;
        }
        assertEquals(0, sensorless.update(t - DT).acquisitions());
    }

    @Test
    void aSensorlessPickupIsAcquiringThenHeldAfterTheDwell() {
        sensorless.commandIntake();
        rollerLoops(25, 1.0, 8.0, 80.0);
        assertEquals(State.EMPTY, sensorless.state());

        Possession p = rollerLoops(4, 1.0, 45.0, 20.0);
        assertEquals(State.EMPTY, p.state(), "the signal has not passed its own debounce");
        p = rollerLoops(1, 1.0, 45.0, 20.0);
        assertEquals(State.ACQUIRING, p.state(), "evidence, but not for the dwell time yet");
        assertFalse(p.holding());
        p = rollerLoops(3, 1.0, 45.0, 20.0);
        assertEquals(State.HELD, p.state(), "sensorless evidence alone may confirm a pickup");
        assertEquals(1, p.acquisitions());
    }

    @Test
    void aSensorlessPickupStaysHeldWhenTheCurrentFalls() {
        // The failure this class exists for: the piece seats, the roller drops to a holding
        // voltage, the current falls, and a naive detector says the piece is gone.
        sensorless.commandIntake();
        rollerLoops(25, 1.0, 8.0, 80.0);
        rollerLoops(10, 1.0, 45.0, 20.0);
        assertEquals(State.HELD, sensorless.state());

        sensorless.commandIdle();
        Possession p = rollerLoops(250, 0.1, 3.0, 0.0);
        assertEquals(State.HELD, p.state(), "five seconds at holding current and it is still held");
        assertEquals(0, p.drops());
        assertFalse(p.degraded(), "the signal is healthy; it just has nothing to say");
        assertTrue(p.reason().contains("remembered"), p.reason());
        assertEquals(0.5, p.confidence(), 1e-12, "a memory, and the confidence says so");

        p = rollerLoops(50, 0.0, 0.0, 0.0);
        assertEquals(State.HELD, p.state(), "motor off entirely: still held");
    }

    @Test
    void sensorlessEvidenceCountsOnlyWhileIntakeIsCommanded() {
        // A roller pushing against the bumper while idling, or stalling on an eject, draws the same
        // current as a pickup.
        rollerLoops(25, 1.0, 8.0, 80.0);
        Possession p = rollerLoops(50, 1.0, 45.0, 20.0);
        assertEquals(State.EMPTY, p.state(), "no intake commanded, so a current spike is not a piece");

        sensorless.commandIntake();
        p = rollerLoops(5, 1.0, 45.0, 20.0);
        assertEquals(State.HELD, p.state(), "the same evidence once intake is commanded");
    }

    @Test
    void aSensorlessReleaseCompletesOnTimeBecauseNothingCanWatchIt() {
        sensorless.seed(true);
        sensorless.commandRelease();

        Possession p = rollerLoops(20, -1.0, 10.0, 60.0);
        assertEquals(State.RELEASING, p.state(), "0.38 s of a 0.5 s eject");
        p = rollerLoops(6, -1.0, 10.0, 60.0);
        assertEquals(State.EMPTY, p.state(), "0.5 s of ejecting with nothing able to watch");
        assertEquals(0, p.drops());
        assertTrue(p.reason().contains("assumed gone"), p.reason());
    }

    @Test
    void aSensorlessReleaseWithdrawnEarlyKeepsThePiece() {
        sensorless.seed(true);
        rollerLoops(5, 0.0, 0.0, 0.0);

        sensorless.commandRelease();
        rollerLoops(5, -1.0, 10.0, 60.0);
        assertEquals(State.RELEASING, sensorless.state());

        // The driver let go of the eject button after a tenth of a second.
        sensorless.commandIdle();
        Possession p = rollerLoops(5, 0.0, 0.0, 0.0);
        assertEquals(State.HELD, p.state(), "an eject too short to finish has not emptied the robot");
        assertEquals(0, p.acquisitions(), "and putting it back is not a pickup");
    }

    @Test
    void aCurrentSpikeWhileEjectingDoesNotBringThePieceBack() {
        sensorless.seed(true);
        sensorless.commandRelease();
        rollerLoops(30, -1.0, 10.0, 60.0);
        assertEquals(State.EMPTY, sensorless.state());

        // Still ejecting, and the next piece on the floor jams against the reversed roller.
        Possession p = rollerLoops(50, -1.0, 45.0, 20.0);
        assertEquals(State.EMPTY, p.state());
        assertEquals(0, p.acquisitions());
    }

    // ------------------------------------------------------------------ preload

    @Test
    void aSeededPreloadIsHeldWithoutEvidence() {
        sensorless.seed(true);
        Possession p = rollerLoops(100, 0.0, 0.0, 0.0);
        assertEquals(State.HELD, p.state());
        assertEquals(0, p.acquisitions(), "a preload was placed, not picked up");
        assertEquals(2.0 - DT, p.secondsInState(), 1e-6, "in state since the first loop after seeding");
    }

    @Test
    void aSeededPreloadThatATrustedSensorCannotSeeIsReportedLost() {
        // The drive team forgot the preload. Better to hear it in the first quarter second of auto
        // than to drive to the goal with nothing.
        withBeam.seed(true);
        Possession p = beamLoops(8, false);
        assertEquals(State.HELD, p.state(), "the sensor gets its debounce and dwell first");
        p = beamLoops(6, false);
        assertEquals(State.LOST, p.state());
        assertEquals(1, p.drops());
    }

    @Test
    void seedingEmptyClearsALatchedLoss() {
        beamLoops(10, false);
        beamLoops(5, true);
        beamLoops(12, false);
        assertEquals(State.LOST, withBeam.state());

        withBeam.seed(false);
        assertEquals(State.EMPTY, beamLoops(1, false).state());
    }

    // ------------------------------------------------------------------ unhealthy sensors

    @Test
    void whenEverySignalIsUnhealthyTheStateIsRetainedAndFlagged() {
        beamLoops(10, false);
        beamLoops(5, true);
        assertEquals(State.HELD, withBeam.state());

        Possession p = null;
        for (int i = 0; i < 100; i++) {
            t += DT;
            beam.update(t, false, false);   // unplugged: reads "clear", flagged unhealthy
            p = withBeam.update(t);
            assertEquals(State.HELD, p.state(), "a dead sensor reading 'clear' must not drop the piece");
            assertTrue(p.degraded());
        }
        assertEquals(0, p.drops());
        assertEquals(0.5, p.confidence(), 1e-12);
        assertTrue(p.reason().contains("unknown") && p.reason().contains("HELD"), p.reason());

        p = beamLoops(5, true);
        assertEquals(State.HELD, p.state());
        assertFalse(p.degraded(), "plugged back in and settled");
        assertEquals(1, p.acquisitions(), "the same piece all along");
    }

    @Test
    void anEmptyRobotWithDeadSensorsStaysEmpty() {
        beamLoops(10, false);
        Possession p = null;
        for (int i = 0; i < 50; i++) {
            t += DT;
            beam.update(t, true, false);
            p = withBeam.update(t);
        }
        assertEquals(State.EMPTY, p.state(), "an unhealthy 'blocked' is no more believable than 'clear'");
        assertTrue(p.degraded());
    }

    @Test
    void aSensorThatComesBackSayingClearThenDropsThePiece() {
        beamLoops(10, false);
        beamLoops(5, true);
        for (int i = 0; i < 20; i++) {
            t += DT;
            beam.update(t, false, false);
            withBeam.update(t);
        }
        assertEquals(State.HELD, withBeam.state());

        Possession p = beamLoops(15, false);
        assertEquals(State.LOST, p.state(), "healthy again and it really is gone");
    }

    @Test
    void aStaleDistanceReadingNeitherDropsNorConfirms() {
        PieceSignal.Range tof = PieceSignal.distance("tof", 0.05, 0.02);
        PossessionCore core = new PossessionCore(tof);
        Possession p = null;
        for (int i = 0; i < 10; i++) {
            t += DT;
            tof.update(t, 0.03, t);
            p = core.update(t);
        }
        assertEquals(State.HELD, p.state());

        // The sensor drops off the bus. The API now returns a default "far" value with the
        // timestamp of the last frame that really arrived.
        double frozenAt = t;
        for (int i = 0; i < 100; i++) {
            t += DT;
            tof.update(t, 0.50, frozenAt);
            p = core.update(t);
            assertEquals(State.HELD, p.state(), "a stale 'far' reading is not a drop, t=" + t);
        }
        assertTrue(p.degraded(), "its only signal is unknown");
        assertEquals(0, p.drops());
    }

    @Test
    void oneHealthySignalIsEnoughToCarryOn() {
        PieceSignal.Binary a = PieceSignal.beamBreak("front beam", 0.0, 0.0);
        PieceSignal.Binary b = PieceSignal.beamBreak("rear beam", 0.0, 0.0);
        PossessionCore core = new PossessionCore(a, b);

        a.update(0.00, false, false);
        b.update(0.00, true);
        Possession p = core.update(0.00);
        assertEquals(State.HELD, p.state(), "the unknown signal is left out, the healthy one decides");
        assertFalse(p.degraded(), "degraded means all of them, not one");

        a.update(0.02, false, false);
        b.update(0.02, false);
        core.update(0.02);
        a.update(0.14, false, false);
        b.update(0.14, false);
        assertEquals(State.LOST, core.update(0.14).state());
    }

    // ------------------------------------------------------------------ fusion

    @Test
    void untrustedSignalsMustAgreeAndLastTheDwell() {
        PieceSignal.Binary left = PieceSignal.beamBreak("left", 0.0, 0.0).as(Role.SUPPORTING, 0.5);
        PieceSignal.Binary right = PieceSignal.beamBreak("right", 0.0, 0.0).as(Role.SUPPORTING, 0.5);
        PossessionCore core = new PossessionCore(left, right);

        left.update(0.00, true);
        right.update(0.00, false);
        Possession p = core.update(0.00);
        assertEquals(State.ACQUIRING, p.state(), "half the evidence is below the 0.6 threshold");
        assertEquals(0.5, p.confidence(), 1e-12);
        assertTrue(p.reason().contains("outweighed by right"), p.reason());

        left.update(1.00, true);
        right.update(1.00, false);
        assertEquals(State.ACQUIRING, core.update(1.00).state(), "and stays unconfirmed however long");

        left.update(1.02, true);
        right.update(1.02, true);
        assertEquals(State.ACQUIRING, core.update(1.02).state(), "agreeing now, dwell just started");
        left.update(1.06, true);
        right.update(1.06, true);
        assertEquals(State.ACQUIRING, core.update(1.06).state());
        left.update(1.08, true);
        right.update(1.08, true);
        p = core.update(1.08);
        assertEquals(State.HELD, p.state(), "agreeing for 0.06 s");
        assertEquals(1.0, p.confidence(), 1e-12);

        // One of them losing sight of a held piece is a dispute, not a drop.
        left.update(1.10, false);
        right.update(1.10, true);
        core.update(1.10);
        left.update(1.30, false);
        right.update(1.30, true);
        p = core.update(1.30);
        assertEquals(State.HELD, p.state());
        assertEquals(0.5, p.confidence(), 1e-12);

        left.update(1.32, false);
        right.update(1.32, false);
        core.update(1.32);
        left.update(1.42, false);
        right.update(1.42, false);
        assertEquals(State.LOST, core.update(1.42).state(), "both clear for the absent dwell");
    }

    @Test
    void aClearBeamOutweighsACurrentSpike() {
        // The roller is stalled against a field element. The beam where a held piece would sit is
        // clear, and it is the one that looks at the piece.
        PossessionCore core = new PossessionCore(beam, spike);
        core.commandIntake();
        Possession p = null;
        for (int i = 0; i < 25; i++) {
            t += DT;
            beam.update(t, false);
            spike.update(t, 1.0, 8.0, 80.0);
            p = core.update(t);
        }
        assertEquals(State.EMPTY, p.state());

        for (int i = 0; i < 50; i++) {
            t += DT;
            beam.update(t, false);
            spike.update(t, 1.0, 45.0, 20.0);
            p = core.update(t);
            assertNotEquals(State.HELD, p.state(), "current says yes, the trusted beam says no, t=" + t);
        }
        assertEquals(State.ACQUIRING, p.state(), "there is evidence, so it is worth saying so");
        assertEquals(0.6 / 1.6, p.confidence(), 1e-9);
    }

    @Test
    void aBeamBreakDropsAPieceTheCurrentSignalCannot() {
        // Beam and current together: the current confirms nothing by going quiet, but the beam
        // still catches the drop.
        PossessionCore core = new PossessionCore(beam, spike);
        core.commandIntake();
        Possession p = null;
        for (int i = 0; i < 10; i++) {
            t += DT;
            beam.update(t, true);
            spike.update(t, 1.0, 45.0, 20.0);
            p = core.update(t);
        }
        assertEquals(State.HELD, p.state());

        core.commandIdle();
        for (int i = 0; i < 50; i++) {
            t += DT;
            beam.update(t, true);
            spike.update(t, 0.1, 3.0, 0.0);
            p = core.update(t);
        }
        assertEquals(State.HELD, p.state(), "current quiet, beam still blocked");

        for (int i = 0; i < 12; i++) {
            t += DT;
            beam.update(t, false);
            spike.update(t, 0.1, 3.0, 0.0);
            p = core.update(t);
        }
        assertEquals(State.LOST, p.state());
    }

    @Test
    void secondsInStateRestartsOnEveryChange() {
        beamLoops(10, false);
        Possession p = beamLoops(3, true);
        assertEquals(State.HELD, p.state());
        assertEquals(0.0, p.secondsInState(), 1e-9);
        p = beamLoops(50, true);
        assertEquals(1.0, p.secondsInState(), 1e-6);
    }

    // ------------------------------------------------------------------ arguments

    @Test
    void badArgumentsAreRefusedWithTheValueInTheMessage() {
        assertTrue(assertThrows(IllegalArgumentException.class, () -> new PossessionCore())
                .getMessage().contains("at least one signal"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new PossessionCore(beam, null)).getMessage().contains("signal 1 is null"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new PossessionCore.Config(0.5, 0.06, 0.1, 0.5)).getMessage().contains("0.5"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new PossessionCore.Config(0.6, -1.0, 0.1, 0.5)).getMessage().contains("-1.0"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new PossessionCore((PossessionCore.Config) null, beam))
                .getMessage().contains("config"));
    }

    // ------------------------------------------------------------------ helpers

    private Possession beamLoops(int loops, boolean blocked) {
        Possession p = null;
        for (int i = 0; i < loops; i++) {
            t += DT;
            beam.update(t, blocked);
            p = withBeam.update(t);
        }
        return p;
    }

    private Possession rollerLoops(int loops, double command, double amps, double speed) {
        Possession p = null;
        for (int i = 0; i < loops; i++) {
            t += DT;
            spike.update(t, command, amps, speed);
            p = sensorless.update(t);
        }
        return p;
    }
}
