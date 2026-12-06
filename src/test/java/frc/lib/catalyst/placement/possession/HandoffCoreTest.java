package frc.lib.catalyst.placement.possession;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.placement.possession.HandoffCore.Action;
import frc.lib.catalyst.placement.possession.HandoffCore.Phase;
import frc.lib.catalyst.placement.possession.HandoffCore.Step;
import frc.lib.catalyst.placement.possession.Possession.State;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Handoffs run loop by loop at 20 ms. Every step of every test is also checked against the two
 * promises that keep a piece off the floor: nothing is fed or reversed out of position, and once a
 * handoff has ended only passive actions come back.
 */
class HandoffCoreTest {

    private static final double DT = 0.02;

    /** Position 1 s, transfer 0.5 s, confirm 1 s, dwell 0.1 s, jam 0.4 s, gap 0.2 s, reseat 0.1 s. */
    private static HandoffCore.Config config(int maxRetries) {
        return new HandoffCore.Config(1.0, 0.5, 1.0, 0.10, 0.4, 0.2, 0.10, maxRetries);
    }

    private HandoffCore handoff = new HandoffCore(config(1));
    private double t;
    private final List<Phase> phases = new ArrayList<>();

    // ------------------------------------------------------------------ the happy path

    @Test
    void beforeItIsStartedItOnlyHoldsWhatIsHeld() {
        Step s = run(5, true, false, true, true);
        assertEquals(Phase.IDLE, s.phase());
        assertEquals(Action.HOLD, s.giver(), "the giver has a piece, so it keeps gripping it");
        assertEquals(Action.STOP, s.receiver(), "the receiver has nothing to grip");
        assertEquals(0, s.attempt());
        assertFalse(s.finished());
    }

    @Test
    void aHandoffPositionsFeedsConfirmsAndFinishes() {
        assertTrue(handoff.start());

        Step s = run(10, true, false, false, false);
        assertEquals(Phase.POSITIONING, s.phase());
        assertEquals(Action.HOLD, s.giver());
        assertEquals(Action.STOP, s.receiver());
        assertEquals(1, s.attempt());

        s = run(1, true, false, true, false);
        assertEquals(Phase.POSITIONING, s.phase(), "one of the two in position is not both");

        s = run(1, true, false, true, true);
        assertEquals(Phase.TRANSFERRING, s.phase());
        assertEquals(Action.FEED_OUT, s.giver());
        assertEquals(Action.FEED_IN, s.receiver());

        run(5, true, false, true, true);
        s = run(1, true, true, true, true);
        assertEquals(Phase.CONFIRMING, s.phase(), "the receiver has it");
        assertEquals(Action.FEED_OUT, s.giver(), "the giver still has it too: part-way across, keep feeding");
        assertEquals(Action.FEED_IN, s.receiver());

        run(2, true, true, true, true);
        s = run(1, false, true, true, true);
        assertEquals(Phase.CONFIRMING, s.phase(), "giver empty, but only just");
        assertEquals(Action.STOP, s.giver());
        assertEquals(Action.HOLD, s.receiver());

        s = run(3, false, true, true, true);
        assertEquals(Phase.CONFIRMING, s.phase(), "0.08 s of the 0.10 s dwell");
        s = run(1, false, true, true, true);
        assertEquals(Phase.DONE, s.phase());
        assertTrue(s.succeeded() && s.finished() && !s.failed());
        assertEquals(1, s.attempt());
        assertEquals("receiver holds, giver empty", s.reason());

        s = run(50, false, true, true, true);
        assertEquals(Phase.DONE, s.phase(), "it stays done until started again");
        assertEquals(Action.HOLD, s.receiver());
        assertEquals(List.of(Phase.POSITIONING, Phase.TRANSFERRING, Phase.CONFIRMING, Phase.DONE), phases);
    }

    @Test
    void theBriefMomentBetweenTheTwoSensorsIsNotALostPiece() {
        handoff.start();
        run(3, true, false, true, true);

        Step s = run(5, false, false, true, true);
        assertEquals(Phase.TRANSFERRING, s.phase(), "0.10 s with neither seeing it: it is in the gap");
        assertEquals(Action.FEED_OUT, s.giver(), "and stopping now is what would strand it there");

        run(1, false, true, true, true);
        s = run(6, false, true, true, true);
        assertEquals(Phase.DONE, s.phase());
    }

    @Test
    void aReceiverThatAlreadyHoldsThePieceIsConfirmedWithoutFeeding() {
        handoff.start();
        Step s = run(1, false, true, false, false);
        assertEquals(Phase.CONFIRMING, s.phase());
        s = run(6, false, true, false, false);
        assertEquals(Phase.DONE, s.phase(), "nothing to transfer, and no need to be in position for that");
        assertEquals(List.of(Phase.CONFIRMING, Phase.DONE), phases);
    }

    // ------------------------------------------------------------------ position

    @Test
    void itNeverFeedsUnlessBothAreInPosition() {
        // The arm bounces on arrival. Every step is checked by run(); this just drives the bounce.
        handoff.start();
        boolean fedAtAll = false;
        for (int i = 0; i < 40; i++) {
            boolean there = i % 3 != 0;
            Step s = run(1, true, false, there, true);
            fedAtAll |= s.giver() == Action.FEED_OUT;
            if (!there) {
                assertEquals(Action.HOLD, s.giver(), "out of position on loop " + i + ": hold, do not feed");
            }
        }
        assertTrue(fedAtAll, "it does feed on the loops where both are in position");
    }

    @Test
    void positionFlickerCannotKeepAHandoffAliveForever() {
        // Timeouts add up the time spent in a phase. If re-entering a phase reset its clock, an
        // arm oscillating around its setpoint would hold the handoff open for the rest of the match.
        handoff.start();
        Step s = null;
        for (int i = 0; i < 1000; i++) {
            s = run(1, true, false, i % 2 == 0, true);
            if (s.finished()) {
                break;
            }
        }
        assertEquals(Phase.TIMED_OUT, s.phase());
        assertTrue(t < 3.0, "ended by itself after " + t + " s");
    }

    @Test
    void neverReachingPositionTimesOutWithoutARetry() {
        handoff.start();
        Step s = run(50, true, false, false, true);
        assertEquals(Phase.POSITIONING, s.phase(), "0.98 s of the 1 s allowed");
        s = run(2, true, false, false, true);
        assertEquals(Phase.TIMED_OUT, s.phase());
        assertEquals(1, s.attempt(), "re-seating a piece does not move an arm, so there is no retry");
        assertEquals(Action.HOLD, s.giver(), "the giver still has the piece and keeps it");
        assertEquals(List.of(Phase.POSITIONING, Phase.TIMED_OUT), phases);
    }

    @Test
    void timeBeforeTheStartDoesNotCountAgainstIt() {
        run(1, true, false, false, false);
        t = 100.0;
        handoff.start();
        Step s = run(1, true, false, false, false);
        assertEquals(Phase.POSITIONING, s.phase(), "100 s of sitting idle is not 100 s of positioning");
        s = run(10, true, false, false, false);
        assertEquals(Phase.POSITIONING, s.phase());
    }

    // ------------------------------------------------------------------ failures and retries

    @Test
    void aReceiverThatNeverConfirmsIsRetriedOnceThenGivenUp() {
        handoff.start();
        Step s = runUntilFinished(true, false);

        assertEquals(Phase.TIMED_OUT, s.phase());
        assertEquals(2, s.attempt());
        assertTrue(s.failed());
        assertTrue(s.reason().contains("gave up after 2 attempts"), s.reason());
        assertEquals(List.of(Phase.TRANSFERRING, Phase.RESEATING, Phase.POSITIONING,
                Phase.TRANSFERRING, Phase.TIMED_OUT), phases);
        assertTrue(t > 1.0 && t < 1.3, "two 0.5 s feeds and a 0.1 s re-seat, took " + t);
        assertEquals(Action.HOLD, s.giver(), "the giver never let go, so it keeps the piece");
        assertEquals(Action.STOP, s.receiver());
    }

    @Test
    void reseatingReversesBothMechanisms() {
        handoff.start();
        Step s = null;
        for (int i = 0; i < 100; i++) {
            s = run(1, true, false, true, true);
            if (s.phase() == Phase.RESEATING) {
                break;
            }
        }
        assertEquals(Phase.RESEATING, s.phase());
        assertEquals(Action.REVERSE, s.giver(), "pull the piece back into the giver");
        assertEquals(Action.REVERSE, s.receiver(), "and push it back out of the receiver");
        assertEquals(1, s.attempt(), "still the first attempt until the re-seat is over");
        assertTrue(s.reason().contains("attempt 1 failed"), s.reason());
    }

    @Test
    void withNoRetriesAllowedTheFirstFailureIsFinal() {
        handoff = new HandoffCore(config(0));
        handoff.start();
        Step s = runUntilFinished(true, false);
        assertEquals(Phase.TIMED_OUT, s.phase());
        assertEquals(1, s.attempt());
        assertFalse(phases.contains(Phase.RESEATING));
    }

    @Test
    void aRetryThatWorksEndsDone() {
        handoff.start();
        run(30, true, false, true, true);       // first attempt times out, re-seat begins
        assertTrue(phases.contains(Phase.RESEATING));
        run(10, true, false, true, true);       // re-seated and feeding again
        assertEquals(Phase.TRANSFERRING, handoff.phase());

        run(1, true, true, true, true);
        Step s = run(7, false, true, true, true);
        assertEquals(Phase.DONE, s.phase());
        assertEquals(2, s.attempt(), "it took the second attempt, and says so");
    }

    @Test
    void aPieceBridgingTheGapIsAJam() {
        handoff.start();
        run(2, true, false, true, true);
        Step s = runUntilFinished(true, true);

        assertEquals(Phase.JAMMED, s.phase());
        assertEquals(2, s.attempt(), "re-seated once, jammed again");
        assertTrue(s.reason().contains("both held the piece"), s.reason());
        assertEquals(Action.HOLD, s.giver(), "stop pushing: both just hold");
        assertEquals(Action.HOLD, s.receiver());
        assertEquals(List.of(Phase.TRANSFERRING, Phase.CONFIRMING, Phase.RESEATING, Phase.POSITIONING,
                Phase.TRANSFERRING, Phase.CONFIRMING, Phase.JAMMED), phases);
    }

    @Test
    void aPieceSeenByBothForAMomentIsNotAJam() {
        handoff.start();
        run(2, true, false, true, true);
        Step s = run(15, true, true, true, true);
        assertEquals(Phase.CONFIRMING, s.phase(), "0.28 s across both sensors: slow, but moving");
        s = run(7, false, true, true, true);
        assertEquals(Phase.DONE, s.phase());
        assertEquals(1, s.attempt());
    }

    @Test
    void aPieceLostMidTransferIsReportedAndNotRetried() {
        handoff.start();
        run(5, true, false, true, true);

        Step s = run(9, false, false, true, true);
        assertEquals(Phase.TRANSFERRING, s.phase(), "0.18 s in the gap, 0.2 s allowed");
        s = run(2, false, false, true, true);
        assertEquals(Phase.PIECE_LOST, s.phase());
        assertTrue(s.failed());
        assertEquals(1, s.attempt(), "there is nothing left to re-seat");
        assertEquals(Action.STOP, s.giver(), "nothing to hold, so stop rather than keep feeding air");
        assertEquals(Action.STOP, s.receiver());
    }

    @Test
    void startingWithNoPieceAnywhereIsAPieceLost() {
        handoff.start();
        Step s = run(15, false, false, true, true);
        assertEquals(Phase.PIECE_LOST, s.phase());
        assertFalse(phases.contains(Phase.TRANSFERRING), "and it never fed");
    }

    @Test
    void aReceiverThatLetsGoIsFedAgainAndTheDwellStartsOver() {
        handoff.start();
        run(2, true, false, true, true);
        run(1, true, true, true, true);
        Step s = run(4, false, true, true, true);
        assertEquals(Phase.CONFIRMING, s.phase(), "0.08 s into the dwell");

        s = run(1, true, false, true, true);
        assertEquals(Phase.TRANSFERRING, s.phase(), "the receiver's grip slipped and the giver has it back");
        assertEquals(Action.FEED_OUT, s.giver());

        run(1, true, true, true, true);
        s = run(4, false, true, true, true);
        assertEquals(Phase.CONFIRMING, s.phase(), "the earlier 0.08 s does not count toward this grip");
        s = run(2, false, true, true, true);
        assertEquals(Phase.DONE, s.phase());
    }

    @Test
    void aGripThatNeverSettlesTimesOutInsteadOfConfirmingForever() {
        // The giver's sensor flickers, so it is never "both" long enough to be a jam nor "receiver
        // only" long enough to be done.
        handoff.start();
        run(2, true, false, true, true);
        Step s = null;
        for (int i = 0; i < 1000; i++) {
            s = run(1, i % 2 == 0, true, true, true);
            if (s.finished()) {
                break;
            }
        }
        assertEquals(Phase.TIMED_OUT, s.phase());
        assertTrue(s.reason().contains("not confirmed"), s.reason());
        assertTrue(t < 3.0, "ended by itself after " + t + " s");
    }

    @Test
    void aReceiverSensorThatFlickersStillEnds() {
        // Holding, not holding, every loop: the handoff bounces between feeding and confirming and
        // must not be able to dodge both timeouts by never staying in either phase.
        handoff.start();
        Step s = null;
        for (int i = 0; i < 1000; i++) {
            s = run(1, true, i % 2 == 0, true, true);
            if (s.finished()) {
                break;
            }
        }
        assertTrue(s.failed(), "ended as a failure, not left running: " + s);
        assertEquals(2, s.attempt(), "after its one retry");
        assertTrue(t < 4.0, "ended by itself after " + t + " s");
    }

    // ------------------------------------------------------------------ abort

    @Test
    void anAbortMidTransferReturnsSafeActionsFromTheNextLoop() {
        handoff.start();
        Step s = run(5, true, false, true, true);
        assertEquals(Action.FEED_OUT, s.giver());

        handoff.abort();
        s = run(1, true, false, true, true);
        assertEquals(Phase.ABORTED, s.phase());
        assertTrue(s.failed());
        assertEquals(Action.HOLD, s.giver(), "the giver still has it and grips it");
        assertEquals(Action.STOP, s.receiver());

        s = run(100, true, false, true, true);
        assertEquals(Phase.ABORTED, s.phase(), "it does not resume by itself");
    }

    @Test
    void itCanBeAbortedInEveryPhaseAndStartedAgain() {
        // Positioning.
        handoff.start();
        run(2, true, false, false, false);
        handoff.abort();
        assertEquals(Phase.ABORTED, run(1, true, false, false, false).phase());

        // Confirming, with the piece across both.
        assertTrue(handoff.start(), "an ended handoff can be started again");
        run(2, true, false, true, true);
        assertEquals(Phase.CONFIRMING, run(1, true, true, true, true).phase());
        handoff.abort();
        Step s = run(1, true, true, true, true);
        assertEquals(Phase.ABORTED, s.phase());
        assertEquals(Action.HOLD, s.giver());
        assertEquals(Action.HOLD, s.receiver());

        // Re-seating.
        handoff.start();
        for (int i = 0; i < 100 && handoff.phase() != Phase.RESEATING; i++) {
            run(1, true, false, true, true);
        }
        assertEquals(Phase.RESEATING, handoff.phase());
        handoff.abort();
        s = run(1, true, false, true, true);
        assertEquals(Phase.ABORTED, s.phase());
        assertNotEquals(Action.REVERSE, s.giver());

        // And after all that, a clean handoff still works.
        handoff.start();
        run(2, true, false, true, true);
        run(1, true, true, true, true);
        s = run(7, false, true, true, true);
        assertEquals(Phase.DONE, s.phase());
        assertEquals(1, s.attempt(), "attempts are counted per handoff");
    }

    @Test
    void startIsIgnoredWhileRunningAndAbortIsIgnoredWhenNot() {
        handoff.abort();
        assertEquals(Phase.IDLE, run(1, true, false, true, true).phase(), "nothing to abort");

        assertTrue(handoff.start());
        run(5, true, false, true, true);
        assertFalse(handoff.start(), "a second start must not restart the timeouts");
        assertEquals(Phase.TRANSFERRING, handoff.phase());

        handoff.reset();
        Step s = run(1, true, false, true, true);
        assertEquals(Phase.IDLE, s.phase());
        assertEquals(0, s.attempt());
    }

    // ------------------------------------------------------------------ with real possession

    @Test
    void aWholeHandoffDrivenByTwoPossessionCores() {
        // A piece at x along the path: 0 is deep in the intake, 1 is seated in the claw. The intake
        // beam sees it below 0.5, the claw beam above 0.4, and it moves only while being fed.
        PieceSignal.Binary intakeBeam = PieceSignal.beamBreak("intake beam", 0.02, 0.04);
        PieceSignal.Binary clawBeam = PieceSignal.beamBreak("claw beam", 0.02, 0.04);
        PossessionCore intake = new PossessionCore(intakeBeam);
        PossessionCore claw = new PossessionCore(clawBeam);
        handoff = new HandoffCore();
        double x = 0.2;

        Step s = null;
        Possession inIntake = null;
        Possession inClaw = null;
        for (int i = 0; i < 400; i++) {
            t += DT;
            intakeBeam.update(t, x < 0.5);
            clawBeam.update(t, x > 0.4);
            inIntake = intake.update(t);
            inClaw = claw.update(t);
            if (i == 20) {
                assertEquals(State.HELD, inIntake.state());
                assertTrue(handoff.start());
            }
            boolean armsThere = i >= 40;
            s = handoff.update(t, inIntake.holding(), inClaw.holding(), armsThere, armsThere);
            check(s, armsThere);

            if (s.giver() == Action.FEED_OUT) {
                intake.commandRelease();
            } else {
                intake.commandIdle();
            }
            if (s.receiver() == Action.FEED_IN) {
                claw.commandIntake();
            } else {
                claw.commandIdle();
            }
            if (s.giver() == Action.FEED_OUT && s.receiver() == Action.FEED_IN && x < 0.9) {
                x += 0.05;
            }
            if (s.finished()) {
                break;
            }
        }

        assertEquals(Phase.DONE, s.phase(), s.reason());
        assertEquals(1, s.attempt());
        assertTrue(x > 0.85, "the piece was fed all the way home, x=" + x);
        assertEquals(State.HELD, inClaw.state());
        assertEquals(1, inClaw.acquisitions());
        assertEquals(State.EMPTY, inIntake.state());
        assertEquals(0, inIntake.drops(), "the intake released its piece; it did not drop it");
    }

    // ------------------------------------------------------------------ arguments

    @Test
    void badArgumentsAreRefusedWithTheValueInTheMessage() {
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new HandoffCore.Config(0.0, 0.5, 1.0, 0.1, 0.4, 0.2, 0.1, 1))
                .getMessage().contains("0.0"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new HandoffCore.Config(1.0, 0.5, 1.0, 0.1, 0.4, 0.2, 0.1, -2))
                .getMessage().contains("-2"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new HandoffCore.Config(1.0, 0.5, 0.2, 0.3, 0.4, 0.2, 0.1, 1))
                .getMessage().contains("no handoff could ever finish"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new HandoffCore(null)).getMessage().contains("config"));
    }

    // ------------------------------------------------------------------ helpers

    private Step run(int loops, boolean giverHolds, boolean receiverHolds, boolean giverInPosition,
            boolean receiverInPosition) {
        Step s = null;
        for (int i = 0; i < loops; i++) {
            t += DT;
            s = handoff.update(t, giverHolds, receiverHolds, giverInPosition, receiverInPosition);
            check(s, giverInPosition && receiverInPosition);
            if (phases.isEmpty() || phases.get(phases.size() - 1) != s.phase()) {
                phases.add(s.phase());
            }
        }
        return s;
    }

    private Step runUntilFinished(boolean giverHolds, boolean receiverHolds) {
        Step s = null;
        for (int i = 0; i < 1000; i++) {
            s = run(1, giverHolds, receiverHolds, true, true);
            if (s.finished()) {
                return s;
            }
        }
        throw new AssertionError("the handoff never ended; last step " + s);
    }

    /** The promises that hold on every loop of every handoff. */
    private static void check(Step s, boolean inPosition) {
        boolean moving = s.giver() == Action.FEED_OUT || s.giver() == Action.REVERSE
                || s.receiver() == Action.FEED_IN || s.receiver() == Action.REVERSE;
        if (!inPosition) {
            assertNotEquals(Phase.TRANSFERRING, s.phase(), "transferring out of position: " + s);
            assertFalse(moving, "moving the piece out of position: " + s);
        }
        if (s.finished() || s.phase() == Phase.IDLE) {
            assertFalse(moving, "an ended or idle handoff must only hold or stop: " + s);
        }
        assertNotEquals(Action.FEED_IN, s.giver(), "the giver never feeds in: " + s);
        assertNotEquals(Action.FEED_OUT, s.receiver(), "the receiver never feeds out: " + s);
    }
}
