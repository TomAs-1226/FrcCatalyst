package frc.lib.catalyst.placement.target;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.placement.target.PlacementGate.Verdict;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * "May I release now?" on a made-up clock. The target faces +Y (90 degrees) throughout, so the
 * approach axis is Y and the lateral axis is X: a gate that measured in field axes instead of the
 * target's would fail these.
 */
class PlacementGateTest {

    private static final double DT = 0.02;
    private static final Translation2d STILL = new Translation2d(0, 0);
    private static final Pose2d TARGET = new Pose2d(2, 3, Rotation2d.fromDegrees(90));

    /** The robot displaced from the target by this much along the approach axis and to its left. */
    private static Pose2d offBy(double along, double left) {
        return new Pose2d(2 - left, 3 + along, Rotation2d.fromDegrees(90));
    }

    private static Verdict onTarget(PlacementGate gate, double now) {
        return gate.update(now, offBy(0, 0), STILL, 0, TARGET, true, true);
    }

    // --- dwell -------------------------------------------------------------

    @Test
    void aRobotOnTheTargetIsReadyOnlyAfterTheDwell() {
        PlacementGate gate = new PlacementGate();   // 0.10 s dwell

        Verdict first = onTarget(gate, 0.00);
        assertFalse(first.ready(), "one good sample is also what sliding through the tolerance looks like");
        assertEquals(PlacementGate.BLOCKER_SETTLING, first.blocker());
        assertEquals("settling: stable for 0.00 of 0.10 s", first.reason());

        assertFalse(onTarget(gate, 0.02).ready());
        assertFalse(onTarget(gate, 0.08).ready());

        Verdict settled = onTarget(gate, 0.10);
        assertTrue(settled.ready());
        assertEquals("", settled.blocker(), "no blocker when ready");
        assertEquals("ready", settled.reason());
        assertEquals(0.10, settled.stableSeconds(), 1e-9);
    }

    @Test
    void anyConditionFailingStartsTheDwellAgain() {
        PlacementGate gate = new PlacementGate();
        onTarget(gate, 0.00);
        onTarget(gate, 0.06);

        // One loop of the elevator dipping out of tolerance.
        Verdict dip = gate.update(0.08, offBy(0, 0), STILL, 0, TARGET, false, true);
        assertEquals(PlacementGate.BLOCKER_MECHANISM, dip.blocker());
        assertEquals(0.0, dip.stableSeconds(), "nothing is stable while a condition fails");

        assertFalse(onTarget(gate, 0.10).ready(), "0.10 s since the first good sample, but 0 s since the dip");
        assertFalse(onTarget(gate, 0.18).ready());
        assertTrue(onTarget(gate, 0.20).ready(), "a full dwell after it came good again");
    }

    @Test
    void withNoDwellAGoodSampleIsEnough() {
        PlacementGate gate = new PlacementGate(new PlacementGate.Config().dwell(0));
        assertTrue(onTarget(gate, 0.0).ready());
    }

    @Test
    void onceReadyItStaysReadyWhileEverythingHolds() {
        PlacementGate gate = new PlacementGate();
        for (int i = 0; i <= 5; i++) {
            onTarget(gate, i * DT);
        }
        for (int i = 6; i < 100; i++) {
            assertTrue(onTarget(gate, i * DT).ready(), "dropped out at loop " + i);
        }
    }

    // --- the conditions ----------------------------------------------------

    @Test
    void theLateralToleranceIsTighterThanTheOneAlongTheApproach() {
        PlacementGate gate = new PlacementGate(new PlacementGate.Config().dwell(0));   // 5 cm along, 2 cm lateral

        Verdict short4cm = gate.update(0.00, offBy(-0.04, 0), STILL, 0, TARGET, true, true);
        assertTrue(short4cm.ready(), "4 cm short along the approach is where the bumpers stopped it");
        assertEquals(-0.04, short4cm.alongErrorMeters(), 1e-9, "negative is short of the target");
        assertEquals(0.0, short4cm.lateralErrorMeters(), 1e-9);

        Verdict left4cm = gate.update(0.02, offBy(0, 0.04), STILL, 0, TARGET, true, true);
        assertFalse(left4cm.ready(), "the same 4 cm sideways misses the peg");
        assertEquals(PlacementGate.BLOCKER_LATERAL, left4cm.blocker());
        assertEquals(0.04, left4cm.lateralErrorMeters(), 1e-9, "positive is left of the target");
        assertEquals(0.0, left4cm.alongErrorMeters(), 1e-9);
        assertEquals("lateral error 0.040 m, limit 0.020", left4cm.reason());

        Verdict long6cm = gate.update(0.04, offBy(0.06, 0), STILL, 0, TARGET, true, true);
        assertEquals(PlacementGate.BLOCKER_ALONG, long6cm.blocker());
    }

    @Test
    void theBlockerIsTheFirstUnmetConditionInTheDocumentedOrder() {
        // Everything is wrong at once, and then one thing at a time is put right, in order. The
        // blocker has to walk down BLOCKER_ORDER without skipping or going back.
        PlacementGate gate = new PlacementGate();
        Translation2d fast = new Translation2d(1.0, 0);
        double t = 0;
        List<String> seen = new ArrayList<>();

        seen.add(gate.update(t += DT, new Pose2d(Double.NaN, 0, new Rotation2d(0)), fast, 5, TARGET, false, false).blocker());
        Pose2d wrong = new Pose2d(2 - 0.5, 3 + 0.5, Rotation2d.fromDegrees(120));
        seen.add(gate.update(t += DT, wrong, fast, 5, TARGET, false, false).blocker());
        seen.add(gate.update(t += DT, wrong, fast, 5, TARGET, false, true).blocker());
        Pose2d lateralFixed = new Pose2d(2, 3 + 0.5, Rotation2d.fromDegrees(120));
        seen.add(gate.update(t += DT, lateralFixed, fast, 5, TARGET, false, true).blocker());
        Pose2d alongFixed = new Pose2d(2, 3, Rotation2d.fromDegrees(120));
        seen.add(gate.update(t += DT, alongFixed, fast, 5, TARGET, false, true).blocker());
        seen.add(gate.update(t += DT, offBy(0, 0), fast, 5, TARGET, false, true).blocker());
        seen.add(gate.update(t += DT, offBy(0, 0), STILL, 5, TARGET, false, true).blocker());
        seen.add(gate.update(t += DT, offBy(0, 0), STILL, 0, TARGET, false, true).blocker());
        seen.add(gate.update(t += DT, offBy(0, 0), STILL, 0, TARGET, true, true).blocker());

        assertEquals(PlacementGate.BLOCKER_ORDER, seen);
        assertEquals(List.of("bad input", "no piece", "lateral error", "along error", "heading error",
                "linear speed", "angular speed", "mechanism not ready", "settling"), PlacementGate.BLOCKER_ORDER,
                "these strings are on dashboards and in logs; changing one is an API change");
    }

    @Test
    void theErrorsAreReportedWhateverTheBlockerIs() {
        PlacementGate gate = new PlacementGate();
        Pose2d robot = new Pose2d(2 - 0.3, 3 - 0.2, Rotation2d.fromDegrees(100));
        Verdict v = gate.update(0, robot, new Translation2d(0.3, 0.4), -0.7, TARGET, true, false);

        assertEquals(PlacementGate.BLOCKER_NO_PIECE, v.blocker());
        assertEquals(-0.2, v.alongErrorMeters(), 1e-9);
        assertEquals(0.3, v.lateralErrorMeters(), 1e-9);
        assertEquals(Math.toRadians(10), v.headingErrorRad(), 1e-9);
        assertEquals(0.5, v.linearSpeed(), 1e-9, "the magnitude, whichever way it is going");
        assertEquals(0.7, v.angularSpeed(), 1e-9, "and the yaw rate without its sign");
    }

    @Test
    void aRobotStillMovingIsNotReadyEvenInsideEveryTolerance() {
        PlacementGate gate = new PlacementGate(new PlacementGate.Config().dwell(0));

        Verdict sliding = gate.update(0.00, offBy(0, 0), new Translation2d(0.12, 0.12), 0, TARGET, true);
        assertEquals(PlacementGate.BLOCKER_LINEAR_SPEED, sliding.blocker(), "0.17 m/s against a 0.15 limit");

        Verdict turning = gate.update(0.02, offBy(0, 0), STILL, -0.5, TARGET, true);
        assertEquals(PlacementGate.BLOCKER_ANGULAR_SPEED, turning.blocker(), "either direction of spin counts");

        assertTrue(gate.update(0.04, offBy(0, 0), new Translation2d(0.1, 0), 0.2, TARGET, true).ready(),
                "creeping is fine");
    }

    @Test
    void theHeadingErrorWrapsThroughPi() {
        PlacementGate gate = new PlacementGate(
                new PlacementGate.Config().dwell(0).headingTolerance(Math.toRadians(3)));
        Pose2d target = new Pose2d(2, 3, Rotation2d.fromDegrees(179));

        Verdict v = gate.update(0, new Pose2d(2, 3, Rotation2d.fromDegrees(-179)), STILL, 0, target, true);
        assertTrue(v.ready(), "-179 and 179 are two degrees apart, not 358");
        assertEquals(Math.toRadians(2), v.headingErrorRad(), 1e-9, "robot minus target, the short way round");

        Verdict other = gate.update(0.02, new Pose2d(2, 3, Rotation2d.fromDegrees(175)), STILL, 0, target, true);
        assertEquals(PlacementGate.BLOCKER_HEADING, other.blocker());
        assertEquals(Math.toRadians(-4), other.headingErrorRad(), 1e-9);
    }

    @Test
    void withNoPieceSensorThePieceIsTakenAsHeld() {
        PlacementGate gate = new PlacementGate(new PlacementGate.Config().dwell(0));
        assertTrue(gate.update(0.00, offBy(0, 0), STILL, 0, TARGET, true).ready());
        assertEquals(PlacementGate.BLOCKER_NO_PIECE,
                gate.update(0.02, offBy(0, 0), STILL, 0, TARGET, true, false).blocker());
    }

    // --- bad input ---------------------------------------------------------

    @Test
    void numbersThatAreNotNumbersAreNeverReadyAndSaySo() {
        PlacementGate gate = new PlacementGate(new PlacementGate.Config().dwell(0));
        Pose2d nanPose = new Pose2d(2, Double.NaN, Rotation2d.fromDegrees(90));

        Verdict pose = gate.update(0.00, nanPose, STILL, 0, TARGET, true, true);
        assertFalse(pose.ready());
        assertEquals(PlacementGate.BLOCKER_BAD_INPUT, pose.blocker());
        assertTrue(pose.reason().startsWith("bad input: robot pose is "), pose.reason());
        assertTrue(Double.isNaN(pose.lateralErrorMeters()), "no error is reported from numbers that are not");

        Verdict target = gate.update(0.02, offBy(0, 0), STILL, 0, nanPose, true, true);
        assertTrue(target.reason().startsWith("bad input: target pose is "), target.reason());

        Verdict velocity = gate.update(0.04, offBy(0, 0), new Translation2d(Double.NaN, 0), 0, TARGET, true, true);
        assertTrue(velocity.reason().startsWith("bad input: velocity is "), velocity.reason());

        Verdict noVelocity = gate.update(0.06, offBy(0, 0), null, 0, TARGET, true, true);
        assertEquals("bad input: velocity is null", noVelocity.reason());

        Verdict spin = gate.update(0.08, offBy(0, 0), STILL, Double.POSITIVE_INFINITY, TARGET, true, true);
        assertEquals("bad input: angular velocity is Infinity", spin.reason());

        Verdict time = gate.update(Double.NaN, offBy(0, 0), STILL, 0, TARGET, true, true);
        assertEquals("bad input: time is NaN", time.reason());
        assertFalse(time.ready());

        assertTrue(gate.update(0.10, offBy(0, 0), STILL, 0, TARGET, true, true).ready(),
                "and it recovers as soon as the numbers do");
    }

    @Test
    void oneBadSampleStartsTheDwellAgain() {
        PlacementGate gate = new PlacementGate();
        onTarget(gate, 0.00);
        onTarget(gate, 0.08);
        gate.update(0.10, new Pose2d(Double.NaN, 3, new Rotation2d(0)), STILL, 0, TARGET, true, true);

        assertFalse(onTarget(gate, 0.12).ready(), "where the robot was during the bad sample is unknown");
        assertTrue(onTarget(gate, 0.22).ready());
    }

    @Test
    void aClockThatGoesBackwardsIsBadInput() {
        PlacementGate gate = new PlacementGate();
        onTarget(gate, 5.00);
        onTarget(gate, 5.10);

        Verdict v = onTarget(gate, 4.00);
        assertEquals(PlacementGate.BLOCKER_BAD_INPUT, v.blocker());
        assertTrue(v.reason().contains("time went backwards"), v.reason());

        assertEquals(PlacementGate.BLOCKER_SETTLING, onTarget(gate, 4.02).blocker(), "then it carries on from the new clock");
        assertTrue(onTarget(gate, 4.12).ready());
    }

    // --- staleness ---------------------------------------------------------

    @Test
    void aReadyThatStopsBeingUpdatedExpires() {
        // The stored boolean that is still true after the loop computing it has stalled.
        PlacementGate gate = new PlacementGate();   // 0.10 s max age
        onTarget(gate, 0.00);
        assertTrue(onTarget(gate, 0.10).ready());

        assertTrue(gate.isReady(0.10));
        assertTrue(gate.isReady(0.15), "a few loops old is still current");
        assertTrue(gate.isReady(0.20));
        assertFalse(gate.isReady(0.21), "older than the max age: nobody knows where the robot is now");
        assertFalse(gate.isReady(Double.NaN));
        assertTrue(gate.last().ready(), "the stored verdict itself is unchanged, which is why isReady exists");
    }

    @Test
    void aGapInTheUpdatesStartsTheDwellAgain() {
        PlacementGate gate = new PlacementGate();
        onTarget(gate, 0.00);
        assertTrue(onTarget(gate, 0.10).ready());

        Verdict afterGap = onTarget(gate, 0.50);
        assertFalse(afterGap.ready(), "0.4 s of silence is not 0.4 s of being stable");
        assertEquals(PlacementGate.BLOCKER_SETTLING, afterGap.blocker());
        assertTrue(onTarget(gate, 0.60).ready());
    }

    @Test
    void isReadyIsFalseBeforeAnyUpdateAndAfterAReset() {
        PlacementGate gate = new PlacementGate(new PlacementGate.Config().dwell(0));
        assertFalse(gate.isReady(0.0));
        assertFalse(gate.last().ready());
        assertEquals("no update yet", gate.last().reason());

        assertTrue(onTarget(gate, 1.0).ready());
        assertTrue(gate.isReady(1.0));

        gate.reset();   // the piece is gone, or the target changed
        assertFalse(gate.isReady(1.0));
        assertTrue(onTarget(gate, 0.5).ready(), "and a reset gate has no clock to go backwards from");
    }

    // --- configuration -----------------------------------------------------

    @Test
    void theLimitsAreConfigurable() {
        PlacementGate loose = new PlacementGate(new PlacementGate.Config()
                .positionTolerance(0.20, 0.10)
                .headingTolerance(Math.toRadians(10))
                .maxSpeed(1.0, 2.0)
                .dwell(0)
                .maxAge(1.0));
        Pose2d sloppy = new Pose2d(2 - 0.08, 3 + 0.15, Rotation2d.fromDegrees(98));

        assertTrue(loose.update(0, sloppy, new Translation2d(0.6, 0.6), 1.5, TARGET, true).ready());
        assertTrue(loose.isReady(0.9));
        assertEquals(PlacementGate.BLOCKER_LATERAL,
                new PlacementGate().update(0, sloppy, new Translation2d(0.6, 0.6), 1.5, TARGET, true).blocker());
    }

    @Test
    void changingTheConfigAfterBuildingDoesNotReachTheGate() {
        PlacementGate.Config config = new PlacementGate.Config();
        PlacementGate gate = new PlacementGate(config);
        config.dwell(0);
        assertFalse(onTarget(gate, 0.0).ready(), "the gate still has the dwell it was built with");
    }

    @Test
    void limitsThatMakeNoSenseAreRefusedWithTheBadValue() {
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> new PlacementGate.Config().positionTolerance(0.05, -0.02));
        assertTrue(e.getMessage().contains("lateral") && e.getMessage().contains("-0.02"), e.getMessage());

        assertThrows(IllegalArgumentException.class, () -> new PlacementGate.Config().positionTolerance(0, 0.02),
                "a zero tolerance can never be met");
        assertThrows(IllegalArgumentException.class, () -> new PlacementGate.Config().headingTolerance(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new PlacementGate.Config().maxSpeed(0.1, 0));
        assertThrows(IllegalArgumentException.class, () -> new PlacementGate.Config().dwell(-0.1));
        assertThrows(IllegalArgumentException.class, () -> new PlacementGate.Config().maxAge(0));
        assertThrows(IllegalArgumentException.class, () -> new PlacementGate(null));
    }
}
