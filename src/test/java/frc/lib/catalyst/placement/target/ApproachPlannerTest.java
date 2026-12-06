package frc.lib.catalyst.placement.target;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.placement.target.ApproachPlanner.Limits;
import frc.lib.catalyst.placement.target.ApproachPlanner.Phase;
import frc.lib.catalyst.placement.target.ApproachPlanner.Step;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Lining up before driving in. The target is at (2, 3) facing +Y, so the robot comes in from below
 * and "off the axis" means off in X.
 */
class ApproachPlannerTest {

    private static final double EPS = 1e-9;
    private static final Pose2d TARGET = new Pose2d(2, 3, Rotation2d.fromDegrees(90));
    /** Standoff 0.5 m; in within 5 cm of the axis and 0.6 m, out beyond 15 cm or 0.8 m. */
    private static final Limits LIMITS = Limits.of(0.5);

    private static Pose2d robot(double x, double y) {
        return new Pose2d(x, y, Rotation2d.fromDegrees(90));
    }

    @Test
    void thePreAlignPoseIsBackedOffAgainstTheTargetsHeading() {
        Pose2d facingUp = ApproachPlanner.preAlignPose(TARGET, 0.5);
        assertEquals(2.0, facingUp.getX(), EPS);
        assertEquals(2.5, facingUp.getY(), EPS, "half a metre before the target, on its own axis");
        assertEquals(90.0, facingUp.getRotation().getDegrees(), EPS, "already facing the way it will score");

        Pose2d facingBack = ApproachPlanner.preAlignPose(new Pose2d(5, 4, Rotation2d.fromDegrees(180)), 0.4);
        assertEquals(5.4, facingBack.getX(), EPS, "a target faced along -X is approached from +X");
        assertEquals(4.0, facingBack.getY(), EPS);

        Pose2d diagonal = ApproachPlanner.preAlignPose(new Pose2d(0, 0, Rotation2d.fromDegrees(45)), Math.sqrt(2));
        assertEquals(-1.0, diagonal.getX(), EPS);
        assertEquals(-1.0, diagonal.getY(), EPS);
    }

    @Test
    void aRobotOffToTheSideIsSentToLineUpFirst() {
        // Half a metre to the side and level with the target: driving straight at it is the scrape.
        Step step = ApproachPlanner.plan(Phase.PRE_ALIGN, robot(2.5, 3.0), TARGET, LIMITS);

        assertEquals(Phase.PRE_ALIGN, step.phase());
        assertEquals(2.0, step.goal().getX(), EPS);
        assertEquals(2.5, step.goal().getY(), EPS, "the goal is the backed-off pose, not the target");
        assertEquals(-0.5, step.lateralErrorMeters(), EPS, "+X is to the right of a robot facing +Y");
        assertEquals(0.5, step.distanceMeters(), EPS);
        assertEquals("pre-aligning: 0.500 m off the axis, needs 0.050", step.reason());
    }

    @Test
    void aRobotLinedUpAtTheStandoffDrivesIn() {
        Step step = ApproachPlanner.plan(Phase.PRE_ALIGN, robot(2.02, 2.5), TARGET, LIMITS);

        assertEquals(Phase.FINAL, step.phase());
        assertEquals(TARGET, step.goal());
        assertEquals("lined up; driving in", step.reason());
    }

    @Test
    void aRobotLinedUpButStillFarAwayKeepsPreAligning() {
        // On the axis, 3 m out. Going FINAL from here would be harmless only if it stayed on the
        // axis the whole way in; the standoff pose is where that is checked.
        Step step = ApproachPlanner.plan(Phase.PRE_ALIGN, robot(2.0, 0.0), TARGET, LIMITS);

        assertEquals(Phase.PRE_ALIGN, step.phase());
        assertEquals("pre-aligning: 3.000 m from the target, needs 0.600", step.reason());
    }

    @Test
    void betweenTheTwoThresholdsThePhaseStaysWhatItWas() {
        // 10 cm off the axis: too far to start going in, not far enough to give up on it.
        Pose2d between = robot(2.10, 2.6);

        assertEquals(Phase.PRE_ALIGN, ApproachPlanner.plan(Phase.PRE_ALIGN, between, TARGET, LIMITS).phase());
        assertEquals(Phase.FINAL, ApproachPlanner.plan(Phase.FINAL, between, TARGET, LIMITS).phase());

        // Likewise 0.7 m out on the axis: beyond where it would start, inside where it would stop.
        Pose2d out = robot(2.0, 2.3);
        assertEquals(Phase.PRE_ALIGN, ApproachPlanner.plan(Phase.PRE_ALIGN, out, TARGET, LIMITS).phase());
        assertEquals(Phase.FINAL, ApproachPlanner.plan(Phase.FINAL, out, TARGET, LIMITS).phase());
    }

    @Test
    void aRobotSittingOnTheEnterThresholdDoesNotAlternate() {
        // Lateral error wobbling 4 cm / 6 cm around the 5 cm enter threshold, fed back loop to loop.
        Phase phase = Phase.PRE_ALIGN;
        int changes = 0;
        for (int i = 0; i < 200; i++) {
            double x = 2.0 + (i % 2 == 0 ? 0.04 : 0.06);
            Phase next = ApproachPlanner.plan(phase, robot(x, 2.5), TARGET, LIMITS).phase();
            if (next != phase) {
                changes++;
            }
            phase = next;
        }
        assertEquals(Phase.FINAL, phase);
        assertEquals(1, changes, "it went in once and stayed in");
    }

    @Test
    void driftingWideOnTheWayInBacksOut() {
        Step wide = ApproachPlanner.plan(Phase.FINAL, robot(1.8, 2.8), TARGET, LIMITS);
        assertEquals(Phase.PRE_ALIGN, wide.phase(), "20 cm off the axis next to the structure: back out, do not scrape");
        assertEquals(0.2, wide.lateralErrorMeters(), EPS, "-X is to the left of a robot facing +Y");
        assertEquals("backing out: 0.200 m off the axis, limit 0.150", wide.reason());

        Step bumped = ApproachPlanner.plan(Phase.FINAL, robot(2.0, 2.0), TARGET, LIMITS);
        assertEquals(Phase.PRE_ALIGN, bumped.phase(), "knocked a metre back: line up again");
        assertEquals("backing out: 1.000 m from the target, limit 0.800", bumped.reason());
    }

    @Test
    void theWholeApproachGoesPreAlignThenFinalOnce() {
        // A robot that slides in from the side, lines up, and drives in.
        Phase phase = null;   // starting on a new target
        StringBuilder trace = new StringBuilder();
        double[][] path = {
            {3.0, 2.0}, {2.6, 2.3}, {2.3, 2.45}, {2.1, 2.5}, {2.03, 2.5}, {2.02, 2.7}, {2.01, 2.9}, {2.0, 3.0}
        };
        for (double[] p : path) {
            Step step = ApproachPlanner.plan(phase, robot(p[0], p[1]), TARGET, LIMITS);
            phase = step.phase();
            trace.append(phase == Phase.FINAL ? 'F' : 'P');
        }
        assertEquals("PPPPFFFF", trace.toString());
    }

    @Test
    void aRobotThatDoesNotKnowWhereItIsIsSentToTheBackedOffPose() {
        Step step = ApproachPlanner.plan(Phase.FINAL, robot(Double.NaN, 2.5), TARGET, LIMITS);

        assertEquals(Phase.PRE_ALIGN, step.phase(), "never drive in on a pose that is not a number");
        assertEquals(2.5, step.goal().getY(), EPS);
        assertTrue(Double.isNaN(step.lateralErrorMeters()));
        assertTrue(Double.isNaN(step.distanceMeters()));
        assertEquals("robot pose is not finite; pre-aligning", step.reason());

        assertEquals(Phase.PRE_ALIGN, ApproachPlanner.plan(Phase.FINAL, null, TARGET, LIMITS).phase());
    }

    @Test
    void withNoStandoffBothPosesAreTheTarget() {
        Limits none = Limits.of(0);
        assertEquals(TARGET, ApproachPlanner.preAlignPose(TARGET, 0));

        Step far = ApproachPlanner.plan(null, robot(2.0, 1.0), TARGET, none);
        assertEquals(Phase.PRE_ALIGN, far.phase());
        assertEquals(TARGET, far.goal(), "either way the drivetrain is sent to the target");
    }

    @Test
    void limitsThatCannotGiveHysteresisAreRefusedWithTheBadValue() {
        IllegalArgumentException lateral = assertThrows(IllegalArgumentException.class,
                () -> new Limits(0.5, 0.10, 0.05, 0.1, 0.3));
        assertTrue(lateral.getMessage().contains("0.05"), "exit below enter is one threshold with extra steps: "
                + lateral.getMessage());

        assertThrows(IllegalArgumentException.class, () -> new Limits(0.5, 0.05, 0.15, 0.3, 0.1));
        assertThrows(IllegalArgumentException.class, () -> new Limits(-0.5, 0.05, 0.15, 0.1, 0.3));
        assertThrows(IllegalArgumentException.class, () -> new Limits(0.5, 0, 0.15, 0.1, 0.3));
        assertThrows(IllegalArgumentException.class, () -> Limits.of(Double.NaN));

        IllegalArgumentException standoff = assertThrows(IllegalArgumentException.class,
                () -> ApproachPlanner.preAlignPose(TARGET, -0.3));
        assertTrue(standoff.getMessage().contains("-0.3"), standoff.getMessage());

        assertThrows(IllegalArgumentException.class, () -> ApproachPlanner.plan(null, robot(2, 2), TARGET, null));
        assertThrows(IllegalArgumentException.class,
                () -> ApproachPlanner.plan(null, robot(2, 2), new Pose2d(Double.NaN, 0, new Rotation2d(0)), LIMITS));
    }
}
