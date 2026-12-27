package frc.lib.catalyst.ghost;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructPublisher;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** The Arc assist: the Arc's pose while it lives, the robot's own (corrected) when it does not. */
class ArcAssistTest {

    private static final double DT = 0.02;

    private double now = 50;
    /** The robot's own pose, as its odometry has it. */
    private Pose2d own = new Pose2d(1, 2, Rotation2d.ZERO);
    /** What the Arc publishes; null before it has published anything. */
    private ArcAssist.Reading arc;
    private double beat;

    private final ArcAssist assist = new ArcAssist(() -> own, () -> arc, () -> now);

    private void arcSays(double x, double y, double degrees) {
        arcSays(x, y, degrees, true, 0.05, "TRACKING");
    }

    private void arcSays(double x, double y, double degrees, boolean ok, double sigma, String state) {
        arc = new ArcAssist.Reading(new Pose2d(x, y, Rotation2d.fromDegrees(degrees)), ++beat, ok, sigma, 1.0, state);
    }

    private Pose2d step() {
        now += DT;
        return assist.get();
    }

    private static void near(double x, double y, double degrees, Pose2d p, double tol) {
        assertEquals(x, p.getX(), tol, p.toString());
        assertEquals(y, p.getY(), tol, p.toString());
        assertEquals(degrees, p.getRotation().getDegrees(), 0.5, p.toString());
    }

    @Test
    void withNoArcTheRobotsOwnPoseIsUsed() {
        near(1, 2, 0, step(), 1e-9);
        assertEquals(ArcAssist.Mode.WAITING, assist.mode());
    }

    @Test
    void theFirstFixIsTakenAtOnce() {
        arcSays(1.4, 2.3, 10);
        near(1.4, 2.3, 10, step(), 1e-9);
        assertEquals(ArcAssist.Mode.ARC, assist.mode());
    }

    @Test
    void whenTheArcDiesTheGhostCarriesOnFromTheLastCorrection() {
        arcSays(1.4, 2.3, 10);
        step();
        // The Arc burns out: no more beats. The robot drives 1 m on its own odometry.
        for (int i = 0; i < 50; i++) {
            own = new Pose2d(own.getX() + 0.02, own.getY(), own.getRotation());
            step();
        }
        Pose2d p = assist.get();
        assertEquals(ArcAssist.Mode.FALLBACK, assist.mode());
        // Odometry's metre, with the Arc's last correction kept.
        near(2.4, 2.3, 10, p, 1e-9);
    }

    @Test
    void aStillRobotKeepsTheArcAliveBecauseTheBeatChanges() {
        arcSays(1.4, 2.3, 10);
        for (int i = 0; i < 100; i++) {
            arcSays(1.4, 2.3, 10);
            step();
        }
        assertEquals(ArcAssist.Mode.ARC, assist.mode());
    }

    @Test
    void aStaleBeatIsADeadArcEvenWithAPoseStillThere() {
        arcSays(1.4, 2.3, 10);
        step();
        for (int i = 0; i < 10; i++) {
            step();                                  // 0.2 s: still alive
        }
        assertEquals(ArcAssist.Mode.ARC, assist.mode());
        for (int i = 0; i < 10; i++) {
            step();                                  // 0.4 s: gone
        }
        assertEquals(ArcAssist.Mode.FALLBACK, assist.mode());
    }

    @Test
    void laterCorrectionsSlewSoThePoseNeverJumps() {
        arcSays(1, 2, 0);
        step();
        arcSays(2, 2, 0);                            // the Arc now says 1 m further on
        Pose2d p = step();
        assertEquals(1 + ArcAssist.SLEW_METERS_PER_SECOND * DT, p.getX(), 1e-9);
        for (int i = 0; i < 60; i++) {
            arcSays(2, 2, 0);
            p = step();
        }
        near(2, 2, 0, p, 1e-9);
    }

    @Test
    void anArcThatIsUnsureOrStoppedIsNotUsed() {
        arcSays(1.4, 2.3, 10, false, 0.05, "TRACKING");
        near(1, 2, 0, step(), 1e-9);
        arcSays(1.4, 2.3, 10, true, ArcAssist.MAX_POSITION_SIGMA + 0.1, "TRACKING");
        near(1, 2, 0, step(), 1e-9);
        arcSays(1.4, 2.3, 10, true, 0.05, "STOPPED");
        near(1, 2, 0, step(), 1e-9);
        assertEquals(ArcAssist.Mode.WAITING, assist.mode());
        arcSays(Double.NaN, 2.3, 10);
        near(1, 2, 0, step(), 1e-9);
    }

    @Test
    void aJumpFarFromThePoseInUseIsRefusedAndCounted() {
        arcSays(1, 2, 0);
        step();
        arcSays(5, 2, 0);
        near(1, 2, 0, step(), 1e-9);
        assertEquals(1, assist.rejected());
        assertEquals(ArcAssist.Mode.FALLBACK, assist.mode());
    }

    @Test
    void anArcThatComesBackIsUsedAgain() {
        arcSays(1, 2, 0);
        step();
        for (int i = 0; i < 30; i++) {
            step();
        }
        assertEquals(ArcAssist.Mode.FALLBACK, assist.mode());
        arcSays(1.1, 2, 0);
        step();
        assertEquals(ArcAssist.Mode.ARC, assist.mode());
    }

    @Test
    void readsWhatGhostdPublishesOverNetworkTables() {
        NetworkTableInstance nt = NetworkTableInstance.create();
        try (StructPublisher<Pose2d> pose = nt.getStructTopic("/Arc/Pose", Pose2d.struct).publish();
             DoubleArrayPublisher health = nt.getDoubleArrayTopic("/Arc/Health").publish();
             StringPublisher state = nt.getStringTopic("/Arc/State").publish()) {
            ArcAssist a = ArcAssist.over(() -> own, nt, "/Arc", () -> now);
            near(1, 2, 0, a.get(), 1e-9);
            assertEquals(ArcAssist.Mode.WAITING, a.mode());

            pose.set(new Pose2d(1.5, 2.5, Rotation2d.fromDegrees(20)));
            health.set(new double[] {1, 1, 0.05, 1.0});
            state.set("TRACKING");
            now += DT;
            near(1.5, 2.5, 20, a.get(), 1e-9);
            assertEquals(ArcAssist.Mode.ARC, a.mode());

            now += 1.0;                               // ghostd stops
            a.get();
            assertEquals(ArcAssist.Mode.FALLBACK, a.mode());
        } finally {
            nt.close();
        }
    }

    @Test
    void headingCorrectionWrapsTheShortWayRound() {
        own = new Pose2d(1, 2, Rotation2d.fromDegrees(179));
        arcSays(1, 2, -179);
        step();
        arcSays(1, 2, -170);
        Pose2d p = step();
        // 9 degrees on, the short way, slewed: not 351 degrees back.
        double moved = p.getRotation().minus(Rotation2d.fromDegrees(-179)).getDegrees();
        assertTrue(moved > 0 && moved <= ArcAssist.SLEW_DEGREES_PER_SECOND * DT + 1e-9, "moved " + moved);
    }
}
