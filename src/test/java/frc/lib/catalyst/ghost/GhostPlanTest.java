package frc.lib.catalyst.ghost;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleFunction;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class GhostPlanTest {

    private static final GhostLimits ROOMY = new GhostLimits(10, 100, 50);

    private static GhostRun drive(double seconds, DoubleFunction<Pose2d> path, GhostRun.Action... actions) {
        List<GhostRun.Sample> samples = new ArrayList<>();
        for (int i = 0; i <= Math.round(seconds / 0.02); i++) {
            samples.add(new GhostRun.Sample(i * 0.02, path.apply(i * 0.02)));
        }
        return new GhostRun(samples, List.of(actions));
    }

    /** At rest, then eased over {@code meters} along x in {@code seconds}, then at rest. */
    private static double eased(double t, double from, double seconds, double meters) {
        double f = Math.clamp((t - from) / seconds, 0.0, 1.0);
        return meters * f * f * (3 - 2 * f);
    }

    @Test
    void textSurvivesTheRoundTrip() {
        GhostRun run = drive(0.1, t -> new Pose2d(t, -t, Rotation2d.fromDegrees(-170)),
                new GhostRun.Action("shoot, twice", 0.02, 0.06, true),
                new GhostRun.Action("intake", 0.04, 0.08, false));
        GhostRun back = GhostRun.parse(run.format());
        assertEquals(run.actions(), back.actions());
        assertEquals(run.samples().size(), back.samples().size());
        assertEquals(-170, back.samples().get(3).pose().getRotation().getDegrees(), 1e-3);
        assertEquals(0.06, back.samples().get(3).pose().getX(), 1e-4);
    }

    @Test
    void aDamagedFileIsRefusedWholeAndNamesTheLine() {
        String good = drive(0.1, t -> new Pose2d(t, 0, Rotation2d.ZERO)).format();
        assertThrows(IllegalArgumentException.class, () -> GhostRun.parse(""));
        assertThrows(IllegalArgumentException.class, () -> GhostRun.parse("pose,0,0,0,0"));
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> GhostRun.parse(good.replaceFirst("pose,0\\.0400,[^,]*,", "pose,0.0400,NaN,")));
        assertTrue(e.getMessage().contains("line 5"), e.getMessage());
    }

    @Test
    void waitingIsTrimmedAndTheRouteAndTimingAreKept() {
        // Three seconds of waiting, a two-second drive, three more of waiting.
        GhostPlan plan = GhostPlan.of(drive(8, t -> new Pose2d(1 + eased(t, 3, 2, 4), 2, Rotation2d.ZERO)), ROOMY);
        assertTrue(plan.duration() > 1.8 && plan.duration() < 2.4, "took " + plan.duration());
        assertEquals(0, plan.addedSeconds(), 1e-9);
        assertEquals(1, plan.start().getX(), 0.02);
        assertEquals(5, plan.at(plan.duration()).pose().getX(), 0.02);
        double fastest = 0;
        for (double t = 0; t < plan.duration(); t += 0.01) {
            fastest = Math.max(fastest, plan.at(t).vx());
        }
        assertEquals(3.0, fastest, 0.1, "4 m eased over 2 s peaks at 3 m/s");
    }

    @Test
    void aDriveTheRobotCannotDoIsSlowedAndItsActionsMoveWithIt() {
        // 4 m in 1 s: peaks at 6 m/s and 24 m/s^2, which no carpet gives.
        GhostLimits real = new GhostLimits(4.5, 6, 10);
        GhostRun run = drive(2, t -> new Pose2d(eased(t, 0.5, 1, 4), 0, Rotation2d.ZERO),
                new GhostRun.Action("intake", 1.0, 1.2, false));
        GhostPlan plan = GhostPlan.of(run, real);
        assertTrue(plan.addedSeconds() > 0.3, "added " + plan.addedSeconds());
        double before = 0;
        for (double t = 0; t <= plan.duration(); t += 0.02) {
            double v = plan.at(t).vx();
            assertTrue(v <= 4.5 * 1.03, "speed " + v + " at " + t);
            assertTrue(Math.abs(v - before) / 0.02 <= 6 * 1.35, "acceleration " + (v - before) / 0.02 + " at " + t);
            before = v;
        }
        assertEquals(2.0, plan.at(plan.actions().get(0).start()).pose().getX(), 0.1,
                "the intake was started half way, and still is");
    }

    @Test
    void aTurnThroughHalfATurnDoesNotUnwind() {
        GhostPlan plan = GhostPlan.of(drive(2,
                t -> new Pose2d(0, 0, Rotation2d.fromDegrees(170 + eased(t, 0.2, 1.5, 20)))), ROOMY);
        for (double t = 0; t < plan.duration(); t += 0.02) {
            assertTrue(plan.at(t).omega() > -0.01, "turned backwards at " + t);
        }
        assertEquals(-170, plan.at(99).pose().getRotation().getDegrees(), 0.5);
    }

    @Test
    void stickJitterIsSmoothedWithoutMovingTheRoute() {
        GhostPlan plan = GhostPlan.of(drive(4, t -> new Pose2d(eased(t, 0.2, 3.5, 4),
                0.01 * Math.sin(t * 100), Rotation2d.ZERO)), ROOMY);
        assertTrue(plan.smoothingMeters() < 0.03, "moved " + plan.smoothingMeters());
        for (double t = 0.5; t < plan.duration() - 0.5; t += 0.02) {
            assertTrue(Math.abs(plan.at(t).vy()) < 0.1, "still shaking at " + t + ": " + plan.at(t).vy());
        }
    }

    @Test
    void aPoseResetOrAnEmptyRecordingIsRefused() {
        assertTrue(assertThrows(IllegalArgumentException.class, () -> GhostPlan.of(
                drive(2, t -> new Pose2d(t < 1 ? 0 : 3, 0, Rotation2d.ZERO)), new GhostLimits(4.5, 6, 10)))
                .getMessage().contains("reset"));
        assertThrows(IllegalArgumentException.class,
                () -> GhostPlan.of(drive(2, t -> Pose2d.ZERO), ROOMY));
        assertThrows(IllegalArgumentException.class, () -> GhostPlan.of(new GhostRun(List.of(), List.of()), ROOMY));
    }

    @Test
    void flippingAndMirroringTwiceGiveTheOriginal() {
        GhostRun run = drive(0.1, t -> new Pose2d(2 + t, 1, Rotation2d.fromDegrees(30)));
        for (GhostRun twice : List.of(run.flipped().flipped(), run.mirrored(8).mirrored(8))) {
            assertEquals(2.02, twice.samples().get(1).pose().getX(), 1e-9);
            assertEquals(1, twice.samples().get(1).pose().getY(), 1e-9);
            assertEquals(30, twice.samples().get(1).pose().getRotation().getDegrees(), 1e-9);
        }
        assertEquals(7, run.mirrored(8).samples().get(0).pose().getY(), 1e-9);
        assertEquals(-30, run.mirrored(8).samples().get(0).pose().getRotation().getDegrees(), 1e-9);
    }
}
