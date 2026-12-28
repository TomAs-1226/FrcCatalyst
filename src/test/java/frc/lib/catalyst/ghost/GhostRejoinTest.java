package frc.lib.catalyst.ghost;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * RECOVERY (2026-12-27): the short route back after a hit, and the choice of where it rejoins, without a
 * robot. A plan is a recorded drive; the robot is a pose and the velocity it was last told to drive at.
 */
class GhostRejoinTest {

    private static final GhostLimits LIMITS = new GhostLimits(4.5, 6, 10);

    private static GhostPlan plan(double seconds, DoubleFunction<Pose2d> path) {
        List<GhostRun.Sample> samples = new ArrayList<>();
        for (int i = 0; i <= Math.round(seconds / 0.02); i++) {
            samples.add(new GhostRun.Sample(i * 0.02, path.apply(i * 0.02)));
        }
        return GhostPlan.of(new GhostRun(samples, List.of()), LIMITS);
    }

    /** 0 to 1 over {@code seconds} from {@code from}, starting and ending at rest. */
    private static double eased(double t, double from, double seconds) {
        double f = Math.clamp((t - from) / seconds, 0.0, 1.0);
        return f * f * (3 - 2 * f);
    }

    /** 6 m along x in 3 s, 3 m/s at the middle, heading {@code degrees}. */
    private static GhostPlan straight(double degrees) {
        return plan(5, t -> new Pose2d(1 + 6 * eased(t, 1, 3), 2, Rotation2d.fromDegrees(degrees)));
    }

    /** 3 m east, then 3 m north: an L with its corner at (4, 2). */
    private static GhostPlan corner() {
        return plan(6, t -> new Pose2d(1 + 3 * eased(t, 0.5, 2.5), 2 + 3 * eased(t, 3, 2.5), Rotation2d.ZERO));
    }

    private static Optional<GhostRejoin> rejoin(GhostPlan plan, double clock, double fence, Pose2d robot,
                                                double vx, double vy, double omega) {
        return GhostRejoin.plan(plan, LIMITS, clock, fence, new GhostPlan.State(robot, vx, vy, omega), p -> p);
    }

    /** The robot where the plan is at {@code clock} plus an offset, moving as the plan does there. */
    private static Optional<GhostRejoin> pushed(GhostPlan plan, double clock, double fence, double dx, double dy,
                                                double degrees) {
        GhostPlan.State s = plan.at(clock);
        Pose2d robot = new Pose2d(s.pose().getX() + dx, s.pose().getY() + dy,
                s.pose().getRotation().plus(Rotation2d.fromDegrees(degrees)));
        return rejoin(plan, clock, fence, robot, s.vx(), s.vy(), s.omega());
    }

    /** The middle of the straight plan, where it is going 3 m/s. */
    private static double middle(GhostPlan plan) {
        return plan.duration() / 2;
    }

    @Test
    void aRobotPushedAheadRejoinsWhereItIsAndNeverDrivesBack() {
        GhostPlan plan = straight(0);
        double clock = middle(plan);
        GhostRejoin r = pushed(plan, clock, plan.duration(), 0.8, 0, 0).orElseThrow();

        double pushedTo = plan.at(clock).pose().getX() + 0.8;
        assertTrue(plan.at(r.rejoinAt()).pose().getX() >= pushedTo - 0.05,
                "it rejoins at or past where the push left it, not behind: " + r.rejoinAt());
        assertTrue(r.gain() >= GhostRejoin.MIN_GAIN_SECONDS, "and it is clearly sooner than going back: " + r.gain());
        double before = pushedTo;
        for (double t = 0; t <= r.duration(); t += 0.005) {
            double x = r.at(t).pose().getX();
            assertTrue(x >= before - 1e-9, "it never drives backwards, at " + t + " s");
            before = x;
        }
    }

    @Test
    void theShortRouteStartsAsTheRobotIsMovingAndEndsAsThePlanIs() {
        GhostPlan plan = straight(0);
        double clock = middle(plan);
        GhostPlan.State s = plan.at(clock);
        Pose2d robot = new Pose2d(s.pose().getX() + 0.3, 2.5, Rotation2d.fromDegrees(40));
        GhostRejoin r = rejoin(plan, clock, plan.duration(), robot, 2.8, -0.4, 0.5).orElseThrow();

        GhostPlan.State start = r.at(0);
        assertEquals(robot.getX(), start.pose().getX(), 1e-9);
        assertEquals(robot.getY(), start.pose().getY(), 1e-9);
        assertEquals(40, start.pose().getRotation().getDegrees(), 1e-9);
        assertEquals(2.8, start.vx(), 1e-9);
        assertEquals(-0.4, start.vy(), 1e-9);
        assertEquals(0.5, start.omega(), 1e-9);

        GhostPlan.State end = r.at(r.duration());
        GhostPlan.State there = plan.at(r.rejoinAt());
        assertTrue(r.rejoinAt() > clock, "further along: " + r.rejoinAt());
        assertEquals(there.pose().getX(), end.pose().getX(), 1e-9);
        assertEquals(there.pose().getY(), end.pose().getY(), 1e-9);
        assertEquals(0, there.pose().getRotation().minus(end.pose().getRotation()).getDegrees(), 1e-9);
        assertEquals(there.vx(), end.vx(), 1e-9);
        assertEquals(there.vy(), end.vy(), 1e-9);
        assertEquals(there.omega(), end.omega(), 1e-9);
    }

    @Test
    void theShortRouteKeepsToTheLimits() {
        GhostPlan plan = straight(0);
        double clock = middle(plan);
        for (double[] push : new double[][] {{0.8, 0}, {0.3, 0.5}, {0.6, -0.4}, {0, 0.7}, {1.2, 0.3}}) {
            GhostRejoin r = pushed(plan, clock, plan.duration(), push[0], push[1], 60).orElseThrow();
            double dt = 0.001;
            for (double t = 0; t + dt <= r.duration(); t += dt) {
                GhostPlan.State a = r.at(t);
                GhostPlan.State b = r.at(t + dt);
                String where = String.format("pushed (%.1f, %.1f), %.3f s in", push[0], push[1], t);
                assertTrue(Math.hypot(a.vx(), a.vy()) <= LIMITS.maxSpeed() * 1.001, where);
                assertTrue(Math.hypot(b.vx() - a.vx(), b.vy() - a.vy()) / dt <= LIMITS.maxAcceleration() * 1.01, where);
                assertTrue(Math.abs(a.omega()) <= LIMITS.maxAngularSpeed() * 1.001, where);
            }
        }
    }

    @Test
    void itIsNeverQuickerThanTheRecordedRouteFromWhereTheRobotIs() {
        // 3 m in 6 s, 0.75 m/s at its fastest: a robot could do it far quicker.
        GhostPlan plan = plan(8, t -> new Pose2d(1 + 3 * eased(t, 1, 6), 2, Rotation2d.ZERO));
        int planned = 0;
        for (double clock = 1; clock < plan.duration() - 1; clock += 0.5) {
            for (double[] push : new double[][] {{0.6, 0}, {0.6, 0.4}, {0.2, -0.5}}) {
                GhostPlan.State s = plan.at(clock);
                Pose2d robot = new Pose2d(s.pose().getX() + push[0], s.pose().getY() + push[1], Rotation2d.ZERO);
                Optional<GhostRejoin> r = rejoin(plan, clock, plan.duration(), robot, s.vx(), s.vy(), 0);
                if (r.isEmpty()) {
                    continue;
                }
                planned++;
                double reached = nearestTime(plan, robot);
                assertTrue(r.get().duration() >= r.get().rejoinAt() - reached - 0.021,
                        String.format("at %.1f s pushed (%.1f, %.1f): %.2f s to rejoin at %.2f, from %.2f", clock,
                                push[0], push[1], r.get().duration(), r.get().rejoinAt(), reached));
            }
        }
        assertTrue(planned > 3, "pushes ahead were planned: " + planned);
    }

    /** When the plan is nearest a pose, seconds, to the plan's own step. */
    private static double nearestTime(GhostPlan plan, Pose2d p) {
        double best = 0;
        for (double t = 0; t <= plan.duration(); t += 0.02) {
            if (plan.at(t).pose().getTranslation().getDistance(p.getTranslation())
                    < plan.at(best).pose().getTranslation().getDistance(p.getTranslation())) {
                best = t;
            }
        }
        return best;
    }

    @Test
    void theHeadingBlendsTheShortWayRound() {
        GhostPlan plan = straight(180);
        double clock = middle(plan);
        // 170 degrees off from -170 the long way; 20 degrees the short way, through 180.
        GhostRejoin r = pushed(plan, clock, plan.duration(), 0.8, 0.2, 20).orElseThrow();
        for (double t = 0; t <= r.duration(); t += 0.005) {
            double off = r.at(t).pose().getRotation().minus(Rotation2d.k180deg).getDegrees();
            assertTrue(Math.abs(off) <= 20 + 1e-6, "at " + t + " s it is " + off + " degrees from 180");
        }
    }

    @Test
    void itNeverRejoinsPastTheFenceNorFurtherThanItLooksAhead() {
        GhostPlan plan = straight(0);
        double clock = 0.8;
        GhostRejoin fenced = pushed(plan, clock, clock + 0.6, 0.8, 0, 0).orElseThrow();
        assertTrue(fenced.rejoinAt() <= clock + 0.6 + 1e-9, "fenced at " + (clock + 0.6) + ": " + fenced.rejoinAt());

        assertFalse(pushed(plan, clock, clock, 0.8, 0, 0).isPresent(), "nothing ahead may be rejoined");
        assertFalse(pushed(plan, clock, clock - 1, 0.8, 0, 0).isPresent(), "an action is waiting");

        GhostRejoin open = pushed(plan, clock, plan.duration(), 3.5, 0, 0).orElseThrow();
        assertTrue(open.rejoinAt() <= clock + GhostRejoin.LOOK_AHEAD_SECONDS + 1e-9, "at most two seconds on: "
                + open.rejoinAt());
    }

    @Test
    void aRobotThatIsOnlyBehindIsLeftToReturn() {
        GhostPlan plan = straight(0);
        // 0.4 m behind where it should be, moving as the plan does: driving on is returning.
        assertFalse(pushed(plan, middle(plan), plan.duration(), -0.4, 0, 0).isPresent());
    }

    @Test
    void theShortRouteStaysNearTheRecordedRoute() {
        GhostPlan plan = corner();
        List<Pose2d> route = List.of(plan.route(2000));
        int planned = 0;
        for (double clock = 1.0; clock < plan.duration() - 0.5; clock += 0.25) {
            for (double[] push : new double[][] {{0.6, 0}, {0, 0.6}, {0.4, -0.4}, {-0.4, 0.4}, {0.5, 0.5}}) {
                GhostPlan.State s = plan.at(clock);
                Pose2d robot = new Pose2d(s.pose().getX() + push[0], s.pose().getY() + push[1], Rotation2d.ZERO);
                Optional<GhostRejoin> r = rejoin(plan, clock, plan.duration(), robot, s.vx(), s.vy(), 0);
                if (r.isEmpty()) {
                    continue;
                }
                planned++;
                double allowed = distance(route, robot) + GhostRejoin.CORRIDOR_METERS;
                for (double t = 0; t <= r.get().duration(); t += 0.01) {
                    // A little over, for the sampling here and in the check.
                    assertTrue(distance(route, r.get().at(t).pose()) <= allowed + 0.03,
                            String.format("at %.2f s pushed (%.1f, %.1f), %.2f s in", clock, push[0], push[1], t));
                }
            }
        }
        assertTrue(planned > 10, "most pushes were planned: " + planned);
    }

    private static double distance(List<Pose2d> route, Pose2d p) {
        return route.stream().mapToDouble(q -> q.getTranslation().getDistance(p.getTranslation())).min().orElseThrow();
    }

    @Test
    void aPoseOrAVelocityThatIsNotANumberIsRefused() {
        GhostPlan plan = straight(0);
        double clock = middle(plan);
        GhostPlan.State s = plan.at(clock);
        Pose2d ahead = new Pose2d(s.pose().getX() + 0.8, 2, Rotation2d.ZERO);
        assertTrue(rejoin(plan, clock, plan.duration(), ahead, s.vx(), 0, 0).isPresent());
        assertFalse(rejoin(plan, clock, plan.duration(), new Pose2d(Double.NaN, 2, Rotation2d.ZERO), s.vx(), 0, 0)
                .isPresent());
        assertFalse(rejoin(plan, clock, plan.duration(), new Pose2d(s.pose().getX() + 0.8, 2, new Rotation2d(Double.NaN)),
                s.vx(), 0, 0).isPresent());
        assertFalse(rejoin(plan, clock, plan.duration(), ahead, Double.NaN, 0, 0).isPresent());
        assertFalse(rejoin(plan, clock, plan.duration(), ahead, s.vx(), 0, Double.POSITIVE_INFINITY).isPresent());
        assertFalse(rejoin(plan, clock, Double.NaN, ahead, s.vx(), 0, 0).isPresent());
    }

    @Test
    void theRobotIsFoundAlongTheRouteNearWhereItShouldBe() {
        GhostPlan plan = straight(0);
        GhostRejoin r = pushed(plan, middle(plan), plan.duration(), 0.3, 0.6, 0).orElseThrow();
        double t = r.duration() / 2;
        Pose2d on = r.at(t).pose();

        GhostRejoin.Nearest there = r.nearest(on, t);
        assertEquals(t, there.t(), 0.011);
        assertEquals(0, there.meters(), 0.01);

        GhostRejoin.Nearest beside = r.nearest(new Pose2d(on.getX(), on.getY() + 0.4, Rotation2d.ZERO), t);
        assertTrue(beside.meters() > 0.2 && beside.meters() <= 0.4 + 1e-9, "beside: " + beside);

        GhostRejoin.Nearest behind = r.nearest(r.at(0).pose(), r.duration());
        assertTrue(behind.t() >= r.duration() - GhostRejoin.SEARCH_SECONDS - 1e-9, "only searched near: " + behind);
    }

    // POSE GUARD (2026-12-28)

    /** A NaN pose frame holds the robot still and pauses the run; the run then carries on as normal. */
    @Test
    void aPoseThatIsNotANumberHoldsStillAndDoesNotPoisonTheRun() {
        GhostPlan plan = straight(0);
        for (GhostRecovery recovery : GhostRecovery.values()) {
            GhostPlayback p = new GhostPlayback(plan, LIMITS, 4, 5, java.util.Map.of(), recovery);
            p.step(0, plan.start(), a -> false);
            GhostPlayback.Output out = null;
            for (int i = 0; i < 10; i++) {
                out = p.step(0.02, new Pose2d(Double.NaN, 2, Rotation2d.ZERO), a -> false);
            }
            assertEquals(0, out.vx());
            assertEquals(GhostPlayback.Status.WAITING_FOR_ROBOT, out.status());
            assertTrue(Double.isFinite(p.clock()), recovery + ": clock " + p.clock());
            out = p.step(0.02, plan.at(p.clock()).pose(), a -> false);
            assertTrue(Double.isFinite(out.vx()) && Double.isFinite(out.omega()), recovery + ": " + out);
        }
    }

    @Test
    void noUsablePoseForLongEndsTheRunAndSaysWhy() {
        GhostPlan plan = straight(0);
        GhostPlayback p = new GhostPlayback(plan, LIMITS, 4, 5, java.util.Map.of(), GhostRecovery.RETURN);
        p.step(0, plan.start(), a -> false);
        GhostPlayback.Output out = null;
        for (int i = 0; i < 100 && (out == null || out.status() != GhostPlayback.Status.STUCK); i++) {
            out = p.step(0.02, new Pose2d(1, Double.NaN, Rotation2d.ZERO), a -> false);
        }
        assertEquals(GhostPlayback.Status.STUCK, out.status());
        assertFalse(p.result().finished());
        assertTrue(p.result().problems().get(0).startsWith("no usable pose"), p.result().summary());
    }
}
