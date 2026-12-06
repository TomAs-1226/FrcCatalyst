package frc.lib.catalyst.placement.reach;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Whole moves, with joints simulated the way Catalyst mechanisms actually behave: each one heads
 * for its own setpoint at its own speed, with no idea what the others are doing.
 */
class ReachFollowerTest {

    private static final double DT = 0.02;

    private static ReachSpace grid() {
        return ReachSpace.builder().joint("x", 0, 10, 1, 1).joint("y", 0, 10, 1, 1).build();
    }

    /** A wall at x = 5 from the bottom up to y = 7. */
    private static final ReachChecker WALL = q -> !(Math.round(q[0]) == 5 && q[1] <= 7.5);

    /** Move each joint toward its setpoint at its own top speed, independently. */
    private static void stepJoints(double[] q, double[] setpoint, double... speeds) {
        for (int i = 0; i < q.length; i++) {
            double max = speeds[i] * DT;
            q[i] += Math.max(-max, Math.min(max, setpoint[i] - q[i]));
        }
    }

    @Test
    void racingJointsNeverLeaveFreeSpaceWhicheverOneIsFaster() {
        // The same path, followed by an x joint 8x faster than y, then by a y joint 8x faster than x.
        for (double[] speeds : new double[][] {{4, 0.5}, {0.5, 4}, {1, 1}}) {
            ReachPlanner planner = new ReachPlanner(grid(), WALL);
            ReachFollower follower = new ReachFollower(planner, 0.05, 0.05);
            double[] q = {0, 0};
            assertTrue(follower.start(planner.plan(q, new double[] {10, 0})));

            ReachFollower.Step step = null;
            for (int loop = 0; loop < 5000; loop++) {
                step = follower.update(q);
                if (step.status() == ReachFollower.Status.ARRIVED) {
                    break;
                }
                assertEquals(ReachFollower.Status.MOVING, step.status(), step.reason());
                stepJoints(q, step.setpoint(), speeds);
                assertTrue(WALL.isFree(q), "joints at " + q[0] + ", " + q[1] + " are inside the wall"
                        + " with speeds " + speeds[0] + ", " + speeds[1]);
            }
            assertEquals(ReachFollower.Status.ARRIVED, step.status(), "never got there");
            assertEquals(10, q[0], 0.05);
            assertEquals(0, q[1], 0.05);
        }
    }

    @Test
    void itHeadsForALaterWaypointAsSoonAsThatIsSafeRatherThanStoppingAtEachCorner() {
        ReachPlanner planner = new ReachPlanner(grid(), WALL);
        ReachFollower follower = new ReachFollower(planner, 0.05, 0.05);
        ReachPath path = planner.plan(new double[] {0, 0}, new double[] {10, 0});
        follower.start(path);
        assertEquals(3, path.size());

        assertEquals(0, follower.update(new double[] {0, 0}).waypoint(), "first, up beside the wall");
        // Well short of the first waypoint's x, but already above the wall: the second is safe now.
        ReachFollower.Step over = follower.update(new double[] {1, 8});
        assertEquals(1, over.waypoint(), "it does not insist on reaching (4, 8) first");
        // Past the wall: straight to the goal, without visiting the second waypoint exactly.
        ReachFollower.Step down = follower.update(new double[] {6, 9});
        assertEquals(2, down.waypoint());
        assertArrayEquals(new double[] {10, 0}, down.setpoint(), 1e-9);
        assertEquals("clear to goal", down.reason());
    }

    @Test
    void itNeverGoesBackToAnEarlierWaypoint() {
        ReachPlanner planner = new ReachPlanner(grid(), WALL);
        ReachFollower follower = new ReachFollower(planner, 0.05, 0.05);
        follower.start(planner.plan(new double[] {0, 0}, new double[] {10, 0}));

        assertEquals(2, follower.update(new double[] {6, 9}).waypoint());
        // Shoved back over the wall's top. The first waypoint is reachable from here, but it was
        // only ever a way of getting to the later ones.
        ReachFollower.Step back = follower.update(new double[] {3, 9});
        assertEquals(ReachFollower.Status.OFF_PATH, back.status(),
                "the goal is not safely reachable from here and it will not retreat on its own");
    }

    @Test
    void knockedIntoABlockedCellItAsksToHoldWhereItIs() {
        ReachPlanner planner = new ReachPlanner(grid(), WALL);
        ReachFollower follower = new ReachFollower(planner, 0.05, 0.05);
        follower.start(planner.plan(new double[] {0, 0}, new double[] {10, 0}));

        ReachFollower.Step step = follower.update(new double[] {5, 3});
        assertEquals(ReachFollower.Status.OFF_PATH, step.status());
        assertArrayEquals(new double[] {5, 3}, step.setpoint(), 1e-9, "hold, do not lunge for a waypoint");
    }

    @Test
    void arrivalIsWithinToleranceOnEveryJoint() {
        ReachPlanner planner = new ReachPlanner(grid(), q -> true);
        ReachFollower follower = new ReachFollower(planner, 0.1, 0.5);
        follower.start(planner.plan(new double[] {0, 0}, new double[] {4, 4}));

        assertEquals(ReachFollower.Status.MOVING, follower.update(new double[] {3.8, 4}).status(),
                "x is 0.2 away and its tolerance is 0.1");
        assertEquals(ReachFollower.Status.ARRIVED, follower.update(new double[] {3.95, 4.4}).status());
    }

    @Test
    void withNoPathItIsIdleAndAsksForNothing() {
        ReachPlanner planner = new ReachPlanner(grid(), q -> true);
        ReachFollower follower = new ReachFollower(planner, 0.1, 0.1);

        ReachFollower.Step step = follower.update(new double[] {2, 3});
        assertEquals(ReachFollower.Status.IDLE, step.status());
        assertArrayEquals(new double[] {2, 3}, step.setpoint(), 1e-9);
        assertFalse(follower.active());
    }

    @Test
    void aPathThatWasNotFoundDoesNotStart() {
        ReachPlanner planner = new ReachPlanner(grid(), q -> q[0] < 8.5);
        ReachFollower follower = new ReachFollower(planner, 0.1, 0.1);

        assertFalse(follower.start(planner.plan(new double[] {0, 0}, new double[] {9, 0})));
        assertFalse(follower.start(null));
        assertEquals(ReachFollower.Status.IDLE, follower.update(new double[] {0, 0}).status());
    }

    @Test
    void aSensorThatReturnsGarbageIsOffPathNotACrash() {
        ReachPlanner planner = new ReachPlanner(grid(), q -> true);
        ReachFollower follower = new ReachFollower(planner, 0.1, 0.1);
        follower.start(planner.plan(new double[] {0, 0}, new double[] {4, 4}));

        assertEquals(ReachFollower.Status.OFF_PATH,
                follower.update(new double[] {Double.NaN, 1}).status());
    }

    @Test
    void theWayOutOfABlockedStartIsFollowedEvenThoughItHasNoGuarantee() {
        ReachPlanner planner = new ReachPlanner(grid(), WALL);
        ReachFollower follower = new ReachFollower(planner, 0.05, 0.05);
        double[] q = {5, 2};
        ReachPath path = planner.plan(q, new double[] {0, 0});
        assertTrue(path.escapedStart());
        follower.start(path);

        ReachFollower.Step first = follower.update(q);
        assertEquals(ReachFollower.Status.MOVING, first.status());
        assertEquals("leaving a start that was in collision", first.reason());
        for (int loop = 0; loop < 2000 && follower.update(q).status() != ReachFollower.Status.ARRIVED; loop++) {
            stepJoints(q, follower.update(q).setpoint(), 1, 1);
        }
        assertEquals(0, q[0], 0.05);
        assertEquals(0, q[1], 0.05);
    }

    @Test
    void tolerancesMustMatchTheSpace() {
        ReachPlanner planner = new ReachPlanner(grid(), q -> true);
        assertThrows(IllegalArgumentException.class, () -> new ReachFollower(planner, 0.1));
        assertThrows(IllegalArgumentException.class, () -> new ReachFollower(planner, 0.1, 0));
    }

    // ---- the real thing: an elevator carrying an arm past an intake -----------------------------

    private static ReachModel elevatorArm() {
        return ReachModel.builder()
                .at(0, 0.2).facingDegrees(90)
                .prismatic("elevator", 0, 1.0, 0.02, 1.5)
                .turnDegrees(-90)
                .revoluteDegrees("arm", -80, 90, 2, 180)
                .link("arm", 0.5, 0.03)
                .box("intake", 0.3, 0.0, 0.5, 0.45)
                .floor(0)
                .build();
    }

    @Test
    void anElevatorAndArmGetPastTheIntakeWithRealClearanceAtEveryInstant() {
        ReachModel model = elevatorArm();
        double margin = 0.02;
        // Stowed with the arm straight up; goal is reaching forward over the intake.
        double[] stow = {0.0, 90};
        double[] score = {0.6, -30};
        assertTrue(model.clearance(stow) > margin);
        assertTrue(model.clearance(score) > margin);
        assertTrue(model.clearance(new double[] {0.0, -30}) <= 0,
                "the trap: swing the arm before the elevator is up and it goes through the intake");

        // Whichever joint is quicker, and in both directions.
        for (double[] speeds : new double[][] {{1.5, 180}, {0.2, 400}, {3.0, 30}}) {
            for (double[][] move : new double[][][] {{stow, score}, {score, stow}}) {
                ReachPlanner planner = ReachPlanner.forModel(model, margin);
                ReachRunner runner = new ReachRunner(planner, new double[] {0.01, 1.0});
                double[] q = move[0].clone();
                double[] cmd = q.clone();
                runner.joint("elevator", () -> q[0], v -> cmd[0] = v)
                        .joint("arm", () -> q[1], v -> cmd[1] = v);

                ReachPath path = runner.request(move[1]);
                assertTrue(path.found(), path.reason());
                assertTrue(path.size() >= 2, "a single move would let the arm race the elevator");

                double worst = Double.POSITIVE_INFINITY;
                int loops = 0;
                while (!runner.arrived() && loops++ < 5000) {
                    runner.periodic();
                    stepJoints(q, cmd, speeds);
                    worst = Math.min(worst, model.clearance(q));
                }
                assertTrue(runner.arrived(), "did not arrive: " + runner.blocker());
                assertEquals(0, runner.replans(), "a clean move never needs to plan again");
                assertTrue(worst > margin, "closest approach was " + worst + " m with speeds "
                        + speeds[0] + ", " + speeds[1] + "; the margin asked for was " + margin);
            }
        }
    }

    @Test
    void anImpossibleRequestMovesNothingAndSaysWhy() {
        ReachModel model = elevatorArm();
        ReachPlanner planner = ReachPlanner.forModel(model, 0.02);
        double[] q = {0.0, 90};
        int[] commands = {0};
        ReachRunner runner = new ReachRunner(planner, new double[] {0.01, 1.0})
                .joint("elevator", () -> q[0], v -> commands[0]++)
                .joint("arm", () -> q[1], v -> commands[0]++);

        ReachPath path = runner.request(0.0, -30);
        runner.periodic();

        assertEquals(ReachPath.Status.GOAL_BLOCKED, path.status());
        assertTrue(runner.blocker().contains("intake"), runner.blocker());
        assertEquals(0, commands[0], "no setpoint was written for a move that cannot be made");
        assertFalse(runner.moving());
    }

    @Test
    void knockedOffThePathTheRunnerPlansAgainFromWhereItIs() {
        ReachPlanner planner = new ReachPlanner(grid(), WALL);
        double[] q = {0, 0};
        double[] cmd = {0, 0};
        ReachRunner runner = new ReachRunner(planner, new double[] {0.05, 0.05})
                .joint("x", () -> q[0], v -> cmd[0] = v)
                .joint("y", () -> q[1], v -> cmd[1] = v);
        runner.request(10, 0);
        runner.periodic();

        // Someone shoves the mechanism to the far side, low down: not on the planned route at all.
        q[0] = 7;
        q[1] = 9;
        runner.periodic();
        q[0] = 3;
        q[1] = 9;
        runner.periodic();

        assertEquals(1, runner.replans(), "one shove back over the wall, one new plan");
        for (int loop = 0; loop < 5000 && !runner.arrived(); loop++) {
            runner.periodic();
            stepJoints(q, cmd, 1, 1);
            assertTrue(WALL.isFree(q));
        }
        assertTrue(runner.arrived());
    }

    @Test
    void aRunnerWithAnUnboundJointRefusesToRunAndNamesIt() {
        ReachPlanner planner = new ReachPlanner(grid(), q -> true);
        ReachRunner runner = new ReachRunner(planner, new double[] {0.1, 0.1})
                .joint("x", () -> 0, v -> { });

        IllegalStateException e = assertThrows(IllegalStateException.class, () -> runner.request(1, 1));
        assertTrue(e.getMessage().contains("y"), e.getMessage());
        assertThrows(IllegalArgumentException.class, () -> runner.joint("wrist", () -> 0, v -> { }));
    }

    @Test
    void theSetpointSupplierHoldsStillUntilThereIsAMove() {
        ReachPlanner planner = new ReachPlanner(grid(), q -> true);
        double[] q = {2, 3};
        ReachRunner runner = new ReachRunner(planner, new double[] {0.1, 0.1})
                .joint("x", () -> q[0])
                .joint("y", () -> q[1]);

        assertEquals(2.0, runner.setpoint("x").getAsDouble(), 1e-9, "idle: wherever the joint already is");
        runner.request(8, 6);
        runner.periodic();
        assertEquals(8.0, runner.setpoint("x").getAsDouble(), 1e-9);
        assertEquals(6.0, runner.setpoint("y").getAsDouble(), 1e-9);
        runner.cancel();
        q[0] = 5;
        assertEquals(5.0, runner.setpoint("x").getAsDouble(), 1e-9, "cancelled: back to holding still");
    }
}
