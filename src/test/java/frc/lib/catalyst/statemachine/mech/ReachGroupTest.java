package frc.lib.catalyst.statemachine.mech;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.placement.reach.ReachChecker;
import frc.lib.catalyst.placement.reach.ReachPlanner;
import frc.lib.catalyst.placement.reach.ReachSpace;
import frc.lib.catalyst.statemachine.robot.Actuator;
import java.util.Set;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

/**
 * Two joints with a wall between where they are and where a state wants them, driven the way the
 * state machine drives them: one pursue command per joint, started and cancelled independently,
 * with the group stepped once a loop before the commands run.
 *
 * <p>The wall stands at x = 5 and reaches up to y = 7.5, so the straight line from (0, 0) to
 * (10, 0) goes through it and the only way across is over the top.
 */
class ReachGroupTest {

    private static final double DT = 0.02;

    private static final ReachChecker WALL = q -> !(Math.round(q[0]) == 5 && q[1] <= 7.5);

    private static final class Mech implements Mechanism {
        private final String name;

        Mech(String name) {
            this.name = name;
        }

        @Override
        public String getName() {
            return name;
        }
    }

    /** The joint's ordinary binding: a goal is a position, and a NaN goal is one it cannot resolve. */
    private final class Plain implements Actuator<Double> {
        private final String key;
        private final int joint;
        private final Mech mech;
        int ordinaryPursues;

        Plain(String key, int joint, Mech mech) {
            this.key = key;
            this.joint = joint;
            this.mech = mech;
        }

        @Override
        public String key() {
            return key;
        }

        @Override
        public boolean atGoal(Double goal, double secondsSinceApplied) {
            return Math.abs(q[joint] - goal) < 0.05;
        }

        @Override
        public String note(Double goal) {
            return "ordinary note";
        }

        @Override
        public Command pursueCommand(Double goal) {
            ordinaryPursues++;
            return Commands.run(() -> { }, mech).withName("hold " + key);
        }

        @Override
        public Set<Mechanism> requirements() {
            return Set.of(mech);
        }
    }

    private Scheduler scheduler;
    private final double[] q = {0, 0};
    private final Mech xMech = new Mech("x");
    private final Mech yMech = new Mech("y");
    private Plain xPlain;
    private Plain yPlain;
    private ReachGroup group;
    private Actuator<Double> x;
    private Actuator<Double> y;
    private boolean positionFails;

    @BeforeEach
    void setUp() {
        scheduler = Scheduler.createIndependentScheduler();
        q[0] = 0;
        q[1] = 0;
        positionFails = false;
        group = new ReachGroup(planner(WALL), 0.05, 0.05);
        xPlain = new Plain("x", 0, xMech);
        yPlain = new Plain("y", 1, yMech);
        x = group.joint("x", xPlain, () -> {
            if (positionFails) {
                throw new IllegalStateException("encoder gone");
            }
            return q[0];
        }, Double::doubleValue, s -> track(0, xMech, s));
        y = group.joint("y", yPlain, () -> q[1], Double::doubleValue, s -> track(1, yMech, s));
    }

    private static ReachPlanner planner(ReachChecker checker) {
        return new ReachPlanner(ReachSpace.builder()
                .joint("x", 0, 10, 1, 1).joint("y", 0, 10, 1, 1).build(), checker);
    }

    /** What a mechanism's track command does, at one unit per second; NaN leaves the target alone. */
    private Command track(int joint, Mech mech, DoubleSupplier setpoint) {
        return Commands.run(() -> {
            double wanted = setpoint.getAsDouble();
            if (Double.isNaN(wanted)) {
                return;
            }
            double max = 1.0 * DT;
            q[joint] += Math.max(-max, Math.min(max, wanted - q[joint]));
        }, mech).withName("track " + mech.getName());
    }

    /** One robot loop: the group first, as Superstructure.periodic does, then the commands. */
    private void loop() {
        group.update();
        scheduler.run();
        assertTrue(WALL.isFree(q), "joints at " + q[0] + ", " + q[1] + " are inside the wall");
    }

    private int loopUntil(java.util.function.BooleanSupplier done, int maxLoops) {
        int loops = 0;
        while (!done.getAsBoolean() && loops < maxLoops) {
            loop();
            loops++;
        }
        return loops;
    }

    private boolean at(double xGoal, double yGoal) {
        return Math.abs(q[0] - xGoal) < 0.05 && Math.abs(q[1] - yGoal) < 0.05;
    }

    @Test
    void twoJointsSentToAStateGoOverTheWallNotThroughIt() {
        scheduler.schedule(x.pursueCommand(10.0));
        scheduler.schedule(y.pursueCommand(0.0));

        int loops = loopUntil(() -> at(10, 0), 5000);

        assertTrue(at(10, 0), "ended at " + q[0] + ", " + q[1]);
        assertTrue(group.following());
        assertEquals("", group.blocker());
        // 26 units of travel over the top at one unit a second, with the joints moving together.
        assertTrue(loops < 20 / DT, "took " + loops + " loops");
        assertEquals(0, xPlain.ordinaryPursues, "the ordinary straight-line command was not used");
    }

    @Test
    void aGoalInsideTheWallMovesNothingAndTheBindingSaysWhy() {
        q[0] = 2;
        q[1] = 2;
        scheduler.schedule(x.pursueCommand(5.0));
        scheduler.schedule(y.pursueCommand(3.0));

        loopUntil(() -> false, 100);

        assertEquals(2, q[0], 1e-9, "x was not moved");
        assertEquals(2, q[1], 1e-9, "y was not moved");
        assertFalse(group.following());
        assertTrue(group.blocker().contains("goal"), group.blocker());
        assertTrue(x.note(5.0).startsWith("reach: "), x.note(5.0));
    }

    @Test
    void aRefusedPlanIsRetriedOnAPeriodNotEveryLoop() {
        q[0] = 2;
        q[1] = 2;
        scheduler.schedule(x.pursueCommand(5.0));
        scheduler.schedule(y.pursueCommand(3.0));

        loopUntil(() -> false, 4 * ReachGroup.RETRY_LOOPS);

        assertTrue(group.plans() >= 3 && group.plans() <= 6, "planned " + group.plans() + " times");
    }

    @Test
    void withoutAProblemTheOrdinaryNoteIsShown() {
        scheduler.schedule(x.pursueCommand(3.0));
        scheduler.schedule(y.pursueCommand(0.0));
        loopUntil(() -> at(3, 0), 1000);

        assertEquals("ordinary note", x.note(3.0));
    }

    @Test
    void aJointSomethingElseIsDrivingIsAnObstacleWhereItIs() {
        // Only x belongs to the state machine; y is the driver's, and is below the top of the wall.
        scheduler.schedule(x.pursueCommand(10.0));

        loopUntil(() -> false, 600);
        assertTrue(q[0] < 4.6, "x waited on its side of the wall, at " + q[0]);
        assertEquals(0, q[1], 1e-9, "the group did not move a joint it does not control");

        // The driver lifts y clear. The group notices, plans again, and x goes across.
        q[1] = 9;
        loopUntil(() -> Math.abs(q[0] - 10) < 0.05, 1000);

        assertEquals(10, q[0], 0.05);
        assertEquals(9, q[1], 1e-9);
    }

    @Test
    void aGoalThatChangesPartWayIsPlannedAgainFromWhereTheJointsAre() {
        Command toFar = x.pursueCommand(10.0);
        scheduler.schedule(toFar);
        scheduler.schedule(y.pursueCommand(0.0));
        loopUntil(() -> q[1] > 4, 2000);
        int before = group.plans();

        // What GoalRunner does on a new goal: cancel the old pursue command, start the new one.
        scheduler.cancel(toFar);
        scheduler.schedule(x.pursueCommand(0.0));
        loopUntil(() -> at(0, 0), 3000);

        assertTrue(at(0, 0), "ended at " + q[0] + ", " + q[1]);
        assertTrue(group.plans() > before);
    }

    @Test
    void whenEveryJointIsGivenUpTheGroupGoesQuiet() {
        Command px = x.pursueCommand(10.0);
        Command py = y.pursueCommand(0.0);
        scheduler.schedule(px);
        scheduler.schedule(py);
        loopUntil(() -> q[1] > 2, 2000);

        scheduler.cancel(px);
        scheduler.cancel(py);
        double[] left = q.clone();
        int plans = group.plans();
        loopUntil(() -> false, 100);

        assertEquals(left[0], q[0], 1e-9);
        assertEquals(left[1], q[1], 1e-9);
        assertFalse(group.following());
        assertEquals(plans, group.plans(), "nothing to plan for");
        assertEquals("", group.blocker());
    }

    @Test
    void aGoalThatIsNotAPositionIsLeftToTheOrdinaryBinding() {
        scheduler.schedule(x.pursueCommand(Double.NaN));
        loopUntil(() -> false, 20);

        assertEquals(1, xPlain.ordinaryPursues);
        assertEquals(0, group.plans());
    }

    @Test
    void aPositionThatCannotBeReadHoldsTheJointsAndNeverThrows() {
        scheduler.schedule(x.pursueCommand(10.0));
        scheduler.schedule(y.pursueCommand(0.0));
        loopUntil(() -> q[1] > 3, 2000);

        // y stops where it is. x, the joint that cannot be read, finishes the step it was on, to a
        // waypoint already checked as clear, and stops there.
        positionFails = true;
        loopUntil(() -> false, 100);
        double[] held = q.clone();
        loopUntil(() -> false, 100);

        assertTrue(group.blocker().contains("encoder gone"), group.blocker());
        assertFalse(group.following());
        assertFalse(at(10, 0));
        assertEquals(held[0], q[0], 1e-9, "x stopped");
        assertEquals(held[1], q[1], 1e-9, "y stopped");

        positionFails = false;
        loopUntil(() -> at(10, 0), 5000);
        assertTrue(at(10, 0), "it picked the move up again once the position came back");
    }

    @Test
    void aJointKeepsItsOrdinaryBindingsAnswers() {
        assertEquals("x", x.key());
        assertEquals(Set.of(xMech), x.requirements());
        q[0] = 4;
        assertTrue(x.atGoal(4.0, 0));
        assertFalse(x.atGoal(6.0, 0));
        assertNull(x.holdCommand(4.0));
    }

    @Test
    void aJointLeadsBackToItsGroup() {
        assertSame(group, ReachGroup.of(x));
        assertNull(ReachGroup.of(xPlain));
    }

    @Test
    void aJointMustBeInTheSpaceAndOnlyOnce() {
        assertThrows(IllegalArgumentException.class,
                () -> group.joint("wrist", xPlain, () -> 0, Double::doubleValue, s -> track(0, xMech, s)));
        assertThrows(IllegalArgumentException.class,
                () -> group.joint("x", xPlain, () -> 0, Double::doubleValue, s -> track(0, xMech, s)));
    }

    @Test
    void aSpaceWithAJointNobodyBoundHoldsAndSaysWhich() {
        ReachGroup partial = new ReachGroup(planner(WALL), 0.05, 0.05);
        Actuator<Double> only = partial.joint("x", xPlain, () -> q[0], Double::doubleValue,
                s -> track(0, xMech, s));
        scheduler.schedule(only.pursueCommand(3.0));

        for (int i = 0; i < 50; i++) {
            partial.update();
            scheduler.run();
        }

        assertEquals(0, q[0], 1e-9);
        assertTrue(partial.blocker().contains("'y'"), partial.blocker());
    }
}
