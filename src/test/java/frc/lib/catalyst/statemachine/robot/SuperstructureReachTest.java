package frc.lib.catalyst.statemachine.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.command.CatalystSubsystem;
import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.placement.reach.ReachChecker;
import frc.lib.catalyst.placement.reach.ReachPlanner;
import frc.lib.catalyst.placement.reach.ReachSpace;
import frc.lib.catalyst.statemachine.Handle;
import frc.lib.catalyst.statemachine.mech.ReachGroup;
import java.util.Set;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/**
 * A reach group driven by a real {@link Superstructure}, on the scheduler a robot uses.
 *
 * <p>{@code ReachGroupTest} starts and cancels the pursue commands by hand and calls
 * {@code update()} itself. Nothing there shows that the pieces a robot actually has do the same
 * job: the builder finding the group behind a bound joint, {@code periodic()} stepping it, the
 * goal runners installed as default commands forking the joints' commands, and the engine calling
 * the state settled only when the joints have really gone round the obstacle. This does.
 *
 * <p>The wall is the one from {@code ReachGroupTest}: at x = 5, up to y = 7.5.
 */
class SuperstructureReachTest {

    private static final double DT = 0.02;

    private static final ReachChecker WALL = q -> !(Math.round(q[0]) == 5 && q[1] <= 7.5);

    private enum State { STOW, SCORE, INSIDE }

    private static final class Axis extends CatalystSubsystem {
        Axis(String name) {
            super(name);
        }
    }

    /** The joint's ordinary binding: a goal is a position. */
    private final class Plain implements Actuator<Double> {
        private final String key;
        private final int joint;
        private final Mechanism mech;

        Plain(String key, int joint, Mechanism mech) {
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
        public Command pursueCommand(Double goal) {
            return Commands.run(() -> { }, mech).withName("hold " + key);
        }

        @Override
        public Set<Mechanism> requirements() {
            return Set.of(mech);
        }
    }

    private static int built;

    private final double[] q = {0, 0};
    private double now;
    private ReachGroup group;
    private Superstructure<State> superstructure;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(), "no HAL, no Driver Station state");
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        int n = ++built;
        Axis xMech = new Axis("ReachX" + n);
        Axis yMech = new Axis("ReachY" + n);
        group = new ReachGroup(new ReachPlanner(ReachSpace.builder()
                .joint("x", 0, 10, 1, 1).joint("y", 0, 10, 1, 1).build(), WALL), 0.05, 0.05);

        var b = Superstructure.builder(State.class, "ReachSuper" + n).clock(() -> now).logging(false);
        Handle<Double> x = b.bind("x", group.joint("x", new Plain("x", 0, xMech), () -> q[0],
                Double::doubleValue, s -> track(0, xMech, s)));
        Handle<Double> y = b.bind("y", group.joint("y", new Plain("y", 1, yMech), () -> q[1],
                Double::doubleValue, s -> track(1, yMech, s)));
        superstructure = b
                .state(State.STOW, s -> s.set(x, 0.0).set(y, 0.0))
                .state(State.SCORE, s -> s.set(x, 10.0).set(y, 0.0))
                .state(State.INSIDE, s -> s.set(x, 5.0).set(y, 3.0))
                .allowBoth(State.STOW, State.SCORE)
                .allowBoth(State.STOW, State.INSIDE)
                .initialState(State.STOW)
                .defaultTimeout(60)
                .build();
        // What a robot does at init: the machine takes no request until it has been told where
        // the mechanisms are.
        superstructure.engine().seed(State.STOW);
    }

    @AfterEach
    void tidy() {
        // Not cancelAll(): on alpha-7 it throws ConcurrentModificationException when a cancelled
        // command has forked children, which every goal runner here does. Each test builds its own
        // mechanisms instead, so what an earlier test left running touches nothing of this one's.
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    /** What a mechanism's track command does, at one unit per second; NaN leaves the target alone. */
    private Command track(int joint, Mechanism mech, DoubleSupplier setpoint) {
        return Commands.run(() -> {
            double wanted = setpoint.getAsDouble();
            if (Double.isNaN(wanted)) {
                return;
            }
            double max = 1.0 * DT;
            q[joint] += Math.max(-max, Math.min(max, wanted - q[joint]));
        }, mech).withName("track " + mech.getName());
    }

    /** One robot loop, and the wall checked after it. */
    private void loop() {
        now += DT;
        Scheduler.getDefault().run();
        assertTrue(WALL.isFree(q), "joints at " + q[0] + ", " + q[1] + " are inside the wall");
    }

    @Test
    void theBuilderFindsTheGroupBehindABoundJoint() {
        assertEquals(1, superstructure.reachGroups().size());
        assertSame(group, superstructure.reachGroups().get(0));
    }

    @Test
    void aStateChangeTakesTheJointsOverTheWallAndSettlesThere() {
        for (int i = 0; i < 10; i++) {
            loop();
        }
        Scheduler.getDefault().schedule(superstructure.goTo(State.SCORE));

        int loops = 0;
        while (!superstructure.isSettledAt(State.SCORE) && loops < 5000) {
            loop();
            loops++;
        }

        assertTrue(superstructure.isSettledAt(State.SCORE),
                "after " + loops + " loops the joints are at " + q[0] + ", " + q[1] + ": "
                        + superstructure.summary() + " / " + superstructure.blocker() + " / "
                        + group.blocker());
        assertEquals(10, q[0], 0.05);
        assertEquals(0, q[1], 0.05);
        assertTrue(group.plans() >= 1, "the planner was used");
        assertFalse(superstructure.isFaulted());
    }

    @Test
    void aStateWhoseGoalIsInsideTheWallMovesNothingAndSaysWhy() {
        q[0] = 2;
        q[1] = 2;
        loop();
        Scheduler.getDefault().schedule(superstructure.goTo(State.INSIDE));
        for (int i = 0; i < 5; i++) {
            loop();
        }
        assertEquals(State.INSIDE, superstructure.target(),
                "the request was taken: " + superstructure.summary() + " / " + superstructure.blocker());
        double[] held = q.clone();

        for (int i = 0; i < 200; i++) {
            loop();
        }

        assertEquals(held[0], q[0], 1e-9, "x was not moved");
        assertEquals(held[1], q[1], 1e-9, "y was not moved");
        assertFalse(superstructure.isSettledAt(State.INSIDE));
        assertTrue(group.blocker().contains("goal"), group.blocker());
    }
}
