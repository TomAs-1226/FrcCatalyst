package frc.lib.catalyst.placement.reach;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

/**
 * The reach move as a real command in a real scheduler, with stand-in mechanisms whose tracking
 * commands do what {@code LinearMechanism.track} and {@code RotationalMechanism.track} do: read a
 * supplier every loop and head for it.
 */
class ReachCommandsTest {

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

    private Scheduler scheduler;
    private final double[] q = {0, 0};
    private ReachPlanner planner;
    private ReachRunner runner;
    private final Mech xMech = new Mech("x");
    private final Mech yMech = new Mech("y");

    @BeforeEach
    void setUp() {
        scheduler = Scheduler.createIndependentScheduler();
        q[0] = 0;
        q[1] = 0;
        planner = new ReachPlanner(ReachSpace.builder()
                .joint("x", 0, 10, 1, 1).joint("y", 0, 10, 1, 1).build(), WALL);
        runner = new ReachRunner(planner, new double[] {0.05, 0.05})
                .joint("x", () -> q[0])
                .joint("y", () -> q[1]);
    }

    /** What a mechanism's track command does, at one unit per second. */
    private Command track(int joint, Mech mech, DoubleSupplier setpoint) {
        return Commands.run(() -> {
            double max = 1.0 * DT;
            q[joint] += Math.max(-max, Math.min(max, setpoint.getAsDouble() - q[joint]));
        }, mech).withName("track " + mech.getName());
    }

    private CatalystCommand move(double x, double y) {
        return ReachCommands.moveTo(runner, new double[] {x, y},
                track(0, xMech, runner.setpoint("x")),
                track(1, yMech, runner.setpoint("y")));
    }

    private int runUntilDone(Command command, int maxLoops) {
        scheduler.schedule(command);
        int loops = 0;
        do {
            scheduler.run();
            loops++;
            assertTrue(WALL.isFree(q), "joints at " + q[0] + ", " + q[1] + " are inside the wall");
        } while (scheduler.isRunning(command) && loops < maxLoops);
        return loops;
    }

    @Test
    void aMoveGoesRoundTheWallAndEndsWhenItArrives() {
        CatalystCommand command = move(10, 0);
        int loops = runUntilDone(command, 5000);

        assertFalse(scheduler.isRunning(command), "the command should end by itself on arrival");
        assertTrue(runner.arrived());
        assertEquals(10, q[0], 0.05);
        assertEquals(0, q[1], 0.05);
        // 18 s of travel at 50 Hz; anything much longer means it stopped at corners.
        assertTrue(loops < 18 / DT + 50, "took " + loops + " loops");
    }

    @Test
    void itRequiresEveryMechanismItMoves() {
        CatalystCommand command = move(10, 0);

        assertTrue(command.requirements().contains(xMech));
        assertTrue(command.requirements().contains(yMech));
    }

    @Test
    void aRefusedMoveEndsAtOnceAndMovesNothing() {
        q[0] = 2;
        q[1] = 2;
        CatalystCommand command = move(5, 3);   // inside the wall
        int loops = runUntilDone(command, 50);

        assertTrue(loops <= 2, "a refused request should not hold the mechanisms, ran " + loops);
        assertFalse(runner.arrived());
        assertTrue(runner.blocker().contains("goal"), runner.blocker());
        assertEquals(2, q[0], 1e-9, "x was not moved");
        assertEquals(2, q[1], 1e-9, "y was not moved");
    }

    @Test
    void thePlanIsMadeWhenTheCommandStartsNotWhenItIsBuilt() {
        CatalystCommand command = move(0, 0);
        // Built at (0,0); by the time it is scheduled the mechanism is on the other side.
        q[0] = 10;
        q[1] = 0;
        runUntilDone(command, 5000);

        assertTrue(runner.arrived());
        assertEquals(0, q[0], 0.05, "it planned from where the joints were when it started");
    }

    @Test
    void theSameCommandCanBeRunAgain() {
        CatalystCommand there = move(10, 0);
        CatalystCommand back = move(0, 0);
        runUntilDone(there, 5000);
        runUntilDone(back, 5000);
        runUntilDone(there, 5000);

        assertTrue(runner.arrived());
        assertEquals(10, q[0], 0.05);
    }

    @Test
    void theFollowUpRunsOnlyIfTheMoveArrived() {
        AtomicInteger scored = new AtomicInteger();
        AtomicInteger failed = new AtomicInteger();
        Command good = ReachCommands.moveToOrElse(runner, new double[] {3, 3},
                Commands.runOnce(scored::incrementAndGet), Commands.runOnce(failed::incrementAndGet),
                track(0, xMech, runner.setpoint("x")), track(1, yMech, runner.setpoint("y")));
        runUntilDone(good, 5000);
        assertEquals(1, scored.get());
        assertEquals(0, failed.get());

        Command bad = ReachCommands.moveToOrElse(runner, new double[] {5, 3},
                Commands.runOnce(scored::incrementAndGet), Commands.runOnce(failed::incrementAndGet),
                track(0, xMech, runner.setpoint("x")), track(1, yMech, runner.setpoint("y")));
        runUntilDone(bad, 200);
        assertEquals(1, scored.get(), "a refused move must not score");
        assertEquals(1, failed.get());
    }

    @Test
    void aMoveWithNothingToMoveIsAMistakeWorthCatching() {
        assertThrows(IllegalArgumentException.class,
                () -> ReachCommands.moveTo(runner, new double[] {1, 1}));
        assertThrows(IllegalArgumentException.class,
                () -> ReachCommands.moveTo(null, new double[] {1, 1}, Commands.none()));
    }
}
