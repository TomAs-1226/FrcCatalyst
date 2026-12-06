package frc.lib.catalyst.command;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.core.CatalystFaults;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

/**
 * Commands Catalyst did not build: written against WPILib directly, or scheduled by another
 * library. Nothing in them isolates a failure, so the library has to do it from outside.
 */
class ForeignCommandTest {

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
    private final AtomicInteger driveTicks = new AtomicInteger();
    private final AtomicInteger ledTicks = new AtomicInteger();

    @BeforeEach
    void setUp() {
        scheduler = Scheduler.createIndependentScheduler();
        driveTicks.set(0);
        ledTicks.set(0);
    }

    /** A plain WPILib command, with no Catalyst around it, that throws on its {@code onLoop}-th loop. */
    private static Command raw(int onLoop, String name, Mechanism... requirements) {
        AtomicInteger loops = new AtomicInteger();
        java.util.function.Consumer<org.wpilib.command3.Coroutine> body = coroutine -> {
            while (true) {
                if (loops.incrementAndGet() >= onLoop) {
                    throw new IllegalStateException(name + " read a dead encoder");
                }
                coroutine.yield();
            }
        };
        return requirements.length == 0
                ? Command.noRequirements(body).named(name)
                : Command.requiring(List.of(requirements)).executing(body).named(name);
    }

    private void bystandersAround(Command middle) {
        scheduler.schedule(Commands.run(driveTicks::incrementAndGet).withName("drive"));
        scheduler.schedule(middle);
        scheduler.schedule(Commands.run(ledTicks::incrementAndGet).withName("leds"));
    }

    private void run(int loops) {
        for (int i = 0; i < loops; i++) {
            SchedulerGuard.run(scheduler);
        }
    }

    @Test
    void unguardedARawCommandThatThrowsComesOutOfTheScheduler() {
        scheduler.schedule(raw(1, "rawBare"));

        assertThrows(IllegalStateException.class, scheduler::run, "what the guard is there for");
    }

    @Test
    void theGuardCatchesARawCommandAndNamesIt() {
        Command bad = raw(3, "rawShooterA");
        bystandersAround(bad);

        assertDoesNotThrow(() -> run(10));

        assertFalse(scheduler.isScheduledOrRunning(bad), "the failing command is gone");
        assertEquals(1, CatalystFaults.of("Command rawShooterA").count(),
                "filed under the command's own name, not under the scheduler");
        assertTrue(CatalystFaults.of("Command rawShooterA").lastMessage().contains("dead encoder"));
        // Every other command ran on every loop but, at most, the one the failure happened in.
        assertTrue(driveTicks.get() >= 9, "drive ticks " + driveTicks.get());
        assertTrue(ledTicks.get() >= 9, "led ticks " + ledTicks.get());
    }

    @Test
    void aRawDefaultCommandThatThrowsEveryLoopIsGuardedAfterItsFirstFailure() {
        Mech intake = new Mech("intake");
        Command idle = raw(1, "rawIdleB", intake);
        scheduler.setDefaultCommand(intake, idle);
        scheduler.schedule(Commands.run(driveTicks::incrementAndGet).withName("drive"));
        scheduler.schedule(Commands.run(ledTicks::incrementAndGet).withName("leds"));

        assertDoesNotThrow(() -> run(50));

        // Unguarded it would cost whichever commands run after it a loop, every loop.
        assertTrue(driveTicks.get() >= 49, "drive ticks " + driveTicks.get());
        assertTrue(ledTicks.get() >= 49, "led ticks " + ledTicks.get());
        assertTrue(scheduler.getDefaultCommandFor(intake) instanceof CatalystCommand,
                "the default command was registered again, guarded");
        assertTrue(CatalystFaults.of("Command rawIdleB").count() >= 10, "and it still reports each failure");
    }

    @Test
    void aRawCommandInsideACatalystGroupIsGuardedByTheGroup() {
        List<String> ran = new ArrayList<>();
        Command root = Commands.sequence(
                raw(2, "rawArmMove"),
                Commands.runOnce(() -> ran.add("score")).withName("score"))
                .withName("rawScoreC");
        bystandersAround(root);

        // The plain scheduler, with no guard under it: the group alone has to hold.
        assertDoesNotThrow(() -> {
            for (int i = 0; i < 10; i++) {
                scheduler.run();
            }
        });

        assertTrue(ran.isEmpty(), "the step after the one that failed did not run");
        assertFalse(scheduler.isScheduledOrRunning(root));
        assertEquals(1, CatalystFaults.of("Command rawScoreC").count());
        assertEquals(10, driveTicks.get(), "nothing else missed a loop");
        assertEquals(10, ledTicks.get(), "nothing else missed a loop");
    }

    @Test
    void rawCommandsHandedToTheOtherCombinatorsAreGuardedToo() {
        scheduler.schedule(Commands.parallel(raw(1, "p")).withName("rawParD"));
        scheduler.schedule(Commands.race(raw(1, "r")).withName("rawRaceD"));
        scheduler.schedule(Commands.either(raw(1, "e"), Commands.none(), () -> true).withName("rawEitherD"));
        scheduler.schedule(Commands.defer(() -> raw(1, "d")).withName("rawDeferD"));
        scheduler.schedule(Commands.repeatingSequence(raw(1, "s")).withName("rawRepeatD"));
        scheduler.schedule(Commands.none().then(raw(1, "t")).withName("rawThenD"));
        scheduler.schedule(Commands.run(() -> { }).together(raw(1, "g")).withName("rawTogetherD"));
        scheduler.schedule(Commands.run(() -> { }).racing(raw(1, "c")).withName("rawRacingD"));

        assertDoesNotThrow(() -> {
            for (int i = 0; i < 5; i++) {
                scheduler.run();
            }
        });

        for (String name : List.of("rawParD", "rawRaceD", "rawEitherD", "rawDeferD", "rawRepeatD",
                "rawThenD", "rawTogetherD", "rawRacingD")) {
            assertEquals(1, CatalystFaults.of("Command " + name).count(), name);
        }
    }

    @Test
    void aPeriodicCallbackThatThrowsIsCaughtToo() {
        scheduler.schedule(Commands.run(driveTicks::incrementAndGet).withName("drive"));
        scheduler.addPeriodic(() -> {
            throw new IllegalStateException("joystick unplugged");
        });

        assertDoesNotThrow(() -> run(3));
        assertTrue(CatalystFaults.of("Scheduler").count() >= 1);
    }

    @Test
    void aLoopWithNothingWrongReportsNothing() {
        scheduler.schedule(Commands.run(driveTicks::incrementAndGet).withName("drive"));

        assertTrue(SchedulerGuard.run(scheduler));
        assertEquals(1, driveTicks.get());
    }
}
