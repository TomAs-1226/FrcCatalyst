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
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

/**
 * One command throwing must cost that command and nothing else.
 *
 * <p>Measured on the released alpha-7 scheduler before this was written: an exception from a
 * command's body comes straight out of {@code Scheduler.run()}, and every command that had not yet
 * run in that loop is skipped. Uncaught in the robot loop, it restarts the robot program.
 */
class CommandFaultIsolationTest {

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
        CatalystFaults.setEnabled(true);
        driveTicks.set(0);
        ledTicks.set(0);
    }

    @AfterEach
    void restore() {
        CatalystFaults.setEnabled(true);
    }

    /** A command that throws on its {@code onLoop}-th loop. */
    private CatalystCommand throwsOn(int onLoop, String name, Mechanism... requirements) {
        AtomicInteger loops = new AtomicInteger();
        return Commands.run(() -> {
            if (loops.incrementAndGet() == onLoop) {
                throw new IllegalStateException(name + " hit a null sensor frame");
            }
        }, requirements).withName(name);
    }

    /** Commands on either side of the failing one, so "skipped this loop" shows whatever the order. */
    private void scheduleBystanders() {
        scheduler.schedule(Commands.run(driveTicks::incrementAndGet).withName("drive"));
    }

    private void scheduleLateBystander() {
        scheduler.schedule(Commands.run(ledTicks::incrementAndGet).withName("leds"));
    }

    private void run(int loops) {
        for (int i = 0; i < loops; i++) {
            scheduler.run();
        }
    }

    @Test
    void aCommandThatThrowsDoesNotComeOutOfTheSchedulerAndNothingElseMissesALoop() {
        scheduleBystanders();
        Command bad = throwsOn(3, "intakeA");
        scheduler.schedule(bad);
        scheduleLateBystander();

        assertDoesNotThrow(() -> run(10));

        assertEquals(10, driveTicks.get(), "the drivetrain ran on every loop, including the bad one");
        assertEquals(10, ledTicks.get(), "so did the command scheduled after the one that threw");
        assertFalse(scheduler.isScheduledOrRunning(bad), "the failing command is gone");
        assertEquals(1, CatalystFaults.of("Command intakeA").count());
        assertTrue(CatalystFaults.of("Command intakeA").lastMessage().contains("null sensor frame"));
    }

    @Test
    void aSequenceStopsAtTheStepThatFailed() {
        List<String> ran = new ArrayList<>();
        Command root = Commands.sequence(
                throwsOn(2, "moveArm"),
                Commands.runOnce(() -> ran.add("score")).withName("score"))
                .withName("scoreHighB");
        scheduler.schedule(root);

        run(6);

        assertTrue(ran.isEmpty(), "scoring after an arm move that failed is the thing to prevent");
        assertFalse(scheduler.isScheduledOrRunning(root));
        assertEquals(1, CatalystFaults.of("Command scoreHighB").count(),
                "the fault is filed under the command the team scheduled, not its inner step");
    }

    @Test
    void cleanupRunsOnceAndSeesAnInterruption() {
        List<Boolean> innerEnds = new ArrayList<>();
        List<Boolean> outerEnds = new ArrayList<>();
        Command root = Commands.sequence(
                throwsOn(2, "stepC").finallyDo(innerEnds::add),
                Commands.none())
                .withName("routineC").finallyDo(outerEnds::add);
        scheduler.schedule(root);

        run(6);

        assertEquals(List.of(true), innerEnds);
        assertEquals(List.of(true), outerEnds);
    }

    @Test
    void theMechanismGoesBackToItsDefaultCommand() {
        Mech arm = new Mech("arm");
        AtomicInteger holdTicks = new AtomicInteger();
        scheduler.setDefaultCommand(arm, Commands.run(holdTicks::incrementAndGet, arm).withName("hold"));
        run(2);
        int before = holdTicks.get();

        scheduler.schedule(throwsOn(2, "armMoveD", arm));
        run(8);

        assertTrue(holdTicks.get() > before + 3,
                "the hold should have taken the arm back, ticks " + before + " -> " + holdTicks.get());
    }

    @Test
    void aDefaultCommandThatThrowsEveryLoopDoesNotStarveTheRest() {
        Mech intake = new Mech("intake");
        scheduler.setDefaultCommand(intake, Commands.run(() -> {
            throw new IllegalStateException("device never enumerated");
        }, intake).withName("intakeIdleE"));
        scheduleBystanders();
        scheduleLateBystander();

        assertDoesNotThrow(() -> run(50));

        assertTrue(driveTicks.get() >= 49, "drive ticks " + driveTicks.get());
        assertTrue(ledTicks.get() >= 49, "led ticks " + ledTicks.get());
        assertTrue(CatalystFaults.of("Command intakeIdleE").count() >= 10);
    }

    @Test
    void aConditionThatThrowsIsIsolatedToo() {
        scheduleBystanders();
        AtomicInteger checks = new AtomicInteger();
        Command waits = Commands.idle().untilTrue(() -> {
            if (checks.incrementAndGet() == 2) {
                throw new IllegalStateException("limit switch read failed");
            }
            return false;
        }).withName("waitForLimitF");
        scheduler.schedule(waits);

        assertDoesNotThrow(() -> run(6));

        assertEquals(6, driveTicks.get());
        assertFalse(scheduler.isScheduledOrRunning(waits));
        assertEquals(1, CatalystFaults.of("Command waitForLimitF").count());
    }

    @Test
    void cancellingACommandIsNotAFault() {
        Command plain = Commands.run(() -> { }).withName("plainG");
        scheduler.schedule(plain);
        run(2);
        scheduler.cancel(plain);
        run(2);

        assertEquals(0, CatalystFaults.of("Command plainG").count());
    }

    @Test
    void switchedOffTheExceptionComesOutOfTheSchedulerAsItUsedTo() {
        CatalystFaults.setEnabled(false);
        scheduler.schedule(throwsOn(2, "intakeH"));

        assertThrows(IllegalStateException.class, () -> run(5));
        assertEquals(0, CatalystFaults.of("Command intakeH").count());
    }
}
