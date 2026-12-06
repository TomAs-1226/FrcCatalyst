package frc.lib.catalyst.opmode;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.core.CatalystFaults;
import frc.lib.catalyst.system.SystemCoreSim;
import frc.lib.catalyst.system.SystemCoreSource;
import frc.lib.catalyst.system.SystemCoreStatus;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/**
 * Nothing a team writes in an opmode's hooks may take the robot program down.
 *
 * <p>An exception out of {@code start()} or {@code periodic()} reaches WPILib's loop, which ends
 * the program. It restarts, the same opmode is still selected, and it throws again.
 */
class OpModeFaultTest {

    @BeforeEach
    void setUp() {
        SystemCoreStatus.useSource(SystemCoreSim.healthy().withAvailable(false));
        assertTrue(HAL.initialize(), "no HAL, no Driver Station state");
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    @AfterEach
    void tidy() {
        SystemCoreStatus.useSource(SystemCoreSource.unavailable());
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    /** An opmode that fails wherever it is told to. */
    private static final class Broken extends CatalystOpMode {
        final String failIn;
        final String label;
        final AtomicInteger periodics = new AtomicInteger();

        Broken(String label, String failIn) {
            super(false);
            this.label = label;
            this.failIn = failIn;
        }

        @Override public String name() {
            return label;
        }

        @Override protected void onStart() {
            if (failIn.equals("start")) {
                throw new IllegalStateException("auto path file missing");
            }
        }

        @Override protected void onPeriodic() {
            periodics.incrementAndGet();
            if (failIn.equals("periodic")) {
                throw new NullPointerException("operator controller unplugged");
            }
            if (failIn.equals("recursion")) {
                recurse(0);
            }
        }

        @Override protected void onEnd() {
            if (failIn.equals("end")) {
                throw new IllegalStateException("could not save the log");
            }
        }

        private int recurse(int depth) {
            return recurse(depth + 1) + 1;
        }
    }

    @Test
    void anOpModeWhoseSetupThrowsStillStartsAndTheBugSaysWhere() {
        Broken mode = new Broken("AutoA", "start");

        assertDoesNotThrow(mode::start);
        assertDoesNotThrow(mode::periodic);

        assertEquals(1, mode.periodics.get(), "the loop runs");
        assertEquals(1, CatalystFaults.of("AutoA.onStart").count());
        mode.end();
    }

    @Test
    void aPeriodicThatThrowsEveryLoopIsCalledEveryLoopAndNeverGetsOut() {
        Broken mode = new Broken("TeleopB", "periodic");
        mode.start();

        assertDoesNotThrow(() -> {
            for (int i = 0; i < 20; i++) {
                mode.periodic();
            }
        });

        assertEquals(20, mode.periodics.get());
        assertEquals(20, CatalystFaults.of("TeleopB.onPeriodic").count());
        mode.end();
    }

    @Test
    void aRunawayRecursionIsABugNotACrash() {
        Broken mode = new Broken("TeleopC", "recursion");
        mode.start();

        assertDoesNotThrow(mode::periodic);
        assertDoesNotThrow(mode::periodic);

        assertEquals(2, CatalystFaults.of("TeleopC.onPeriodic").count());
        assertTrue(CatalystFaults.of("TeleopC.onPeriodic").lastMessage().contains("StackOverflowError"));
        mode.end();
    }

    @Test
    void anEndThatThrowsDoesNotGetOutEither() {
        Broken mode = new Broken("AutoD", "end");
        mode.start();

        assertDoesNotThrow(mode::end);

        assertEquals(1, CatalystFaults.of("AutoD.onEnd").count());
    }

}
