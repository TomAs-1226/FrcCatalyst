package frc.lib.catalyst.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** The kernel's one promise: a reader is only ever told "this loop" while a loop is really running. */
class CatalystCoreTest {

    private long nanos;

    private void advanceMillis(double ms) {
        nanos += (long) (ms * 1e6);
    }

    @BeforeEach
    void start() {
        CatalystCore.reset();
        nanos = 1_000_000_000L;
        CatalystCore.setClock(() -> nanos);
    }

    @AfterEach
    void restore() {
        CatalystCore.reset();
    }

    @Test
    void beforeAnyLoopHasBegunReadersAreToldToReadTheDevice() {
        assertEquals(CatalystCore.NOT_RUNNING, CatalystCore.currentLoop());
        assertFalse(CatalystCore.isRunning());
    }

    @Test
    void everyReadInsideOneLoopSeesTheSameLoopNumber() {
        CatalystCore.beginLoop();
        long first = CatalystCore.currentLoop();
        advanceMillis(12);
        assertEquals(first, CatalystCore.currentLoop());
        assertTrue(CatalystCore.isRunning());
    }

    @Test
    void theNextLoopHasADifferentNumber() {
        CatalystCore.beginLoop();
        long first = CatalystCore.currentLoop();
        advanceMillis(20);
        CatalystCore.beginLoop();
        assertNotEquals(first, CatalystCore.currentLoop());
        assertNotEquals(CatalystCore.NOT_RUNNING, CatalystCore.currentLoop());
    }

    @Test
    void aLoopThatStopsBeingTickedGoesBackToLiveReads() {
        CatalystCore.beginLoop();
        advanceMillis(49);
        assertTrue(CatalystCore.isRunning(), "two late loops are still a running robot");
        advanceMillis(2);
        assertEquals(CatalystCore.NOT_RUNNING, CatalystCore.currentLoop(),
                "past 50 ms nothing may be served as this loop's data");
    }

    @Test
    void tickingAgainAfterAStallResumesWithAFreshNumber() {
        CatalystCore.beginLoop();
        long before = CatalystCore.currentLoop();
        advanceMillis(500);
        assertFalse(CatalystCore.isRunning());
        CatalystCore.beginLoop();
        assertTrue(CatalystCore.isRunning());
        assertNotEquals(before, CatalystCore.currentLoop(),
                "a reader holding the stalled loop's snapshot must refresh");
    }

    @Test
    void switchedOffItNeverAnswersALoopEvenWhileTicked() {
        CatalystCore.setEnabled(false);
        CatalystCore.beginLoop();
        assertEquals(CatalystCore.NOT_RUNNING, CatalystCore.currentLoop());
        assertFalse(CatalystCore.isEnabled());

        CatalystCore.setEnabled(true);
        CatalystCore.beginLoop();
        assertTrue(CatalystCore.isRunning());
    }

    @Test
    void loopNumbersNeverCollideWithNotRunning() {
        for (int i = 0; i < 1000; i++) {
            CatalystCore.beginLoop();
            assertTrue(CatalystCore.currentLoop() >= 0);
        }
    }
}
