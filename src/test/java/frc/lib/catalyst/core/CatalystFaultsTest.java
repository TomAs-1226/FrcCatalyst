package frc.lib.catalyst.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** A throw from one guarded piece is counted, reported sparingly, and goes no further. */
class CatalystFaultsTest {

    private long nanos;
    private final List<String> reports = new ArrayList<>();

    @BeforeEach
    void start() {
        CatalystFaults.reset();
        nanos = 1_000_000_000L;
        CatalystFaults.setClock(() -> nanos);
        CatalystFaults.setReporter((text, trace) -> reports.add(text));
        reports.clear();
    }

    @AfterEach
    void restore() {
        CatalystFaults.reset();
    }

    private static void boom() {
        throw new IllegalStateException("sensor gone");
    }

    @Test
    void aThrowIsSwallowedAndCounted() {
        boolean ok = CatalystFaults.guard("Vision", CatalystFaultsTest::boom);

        assertFalse(ok);
        assertEquals(1, CatalystFaults.total());
        assertEquals("Vision", CatalystFaults.lastUnit());
        CatalystFaults.Fault fault = CatalystFaults.of("Vision");
        assertEquals(1, fault.count());
        assertTrue(fault.lastMessage().contains("sensor gone"), fault.lastMessage());
    }

    @Test
    void aCleanRunReturnsTrueAndRecordsNothing() {
        int[] ran = {0};
        assertTrue(CatalystFaults.guard("Vision", () -> ran[0]++));

        assertEquals(1, ran[0]);
        assertEquals(0, CatalystFaults.total());
        assertTrue(CatalystFaults.faults().isEmpty());
        assertTrue(reports.isEmpty());
    }

    @Test
    void oneUnitFailingLeavesTheOthersClean() {
        CatalystFaults.guard("Intake", CatalystFaultsTest::boom);
        CatalystFaults.guard("Drive", () -> { });

        assertEquals(1, CatalystFaults.faults().size());
        assertEquals("Intake", CatalystFaults.faults().get(0).unit());
        assertEquals(0, CatalystFaults.of("Drive").count());
    }

    @Test
    void aUnitThatThrowsEveryLoopIsReportedOnceEveryFiveSecondsNotFiftyTimesASecond() {
        for (int loop = 0; loop < 500; loop++) {          // ten seconds of 20 ms loops
            CatalystFaults.guard("Vision", CatalystFaultsTest::boom);
            nanos += 20_000_000L;
        }

        assertEquals(500, CatalystFaults.of("Vision").count());
        assertEquals(2, reports.size(), reports.toString());
        assertTrue(reports.get(0).startsWith("Vision threw"), reports.get(0));
        assertTrue(reports.get(1).contains("has thrown 251 times"), reports.get(1));
    }

    @Test
    void theReportSaysWhatTheRobotDidInstead() {
        CatalystFaults.record("Command scoreHigh", new IllegalStateException("arm encoder read failed"),
                "the command was cancelled");

        assertTrue(reports.get(0).contains("The robot kept running: the command was cancelled."),
                reports.get(0));
    }

    @Test
    void aFailureLeavesABugWithItsFirstMessageAndItsLatest() {
        CatalystFaults.record("Vision", new IllegalStateException("first"));
        nanos += 2_000_000_000L;
        CatalystFaults.record("Vision", new IllegalStateException("second"));

        CatalystFaults.Bug bug = CatalystFaults.bugs().get(0);

        assertEquals("Vision", bug.unit());
        assertEquals(2, bug.count());
        assertTrue(bug.message().contains("first"));
        assertTrue(bug.lastMessage().contains("second"));
        assertEquals(0.0, bug.firstSeconds(), 1e-9);
        assertEquals(2.0, bug.lastSeconds(), 1e-9);
        assertFalse(bug.stack().isEmpty());
        assertTrue(bug.stack().size() <= CatalystFaults.STACK_FRAMES);
    }

    @Test
    void nothingFailedMeansNoBugs() {
        CatalystFaults.guard("Vision", () -> { });

        assertTrue(CatalystFaults.bugs().isEmpty());
    }

    @Test
    void eachUnitGetsItsOwnFirstReport() {
        CatalystFaults.guard("Vision", CatalystFaultsTest::boom);
        CatalystFaults.guard("Intake", CatalystFaultsTest::boom);

        assertEquals(2, reports.size());
    }

    @Test
    void aReporterThatThrowsDoesNotBecomeAFault() {
        CatalystFaults.setReporter((text, trace) -> {
            throw new IllegalStateException("driver station gone too");
        });

        assertFalse(CatalystFaults.guard("Vision", CatalystFaultsTest::boom));
        assertEquals(1, CatalystFaults.total());
    }

    @Test
    void withAlarmOnFaultAFaultRaisesAnAlarmThatRepeatsUntilItIsCleared() {
        CatalystFaults.alarmOnFault(true);
        assertFalse(CatalystFaults.isAlarmRaised(), "nothing has gone wrong yet");

        assertFalse(CatalystFaults.guard("Vision", CatalystFaultsTest::boom), "still isolated, never thrown");
        assertTrue(CatalystFaults.isAlarmRaised());
        reports.clear();
        for (int loop = 0; loop < 50 * 12; loop++) {       // twelve seconds of loops
            CatalystFaults.remind();
            nanos += 20_000_000L;
        }

        assertEquals(3, reports.size(), "at once, then at 5 s and 10 s: " + reports);
        assertTrue(reports.get(0).startsWith("FAULT ALARM: 1 bug this run (Vision x1)"), reports.get(0));

        CatalystFaults.clearAlarm();
        reports.clear();
        for (int loop = 0; loop < 500; loop++) {
            CatalystFaults.remind();
            nanos += 20_000_000L;
        }
        assertTrue(reports.isEmpty(), "acknowledged");
        assertEquals(1, CatalystFaults.bugs().size(), "the bug is still on record");
    }

    @Test
    void withoutAlarmOnFaultNothingRepeats() {
        CatalystFaults.guard("Vision", CatalystFaultsTest::boom);
        reports.clear();
        for (int loop = 0; loop < 500; loop++) {
            CatalystFaults.remind();
            nanos += 20_000_000L;
        }

        assertFalse(CatalystFaults.isAlarmRaised());
        assertTrue(reports.isEmpty());
    }

    @Test
    void theAlarmNamesEveryBug() {
        CatalystFaults.alarmOnFault(true);
        CatalystFaults.guard("Vision", CatalystFaultsTest::boom);
        nanos += 1_000_000L;
        CatalystFaults.guard("Intake", CatalystFaultsTest::boom);
        CatalystFaults.guard("Intake", CatalystFaultsTest::boom);
        reports.clear();

        CatalystFaults.remind();

        assertEquals(1, reports.size());
        assertTrue(reports.get(0).contains("2 bugs this run (Vision x1, Intake x2)"), reports.get(0));
    }

    @Test
    void switchingTheAlarmOnAfterAFaultRaisesItForWhatAlreadyHappened() {
        CatalystFaults.guard("Vision", CatalystFaultsTest::boom);

        CatalystFaults.alarmOnFault(true);

        assertTrue(CatalystFaults.isAlarmRaised());
    }

    @Test
    void aListenerHearsEachBugOnceAndCannotBreakAnything() {
        List<String> heard = new ArrayList<>();
        CatalystFaults.onFault(bug -> heard.add(bug.unit()));
        CatalystFaults.onFault(bug -> {
            throw new IllegalStateException("the LED strip is unplugged");
        });

        CatalystFaults.guard("Vision", CatalystFaultsTest::boom);
        CatalystFaults.guard("Vision", CatalystFaultsTest::boom);
        CatalystFaults.guard("Intake", CatalystFaultsTest::boom);

        assertEquals(List.of("Vision", "Intake"), heard);
        assertEquals(3, CatalystFaults.total(), "the listener's own failure was not counted as a fault");
    }

    @Test
    void aStackOverflowIsIsolated() {
        assertFalse(CatalystFaults.guard("Recursion", () -> {
            throw new StackOverflowError();
        }));
        assertEquals(1, CatalystFaults.of("Recursion").count());
    }

    @Test
    void aMissingClassIsIsolated() {
        assertFalse(CatalystFaults.guard("Rare path", () -> {
            throw new NoClassDefFoundError("frc/robot/Forgotten");
        }));
    }

    @Test
    void runningOutOfMemoryIsNot() {
        assertThrows(OutOfMemoryError.class, () -> CatalystFaults.guard("Heap", () -> {
            throw new OutOfMemoryError("simulated");
        }));
    }

    @Test
    void aBackgroundThreadThatDiesLeavesABug() throws InterruptedException {
        CatalystFaults.watchThreads();
        Thread worker = new Thread(() -> {
            throw new IllegalStateException("camera stream closed");
        }, "vision-worker");
        worker.start();
        worker.join();

        assertEquals(1, CatalystFaults.of("Thread vision-worker").count());
    }

    @Test
    void anErrorIsNotIsolated() {
        assertThrows(AssertionError.class, () -> CatalystFaults.guard("Test", () -> {
            throw new AssertionError("a failed assertion must still fail the test");
        }));
    }

    @Test
    void aUnitWithNoNameIsStillGuarded() {
        assertFalse(CatalystFaults.guard(null, CatalystFaultsTest::boom));
        assertEquals(1, CatalystFaults.of("unnamed").count());
    }
}
