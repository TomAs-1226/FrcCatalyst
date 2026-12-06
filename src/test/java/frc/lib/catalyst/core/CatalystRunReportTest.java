package frc.lib.catalyst.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.util.MiniJson;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** The file a run leaves behind says what ran and what went wrong, in a shape a program can read. */
class CatalystRunReportTest {

    @TempDir
    Path dir;

    private long nanos;

    @BeforeEach
    void start() {
        CatalystRunReport.reset();
        CatalystFaults.reset();
        CatalystCore.reset();
        nanos = 1_000_000_000L;
        CatalystFaults.setClock(() -> nanos);
        CatalystCore.setClock(() -> nanos);
        CatalystFaults.setReporter((text, trace) -> { });
    }

    @AfterEach
    void restore() {
        CatalystRunReport.reset();
        CatalystFaults.reset();
        CatalystCore.reset();
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) {
            nanos += 20_000_000L;
            CatalystCore.beginLoop();
        }
    }

    private static void nullFrame() {
        throw new IllegalStateException("vision frame was null");
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> map(Object value) {
        return (Map<String, Object>) value;
    }

    @SuppressWarnings("unchecked")
    private static List<Object> list(Object value) {
        return (List<Object>) value;
    }

    private Map<String, Object> written() throws IOException {
        Path file = CatalystRunReport.saveNow();
        assertNotNull(file, "the report was written");
        return MiniJson.readObject(Files.readString(file, StandardCharsets.UTF_8));
    }

    @Test
    void aRunWithNothingWrongIsWrittenAsClean() throws IOException {
        CatalystRunReport.start(dir);
        CatalystRunReport.opModeStarted("Teleop");
        loops(100);
        CatalystRunReport.opModeEnded("Teleop");

        Map<String, Object> report = written();

        assertEquals("catalyst-run-report", report.get("kind"));
        assertEquals(1, ((Number) report.get("schema")).intValue());
        assertEquals("clean", map(report.get("summary")).get("verdict"));
        assertTrue(list(report.get("bugs")).isEmpty());
        Map<String, Object> mode = map(list(report.get("opModes")).get(0));
        assertEquals("Teleop", mode.get("name"));
        assertEquals(100, ((Number) mode.get("loops")).intValue());
        assertEquals(100, ((Number) map(report.get("loop")).get("loops")).intValue());
        assertEquals(20.0, ((Number) map(report.get("loop")).get("averageMs")).doubleValue(), 0.01);
    }

    @Test
    void anIsolatedFailureIsInTheFileAsABugWithWhereAndWhatHappenedInstead() throws IOException {
        CatalystRunReport.start(dir);
        CatalystRunReport.opModeStarted("Auto");
        loops(50);
        CatalystFaults.unit("Vision").fallback("the frame was ignored and the last pose kept")
                .run(CatalystRunReportTest::nullFrame);
        loops(50);
        CatalystFaults.guard("Vision", CatalystRunReportTest::nullFrame);
        CatalystRunReport.opModeEnded("Auto");

        Map<String, Object> report = written();

        assertEquals("bugs", map(report.get("summary")).get("verdict"));
        assertEquals(2, ((Number) map(report.get("summary")).get("failures")).intValue());
        assertEquals(1, list(report.get("bugs")).size());
        Map<String, Object> bug = map(list(report.get("bugs")).get(0));
        assertEquals("Vision", bug.get("unit"));
        assertEquals("exception", bug.get("kind"));
        assertEquals("java.lang.IllegalStateException", bug.get("exception"));
        assertTrue(((String) bug.get("message")).contains("vision frame was null"));
        assertEquals("the frame was ignored and the last pose kept", bug.get("fallback"));
        assertEquals(2, ((Number) bug.get("count")).intValue());
        assertEquals(1.0, ((Number) bug.get("firstSeconds")).doubleValue(), 0.001);
        assertEquals(2.0, ((Number) bug.get("lastSeconds")).doubleValue(), 0.001);
        assertEquals(50, ((Number) bug.get("firstLoop")).intValue());
        String top = (String) list(bug.get("stack")).get(0);
        assertTrue(top.contains("CatalystRunReportTest.nullFrame"), top);
        assertEquals(2, ((Number) map(list(report.get("opModes")).get(0)).get("failures")).intValue());
    }

    @Test
    void aProblemCodeHandledItselfIsABugTooWithoutAnythingBeingThrown() throws IOException {
        CatalystRunReport.start(dir);
        CatalystFaults.report("Shooter", "distance to the goal was NaN", "used the last good shot");

        Map<String, Object> bug = map(list(written().get("bugs")).get(0));

        assertEquals("reported", bug.get("kind"));
        assertEquals("", bug.get("exception"));
        assertEquals("distance to the goal was NaN", bug.get("message"));
        assertEquals("used the last good shot", bug.get("fallback"));
        assertTrue(((String) list(bug.get("stack")).get(0)).contains("CatalystRunReportTest"),
                "the stack says who reported it");
    }

    @Test
    void theSameBugHasTheSameSignatureInAnotherRun() {
        CatalystFaults.guard("Vision", CatalystRunReportTest::nullFrame);
        String first = CatalystFaults.bugs().get(0).signature();

        CatalystFaults.reset();
        CatalystFaults.setReporter((text, trace) -> { });
        nanos += 77_000_000_000L;
        CatalystFaults.guard("Vision", CatalystRunReportTest::nullFrame);

        assertEquals(first, CatalystFaults.bugs().get(0).signature());
    }

    @Test
    void anOpModeStillRunningIsListedWithNoEnd() {
        CatalystRunReport.start(dir);
        CatalystRunReport.opModeStarted("Teleop");
        loops(10);

        Map<String, Object> mode = map(list(CatalystRunReport.snapshot().get("opModes")).get(0));

        assertNull(mode.get("endSeconds"));
        assertEquals(10, ((Number) mode.get("loops")).intValue());
    }

    @Test
    void notesAreCarriedIntoTheFile() throws IOException {
        CatalystRunReport.start(dir);
        CatalystRunReport.note("match", "Q12");
        CatalystRunReport.note("battery", 7);

        Map<String, Object> notes = map(written().get("notes"));

        assertEquals("Q12", notes.get("match"));
        assertEquals(7, ((Number) notes.get("battery")).intValue());
    }

    @Test
    void slowLoopsAreCounted() {
        loops(10);
        nanos += 45_000_000L;          // one 45 ms loop
        CatalystCore.beginLoop();
        loops(10);

        CatalystCore.LoopStats stats = CatalystCore.loopStats();

        assertEquals(21, stats.loops());
        assertEquals(1, stats.overruns());
        assertEquals(45.0, stats.maxMs(), 0.001);
    }

    @Test
    void aPauseIsNotCountedAsASlowLoop() {
        loops(10);
        nanos += 3_000_000_000L;       // the program was stopped at a breakpoint, or between modes
        CatalystCore.beginLoop();
        loops(10);

        assertEquals(0, CatalystCore.loopStats().overruns());
        assertEquals(20.0, CatalystCore.loopStats().maxMs(), 0.001);
    }

    @Test
    void beforeTheReportIsStartedNothingIsWritten() throws IOException {
        CatalystFaults.guard("Vision", CatalystRunReportTest::nullFrame);

        assertNull(CatalystRunReport.saveNow());
        assertFalse(CatalystRunReport.isActive());
        try (Stream<Path> files = Files.list(dir)) {
            assertEquals(0, files.count());
        }
        assertEquals("bugs", map(CatalystRunReport.snapshot().get("summary")).get("verdict"),
                "the report can still be read in memory");
    }

    @Test
    void switchedOffItNeverStarts() {
        CatalystRunReport.setEnabled(false);
        CatalystRunReport.start(dir);

        assertFalse(CatalystRunReport.isActive());
    }

    @Test
    void onlyTheNewestRunsAreKept() throws Exception {
        for (int i = 0; i < CatalystRunReport.KEEP_RUNS + 10; i++) {
            Files.writeString(dir.resolve(String.format("run-20260101-0000%02d-000.json", i)), "{}");
        }
        Files.writeString(dir.resolve("notes.txt"), "not a run");

        CatalystRunReport.start(dir);
        CatalystRunReport.save();
        Path mine = CatalystRunReport.file();
        for (int i = 0; i < 200 && !Files.exists(mine); i++) {
            Thread.sleep(10);
        }

        try (Stream<Path> files = Files.list(dir)) {
            List<String> names = files.map(p -> p.getFileName().toString()).sorted().toList();
            long runs = names.stream().filter(n -> n.startsWith("run-")).count();
            assertEquals(CatalystRunReport.KEEP_RUNS, runs, names.toString());
            assertTrue(names.contains("notes.txt"), "only run files are deleted");
            assertFalse(names.contains("run-20260101-000000-000.json"), "the oldest went first");
            assertTrue(names.contains(mine.getFileName().toString()));
        }
    }

    @Test
    void aSampleIsLeftForTheReaderTool() throws IOException {
        // tools/catalyst-run-report.py is checked by hand against this file.
        Path sample = Path.of("build", "run-report-sample");
        CatalystRunReport.start(sample);
        CatalystRunReport.note("match", "Q12");
        CatalystRunReport.opModeStarted("Auto");
        loops(750);
        CatalystFaults.record("Command scoreHigh", new IllegalStateException("arm encoder read failed"),
                "the command was cancelled and the arm went back to its hold");
        CatalystRunReport.opModeEnded("Auto");
        CatalystRunReport.opModeStarted("Teleop");
        loops(100);
        CatalystFaults.report("Shooter", "distance to the goal was NaN", "used the last good shot");

        assertNotNull(CatalystRunReport.saveNow());
    }
}
