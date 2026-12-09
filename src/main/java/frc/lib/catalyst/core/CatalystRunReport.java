package frc.lib.catalyst.core;

import frc.lib.catalyst.util.MiniJson;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.time.Instant;
import java.time.ZoneOffset;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.locks.LockSupport;
import java.util.stream.Stream;

/**
 * One JSON file per run of the robot program, saying what happened in it: which opmodes ran, how
 * the loop kept time, and every bug {@link CatalystFaults} isolated.
 *
 * <p>Fault isolation keeps a robot driving through a failure, which also makes the failure easy to
 * miss. This is the other half: the run leaves a record that can be read after the match by a
 * person, by {@code tools/catalyst-run-report.py}, or by an agent asked why the robot misbehaved.
 * It is structured so that none of them has to read a log to learn that something went wrong.
 *
 * <p>{@code CatalystOpMode} starts the report by itself. A robot program with its own main loop
 * calls {@link #start()} once. The file is written when an opmode ends, a few seconds after a bug
 * appears or recurs, and when the program shuts down, always from a background thread: the robot
 * loop never waits on the disk. Each write replaces the whole file, so a robot that is powered off
 * mid-match leaves the last complete report rather than half of one.
 *
 * <p><b>Where.</b> {@code /home/systemcore/catalyst/runs/run-<UTC time>.json} on a Systemcore, and
 * {@code catalyst-runs/} under the working directory anywhere else. The newest {@link #KEEP_RUNS}
 * are kept. Set the system property {@code catalyst.runs.dir} to put them somewhere else.
 *
 * <p><b>Shape</b> (schema {@value #SCHEMA}):
 *
 * <pre>{@code
 * {
 *   "kind": "catalyst-run-report", "schema": 1,
 *   "run":     { "id", "startedUtc", "writtenUtc", "uptimeSeconds", "library", "java", "simulation" },
 *   "summary": { "verdict": "clean" | "bugs", "bugs", "failures", "loopOverruns" },
 *   "loop":    { "loops", "averageMs", "maxMs", "overruns", "overrunThresholdMs" },
 *   "opModes": [ { "name", "startSeconds", "endSeconds", "loops", "failures" } ],
 *   "bugs":    [ { "unit", "kind", "exception", "message", "lastMessage", "fallback", "count",
 *                  "firstSeconds", "lastSeconds", "firstLoop", "enabled", "signature", "stack" } ],
 *   "health":  [ { "timestamp", "subsystem", "id", "severity", "kind", "detail" } ],
 *   "notes":   { ... whatever note(key, value) was given ... }
 * }
 * }</pre>
 *
 * <p>Times in {@code opModes} and {@code bugs} are seconds since the program started. A bug's
 * {@code signature} is the same in every run the bug appears in, which is what lets a reader count
 * how many runs it has shown up in.
 *
 * @since 2.5.0
 */
public final class CatalystRunReport {

    /** The report's schema number. It changes only when a reader written for the old one would break. */
    public static final int SCHEMA = 1;

    /** How many run files are kept; older ones are deleted when a run starts. */
    public static final int KEEP_RUNS = 30;

    /** The system property that overrides the directory reports are written to. */
    public static final String DIRECTORY_PROPERTY = "catalyst.runs.dir";

    /** The least time between two writes of the file, so a bug that recurs every loop is cheap. */
    static final long SAVE_INTERVAL_MILLIS = 5_000;

    private static final int MAX_HEALTH_EVENTS = 100;
    private static final Path SYSTEMCORE_HOME = Path.of("/home/systemcore");
    private static final DateTimeFormatter ID_TIME =
            DateTimeFormatter.ofPattern("yyyyMMdd-HHmmss").withZone(ZoneOffset.UTC);

    private record OpModeRun(String name, double startSeconds, double endSeconds, long startLoop,
            long endLoop, int startFailures, int endFailures) {}

    private static final Object LOCK = new Object();
    private static final List<OpModeRun> OP_MODES = new ArrayList<>();
    private static final Map<String, Object> NOTES = new LinkedHashMap<>();

    private static volatile boolean enabled = true;
    private static volatile boolean active;
    private static volatile boolean pending;
    private static volatile Path file;
    private static volatile Thread writer;
    private static String runId = "";
    private static Instant started = Instant.now();
    private static OpModeRun open;

    private CatalystRunReport() {
    }

    // ------------------------------------------------------------------ starting

    /**
     * Begin this run's report in the default directory. Calling it again does nothing.
     * {@code CatalystOpMode} calls it when the first opmode starts.
     */
    public static void start() {
        start(defaultDirectory());
    }

    /** Begin this run's report in {@code directory}. Calling it again does nothing. */
    public static void start(Path directory) {
        synchronized (LOCK) {
            if (active || !enabled || directory == null) {
                return;
            }
            started = Instant.now();
            runId = ID_TIME.format(started) + "-"
                    + String.format("%03x", (int) (System.nanoTime() & 0xfff));
            file = directory.resolve("run-" + runId + ".json");
            active = true;
            try {
                Runtime.getRuntime().addShutdownHook(
                        new Thread(CatalystRunReport::saveNow, "Catalyst-RunReport-Shutdown"));
            } catch (RuntimeException alreadyShuttingDown) {
                // Nothing to add a hook to; the periodic saves still happen.
            }
            Thread thread = new Thread(() -> writeLoop(directory), "Catalyst-RunReport");
            thread.setDaemon(true);
            thread.setPriority(Thread.MIN_PRIORITY);
            writer = thread;
            thread.start();
        }
    }

    /**
     * Switch report files off, or back on, before the run starts. Off, nothing is written;
     * {@link #snapshot()} and {@link #json()} still work.
     */
    public static void setEnabled(boolean on) {
        enabled = on;
    }

    /** True once {@link #start()} has begun a report for this run. */
    public static boolean isActive() {
        return active;
    }

    /** The file this run is written to, or null before {@link #start()}. */
    public static Path file() {
        return file;
    }

    private static Path defaultDirectory() {
        String override = System.getProperty(DIRECTORY_PROPERTY);
        if (override != null && !override.isBlank()) {
            return Path.of(override);
        }
        if (Files.isDirectory(SYSTEMCORE_HOME)) {
            return SYSTEMCORE_HOME.resolve("catalyst").resolve("runs");
        }
        return Path.of("catalyst-runs");
    }

    // ------------------------------------------------------------------ what goes in

    /** An opmode has started. Starts the report if nothing has yet. */
    public static void opModeStarted(String name) {
        start();
        synchronized (LOCK) {
            closeOpen();
            open = new OpModeRun(String.valueOf(name), CatalystFaults.uptimeSeconds(), Double.NaN,
                    CatalystCore.loopCount(), -1, CatalystFaults.total(), -1);
        }
    }

    /** The running opmode has ended. Asks for the file to be written. */
    public static void opModeEnded(String name) {
        synchronized (LOCK) {
            closeOpen();
        }
        save();
    }

    private static void closeOpen() {
        if (open != null) {
            OP_MODES.add(new OpModeRun(open.name(), open.startSeconds(),
                    CatalystFaults.uptimeSeconds(), open.startLoop(), CatalystCore.loopCount(),
                    open.startFailures(), CatalystFaults.total()));
            open = null;
        }
    }

    /**
     * Put a fact about this run in the report: the event, the match number, the battery that was
     * in. {@code value} should be text, a number or a boolean.
     */
    public static void note(String key, Object value) {
        if (key == null) {
            return;
        }
        synchronized (LOCK) {
            NOTES.put(key, value instanceof Number || value instanceof Boolean || value == null
                    ? value : String.valueOf(value));
        }
    }

    // ------------------------------------------------------------------ reading it

    /** The report as it stands now, as nested maps and lists. */
    public static Map<String, Object> snapshot() {
        List<CatalystFaults.Bug> bugs = CatalystFaults.bugs();
        CatalystCore.LoopStats loop = CatalystCore.loopStats();

        Map<String, Object> run = new LinkedHashMap<>();
        Map<String, Object> root = new LinkedHashMap<>();
        root.put("kind", "catalyst-run-report");
        root.put("schema", SCHEMA);
        synchronized (LOCK) {
            run.put("id", runId);
            run.put("startedUtc", started.toString());
        }
        run.put("writtenUtc", Instant.now().toString());
        run.put("uptimeSeconds", round(CatalystFaults.uptimeSeconds()));
        run.put("library", libraryVersion());
        run.put("java", System.getProperty("java.version", ""));
        run.put("simulation", simulation());
        root.put("run", run);

        Map<String, Object> summary = new LinkedHashMap<>();
        summary.put("verdict", bugs.isEmpty() ? "clean" : "bugs");
        summary.put("bugs", bugs.size());
        summary.put("failures", CatalystFaults.total());
        summary.put("loopOverruns", loop.overruns());
        root.put("summary", summary);

        Map<String, Object> timing = new LinkedHashMap<>();
        timing.put("loops", loop.loops());
        timing.put("averageMs", round(loop.averageMs()));
        timing.put("maxMs", round(loop.maxMs()));
        timing.put("overruns", loop.overruns());
        timing.put("overrunThresholdMs", round(CatalystCore.OVERRUN_SECONDS * 1000.0));
        root.put("loop", timing);

        List<Object> opModes = new ArrayList<>();
        synchronized (LOCK) {
            for (OpModeRun mode : OP_MODES) {
                opModes.add(opMode(mode));
            }
            if (open != null) {
                opModes.add(opMode(open));
            }
        }
        root.put("opModes", opModes);

        List<Object> bugList = new ArrayList<>();
        for (CatalystFaults.Bug bug : bugs) {
            Map<String, Object> b = new LinkedHashMap<>();
            b.put("unit", bug.unit());
            b.put("kind", bug.kind());
            b.put("exception", bug.exception());
            b.put("message", bug.message());
            b.put("lastMessage", bug.lastMessage());
            b.put("fallback", bug.fallback());
            b.put("count", bug.count());
            b.put("firstSeconds", round(bug.firstSeconds()));
            b.put("lastSeconds", round(bug.lastSeconds()));
            b.put("firstLoop", bug.firstLoop());
            b.put("enabled", bug.enabled());
            b.put("signature", bug.signature());
            b.put("stack", new ArrayList<Object>(bug.stack()));
            bugList.add(b);
        }
        root.put("bugs", bugList);
        root.put("health", health());
        synchronized (LOCK) {
            root.put("notes", new LinkedHashMap<>(NOTES));
        }
        return root;
    }

    /** The report as it stands now, as JSON text. */
    public static String json() {
        return MiniJson.pretty(snapshot());
    }

    private static Map<String, Object> opMode(OpModeRun mode) {
        boolean running = mode.endLoop() < 0;
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("name", mode.name());
        m.put("startSeconds", round(mode.startSeconds()));
        m.put("endSeconds", running ? null : round(mode.endSeconds()));
        m.put("loops", (running ? CatalystCore.loopCount() : mode.endLoop()) - mode.startLoop());
        m.put("failures", (running ? CatalystFaults.total() : mode.endFailures()) - mode.startFailures());
        return m;
    }

    private static List<Object> health() {
        List<Object> out = new ArrayList<>();
        try {
            List<frc.lib.catalyst.util.HealthHistory.Event> events =
                    frc.lib.catalyst.util.HealthHistory.snapshot();
            int from = Math.max(0, events.size() - MAX_HEALTH_EVENTS);
            for (int i = from; i < events.size(); i++) {
                frc.lib.catalyst.util.HealthHistory.Event e = events.get(i);
                Map<String, Object> m = new LinkedHashMap<>();
                m.put("timestamp", round(e.timestamp()));
                m.put("subsystem", e.subsystem());
                m.put("id", e.id());
                m.put("severity", String.valueOf(e.severity()));
                m.put("kind", String.valueOf(e.kind()));
                m.put("detail", e.detail() == null ? "" : e.detail());
                out.add(m);
            }
        } catch (RuntimeException | LinkageError unavailable) {
            // A report without the health section is still a report.
        }
        return out;
    }

    private static String libraryVersion() {
        try {
            return frc.lib.catalyst.identity.CatalystVersion.describe();
        } catch (RuntimeException | LinkageError unavailable) {
            return "";
        }
    }

    private static boolean simulation() {
        try {
            return org.wpilib.framework.RobotBase.isSimulation();
        } catch (RuntimeException | LinkageError unavailable) {
            return false;
        }
    }

    private static double round(double value) {
        return Double.isFinite(value) ? Math.round(value * 1000.0) / 1000.0 : 0.0;
    }

    // ------------------------------------------------------------------ writing

    /** Ask for the file to be written soon, from the background thread. Returns at once. */
    public static void save() {
        if (!active) {
            return;
        }
        pending = true;
        Thread thread = writer;
        if (thread != null) {
            LockSupport.unpark(thread);
        }
    }

    /**
     * Write the file now, on the calling thread. For a test, or a program about to exit; the robot
     * loop should use {@link #save()}.
     *
     * @return the file written, or null when the report is not active or the write failed
     */
    public static Path saveNow() {
        Path target = file;
        if (!active || target == null) {
            return null;
        }
        synchronized (CatalystRunReport.class) {
            Path temp = target.resolveSibling(target.getFileName() + ".tmp");
            try {
                Path parent = target.toAbsolutePath().getParent();
                if (parent != null) {
                    Files.createDirectories(parent);
                }
                Files.writeString(temp, json(), StandardCharsets.UTF_8);
                try {
                    Files.move(temp, target, StandardCopyOption.REPLACE_EXISTING,
                            StandardCopyOption.ATOMIC_MOVE);
                } catch (IOException notAtomic) {
                    Files.move(temp, target, StandardCopyOption.REPLACE_EXISTING);
                }
                return target;
            } catch (IOException | RuntimeException failed) {
                // A full or missing disk must not become a robot problem. Said once per failure
                // on stderr, which is not rate-limited by anything here because saves already are.
                System.err.println("[Catalyst] could not write the run report to " + target + ": " + failed);
                try {
                    Files.deleteIfExists(temp);
                } catch (IOException | RuntimeException ignored) {
                    // Nothing more to do.
                }
                return null;
            }
        }
    }

    /** A bug was recorded or happened again. Called by {@link CatalystFaults}. */
    static void bugChanged() {
        save();
    }

    private static void writeLoop(Path directory) {
        prune(directory);
        while (true) {
            while (!pending) {
                LockSupport.park();
                if (Thread.interrupted()) {
                    return;
                }
            }
            pending = false;
            saveNow();
            try {
                Thread.sleep(SAVE_INTERVAL_MILLIS);
            } catch (InterruptedException stop) {
                return;
            }
        }
    }

    /** Delete all but the newest run files. The names sort by time. */
    private static void prune(Path directory) {
        try (Stream<Path> files = Files.list(directory)) {
            List<Path> runs = files
                    .filter(p -> {
                        String name = p.getFileName().toString();
                        return name.startsWith("run-") && name.endsWith(".json");
                    })
                    .sorted()
                    .toList();
            // This run's file is about to be added, so leave room for it.
            for (int i = 0; i < runs.size() - (KEEP_RUNS - 1); i++) {
                Files.deleteIfExists(runs.get(i));
            }
        } catch (IOException | RuntimeException nothingToPrune) {
            // The directory does not exist yet, or cannot be read. Either way nothing to delete.
        }
    }

    /** For tests: forget the run, stop writing, and allow {@link #start(Path)} again. */
    static void reset() {
        Thread thread;
        synchronized (LOCK) {
            thread = writer;
            if (thread != null) {
                thread.interrupt();
            }
            writer = null;
            active = false;
            pending = false;
            file = null;
            enabled = true;
            runId = "";
            open = null;
            OP_MODES.clear();
            NOTES.clear();
        }
        // Wait for a save already under way, outside the lock it takes: otherwise its file can appear
        // after the caller has moved on, such as into a test's temporary directory being deleted.
        if (thread != null && thread != Thread.currentThread()) {
            try {
                thread.join(2000);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }
}
