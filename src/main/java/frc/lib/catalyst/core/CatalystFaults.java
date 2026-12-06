package frc.lib.catalyst.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.BiConsumer;
import java.util.function.LongSupplier;

/**
 * Fault isolation: one part of the robot program throwing does not stop the rest, and what went
 * wrong is written down as a bug to fix afterwards.
 *
 * <p>A robot loop is one thread running every mechanism, every command and every piece of
 * telemetry in turn. An exception from any one of them, left alone, climbs out of the loop and the
 * robot program restarts - several seconds of a dead robot because, say, an intake's sensor
 * returned something a command did not expect. This class is where the library stops that climb:
 * the failing piece is cut short for this loop, the failure is counted and reported, and everything
 * else runs as if nothing had happened.
 *
 * <pre>{@code
 * CatalystFaults.guard("Vision", () -> vision.update());   // a throw here costs only this call
 *
 * // Code that already has its own fallback says so, without throwing anything:
 * if (!Double.isFinite(distance)) {
 *     CatalystFaults.report("Shooter", "distance to the goal was " + distance, "used the last good shot");
 *     distance = lastGoodDistance;
 * }
 *
 * if (CatalystFaults.total() > 0) {
 *     leds.warn();                                         // something is failing; look at the report
 * }
 * }</pre>
 *
 * <p>The library guards its own entry points: every mechanism's {@code periodic()}, every
 * {@code CatalystCommand}, and each step of the loop in {@code CatalystOpMode}. A command that
 * throws is cancelled together with the group it is part of - a sequence does not carry on to its
 * next step past one that failed - which gives its mechanisms back to their default commands. The
 * other commands running in that loop are not touched.
 *
 * <p><b>A survived failure is still a bug.</b> Each unit that has failed keeps a {@link Bug}: what
 * was thrown, where from, when it first and last happened, how many times, and what the robot did
 * instead. {@link #bugs()} lists them, and {@link CatalystRunReport} writes them to a file for
 * every run, so that the fault that did not cost a match is found by whoever looks at the robot
 * afterwards - a person, or an agent reading the report.
 *
 * <p><b>What is reported live.</b> The first failure of a unit goes to the Driver Station with its
 * stack trace. After that the unit is reported at most once every {@link #REPORT_SECONDS} seconds,
 * with the count - a piece that throws every loop would otherwise write fifty stack traces a
 * second, which is a loop overrun of its own. Each failure also updates
 * {@code Catalyst/Core/Faults/} in telemetry.
 *
 * <p>Only {@link RuntimeException} is isolated. An {@link Error} - out of memory, a failed
 * assertion in a test - still propagates, because nothing here can make those safe to continue
 * from.
 *
 * <p>{@link #setEnabled(boolean) setEnabled(false)} turns isolation off, so a throw propagates as
 * it did before 2.5.0. That is the setting for finding a bug at a desk; it is not the setting for a
 * match.
 *
 * @since 2.5.0
 */
public final class CatalystFaults {

    /** Seconds between Driver Station reports for a unit that keeps failing. */
    public static final double REPORT_SECONDS = 5.0;

    /** How many stack frames a {@link Bug} keeps. */
    public static final int STACK_FRAMES = 12;

    private static final long REPORT_NANOS = (long) (REPORT_SECONDS * 1e9);

    private static final String DEFAULT_FALLBACK =
            "this piece was cut short for the loop; everything else kept running";

    /**
     * One unit's count.
     *
     * @param unit        the name it was guarded under
     * @param count       how many times it has failed
     * @param lastMessage the latest failure, as text
     */
    public record Fault(String unit, int count, String lastMessage) {}

    /**
     * A failure the robot survived, written down so it gets fixed.
     *
     * @param unit         the name it was guarded under, such as {@code "Command scoreHigh"}
     * @param kind         {@code "exception"} for something that was thrown, {@code "reported"} for
     *                     a problem code noticed and reported itself
     * @param exception    the exception's class name, or empty for a reported problem
     * @param message      the first failure's message
     * @param lastMessage  the latest failure's message
     * @param fallback     what the robot did instead of crashing
     * @param count        how many times it has happened
     * @param firstSeconds seconds after the program started that it first happened
     * @param lastSeconds  seconds after the program started that it last happened
     * @param firstLoop    the Catalyst Core loop number it first happened in, or -1
     * @param enabled      whether the robot was enabled the first time
     * @param stack        the first failure's top stack frames, innermost first
     */
    public record Bug(String unit, String kind, String exception, String message, String lastMessage,
            String fallback, int count, double firstSeconds, double lastSeconds, long firstLoop,
            boolean enabled, List<String> stack) {

        /**
         * The same bug has the same signature in every run: the unit, the exception and where it
         * was thrown from. Counts and times are not part of it.
         */
        public String signature() {
            return unit + "|" + exception + "|" + (stack.isEmpty() ? message : stack.get(0));
        }
    }

    /**
     * A named piece of the robot program that is run guarded. Holding one avoids looking the name
     * up on every loop.
     */
    public static final class Unit {
        private final String name;
        private volatile int count;
        private volatile String lastMessage = "";
        private volatile String fallback = DEFAULT_FALLBACK;
        private long lastReportNanos;
        private boolean reported;

        // The bug: filled in by the first failure.
        private String kind = "";
        private String exception = "";
        private String firstMessage = "";
        private double firstSeconds;
        private double lastSeconds;
        private long firstLoop = CatalystCore.NOT_RUNNING;
        private boolean enabledAtFirst;
        private List<String> stack = List.of();

        private Unit(String name) {
            this.name = name;
        }

        /**
         * Say what the robot does instead when this unit fails, for the bug record. For example
         * {@code "the frame was ignored and the last pose kept"}.
         */
        public Unit fallback(String whatHappensInstead) {
            if (whatHappensInstead != null && !whatHappensInstead.isEmpty()) {
                this.fallback = whatHappensInstead;
            }
            return this;
        }

        /**
         * Run {@code body}. If it throws a {@link RuntimeException}, record it and return false
         * instead of letting it out.
         */
        public boolean run(Runnable body) {
            try {
                body.run();
            } catch (RuntimeException ex) {
                if (!enabled) {
                    throw ex;
                }
                record(ex);
                return false;
            }
            return true;
        }

        /** Record a failure that was caught somewhere else. Never throws. */
        public void record(Throwable failure) {
            note("exception", failure == null ? "" : failure.getClass().getName(),
                    String.valueOf(failure),
                    failure == null ? new StackTraceElement[0] : failure.getStackTrace(),
                    "threw", "thrown");
        }

        /**
         * Record a problem that was noticed and handled without anything being thrown. Never
         * throws.
         *
         * @param what what was wrong, such as {@code "distance to the goal was NaN"}
         */
        public void report(String what) {
            // The stack is only kept for the first one, so only walk it for the first one.
            StackTraceElement[] where = count == 0
                    ? new Throwable().getStackTrace() : new StackTraceElement[0];
            note("reported", "", String.valueOf(what), where, "reported", "reported");
        }

        private void note(String how, String type, String message, StackTraceElement[] trace,
                String did, String done) {
            long now = clock.getAsLong();
            double seconds = (now - startNanos) / 1e9;
            boolean report;
            synchronized (this) {
                if (count == 0) {
                    kind = how;
                    exception = type;
                    firstMessage = message;
                    firstSeconds = seconds;
                    firstLoop = CatalystCore.loopCount();
                    enabledAtFirst = robotEnabled();
                    stack = frames(trace);
                }
                count++;
                lastSeconds = seconds;
                report = !reported || now - lastReportNanos >= REPORT_NANOS;
                if (report) {
                    reported = true;
                    lastReportNanos = now;
                }
            }
            total++;
            lastMessage = message;
            lastUnit = name;
            if (report) {
                String text = count == 1
                        ? name + " " + did + ": " + message
                        : name + " has " + done + " " + count + " times, latest: " + message;
                try {
                    reporter.accept(text + ". The robot kept running: " + fallback + ".", trace);
                } catch (RuntimeException | LinkageError ignored) {
                    // Reporting a fault must not become a fault.
                }
            }
            try {
                publisher.accept(name, snapshot());
            } catch (RuntimeException | LinkageError ignored) {
                // As above.
            }
            CatalystRunReport.bugChanged();
        }

        /** This unit's count so far. */
        public Fault snapshot() {
            return new Fault(name, count, lastMessage);
        }

        /** This unit's bug, or null when it has never failed. */
        public synchronized Bug bug() {
            if (count == 0) {
                return null;
            }
            return new Bug(name, kind, exception, firstMessage, lastMessage, fallback, count,
                    firstSeconds, lastSeconds, firstLoop, enabledAtFirst, stack);
        }

        /** The name this unit is guarded under. */
        public String name() {
            return name;
        }

        private synchronized void clear() {
            count = 0;
            lastMessage = "";
            reported = false;
            kind = "";
            exception = "";
            firstMessage = "";
            stack = List.of();
        }
    }

    private static final Map<String, Unit> UNITS = new ConcurrentHashMap<>();

    private static volatile boolean enabled = true;
    private static volatile int total;
    private static volatile String lastUnit = "";
    private static volatile LongSupplier clock = System::nanoTime;
    private static volatile long startNanos = System.nanoTime();
    private static volatile BiConsumer<String, StackTraceElement[]> reporter = CatalystFaults::toDriverStation;
    private static volatile BiConsumer<String, Fault> publisher = CatalystFaults::toTelemetry;

    private CatalystFaults() {
    }

    /** The unit named {@code name}, created on first use. */
    public static Unit unit(String name) {
        String key = name == null || name.isEmpty() ? "unnamed" : name;
        Unit existing = UNITS.get(key);
        return existing != null ? existing : UNITS.computeIfAbsent(key, Unit::new);
    }

    /**
     * Run {@code body} as the unit named {@code name}. A {@link RuntimeException} is recorded and
     * swallowed.
     *
     * @return true when the body ran without throwing
     */
    public static boolean guard(String name, Runnable body) {
        return unit(name).run(body);
    }

    /** Record a failure caught somewhere else under the unit named {@code name}. */
    public static void record(String name, Throwable failure) {
        unit(name).record(failure);
    }

    /**
     * Record a failure caught somewhere else, saying what the robot did instead.
     *
     * @param fallback what happened instead of a crash, for the bug record
     */
    public static void record(String name, Throwable failure, String fallback) {
        unit(name).fallback(fallback).record(failure);
    }

    /**
     * Record a problem that code noticed and handled itself, as a bug to fix later. Nothing is
     * thrown and nothing stops; this is for the place that already has a safe answer and wants the
     * bad input known about.
     *
     * @param name     the unit, such as {@code "Shooter"}
     * @param what     what was wrong
     * @param fallback what the code did instead
     */
    public static void report(String name, String what, String fallback) {
        unit(name).fallback(fallback).report(what);
    }

    /** Every unit that has failed at least once, as counts. */
    public static List<Fault> faults() {
        List<Fault> out = new ArrayList<>();
        for (Unit u : UNITS.values()) {
            if (u.count > 0) {
                out.add(u.snapshot());
            }
        }
        return out;
    }

    /** Every bug so far, oldest first. */
    public static List<Bug> bugs() {
        List<Bug> out = new ArrayList<>();
        for (Unit u : UNITS.values()) {
            Bug bug = u.bug();
            if (bug != null) {
                out.add(bug);
            }
        }
        out.sort((a, b) -> Double.compare(a.firstSeconds(), b.firstSeconds()));
        return out;
    }

    /** The count for one unit; zero when it has never failed. */
    public static Fault of(String name) {
        return unit(name).snapshot();
    }

    /** How many failures have been isolated since the program started, over every unit. */
    public static int total() {
        return total;
    }

    /** The unit that failed most recently, or empty when nothing has. */
    public static String lastUnit() {
        return lastUnit;
    }

    /**
     * Switch isolation off or back on. Off, a guarded piece that throws lets the exception out, as
     * before 2.5.0.
     */
    public static void setEnabled(boolean on) {
        enabled = on;
    }

    /** Whether failures are being isolated. They are by default. */
    public static boolean isEnabled() {
        return enabled;
    }

    /** Seconds since the program started, on the clock bug times are measured with. */
    static double uptimeSeconds() {
        return (clock.getAsLong() - startNanos) / 1e9;
    }

    /** For tests: forget everything and restore the defaults. */
    static void reset() {
        // Zeroed, not removed: callers hold units in fields.
        for (Unit u : UNITS.values()) {
            u.clear();
        }
        enabled = true;
        total = 0;
        lastUnit = "";
        clock = System::nanoTime;
        startNanos = System.nanoTime();
        reporter = CatalystFaults::toDriverStation;
        publisher = CatalystFaults::toTelemetry;
    }

    /** For tests: replace the clock (nanoseconds). The program is taken to have started now. */
    static void setClock(LongSupplier nanos) {
        clock = nanos;
        startNanos = nanos.getAsLong();
    }

    /** For tests: replace where reports go. */
    static void setReporter(BiConsumer<String, StackTraceElement[]> to) {
        reporter = to;
    }

    private static List<String> frames(StackTraceElement[] trace) {
        List<String> out = new ArrayList<>();
        if (trace == null) {
            return out;
        }
        for (StackTraceElement frame : trace) {
            // The frames of this class say nothing about where the problem is.
            if (frame.getClassName().startsWith(CatalystFaults.class.getName())) {
                continue;
            }
            out.add(frame.toString());
            if (out.size() == STACK_FRAMES) {
                break;
            }
        }
        return List.copyOf(out);
    }

    private static boolean robotEnabled() {
        try {
            return org.wpilib.driverstation.RobotState.isEnabled();
        } catch (RuntimeException | LinkageError noDriverStation) {
            return false;
        }
    }

    private static void toDriverStation(String text, StackTraceElement[] trace) {
        try {
            org.wpilib.driverstation.DriverStationErrors.reportError("[Catalyst] " + text, trace);
        } catch (RuntimeException | LinkageError noDriverStation) {
            System.err.println("[Catalyst] " + text);
        }
    }

    private static void toTelemetry(String name, Fault fault) {
        frc.lib.catalyst.logging.CatalystLog.log("Core/Faults/Total", total);
        frc.lib.catalyst.logging.CatalystLog.log("Core/Faults/LastUnit", name);
        frc.lib.catalyst.logging.CatalystLog.log("Core/Faults/LastMessage", fault.lastMessage());
    }
}
