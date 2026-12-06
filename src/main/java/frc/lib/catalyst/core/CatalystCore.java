package frc.lib.catalyst.core;

import java.util.function.LongSupplier;

/**
 * The loop kernel: the one place that knows which robot loop is running.
 *
 * <p>Everything hardware-facing in the library reads its sensors through here, in the sense that it
 * asks "has this loop already been read?" before going to the device. The first read of a motor in
 * a loop refreshes all of that motor's signals in one call; every later read in the same loop
 * answers from that snapshot. On a twelve-motor robot the old path made some 250 separate device
 * refreshes a loop, most of them re-reading a number another part of the library had read a
 * millisecond earlier, and two readers in one loop could see two different positions.
 *
 * <p><b>It cannot make a robot worse than not having it.</b> The kernel only counts as running
 * while something is calling {@link #beginLoop()} every loop - {@code CatalystOpMode} does, before
 * it runs the scheduler. If nothing has called it within {@link #STALE_SECONDS}, because the robot
 * program does not use {@code CatalystOpMode}, or the loop has stalled, or the code is running
 * outside the robot loop altogether, {@link #currentLoop()} answers {@link #NOT_RUNNING} and every
 * reader goes back to refreshing on every read, exactly as before the kernel existed. A reader
 * never has to trust a snapshot older than that.
 *
 * <p>A robot program with its own main loop opts in with one line at the top of it:
 *
 * <pre>{@code
 * CatalystCore.beginLoop();
 * }</pre>
 *
 * @since 2.5.0
 */
public final class CatalystCore {

    /** What {@link #currentLoop()} answers when nothing is ticking the kernel. */
    public static final long NOT_RUNNING = -1;

    /**
     * How long after the last {@link #beginLoop()} the kernel still counts as running: two and a
     * half 20 ms loops. A loop that overruns past this drops back to live reads for its remainder,
     * which is the safe direction - late data is never served as this loop's data.
     */
    public static final double STALE_SECONDS = 0.05;

    private static final long STALE_NANOS = (long) (STALE_SECONDS * 1e9);

    /** A loop this much longer than the nominal 20 ms counts as an overrun in {@link #loopStats()}. */
    public static final double OVERRUN_SECONDS = 0.03;

    private static final long OVERRUN_NANOS = (long) (OVERRUN_SECONDS * 1e9);

    /** A gap longer than this is the program being paused or not looping, not a slow loop. */
    private static final long PAUSE_NANOS = 500_000_000L;

    /**
     * How the loop has been keeping time since the program started.
     *
     * @param loops     how many loops have begun
     * @param averageMs the mean time from one loop's start to the next
     * @param maxMs     the longest such time
     * @param overruns  how many were longer than {@link #OVERRUN_SECONDS}
     */
    public record LoopStats(long loops, double averageMs, double maxMs, long overruns) {}

    private static long loopsBegun;
    private static long periods;
    private static long periodSumNanos;
    private static long maxPeriodNanos;
    private static long overruns;

    private static volatile LongSupplier clock = System::nanoTime;
    private static volatile long loop = NOT_RUNNING;
    private static volatile long beganNanos;
    private static volatile boolean enabled = true;

    private CatalystCore() {
    }

    /**
     * Mark the start of a robot loop. Call once per loop, before anything reads a sensor.
     * {@code CatalystOpMode} already does.
     */
    public static void beginLoop() {
        long now = clock.getAsLong();
        if (loopsBegun > 0) {
            long period = now - beganNanos;
            if (period > 0 && period < PAUSE_NANOS) {
                periods++;
                periodSumNanos += period;
                if (period > maxPeriodNanos) {
                    maxPeriodNanos = period;
                }
                if (period > OVERRUN_NANOS) {
                    overruns++;
                }
            }
        }
        loopsBegun++;
        beganNanos = now;
        long next = loop + 1;
        loop = next < 0 ? 0 : next;
    }

    /**
     * The number of the loop now running, or {@link #NOT_RUNNING} when the kernel is switched off or
     * {@link #beginLoop()} has not been called within {@link #STALE_SECONDS}.
     *
     * <p>A reader keeps the number it last refreshed on and refreshes again when this differs.
     * On {@link #NOT_RUNNING} it must read the device directly.
     */
    public static long currentLoop() {
        long current = loop;
        if (!enabled || current == NOT_RUNNING) {
            return NOT_RUNNING;
        }
        return clock.getAsLong() - beganNanos > STALE_NANOS ? NOT_RUNNING : current;
    }

    /** How many loops have begun since the program started, running or not. */
    public static long loopCount() {
        return loopsBegun;
    }

    /** How the loop has been keeping time since the program started. */
    public static LoopStats loopStats() {
        double average = periods == 0 ? 0.0 : periodSumNanos / (double) periods / 1e6;
        return new LoopStats(loopsBegun, average, maxPeriodNanos / 1e6, overruns);
    }

    /** True while {@link #currentLoop()} would answer a loop number. */
    public static boolean isRunning() {
        return currentLoop() != NOT_RUNNING;
    }

    /**
     * Switch per-loop snapshots off or back on. Off, every read goes to the device as it did before
     * 2.5.0; this is the switch to throw if a robot ever behaves differently with the kernel
     * running, and the first thing to try before suspecting it.
     */
    public static void setEnabled(boolean on) {
        enabled = on;
    }

    /** Whether per-loop snapshots are switched on. They are by default. */
    public static boolean isEnabled() {
        return enabled;
    }

    /** For tests: replace the clock (nanoseconds), or pass null to restore the real one. */
    static void setClock(LongSupplier nanos) {
        clock = nanos == null ? System::nanoTime : nanos;
    }

    /** For tests: forget every loop, as if the program had just started. */
    static void reset() {
        loop = NOT_RUNNING;
        beganNanos = 0;
        loopsBegun = 0;
        periods = 0;
        periodSumNanos = 0;
        maxPeriodNanos = 0;
        overruns = 0;
        enabled = true;
        clock = System::nanoTime;
    }
}
