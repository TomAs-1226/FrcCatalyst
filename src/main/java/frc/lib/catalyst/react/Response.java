package frc.lib.catalyst.react;

import java.util.function.Consumer;
import java.util.function.DoubleConsumer;

/**
 * What a {@link Reflex} does. {@link #engage()} once when it takes effect, {@link #hold()} every loop
 * while it is in effect, {@link #release()} once when it ends, however it ends.
 *
 * <p>A response should be bounded and undoable: cap a current, slow the drive, switch a source,
 * light a warning. It is called from {@link Reflexes#update(double)} on the robot loop, so it must
 * not block. One that throws is recorded in {@code CatalystFaults} and does not stop the rest.
 *
 * @since 2.5.0
 */
public interface Response {

    /** Called once, when the reflex takes effect. */
    void engage();

    /** Called every loop while the reflex is in effect, after the loop it engaged in. */
    default void hold() {}

    /** Called once, when the reflex stops being in effect: cleared, gave up, or outranked. */
    void release();

    /** A response from two actions. */
    static Response of(Runnable engage, Runnable release) {
        if (engage == null || release == null) {
            throw new IllegalArgumentException("a response needs both an engage and a release action");
        }
        return new Response() {
            @Override public void engage() { engage.run(); }
            @Override public void release() { release.run(); }
        };
    }

    /** A response that sets a flag: {@code true} on engage, {@code false} on release. */
    static Response flag(Consumer<Boolean> flag) {
        if (flag == null) {
            throw new IllegalArgumentException("a flag response needs somewhere to set the flag");
        }
        return of(() -> flag.accept(true), () -> flag.accept(false));
    }

    /**
     * A response that sets a number to {@code engaged} on engage and back to {@code normal} on
     * release: a current limit, a speed scale, a rumble strength.
     */
    static Response set(DoubleConsumer target, double engaged, double normal) {
        if (target == null) {
            throw new IllegalArgumentException("a set response needs something to set");
        }
        return of(() -> target.accept(engaged), () -> target.accept(normal));
    }

    /** Only telemetry and the run report: for a reflex that is a named warning and nothing else. */
    static Response none() {
        return of(() -> {}, () -> {});
    }
}
