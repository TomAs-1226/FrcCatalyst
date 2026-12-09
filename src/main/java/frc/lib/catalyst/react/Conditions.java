package frc.lib.catalyst.react;

import frc.lib.catalyst.core.CatalystFaults;
import frc.lib.catalyst.placement.possession.Possession;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Ready-made conditions for a {@link Reflex}, over readings Catalyst already has. Any
 * {@code BooleanSupplier} works as a condition; these cover the ones that are easy to get nearly
 * right. A reading that is not a number never makes a condition true.
 *
 * @since 2.5.0
 */
public final class Conditions {

    private Conditions() {}

    /** True while {@code value} is above {@code threshold}. */
    public static BooleanSupplier above(DoubleSupplier value, double threshold) {
        nonNull(value, "above");
        return () -> value.getAsDouble() > threshold;
    }

    /** True while {@code value} is below {@code threshold}. */
    public static BooleanSupplier below(DoubleSupplier value, double threshold) {
        nonNull(value, "below");
        return () -> value.getAsDouble() < threshold;
    }

    /**
     * True while a timestamped reading is older than {@code maxAgeSeconds}, or has never come: a
     * vision pose, a sensor that updates on its own schedule. {@code lastSeconds} is when the reading
     * last arrived (NaN or less than zero for never) and {@code now} the same clock.
     */
    public static BooleanSupplier stale(DoubleSupplier lastSeconds, DoubleSupplier now, double maxAgeSeconds) {
        nonNull(lastSeconds, "stale");
        nonNull(now, "stale");
        return () -> {
            double last = lastSeconds.getAsDouble();
            return Double.isNaN(last) || last < 0 || now.getAsDouble() - last > maxAgeSeconds;
        };
    }

    /**
     * True while a mechanism's possession is {@code LOST}: a held piece vanished without a commanded
     * release. {@code possession} is the {@code Possession} its {@code PossessionCore} last returned.
     */
    public static BooleanSupplier lost(Supplier<Possession> possession) {
        nonNull(possession, "lost");
        return () -> {
            Possession p = possession.get();
            return p != null && p.state() == Possession.State.LOST;
        };
    }

    /**
     * True for as long as the count of failures {@code CatalystFaults} has isolated is higher than
     * when this condition was made, or last {@link Latch#reset() reset}: "something has thrown since".
     */
    public static Latch newFault() {
        return new Latch();
    }

    /** True while {@code condition} is false. */
    public static BooleanSupplier not(BooleanSupplier condition) {
        nonNull(condition, "not");
        return () -> !condition.getAsBoolean();
    }

    /** True while both are. */
    public static BooleanSupplier and(BooleanSupplier a, BooleanSupplier b) {
        nonNull(a, "and");
        nonNull(b, "and");
        return () -> a.getAsBoolean() && b.getAsBoolean();
    }

    /** True while either is. */
    public static BooleanSupplier or(BooleanSupplier a, BooleanSupplier b) {
        nonNull(a, "or");
        nonNull(b, "or");
        return () -> a.getAsBoolean() || b.getAsBoolean();
    }

    /** See {@link #newFault()}. */
    public static final class Latch implements BooleanSupplier {
        private int seen = CatalystFaults.total();

        private Latch() {}

        @Override
        public boolean getAsBoolean() {
            return CatalystFaults.total() > seen;
        }

        /** Treat every failure so far as seen. */
        public void reset() {
            seen = CatalystFaults.total();
        }
    }

    private static void nonNull(Object o, String what) {
        if (o == null) {
            throw new IllegalArgumentException(what + " needs a reading");
        }
    }
}
