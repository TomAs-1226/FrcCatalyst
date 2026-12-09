package frc.lib.catalyst.react;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * One reflex: when a condition has held long enough, take a bounded action; when it has been gone
 * long enough, undo it. Built with {@link #when(String, BooleanSupplier)} and run by {@link Reflexes}.
 *
 * <pre>{@code
 * Reflex hotDrive = Reflex.when("HotDrive", () -> drive.hottestMotorCelsius() > 80)
 *         .after(0.5).clearsAfter(3.0).cooldown(5.0)
 *         .group("DriveSpeed", 1)
 *         .because(() -> String.format("drive motor at %.0f C", drive.hottestMotorCelsius()))
 *         .then(Response.set(drive::setSpeedScale, 0.6, 1.0));
 * }</pre>
 *
 * <p>The timings, all in seconds:
 * <ul>
 *   <li>{@code after}: how long the condition must hold before the reflex engages. Zero is at once.
 *   <li>{@code clearsAfter}: how long it must be gone before the reflex releases. A condition that
 *       comes back inside this keeps the reflex engaged without a second {@code engage()}.
 *   <li>{@code cooldown}: after a release, how long before it may engage again.
 *   <li>{@code atMost}: the longest it stays engaged. Past this it releases and cools down even if the
 *       condition still holds, and says it gave up. Unbounded by default.
 * </ul>
 *
 * <p>Reflexes that act on the same thing share a {@code group}. In a group only one is engaged at a
 * time: the highest priority that wants to be. A higher one outranks a lower one that is already
 * engaged, which is released first; equal priority keeps the one already engaged.
 *
 * @since 2.5.0
 */
public final class Reflex {

    final String name;
    final BooleanSupplier condition;
    final double onsetSeconds;
    final double clearSeconds;
    final double cooldownSeconds;
    final double maxSeconds;
    final String group;
    final int priority;
    final Supplier<String> reason;
    final Response response;

    private Reflex(Builder b, Response response) {
        this.name = b.name;
        this.condition = b.condition;
        this.onsetSeconds = b.onsetSeconds;
        this.clearSeconds = b.clearSeconds;
        this.cooldownSeconds = b.cooldownSeconds;
        this.maxSeconds = b.maxSeconds;
        this.group = b.group;
        this.priority = b.priority;
        this.reason = b.reason;
        this.response = response;
    }

    /** Start a reflex named {@code name} that wants to engage while {@code condition} is true. */
    public static Builder when(String name, BooleanSupplier condition) {
        if (name == null || name.isBlank() || name.contains("/")) {
            throw new IllegalArgumentException("a reflex needs a plain name, got \"" + name + "\"");
        }
        if (condition == null) {
            throw new IllegalArgumentException("reflex " + name + " needs a condition");
        }
        return new Builder(name.strip(), condition);
    }

    /** The reflex's name, as published and recorded. */
    public String name() {
        return name;
    }

    /** Its group, or null when it acts alone. */
    public String group() {
        return group;
    }

    /** Its priority within its group; higher wins. */
    public int priority() {
        return priority;
    }

    /** Builds a {@link Reflex}. Every timing defaults to zero, and {@code atMost} to unbounded. */
    public static final class Builder {
        private final String name;
        private final BooleanSupplier condition;
        private double onsetSeconds;
        private double clearSeconds;
        private double cooldownSeconds;
        private double maxSeconds = Double.POSITIVE_INFINITY;
        private String group;
        private int priority;
        private Supplier<String> reason;

        private Builder(String name, BooleanSupplier condition) {
            this.name = name;
            this.condition = condition;
        }

        /** Engage only once the condition has held this long. */
        public Builder after(double seconds) {
            onsetSeconds = nonNegative("after", seconds);
            return this;
        }

        /** Release only once the condition has been gone this long. */
        public Builder clearsAfter(double seconds) {
            clearSeconds = nonNegative("clearsAfter", seconds);
            return this;
        }

        /** After a release, wait this long before engaging again. */
        public Builder cooldown(double seconds) {
            cooldownSeconds = nonNegative("cooldown", seconds);
            return this;
        }

        /** Stay engaged at most this long, then give up and cool down. */
        public Builder atMost(double seconds) {
            if (!(seconds > 0)) {
                throw new IllegalArgumentException("reflex " + name + ": atMost must be more than zero, got " + seconds);
            }
            maxSeconds = seconds;
            return this;
        }

        /** Share {@code group} with the other reflexes that act on the same thing. Higher priority wins. */
        public Builder group(String group, int priority) {
            if (group == null || group.isBlank()) {
                throw new IllegalArgumentException("reflex " + name + ": a group needs a name");
            }
            this.group = group.strip();
            this.priority = priority;
            return this;
        }

        /** Why it engaged, in words, read when it engages. Defaults to how long the condition held. */
        public Builder because(Supplier<String> reason) {
            this.reason = reason;
            return this;
        }

        /** Finish the reflex with what it does. */
        public Reflex then(Response response) {
            if (response == null) {
                throw new IllegalArgumentException("reflex " + name + " needs a response; Response.none() for a warning only");
            }
            return new Reflex(this, response);
        }

        private double nonNegative(String what, double seconds) {
            if (!(seconds >= 0) || Double.isInfinite(seconds)) {
                throw new IllegalArgumentException("reflex " + name + ": " + what + " must be zero or more seconds, got " + seconds);
            }
            return seconds;
        }
    }
}
