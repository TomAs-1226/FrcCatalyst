package frc.lib.catalyst.react;

import frc.lib.catalyst.core.CatalystFaults;
import frc.lib.catalyst.core.CatalystRunReport;
import frc.lib.catalyst.logging.CatalystLog;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Deque;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;

/**
 * Runs a robot's {@link Reflex reflexes}: reads every condition once a loop, engages and releases
 * their responses, and keeps one per group.
 *
 * <pre>{@code
 * Reflexes reflexes = new Reflexes()
 *         .add(Reflex.when("Brownout", () -> RobotController.getBatteryVoltage() < 7.5)
 *                 .after(0.1).clearsAfter(1.0)
 *                 .group("DriveSpeed", 2)
 *                 .then(Response.set(drive::setSpeedScale, 0.5, 1.0)))
 *         .add(Reflex.when("HotDrive", () -> drive.hottestMotorCelsius() > 80)
 *                 .after(0.5).clearsAfter(3.0).cooldown(5.0)
 *                 .group("DriveSpeed", 1)
 *                 .then(Response.set(drive::setSpeedScale, 0.7, 1.0)))
 *         .add(Reflex.when("PieceLost", Conditions.lost(() -> intakeHeld))
 *                 .atMost(1.5).cooldown(0.5)
 *                 .then(Response.of(intake::startIntaking, intake::stopIntaking)))
 *         .publish();
 *
 * // Every loop, before the commands that read what the responses set:
 * reflexes.update(Timer.getTimestamp());
 * // On disable, so nothing stays derated or running:
 * reflexes.releaseAll(Timer.getTimestamp());
 * }</pre>
 *
 * <p>The order inside one {@link #update(double)}: every condition is read; reflexes whose
 * conditions have cleared, or that have been engaged too long, are released; then the reflexes
 * that are ready engage, one per group, highest priority first; then every reflex still engaged is
 * held. A release always comes before the engage that replaces it, so two responses never act on
 * the same thing in the same loop.
 *
 * <p>A condition or response that throws is recorded in {@code CatalystFaults} under
 * {@code React.<name>} and does not stop the others: a throwing condition counts as false.
 *
 * <p>Logic only: nothing here is published or written until {@link #publish()} is called, and the
 * clock is an argument, so a whole match of reflexes runs in a unit test.
 *
 * @since 2.5.0
 */
public final class Reflexes {

    /** Where a reflex is. */
    public enum State {
        /** Its condition is false, or it has just cooled down. */
        IDLE,
        /** Its condition holds, not yet for {@code after} seconds. */
        ARMING,
        /** Its response is in effect. */
        ENGAGED,
        /** Engaged, and its condition has gone, not yet for {@code clearsAfter} seconds. */
        CLEARING,
        /** Ready to engage, but another reflex in its group outranks it. */
        SUPPRESSED,
        /** Released, waiting out its {@code cooldown}. */
        COOLDOWN
    }

    /** One thing that happened to a reflex. */
    public enum Kind {
        /** Its response took effect. */
        ENGAGED,
        /** Its condition cleared and its response was undone. */
        RELEASED,
        /** It was engaged for {@code atMost} seconds and was released with its condition still true. */
        GAVE_UP,
        /** A higher priority reflex in its group took over. */
        OUTRANKED,
        /** Released by {@link #releaseAll(double)}. */
        RELEASED_ALL
    }

    /** One entry of {@link #events()}. */
    public record Event(double timeSeconds, String reflex, Kind kind, String detail) {
        @Override
        public String toString() {
            return String.format(Locale.ROOT, "%.2f %s %s: %s", timeSeconds, reflex, kind, detail);
        }
    }

    /** A reflex as it stands after the last {@link #update(double)}. */
    public record Status(String name, State state, boolean engaged, int engagements, String reason,
                         double secondsInState) {}

    /** How many {@link #events()} are kept: the newest. */
    public static final int MAX_EVENTS = 200;

    private static final class Slot {
        final Reflex reflex;
        final String faultUnit;
        final int order;
        State state = State.IDLE;
        double since;
        double armedAt;
        double engagedAt;
        double clearingAt;
        double cooldownUntil;
        boolean condition;
        boolean engagedThisLoop;
        int engagements;
        String reason = "";
        String[] keys;

        Slot(Reflex reflex, int order) {
            this.reflex = reflex;
            this.faultUnit = "React." + reflex.name;
            this.order = order;
        }

        boolean inEffect() {
            return state == State.ENGAGED || state == State.CLEARING;
        }
    }

    private final Map<String, Slot> slots = new LinkedHashMap<>();
    private final Deque<Event> events = new ArrayDeque<>();
    private boolean publishing;
    private double lastNow;

    /** Add a reflex. Names are unique. */
    public Reflexes add(Reflex reflex) {
        if (reflex == null) {
            throw new IllegalArgumentException("add needs a reflex");
        }
        if (slots.containsKey(reflex.name)) {
            throw new IllegalArgumentException("there is already a reflex named " + reflex.name);
        }
        Slot slot = new Slot(reflex, slots.size());
        if (publishing) {
            slot.keys = keys(reflex.name);
        }
        slots.put(reflex.name, slot);
        return this;
    }

    /**
     * Publish every reflex under {@code React/<name>/} ({@code State}, {@code Engaged},
     * {@code Engagements}, {@code Reason}) and the names engaged now under {@code React/Engaged},
     * and put each engagement in the run report. Off unless asked. The key names are API.
     */
    public Reflexes publish() {
        publishing = true;
        for (Slot s : slots.values()) {
            s.keys = keys(s.reflex.name);
        }
        return this;
    }

    private static String[] keys(String name) {
        String base = "React/" + name + "/";
        return new String[] {base + "State", base + "Engaged", base + "Engagements", base + "Reason"};
    }

    /** Run one loop of every reflex. Call once per robot loop with a clock in seconds. */
    public void update(double now) {
        lastNow = now;
        for (Slot s : slots.values()) {
            s.engagedThisLoop = false;
            s.condition = read(s);
        }

        // Releases and the transitions that need no arbitration.
        for (Slot s : slots.values()) {
            switch (s.state) {
                case COOLDOWN -> {
                    if (now >= s.cooldownUntil) {
                        enter(s, s.condition ? State.ARMING : State.IDLE, now);
                        s.armedAt = now;
                    }
                }
                case IDLE -> {
                    if (s.condition) {
                        enter(s, State.ARMING, now);
                        s.armedAt = now;
                    }
                }
                case ARMING, SUPPRESSED -> {
                    if (!s.condition) {
                        enter(s, State.IDLE, now);
                    }
                }
                case ENGAGED, CLEARING -> {
                    if (now - s.engagedAt >= s.reflex.maxSeconds) {
                        release(s, now, Kind.GAVE_UP, String.format(Locale.ROOT,
                                "still %s after %.1fs; gave up", s.condition ? "true" : "clearing",
                                now - s.engagedAt));
                        afterRelease(s, now);
                    } else if (s.condition) {
                        if (s.state == State.CLEARING) {
                            enter(s, State.ENGAGED, now);
                        }
                    } else if (s.state == State.ENGAGED && s.reflex.clearSeconds > 0) {
                        enter(s, State.CLEARING, now);
                        s.clearingAt = now;
                    } else if (s.state == State.ENGAGED || now - s.clearingAt >= s.reflex.clearSeconds) {
                        release(s, now, Kind.RELEASED, "condition cleared");
                        afterRelease(s, now);
                    }
                }
            }
        }

        // Engages: ungrouped ones as they come, grouped ones one per group.
        Map<String, List<Slot>> ready = new LinkedHashMap<>();
        for (Slot s : slots.values()) {
            boolean wants = (s.state == State.ARMING && now - s.armedAt >= s.reflex.onsetSeconds)
                    || s.state == State.SUPPRESSED;
            if (!wants) {
                continue;
            }
            if (s.reflex.group == null) {
                engage(s, now);
            } else {
                ready.computeIfAbsent(s.reflex.group, g -> new ArrayList<>()).add(s);
            }
        }
        for (Map.Entry<String, List<Slot>> e : ready.entrySet()) {
            arbitrate(e.getKey(), e.getValue(), now);
        }

        // Holds.
        for (Slot s : slots.values()) {
            if (s.inEffect() && !s.engagedThisLoop) {
                guard(s, () -> s.reflex.response.hold(), "skipped this loop's hold");
            }
        }

        if (publishing) {
            publishAll(now);
        }
    }

    private void arbitrate(String group, List<Slot> candidates, double now) {
        Slot best = null;
        for (Slot c : candidates) {
            if (best == null || c.reflex.priority > best.reflex.priority) {
                best = c;
            }
        }
        Slot holder = null;
        for (Slot s : slots.values()) {
            if (s.inEffect() && group.equals(s.reflex.group)) {
                holder = s;
                break;
            }
        }
        if (holder != null && best.reflex.priority > holder.reflex.priority) {
            release(holder, now, Kind.OUTRANKED, best.reflex.name + " outranks it in " + group);
            if (holder.condition) {
                enter(holder, State.SUPPRESSED, now);
            } else {
                afterRelease(holder, now);
            }
            holder = null;
        }
        for (Slot c : candidates) {
            if (c == best && holder == null) {
                engage(c, now);
            } else if (c.state != State.SUPPRESSED) {
                enter(c, State.SUPPRESSED, now);
            }
        }
    }

    private void engage(Slot s, double now) {
        String why = null;
        if (s.reflex.reason != null) {
            try {
                why = s.reflex.reason.get();
            } catch (RuntimeException ex) {
                CatalystFaults.record(s.faultUnit, ex, "used the default reason");
            }
        }
        if (why == null || why.isBlank()) {
            why = s.state == State.SUPPRESSED
                    ? "condition held; no longer outranked"
                    : String.format(Locale.ROOT, "condition held for %.2fs", now - s.armedAt);
        }
        s.reason = why;
        s.engagements++;
        s.engagedAt = now;
        s.engagedThisLoop = true;
        enter(s, State.ENGAGED, now);
        guard(s, () -> s.reflex.response.engage(), "counted it as engaged, so its release still runs");
        record(now, s, Kind.ENGAGED, why);
        if (publishing) {
            CatalystRunReport.note("React/" + s.reflex.name + "/Engagements", s.engagements);
            CatalystRunReport.note("React/" + s.reflex.name + "/LastReason", why);
        }
    }

    private void release(Slot s, double now, Kind kind, String detail) {
        guard(s, () -> s.reflex.response.release(), "counted it as released");
        record(now, s, kind, detail);
    }

    private void afterRelease(Slot s, double now) {
        if (s.reflex.cooldownSeconds > 0) {
            enter(s, State.COOLDOWN, now);
            s.cooldownUntil = now + s.reflex.cooldownSeconds;
        } else {
            enter(s, State.IDLE, now);
        }
    }

    /**
     * Release every reflex in effect and leave them all idle, as on disable or at the end of a
     * match. Reflexes engage again from scratch on the next {@link #update(double)} whose conditions
     * hold for long enough.
     */
    public void releaseAll(double now) {
        for (Slot s : slots.values()) {
            if (s.inEffect()) {
                release(s, now, Kind.RELEASED_ALL, "released with every reflex");
            }
            enter(s, State.IDLE, now);
        }
        if (publishing) {
            publishAll(now);
        }
    }

    private boolean read(Slot s) {
        try {
            return s.reflex.condition.getAsBoolean();
        } catch (RuntimeException ex) {
            CatalystFaults.record(s.faultUnit, ex, "treated its condition as false");
            return false;
        }
    }

    private void guard(Slot s, Runnable body, String fallback) {
        try {
            body.run();
        } catch (RuntimeException ex) {
            CatalystFaults.record(s.faultUnit, ex, fallback);
        }
    }

    private static void enter(Slot s, State state, double now) {
        if (s.state != state) {
            s.state = state;
            s.since = now;
        }
    }

    private void record(double now, Slot s, Kind kind, String detail) {
        events.addLast(new Event(now, s.reflex.name, kind, detail));
        while (events.size() > MAX_EVENTS) {
            events.removeFirst();
        }
    }

    private void publishAll(double now) {
        List<String> engaged = new ArrayList<>();
        for (Slot s : slots.values()) {
            CatalystLog.log(s.keys[0], s.state.name());
            CatalystLog.log(s.keys[1], s.inEffect());
            CatalystLog.log(s.keys[2], (long) s.engagements);
            CatalystLog.log(s.keys[3], s.reason);
            if (s.inEffect()) {
                engaged.add(s.reflex.name);
            }
        }
        CatalystLog.log("React/Engaged", engaged.toArray(new String[0]));
    }

    // ------------------------------------------------------------------ reading it

    /** Whether the reflex named {@code name} is in effect. False for a name that is not added. */
    public boolean engaged(String name) {
        Slot s = slots.get(name);
        return s != null && s.inEffect();
    }

    /** The reflex named {@code name} as it stands, if there is one. */
    public Optional<Status> status(String name) {
        Slot s = slots.get(name);
        return s == null ? Optional.empty() : Optional.of(status(s));
    }

    /** Every reflex as it stands, in the order added. */
    public List<Status> statuses() {
        List<Status> out = new ArrayList<>(slots.size());
        for (Slot s : slots.values()) {
            out.add(status(s));
        }
        return Collections.unmodifiableList(out);
    }

    private Status status(Slot s) {
        return new Status(s.reflex.name, s.state, s.inEffect(), s.engagements, s.reason, lastNow - s.since);
    }

    /** The names of the reflexes in effect now, in the order added. */
    public List<String> engagedNames() {
        List<String> out = new ArrayList<>();
        for (Slot s : slots.values()) {
            if (s.inEffect()) {
                out.add(s.reflex.name);
            }
        }
        return Collections.unmodifiableList(out);
    }

    /** What has happened, oldest first: the newest {@link #MAX_EVENTS}. */
    public List<Event> events() {
        return List.copyOf(events);
    }
}
