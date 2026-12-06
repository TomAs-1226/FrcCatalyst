package frc.lib.catalyst.placement.target;

import java.util.HashMap;
import java.util.Iterator;
import java.util.Map;

/**
 * Which scoring targets are no longer worth driving to, and why.
 *
 * <p>A selector that only knows geometry sends the robot back to the nearest target every cycle,
 * including the one it scored on ten seconds ago and the one a partner is parked in front of. This
 * is the memory that prevents it: a target is {@link State#OPEN} until something marks it
 *
 * <ul>
 *   <li>{@link State#FILLED} — a piece is on it. Permanent until cleared.</li>
 *   <li>{@link State#BLOCKED} — it cannot be reached right now: a defender, a dropped piece, the
 *       operator's judgement. May expire by itself, because a block that nobody remembers to lift
 *       is a target lost for the rest of the match.</li>
 *   <li>{@link State#RESERVED} — <b>someone else</b> has claimed it, typically a partner. May
 *       expire too. Do not reserve this robot's own choice here: the selector would then see its
 *       own target as taken and leave it.</li>
 * </ul>
 *
 * <p>Marking a target replaces whatever it was marked as. Ids are not checked against any map, so
 * one occupancy can outlive an alliance flip (the ids are the same on both sides) and a report about
 * a target this robot does not know is harmless.
 *
 * <p>{@link #revision()} goes up by one each time what this object would answer changes, including
 * when a mark expires, so a dashboard or a planner can tell cheaply that it has to look again.
 *
 * <p>Pure: the clock is an argument. Not thread-safe; call it from the robot loop.
 *
 * @since 2.5.0
 */
public final class TargetOccupancy {

    /** What a target is marked as. Only {@link #OPEN} targets are offered to the selector. */
    public enum State { OPEN, FILLED, BLOCKED, RESERVED }

    private record Mark(State state, double sinceSeconds, double untilSeconds) {
        boolean expired(double nowSeconds) {
            return nowSeconds >= untilSeconds;
        }
    }

    private final Map<String, Mark> marks = new HashMap<>();
    private long revision;

    /** A piece is on this target. It stays filled until {@link #clear} or {@link #clearAll}. */
    public void markFilled(String id, double nowSeconds) {
        put(id, State.FILLED, nowSeconds, Double.POSITIVE_INFINITY);
    }

    /** This target cannot be used until someone clears it. */
    public void markBlocked(String id, double nowSeconds) {
        put(id, State.BLOCKED, nowSeconds, Double.POSITIVE_INFINITY);
    }

    /**
     * This target cannot be used for the next {@code forSeconds}, after which it is open again
     * without anyone having to remember it.
     */
    public void markBlocked(String id, double nowSeconds, double forSeconds) {
        put(id, State.BLOCKED, nowSeconds, nowSeconds + requireDuration(forSeconds));
    }

    /** Someone else has claimed this target, until it is cleared or marked filled. */
    public void markReserved(String id, double nowSeconds) {
        put(id, State.RESERVED, nowSeconds, Double.POSITIVE_INFINITY);
    }

    /**
     * Someone else has claimed this target for the next {@code forSeconds}. Use it for a partner's
     * claim that is refreshed while it stands, so a partner that drops off the network does not hold
     * the target forever.
     */
    public void markReserved(String id, double nowSeconds, double forSeconds) {
        put(id, State.RESERVED, nowSeconds, nowSeconds + requireDuration(forSeconds));
    }

    /** Make one target open again. Does nothing, and does not count as a change, if it already is. */
    public void clear(String id) {
        if (id != null && marks.remove(id) != null) {
            revision++;
        }
    }

    /** Make everything open again, for the start of a match. */
    public void clearAll() {
        if (!marks.isEmpty()) {
            marks.clear();
            revision++;
        }
    }

    /**
     * What this target is marked as at {@code nowSeconds}. A mark whose time has run out is dropped
     * here, which is the moment {@link #revision()} records the change.
     */
    public State state(String id, double nowSeconds) {
        Mark m = id == null ? null : marks.get(id);
        if (m == null) {
            return State.OPEN;
        }
        if (m.expired(nowSeconds)) {
            marks.remove(id);
            revision++;
            return State.OPEN;
        }
        return m.state();
    }

    /** True when nothing stops the robot scoring here. */
    public boolean isOpen(String id, double nowSeconds) {
        return state(id, nowSeconds) == State.OPEN;
    }

    /**
     * How long this target has been in its current marked state, s; 0 for an open target. Marking
     * a target as what it already is does not restart this.
     */
    public double secondsInState(String id, double nowSeconds) {
        if (state(id, nowSeconds) == State.OPEN) {
            return 0.0;
        }
        return Math.max(0.0, nowSeconds - marks.get(id).sinceSeconds());
    }

    /** How many targets are marked as this at {@code nowSeconds}. {@link State#OPEN} is not counted: 0. */
    public int count(State state, double nowSeconds) {
        expire(nowSeconds);
        int n = 0;
        for (Mark m : marks.values()) {
            if (m.state() == state) {
                n++;
            }
        }
        return n;
    }

    /**
     * Goes up by one every time a target's state changes, and never goes down. Re-marking a target
     * as what it already is, which is how a standing claim is refreshed, only moves its expiry and
     * is not a change.
     */
    public long revision() {
        return revision;
    }

    private void expire(double nowSeconds) {
        for (Iterator<Mark> it = marks.values().iterator(); it.hasNext();) {
            if (it.next().expired(nowSeconds)) {
                it.remove();
                revision++;
            }
        }
    }

    private void put(String id, State state, double nowSeconds, double untilSeconds) {
        if (id == null || id.isBlank()) {
            throw new IllegalArgumentException("occupancy needs a non-blank target id, got "
                    + (id == null ? "null" : "\"" + id + "\""));
        }
        if (!Double.isFinite(nowSeconds)) {
            throw new IllegalArgumentException("occupancy needs a finite time, got " + nowSeconds);
        }
        Mark old = marks.get(id);
        if (old != null && old.expired(nowSeconds)) {
            old = null;
        }
        // The same state keeps its original timestamp: a partner refreshing a claim every loop has
        // held it since the first one.
        double since = old != null && old.state() == state ? old.sinceSeconds() : nowSeconds;
        marks.put(id, new Mark(state, since, untilSeconds));
        if (old == null || old.state() != state) {
            revision++;
        }
    }

    private static double requireDuration(double forSeconds) {
        if (!(forSeconds > 0) || !Double.isFinite(forSeconds)) {
            throw new IllegalArgumentException("an expiry must be positive and finite seconds, got "
                    + forSeconds);
        }
        return forSeconds;
    }
}
