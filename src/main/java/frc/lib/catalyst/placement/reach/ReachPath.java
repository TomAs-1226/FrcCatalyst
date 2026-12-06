package frc.lib.catalyst.placement.reach;

import java.util.ArrayList;
import java.util.List;

/**
 * The planner's answer: a short list of setpoints to visit in order, or the reason there is none.
 *
 * <p>Each waypoint is a full set of joint values. The promise a found path makes is about the
 * <em>box</em> between consecutive waypoints, not the straight line: every configuration in which
 * each joint lies somewhere between its value at one waypoint and its value at the next is free.
 * That is what lets independently profiled mechanisms follow it. An elevator on Motion Magic and an
 * arm on its own profile do not move in proportion, so the real route between two setpoints bulges
 * one way or the other - and whichever way it bulges, it stays inside that box.
 *
 * @since 2.5.0
 */
public final class ReachPath {

    /** How planning ended. */
    public enum Status {
        /** There is a route; {@link #waypoints()} holds it. */
        FOUND,
        /** The start is in collision and no free configuration is close enough to escape to. */
        START_BLOCKED,
        /** The goal itself is in collision. No amount of routing fixes that. */
        GOAL_BLOCKED,
        /** Start and goal are both free but nothing connects them. */
        NO_ROUTE,
        /** The search hit its expansion limit before finishing. */
        BUDGET_EXCEEDED,
        /** A start or goal value was not a finite number. */
        INVALID
    }

    private final Status status;
    private final List<double[]> waypoints;
    private final double seconds;
    private final int expanded;
    private final boolean escapedStart;
    private final String reason;

    ReachPath(Status status, List<double[]> waypoints, double seconds, int expanded,
            boolean escapedStart, String reason) {
        this.status = status;
        this.waypoints = waypoints;
        this.seconds = seconds;
        this.expanded = expanded;
        this.escapedStart = escapedStart;
        this.reason = reason;
    }

    static ReachPath failed(Status status, int expanded, String reason) {
        return new ReachPath(status, List.of(), Double.NaN, expanded, false, reason);
    }

    public Status status() {
        return status;
    }

    /** True when there is a route to follow. */
    public boolean found() {
        return status == Status.FOUND;
    }

    /**
     * The setpoints to visit, in order. The start is not included; the last one is the goal. Empty
     * unless {@link #found()}. The arrays are copies.
     */
    public List<double[]> waypoints() {
        List<double[]> copy = new ArrayList<>(waypoints.size());
        for (double[] w : waypoints) {
            copy.add(w.clone());
        }
        return copy;
    }

    /** How many waypoints there are. */
    public int size() {
        return waypoints.size();
    }

    /** One waypoint, copied. */
    public double[] waypoint(int index) {
        return waypoints.get(index).clone();
    }

    double[] raw(int index) {
        return waypoints.get(index);
    }

    /**
     * Estimated duration at each joint's top speed, ignoring acceleration and assuming no stop at
     * intermediate waypoints. NaN when no route was found.
     */
    public double seconds() {
        return seconds;
    }

    /** Grid cells the search expanded, as a measure of how hard the question was. */
    public int expanded() {
        return expanded;
    }

    /**
     * True when the start was in collision and the first waypoint is the nearest free configuration.
     * That first move is the one segment that carries no box guarantee: it is the way out.
     */
    public boolean escapedStart() {
        return escapedStart;
    }

    /** A short human-readable explanation, suitable for telemetry. */
    public String reason() {
        return reason;
    }

    @Override
    public String toString() {
        return "ReachPath[" + status + ", " + waypoints.size() + " waypoints, " + reason + "]";
    }
}
