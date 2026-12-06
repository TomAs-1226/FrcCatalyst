package frc.lib.catalyst.placement.reach;

/**
 * Walks a {@link ReachPath}: each loop, given where the joints actually are, it says which setpoint
 * every mechanism should be chasing.
 *
 * <p>The obvious follower sends waypoint one, waits for every joint to arrive, sends waypoint two.
 * That is safe and slow - the superstructure stops at every corner. This one asks a better question
 * each loop: from where the joints are <em>right now</em>, what is the furthest waypoint whose box
 * is entirely free? That one becomes the setpoint. The moment the elevator has cleared the intake
 * the arm is released toward the goal, without waiting for the elevator to finish, and without
 * either joint ever being somewhere the planner did not vouch for.
 *
 * <p>If the joints are found somewhere no waypoint can be reached from safely - something pushed
 * the mechanism, or it overshot into the margin - the follower says {@code OFF_PATH} and asks for
 * the mechanisms to hold where they are. Plan again from there; {@link ReachRunner} does that
 * for you.
 *
 * <p>All state is here and the measurement is an argument, so a whole move can be exercised in a
 * unit test with simulated joints. Nothing here touches hardware.
 *
 * @since 2.5.0
 */
public final class ReachFollower {

    /** What the follower is doing. */
    public enum Status {
        /** No path has been started. */
        IDLE,
        /** Chasing a waypoint. */
        MOVING,
        /** Every joint is within tolerance of the goal. */
        ARRIVED,
        /** No waypoint can be reached safely from here; hold and plan again. */
        OFF_PATH
    }

    /**
     * @param setpoint      what each joint should be commanded to this loop; a copy
     * @param waypoint      index of the waypoint being chased, or -1 when idle
     * @param waypointCount how many waypoints the path has
     * @param status        what the follower is doing
     * @param reason        a short human-readable explanation, for telemetry
     */
    public record Step(double[] setpoint, int waypoint, int waypointCount, Status status,
            String reason) {}

    private final ReachPlanner planner;
    private final double[] tolerance;
    private ReachPath path;
    private int index;

    /**
     * @param planner   the planner the paths come from; its grid decides what "safe from here" means
     * @param tolerance per joint, how close counts as arrived, in the joint's own unit
     */
    public ReachFollower(ReachPlanner planner, double... tolerance) {
        if (planner == null) {
            throw new IllegalArgumentException("a follower needs a planner");
        }
        if (tolerance == null || tolerance.length != planner.space().size()) {
            throw new IllegalArgumentException("expected " + planner.space().size()
                    + " tolerances, got " + (tolerance == null ? "null" : tolerance.length));
        }
        for (double t : tolerance) {
            if (!Double.isFinite(t) || !(t > 0)) {
                throw new IllegalArgumentException("tolerances must be positive, got " + t);
            }
        }
        this.planner = planner;
        this.tolerance = tolerance.clone();
    }

    /**
     * Begin following a path. A path that was not found leaves the follower idle.
     *
     * @return true when there is a path to follow
     */
    public boolean start(ReachPath path) {
        if (path == null || !path.found() || path.size() == 0) {
            this.path = null;
            this.index = 0;
            return false;
        }
        this.path = path;
        this.index = 0;
        return true;
    }

    /** Stop following. The next update reports {@code IDLE}. */
    public void cancel() {
        path = null;
        index = 0;
    }

    /** True while a path is being followed, including after it has arrived. */
    public boolean active() {
        return path != null;
    }

    /**
     * Decide this loop.
     *
     * @param measured where each joint actually is, in the joint's own unit
     */
    public Step update(double[] measured) {
        planner.space().requireSize(measured);
        if (path == null) {
            return new Step(measured.clone(), -1, 0, Status.IDLE, "no path");
        }
        int count = path.size();
        if (!ReachSpace.finite(measured)) {
            return new Step(path.waypoint(index), index, count, Status.OFF_PATH,
                    "a joint position is not a finite number");
        }

        double[] goal = path.raw(count - 1);
        boolean there = true;
        for (int i = 0; i < measured.length; i++) {
            if (Math.abs(measured[i] - goal[i]) > tolerance[i]) {
                there = false;
                break;
            }
        }
        if (there) {
            index = count - 1;
            return new Step(goal.clone(), index, count, Status.ARRIVED, "at goal");
        }

        // The furthest waypoint whose whole box from here is free. Never go backwards: an earlier
        // waypoint was only ever a way of getting to a later one.
        int best = -1;
        for (int j = count - 1; j >= index; j--) {
            if (planner.boxFree(measured, path.raw(j))) {
                best = j;
                break;
            }
        }
        if (best < 0) {
            // The one segment with no box guarantee is the way out of a start that was in collision.
            if (index == 0 && path.escapedStart()) {
                return new Step(path.waypoint(0), 0, count, Status.MOVING,
                        "leaving a start that was in collision");
            }
            return new Step(planner.space().clamp(measured), index, count, Status.OFF_PATH,
                    "no waypoint is safely reachable from here; hold and plan again");
        }
        index = best;
        return new Step(path.waypoint(best), best, count, Status.MOVING,
                best == count - 1 ? "clear to goal" : "waypoint " + (best + 1) + " of " + count);
    }
}
