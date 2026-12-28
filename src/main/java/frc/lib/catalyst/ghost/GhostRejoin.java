package frc.lib.catalyst.ghost;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import java.util.Optional;
import java.util.function.UnaryOperator;

/**
 * <b>Added 2026-12-27.</b> The short route a {@link GhostRecovery#REPLAN} playback drives after a hit,
 * from where the robot is to a point further along its plan, and how that point is chosen.
 *
 * <p><b>The route.</b> x, y and heading are each a cubic in time (a Hermite curve). It starts at the
 * robot's pose, moving as the robot was last told to, and ends on the plan at the rejoin point, moving
 * as the plan does there. So the command does not jump when it begins, and the plan carries on without
 * a jolt when it ends. A straight line would be shorter, but the robot is moving when it is hit and
 * cannot turn its velocity at once; the cubic is the simplest route that starts as the robot moves and
 * ends as the plan does. Its length is the shortest, in steps of {@link GhostPlan#STEP}, at which it
 * keeps to the robot's {@link GhostLimits} (top speed, acceleration and angular speed) and is no quicker
 * than the recorded route (below).
 *
 * <p><b>The rejoin point.</b> Points every {@link #CANDIDATE_SECONDS} of plan are tried, from just after
 * the point the robot was knocked from up to the first of: {@link #LOOK_AHEAD_SECONDS} further on, the
 * fence the playback gives (before the next action), and the end. Each is scored by when it puts the
 * run back on schedule: the length of its route less the plan time it skips. Returning is scored the
 * same way, as the shorter of two such routes back to the point the robot was knocked from: arriving at
 * rest, as when the clock has stopped to wait there, or moving as the plan does, as when it never had
 * to. The best point is used only when it is back on schedule at least {@link #MIN_GAIN_SECONDS} sooner
 * than returning.
 *
 * <p><b>What keeps it honest.</b> Nothing on the field is sensed, so a route:
 * <ul>
 *   <li>never goes further from the recorded route than the robot already is, plus
 *       {@link #CORRIDOR_METERS}: the recorded route is the one stretch of field known to be clear;</li>
 *   <li>is never quicker than the recorded route from the point of it nearest the robot to the rejoin
 *       point. A rejoin ahead wins only for what the hit did, carrying the robot forward or leaving it
 *       moving the right way, and never by hurrying along the route.</li>
 * </ul>
 *
 * <p>Pure: the plan, the robot and the fence are passed in. A route's speed is checked at 25 points
 * along it, a few millimetres per second from exact; its acceleration and turn rate are checked exactly.
 *
 * @since 2.5.0
 */
final class GhostRejoin {

    /** Seconds of plan after the point the robot was knocked from, within which it may rejoin. */
    static final double LOOK_AHEAD_SECONDS = 2.0;
    /** Seconds of plan between the rejoin points tried. */
    static final double CANDIDATE_SECONDS = 0.1;
    /** How much sooner than returning, seconds, a rejoin must be back on schedule to be used. */
    static final double MIN_GAIN_SECONDS = 0.25;
    /** How much further from the recorded route than the robot already is a route may go, metres. */
    static final double CORRIDOR_METERS = 0.15;
    /** The longest route tried, seconds. */
    static final double MAX_SECONDS = 3.0;
    /** Seconds either side of where the robot should be on a route that are searched for where it is. */
    static final double SEARCH_SECONDS = 0.5;
    /** Intervals at which a route's speed, and its distance from the recorded route, are checked. */
    private static final int SAMPLES = 24;

    /**
     * The point of a route nearest the robot.
     *
     * @param t      seconds into the route
     * @param meters how far the robot is from it
     */
    record Nearest(double t, double meters) {}

    /** One coordinate of a route: a cubic in u, the share of the route's time gone, from 0 to 1. */
    private record Cubic(double c0, double c1, double c2, double c3) {

        /** From {@code p0} moving at {@code v0} to {@code p1} moving at {@code v1}, in {@code seconds}. */
        static Cubic hermite(double p0, double v0, double p1, double v1, double seconds) {
            double d = p1 - p0;
            return new Cubic(p0, v0 * seconds, 3 * d - (2 * v0 + v1) * seconds, -2 * d + (v0 + v1) * seconds);
        }

        double at(double u) {
            return c0 + u * (c1 + u * (c2 + u * c3));
        }

        /** d/du: divided by the route's seconds, a velocity. */
        double slope(double u) {
            return c1 + u * (2 * c2 + 3 * u * c3);
        }

        /** d²/du²: divided by the route's seconds squared, an acceleration. A straight line in u. */
        double bend(double u) {
            return 2 * c2 + 6 * u * c3;
        }

        /** The largest |slope| for u from 0 to 1: at an end, or where the slope turns. */
        double steepest() {
            double most = Math.max(Math.abs(slope(0)), Math.abs(slope(1)));
            double u = c3 == 0 ? -1 : -c2 / (3 * c3);
            return u > 0 && u < 1 ? Math.max(most, Math.abs(slope(u))) : most;
        }
    }

    /** The recorded route either side of the point the robot was knocked from, as driven to. */
    private record Stretch(double start, double[] xs, double[] ys) {

        static Stretch of(GhostPlan plan, UnaryOperator<Pose2d> target, double from, double to) {
            double start = Math.max(0, from);
            double end = Math.min(plan.duration(), to);
            int n = Math.max(1, (int) Math.ceil((end - start) / GhostPlan.STEP)) + 1;
            double[] xs = new double[n];
            double[] ys = new double[n];
            for (int i = 0; i < n; i++) {
                Pose2d p = target.apply(plan.at(Math.min(end, start + i * GhostPlan.STEP)).pose());
                xs[i] = p.getX();
                ys[i] = p.getY();
            }
            return new Stretch(start, xs, ys);
        }

        /** The index of the point nearest (x, y). Squared distances: this runs for every point of every route tried. */
        private int nearest(double x, double y) {
            int best = 0;
            double bestSquared = Double.POSITIVE_INFINITY;
            for (int i = 0; i < xs.length; i++) {
                double dx = xs[i] - x;
                double dy = ys[i] - y;
                double squared = dx * dx + dy * dy;
                if (squared < bestSquared) {
                    best = i;
                    bestSquared = squared;
                }
            }
            return best;
        }

        /** How far a point is from the route, metres. */
        double distance(double x, double y) {
            int i = nearest(x, y);
            return Math.hypot(xs[i] - x, ys[i] - y);
        }

        /** When the plan is nearest a point, seconds. */
        double time(double x, double y) {
            return start + nearest(x, y) * GhostPlan.STEP;
        }
    }

    private final double rejoinAt;
    private final double duration;
    private final double gain;
    private final Cubic x;
    private final Cubic y;
    private final Cubic heading;

    private GhostRejoin(double rejoinAt, double duration, double gain, Cubic x, Cubic y, Cubic heading) {
        this.rejoinAt = rejoinAt;
        this.duration = duration;
        this.gain = gain;
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    /**
     * The route to take after a hit, or empty when returning is as good or nothing better is allowed.
     *
     * @param clock  where in the plan the robot was knocked from, seconds
     * @param fence  the furthest point of the plan, seconds, the route may rejoin at
     * @param robot  the robot's pose, with the velocity it was last told to drive at, field frame
     * @param target the pose to drive to for a pose of the plan: the plan's own, or a live correction of it
     */
    static Optional<GhostRejoin> plan(GhostPlan plan, GhostLimits limits, double clock, double fence,
                                      GhostPlan.State robot, UnaryOperator<Pose2d> target) {
        double last = Math.min(Math.min(fence, clock + LOOK_AHEAD_SECONDS), plan.duration());
        // Written so that a NaN anywhere refuses.
        if (!finite(robot) || !(last > clock + 1e-6)) {
            return Optional.empty();
        }
        double rx = robot.pose().getX();
        double ry = robot.pose().getY();
        Stretch near = Stretch.of(plan, target, clock - LOOK_AHEAD_SECONDS, clock + LOOK_AHEAD_SECONDS);
        double allowed = near.distance(rx, ry) + CORRIDOR_METERS;
        // Where the robot is along the route: a route to a point of it takes at least as long as the plan.
        double reached = near.time(rx, ry);

        GhostPlan.State knockedFrom = on(plan, target, clock);
        double backCost = Math.min(
                seconds(fastest(robot, new GhostPlan.State(knockedFrom.pose(), 0, 0, 0), 0, limits, clock)),
                seconds(fastest(robot, knockedFrom, 0, limits, clock)));

        GhostRejoin best = null;
        double bestCost = Double.POSITIVE_INFINITY;
        int count = (int) Math.ceil((last - clock) / CANDIDATE_SECONDS - 1e-9);
        for (int k = 1; k <= count; k++) {
            double at = Math.min(last, clock + k * CANDIDATE_SECONDS);
            GhostRejoin candidate = fastest(robot, on(plan, target, at), at - reached, limits, at);
            double cost = candidate == null ? Double.POSITIVE_INFINITY : candidate.duration - (at - clock);
            // The corridor is the dear check, so it is made only for a route that would be the best.
            if (cost < bestCost && candidate.within(near, allowed)) {
                best = candidate;
                bestCost = cost;
            }
        }
        double gain = backCost - bestCost;
        if (best == null || !(gain >= MIN_GAIN_SECONDS)) {
            return Optional.empty();
        }
        return Optional.of(new GhostRejoin(best.rejoinAt, best.duration, gain, best.x, best.y, best.heading));
    }

    /** The plan's state at a time, at the pose driven to there. */
    private static GhostPlan.State on(GhostPlan plan, UnaryOperator<Pose2d> target, double t) {
        GhostPlan.State s = plan.at(t);
        return new GhostPlan.State(target.apply(s.pose()), s.vx(), s.vy(), s.omega());
    }

    private static double seconds(GhostRejoin route) {
        return route == null ? Double.POSITIVE_INFINITY : route.duration;
    }

    /**
     * The shortest route between two states, {@code atLeast} seconds or longer, that keeps to the limits;
     * null if none is {@link #MAX_SECONDS} or shorter. The top speeds are raised to those of the two ends
     * where they are higher: the plan may ask for a hair more than the limit where it was driven flat out.
     */
    private static GhostRejoin fastest(GhostPlan.State from, GhostPlan.State to, double atLeast, GhostLimits limits,
                                       double rejoinAt) {
        double x0 = from.pose().getX();
        double y0 = from.pose().getY();
        double h0 = from.pose().getRotation().getRadians();
        double x1 = to.pose().getX();
        double y1 = to.pose().getY();
        // The short way round.
        double h1 = h0 + to.pose().getRotation().minus(from.pose().getRotation()).getRadians();
        double maxSpeed = Math.max(limits.maxSpeed(),
                Math.max(Math.hypot(from.vx(), from.vy()), Math.hypot(to.vx(), to.vy())));
        double maxTurn = Math.max(limits.maxAngularSpeed(), Math.max(Math.abs(from.omega()), Math.abs(to.omega())));
        double shortest = Math.max(Math.max(GhostPlan.STEP, atLeast),
                Math.max(Math.hypot(x1 - x0, y1 - y0) / maxSpeed, Math.abs(h1 - h0) / maxTurn));
        for (double t = shortest; t <= MAX_SECONDS + 1e-9; t += GhostPlan.STEP) {
            Cubic cx = Cubic.hermite(x0, from.vx(), x1, to.vx(), t);
            Cubic cy = Cubic.hermite(y0, from.vy(), y1, to.vy(), t);
            Cubic ch = Cubic.hermite(h0, from.omega(), h1, to.omega(), t);
            if (keeps(cx, cy, ch, t, maxSpeed, limits.maxAcceleration(), maxTurn)) {
                return new GhostRejoin(rejoinAt, t, 0, cx, cy, ch);
            }
        }
        return null;
    }

    private static boolean keeps(Cubic x, Cubic y, Cubic h, double seconds, double maxSpeed, double maxAcceleration,
                                 double maxTurn) {
        double slack = 1 + 1e-9;
        // The acceleration is a straight line in u, so it is largest at one end or the other.
        double accelerationLimit = maxAcceleration * seconds * seconds * slack;
        if (!under(x.bend(0), y.bend(0), accelerationLimit) || !under(x.bend(1), y.bend(1), accelerationLimit)) {
            return false;
        }
        if (h.steepest() > maxTurn * seconds * slack) {
            return false;
        }
        double speedLimit = maxSpeed * seconds * slack;
        for (int k = 0; k <= SAMPLES; k++) {
            double u = (double) k / SAMPLES;
            if (!under(x.slope(u), y.slope(u), speedLimit)) {
                return false;
            }
        }
        return true;
    }

    /** Whether the vector (a, b) is no longer than {@code limit}. */
    private static boolean under(double a, double b, double limit) {
        return a * a + b * b <= limit * limit;
    }

    /** Whether no point of this route is further than {@code allowed} from the recorded route. */
    private boolean within(Stretch route, double allowed) {
        for (int k = 1; k < SAMPLES; k++) {
            double u = (double) k / SAMPLES;
            if (route.distance(x.at(u), y.at(u)) > allowed) {
                return false;
            }
        }
        return true;
    }

    private static boolean finite(GhostPlan.State s) {
        return Double.isFinite(s.pose().getX()) && Double.isFinite(s.pose().getY())
                && Double.isFinite(s.pose().getRotation().getRadians())
                && Double.isFinite(s.vx()) && Double.isFinite(s.vy()) && Double.isFinite(s.omega());
    }

    // ---------------------------------------------------------------- driving it

    /** Where on the plan the route ends, seconds. */
    double rejoinAt() {
        return rejoinAt;
    }

    /** How long the route takes, seconds. */
    double duration() {
        return duration;
    }

    /** How much sooner than returning it is back on schedule, seconds. */
    double gain() {
        return gain;
    }

    /**
     * Where the route is and how fast it moves {@code t} seconds in, field frame. Held at the ends, where
     * it moves as the robot did at the start and as the plan does at the end.
     */
    GhostPlan.State at(double t) {
        double u = Math.clamp(t / duration, 0.0, 1.0);
        return new GhostPlan.State(new Pose2d(x.at(u), y.at(u), new Rotation2d(heading.at(u))),
                x.slope(u) / duration, y.slope(u) / duration, heading.slope(u) / duration);
    }

    /** The point of the route nearest {@code pose}, searched within {@link #SEARCH_SECONDS} of {@code around}. */
    Nearest nearest(Pose2d pose, double around) {
        int reach = (int) Math.round(SEARCH_SECONDS / GhostPlan.STEP);
        Nearest best = null;
        for (int k = -reach; k <= reach; k++) {
            double t = Math.clamp(around + k * GhostPlan.STEP, 0.0, duration);
            double u = t / duration;
            double meters = Math.hypot(x.at(u) - pose.getX(), y.at(u) - pose.getY());
            if (best == null || meters < best.meters()) {
                best = new Nearest(t, meters);
            }
        }
        return best;
    }

    /** The route, for drawing on a field view: {@code points} poses, at least two. */
    Pose2d[] route(int points) {
        int count = Math.max(2, points);
        Pose2d[] out = new Pose2d[count];
        for (int i = 0; i < count; i++) {
            out[i] = at(duration * i / (count - 1)).pose();
        }
        return out;
    }
}
