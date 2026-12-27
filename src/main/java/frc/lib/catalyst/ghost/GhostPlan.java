package frc.lib.catalyst.ghost;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/**
 * A recorded drive made ready to run: waiting trimmed from both ends, stick jitter smoothed out, and
 * slowed down where it asked for more than the robot's {@link GhostLimits}.
 *
 * <p>The route is the driver's. Only its timing changes, only ever slower, and the actions move with
 * it, so an intake that was started at a place still starts at that place.
 *
 * @since 2.5.0
 */
public final class GhostPlan {

    /** Seconds between states. */
    static final double STEP = 0.02;
    /** Width of the smoothing, seconds. Removes jitter; a deliberate turn is many times longer. */
    private static final double SMOOTHING = 0.06;
    /** A step this far, in one loop, is a pose reset and not a drive. */
    private static final double JUMP_METERS = 0.5;

    /** Where the robot should be and how fast it should be moving there, in the field frame. */
    public record State(Pose2d pose, double vx, double vy, double omega) {}

    private final double[] x;
    private final double[] y;
    private final double[] heading;
    private final List<GhostRun.Action> actions;
    private final double addedSeconds;
    private final double smoothingMeters;

    private GhostPlan(double[] x, double[] y, double[] heading, List<GhostRun.Action> actions,
                      double addedSeconds, double smoothingMeters) {
        this.x = x;
        this.y = y;
        this.heading = heading;
        this.actions = actions;
        this.addedSeconds = addedSeconds;
        this.smoothingMeters = smoothingMeters;
    }

    /**
     * Prepare a recording.
     *
     * @throws IllegalArgumentException saying what is wrong, when the run cannot be an autonomous:
     *     nothing was driven, or the pose was reset part-way
     */
    public static GhostPlan of(GhostRun run, GhostLimits limits) {
        List<GhostRun.Sample> s = run.samples();
        List<GhostRun.Sample> clean = new ArrayList<>(s.size());
        for (GhostRun.Sample sample : s) {
            if (clean.isEmpty() || sample.t() > clean.get(clean.size() - 1).t() + 1e-6) {
                clean.add(sample);
            }
        }
        if (clean.size() < 2) {
            throw new IllegalArgumentException("the recording has no driving in it");
        }
        int n = clean.size();
        double[] t = new double[n];
        double[] px = new double[n];
        double[] py = new double[n];
        double[] ph = new double[n];
        for (int i = 0; i < n; i++) {
            Pose2d p = clean.get(i).pose();
            t[i] = clean.get(i).t();
            px[i] = p.getX();
            py[i] = p.getY();
            double h = p.getRotation().getRadians();
            // Unwrapped, so that 179 to -179 degrees is two degrees of turning and not 358.
            ph[i] = i == 0 ? h : ph[i - 1] + Math.IEEEremainder(h - ph[i - 1], 2 * Math.PI);
            if (i > 0) {
                double step = Math.hypot(px[i] - px[i - 1], py[i] - py[i - 1]);
                if (step > JUMP_METERS + limits.maxSpeed() * (t[i] - t[i - 1])) {
                    throw new IllegalArgumentException(String.format(
                            "the pose jumped %.2f m at %.2f s: it was reset during the recording. Record it again",
                            step, t[i]));
                }
            }
        }

        double from = t[n - 1];
        for (int i = 0; i < n; i++) {
            if (moved(px, py, ph, i, 0)) {
                from = t[i];
                break;
            }
        }
        double to = t[0];
        for (int i = n - 1; i >= 0; i--) {
            if (moved(px, py, ph, i, n - 1)) {
                to = t[i];
                break;
            }
        }
        for (GhostRun.Action a : run.actions()) {
            from = Math.min(from, a.start());
            to = Math.max(to, a.end());
        }
        if (to <= from) {
            throw new IllegalArgumentException("the recording has no driving and no actions in it");
        }
        // A little either side, so the robot starts and ends at rest.
        from = Math.max(t[0], from - 0.2);
        to = Math.min(t[n - 1], to + 0.2);

        int m = Math.max(2, (int) Math.ceil((to - from) / STEP) + 1);
        double[] at = new double[m];
        for (int i = 0; i < m; i++) {
            at[i] = Math.min(to, from + i * STEP);
        }
        double[] rx = resample(t, px, at);
        double[] ry = resample(t, py, at);
        double[] sx = smooth(rx);
        double[] sy = smooth(ry);
        double[] sh = smooth(resample(t, ph, at));
        double off = 0;
        for (int i = 0; i < m; i++) {
            off = Math.max(off, Math.hypot(sx[i] - rx[i], sy[i] - ry[i]));
        }

        double[] when = retime(sx, sy, sh, limits);
        double length = when[m - 1];
        int k = Math.max(2, (int) Math.ceil(length / STEP) + 1);
        double[] grid = new double[k];
        for (int i = 0; i < k; i++) {
            grid[i] = Math.min(length, i * STEP);
        }

        double[] old = new double[m];
        for (int i = 0; i < m; i++) {
            old[i] = i * STEP;
        }
        List<GhostRun.Action> actions = new ArrayList<>();
        for (GhostRun.Action a : run.actions()) {
            actions.add(new GhostRun.Action(a.name(), interpolate(old, when, a.start() - from),
                    interpolate(old, when, a.end() - from), a.finished()));
        }
        actions.sort(Comparator.comparingDouble(GhostRun.Action::start));
        return new GhostPlan(resample(when, sx, grid), resample(when, sy, grid), resample(when, sh, grid),
                List.copyOf(actions), length - old[m - 1], off);
    }

    private static boolean moved(double[] x, double[] y, double[] h, int i, int from) {
        // Fine, because the last centimetre of a drive is the driver lining up the shot.
        return Math.hypot(x[i] - x[from], y[i] - y[from]) > 0.005
                || Math.abs(h[i] - h[from]) > Math.toRadians(0.3);
    }

    /** New times for points {@link #STEP} apart, so that no step asks for more than the limits. */
    private static double[] retime(double[] x, double[] y, double[] h, GhostLimits limits) {
        int n = x.length;
        double[] driven = new double[n];
        double[] speed = new double[n];
        double[] curvature = new double[n];
        for (int i = 0; i < n; i++) {
            double vx = slope(x, i);
            double vy = slope(y, i);
            driven[i] = Math.hypot(vx, vy);
            if (i > 0 && i < n - 1 && driven[i] > 0.3) {
                double ax = (x[i + 1] - 2 * x[i] + x[i - 1]) / (STEP * STEP);
                double ay = (y[i + 1] - 2 * y[i] + y[i - 1]) / (STEP * STEP);
                curvature[i] = Math.abs(vx * ay - vy * ax) / Math.pow(driven[i], 3);
            }
            speed[i] = Math.min(driven[i], limits.maxSpeed());
            if (curvature[i] > 0) {
                speed[i] = Math.min(speed[i], Math.sqrt(limits.maxAcceleration() / curvature[i]));
            }
        }
        for (int i = 1; i < n; i++) {
            speed[i] = Math.min(speed[i], reachable(speed[i - 1], curvature[i - 1], distance(x, y, i - 1), limits));
        }
        for (int i = n - 2; i >= 0; i--) {
            speed[i] = Math.min(speed[i], reachable(speed[i + 1], curvature[i + 1], distance(x, y, i), limits));
        }
        double[] when = new double[n];
        for (int i = 0; i < n - 1; i++) {
            double dt = STEP;
            double both = speed[i] + speed[i + 1];
            boolean slowed = speed[i] < driven[i] - 1e-9 || speed[i + 1] < driven[i + 1] - 1e-9;
            if (slowed && both > 1e-3) {
                dt = Math.max(dt, 2 * distance(x, y, i) / both);
            }
            dt = Math.max(dt, Math.abs(h[i + 1] - h[i]) / limits.maxAngularSpeed());
            when[i + 1] = when[i] + dt;
        }
        return when;
    }

    /** The speed reachable over {@code ds}, with whatever grip cornering leaves over. */
    private static double reachable(double speed, double curvature, double ds, GhostLimits limits) {
        double a = limits.maxAcceleration();
        double cornering = Math.min(a, curvature * speed * speed);
        double along = Math.max(0.2 * a, Math.sqrt(a * a - cornering * cornering));
        return Math.sqrt(speed * speed + 2 * along * ds);
    }

    private static double distance(double[] x, double[] y, int i) {
        return Math.hypot(x[i + 1] - x[i], y[i + 1] - y[i]);
    }

    private static double slope(double[] v, int i) {
        int a = Math.max(0, i - 1);
        int b = Math.min(v.length - 1, i + 1);
        return (v[b] - v[a]) / ((b - a) * STEP);
    }

    /** A Gaussian centred on each point, so the result does not lag the drive. The ends stay put. */
    private static double[] smooth(double[] v) {
        int n = v.length;
        int reach = (int) Math.round(3 * SMOOTHING / STEP);
        double[] out = new double[n];
        for (int i = 0; i < n; i++) {
            // Narrower toward the ends: a full window there would pull the start pose inwards.
            int r = Math.min(reach, Math.min(i, n - 1 - i));
            double sum = 0;
            double weight = 0;
            for (int j = -r; j <= r; j++) {
                double w = Math.exp(-0.5 * Math.pow(j * STEP / SMOOTHING, 2));
                sum += w * v[i + j];
                weight += w;
            }
            out[i] = sum / weight;
        }
        return out;
    }

    private static double[] resample(double[] t, double[] v, double[] at) {
        double[] out = new double[at.length];
        for (int i = 0; i < at.length; i++) {
            out[i] = interpolate(t, v, at[i]);
        }
        return out;
    }

    private static double interpolate(double[] t, double[] v, double at) {
        int n = t.length;
        if (at <= t[0]) {
            return v[0];
        }
        if (at >= t[n - 1]) {
            return v[n - 1];
        }
        int found = java.util.Arrays.binarySearch(t, at);
        if (found >= 0) {
            return v[found];
        }
        int hi = -found - 1;
        double f = (at - t[hi - 1]) / (t[hi] - t[hi - 1]);
        return v[hi - 1] + f * (v[hi] - v[hi - 1]);
    }

    /** How long the plan takes when nothing holds it up, seconds. */
    public double duration() {
        return (x.length - 1) * STEP;
    }

    /** Seconds added to stay inside the limits. Large means the simulation is quicker than the robot. */
    public double addedSeconds() {
        return addedSeconds;
    }

    /** The furthest smoothing moved any point of the route, metres. */
    public double smoothingMeters() {
        return smoothingMeters;
    }

    /** The actions, at their times in this plan. */
    public List<GhostRun.Action> actions() {
        return actions;
    }

    /** Where the robot has to be placed. */
    public Pose2d start() {
        return new Pose2d(x[0], y[0], new Rotation2d(heading[0]));
    }

    /** The state at a time, held at the ends. At both ends the robot is at rest. */
    public State at(double t) {
        double last = duration();
        double at = Math.clamp(t, 0.0, last) / STEP;
        int i = Math.min((int) at, x.length - 2);
        double f = at - i;
        Pose2d pose = new Pose2d(mix(x, i, f), mix(y, i, f), new Rotation2d(mix(heading, i, f)));
        if (t <= 0 || t >= last) {
            return new State(pose, 0, 0, 0);
        }
        return new State(pose, velocity(x, i, f), velocity(y, i, f), velocity(heading, i, f));
    }

    private static double mix(double[] v, int i, double f) {
        return v[i] + f * (v[i + 1] - v[i]);
    }

    private static double velocity(double[] v, int i, double f) {
        return slope(v, i) + f * (slope(v, i + 1) - slope(v, i));
    }

    /** The route, for drawing on a field view. At most {@code points} poses. */
    public Pose2d[] route(int points) {
        int count = Math.max(2, Math.min(points, x.length));
        Pose2d[] out = new Pose2d[count];
        for (int i = 0; i < count; i++) {
            out[i] = at(duration() * i / (count - 1)).pose();
        }
        return out;
    }
}
