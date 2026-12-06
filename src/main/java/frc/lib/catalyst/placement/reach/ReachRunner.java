package frc.lib.catalyst.placement.reach;

import java.util.Arrays;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * Connects a {@link ReachPlanner} to real mechanisms: reads where each joint is, plans, follows,
 * and writes each joint's setpoint, replanning by itself when the mechanism is knocked off the
 * path.
 *
 * <p>It knows mechanisms only as a number to read and a number to write, so it works with anything
 * that takes a position setpoint - a {@code LinearMechanism}, a {@code RotationalMechanism}, or a
 * subsystem of your own - and it can be driven in a unit test with plain lambdas.
 *
 * <pre>{@code
 * ReachRunner reach = new ReachRunner(planner, new double[] {0.02, 2.0})
 *     .joint("elevator", elevator::getPosition)
 *     .joint("arm",      arm::getAngle);
 *
 * // Each mechanism chases whatever the runner currently wants of it.
 * arm.track(reach.setpoint("arm"));
 *
 * reach.request(0.95, -35);          // from a command's initialize
 * reach.periodic();                  // every loop while that command runs
 * reach.arrived();                   // the command's end condition
 * }</pre>
 *
 * <p>There are two ways to get setpoints out. {@link #setpoint(String)} is a supplier a tracking
 * command can read, which suits mechanisms that are driven by commands. Or pass a setter to
 * {@link #joint(String, DoubleSupplier, DoubleConsumer)}; setters are called every loop while a
 * move is active and not at all when idle, so an idle runner leaves the mechanisms to whatever else
 * is commanding them.
 *
 * @since 2.5.0
 */
public final class ReachRunner {

    private final ReachPlanner planner;
    private final ReachFollower follower;
    private final int n;
    private final DoubleSupplier[] measure;
    private final DoubleConsumer[] command;
    private int bound;

    private double[] goal;
    private ReachPath path;
    private ReachFollower.Step last;
    private int replans;
    private int maxReplans = 3;
    private String refusal = "";
    private final double[] wanted;

    /**
     * @param planner   the planner to route with
     * @param tolerance per joint, how close counts as arrived, in the joint's own unit
     */
    public ReachRunner(ReachPlanner planner, double[] tolerance) {
        this.planner = planner;
        this.follower = new ReachFollower(planner, tolerance);
        this.n = planner.space().size();
        this.measure = new DoubleSupplier[n];
        this.command = new DoubleConsumer[n];
        this.wanted = new double[n];
        Arrays.fill(wanted, Double.NaN);
    }

    /** Bind one joint that takes its setpoint from {@link #setpoint(String)}. */
    public ReachRunner joint(String name, DoubleSupplier position) {
        return joint(name, position, v -> { });
    }

    /**
     * Bind one joint. Every joint in the planner's space must be bound before the first request.
     *
     * @param name     the joint's name in the {@link ReachSpace}
     * @param position reads where the joint is, in the joint's own unit
     * @param setpoint commands where the joint should go, in the same unit
     */
    public ReachRunner joint(String name, DoubleSupplier position, DoubleConsumer setpoint) {
        int i = planner.space().indexOf(name);
        if (i < 0) {
            throw new IllegalArgumentException("the reach space has no joint named '" + name + "'");
        }
        if (position == null || setpoint == null) {
            throw new IllegalArgumentException("joint '" + name + "' needs a position and a setpoint");
        }
        if (measure[i] == null) {
            bound++;
        }
        measure[i] = position;
        command[i] = setpoint;
        return this;
    }

    /**
     * How many times one request may plan again after being knocked off its path before it gives up
     * and holds. The default is 3; a mechanism that needs more than that is being fought.
     */
    public ReachRunner maxReplans(int count) {
        if (count < 0) {
            throw new IllegalArgumentException("max replans must be zero or more, got " + count);
        }
        this.maxReplans = count;
        return this;
    }

    /**
     * Plan from where the joints are now to {@code goal} and start moving there.
     *
     * @return the plan; when it was not found nothing moves and {@link #blocker()} says why
     */
    public ReachPath request(double... goal) {
        requireBound();
        planner.space().requireSize(goal);
        this.goal = goal.clone();
        this.replans = 0;
        // Until the first periodic() of this move, hold still rather than chase the last move's goal.
        Arrays.fill(wanted, Double.NaN);
        return replan();
    }

    /** Give up the current move. The mechanisms are left at their last setpoints. */
    public void cancel() {
        follower.cancel();
        goal = null;
        path = null;
        last = null;
        refusal = "";
        Arrays.fill(wanted, Double.NaN);
    }

    /** Run once per loop while a move is active. Does nothing when idle. */
    public void periodic() {
        if (goal == null || !follower.active()) {
            return;
        }
        double[] now = read();
        ReachFollower.Step step = follower.update(now);
        if (step.status() == ReachFollower.Status.OFF_PATH) {
            if (replans < maxReplans) {
                replans++;
                replan();
                if (follower.active()) {
                    step = follower.update(now);
                }
            } else {
                refusal = "knocked off the path " + (replans + 1) + " times; holding";
            }
        }
        last = step;
        for (int i = 0; i < n; i++) {
            wanted[i] = step.setpoint()[i];
            command[i].accept(wanted[i]);
        }
    }

    /**
     * What the runner currently wants of one joint, as a supplier a tracking command can follow.
     * Before the first move, and after {@link #cancel()}, it reports the joint's own position, so
     * a mechanism tracking it holds still rather than jumping to a stale number.
     */
    public DoubleSupplier setpoint(String name) {
        final int i = planner.space().indexOf(name);
        if (i < 0) {
            throw new IllegalArgumentException("the reach space has no joint named '" + name + "'");
        }
        return () -> Double.isNaN(wanted[i]) && measure[i] != null
                ? measure[i].getAsDouble() : wanted[i];
    }

    /** True once every joint is within tolerance of the requested goal. */
    public boolean arrived() {
        return last != null && last.status() == ReachFollower.Status.ARRIVED;
    }

    /** True while a request is being worked on and has not arrived. */
    public boolean moving() {
        return goal != null && follower.active() && !arrived();
    }

    /**
     * True when there is nothing more this request will do: it arrived, it was refused, or it was
     * knocked off its path too many times and is holding. The end condition for a command.
     */
    public boolean finished() {
        return goal == null || arrived() || !refusal.isEmpty();
    }

    /** Why the last request was refused or is being held, or empty when nothing is wrong. */
    public String blocker() {
        return refusal;
    }

    /** The most recent follower decision, or null before the first {@link #periodic()} of a move. */
    public ReachFollower.Step lastStep() {
        return last;
    }

    /** The plan currently being followed, or null. */
    public ReachPath path() {
        return path;
    }

    /** How many times the current request has planned again. */
    public int replans() {
        return replans;
    }

    /** Where every joint is right now. */
    public double[] read() {
        requireBound();
        double[] out = new double[n];
        for (int i = 0; i < n; i++) {
            out[i] = measure[i].getAsDouble();
        }
        return out;
    }

    private ReachPath replan() {
        double[] now = read();
        path = planner.plan(now, goal);
        last = null;
        if (follower.start(path)) {
            refusal = "";
        } else {
            refusal = path.reason() + " (from " + Arrays.toString(now) + ")";
        }
        return path;
    }

    private void requireBound() {
        if (bound != n) {
            StringBuilder missing = new StringBuilder();
            for (int i = 0; i < n; i++) {
                if (measure[i] == null) {
                    missing.append(missing.length() == 0 ? "" : ", ")
                            .append(planner.space().joint(i).name());
                }
            }
            throw new IllegalStateException("reach runner has unbound joints: " + missing);
        }
    }
}
