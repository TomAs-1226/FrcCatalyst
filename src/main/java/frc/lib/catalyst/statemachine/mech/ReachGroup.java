package frc.lib.catalyst.statemachine.mech;

import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.mechanisms.LinearMechanism;
import frc.lib.catalyst.mechanisms.MechanismView;
import frc.lib.catalyst.mechanisms.RotationalMechanism;
import frc.lib.catalyst.placement.reach.ReachFollower;
import frc.lib.catalyst.placement.reach.ReachPath;
import frc.lib.catalyst.placement.reach.ReachPlanner;
import frc.lib.catalyst.placement.reach.ReachRunner;
import frc.lib.catalyst.placement.reach.ReachSpace;
import frc.lib.catalyst.statemachine.goals.LinearGoal;
import frc.lib.catalyst.statemachine.goals.RotationalGoal;
import frc.lib.catalyst.statemachine.robot.Actuator;
import java.util.Arrays;
import java.util.Objects;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.ToDoubleFunction;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/**
 * Joints of a superstructure that move between states along a planned, collision-free path instead
 * of each heading straight for its own goal.
 *
 * <p>A state still says where the elevator and the arm should end up, exactly as before. What
 * changes is the way there: the group reads where every joint is, asks the {@link ReachPlanner} for
 * a route to the state's goals, and feeds each mechanism the waypoint it should be chasing this
 * loop. The hand-written {@code edge(STOW, AIM, e -> e.stage(elevator).stage(arm))} that existed
 * only to keep the arm out of the chassis is no longer needed, and a move the planner cannot make
 * safely is not made at all.
 *
 * <pre>{@code
 * ReachGroup reach = new ReachGroup(planner, 0.02, 2.0);   // one path tolerance per joint
 *
 * var b = Superstructure.builder(SuperState.class, "Superstructure");
 * var elevator = b.bind("elevator", reach.linear("elevator", elevatorMech));
 * var arm      = b.bind("arm",      reach.rotational("arm", armMech));
 * // states, edges and everything else are written the same way as without the group
 * }</pre>
 *
 * <p>The name given to {@link #linear} and {@link #rotational} is the joint's name in the planner's
 * {@link ReachSpace}, and becomes the binding's key. {@code Superstructure} steps the group once a
 * loop by itself; a machine built directly on {@code StateMachineCore} calls {@link #update()}.
 *
 * <h2>What it does when it cannot plan</h2>
 *
 * <p>It holds every joint it controls where that joint was, and says why in the binding's note,
 * which the state machine shows as the blocker. It never falls back to driving the joints straight
 * to their goals: the straight line is the move the planner was added to prevent. The state
 * machine's own deadline then reports the transition as stuck. A refused plan is tried again every
 * half second, and at once when a goal changes.
 *
 * <p>A joint the state machine is not driving - a driver has taken it over, or the state released
 * it - is treated as fixed where it is. The other joints route around it, and plan again when it
 * has moved.
 *
 * <p>Whether a state has been reached is still each mechanism's own measurement against the state's
 * goal, with the mechanism's own tolerance. The tolerances given here only decide when a waypoint
 * counts as passed.
 *
 * @since 2.5.0
 */
public final class ReachGroup {

    /** Loops between plans caused by a joint the group does not control having moved. */
    static final int REPLAN_LOOPS = 5;

    /** Loops between attempts at a plan that was refused. */
    static final int RETRY_LOOPS = 25;

    private final ReachPlanner planner;
    private final ReachRunner runner;
    private final ReachSpace space;
    private final double[] tolerance;
    private final int n;

    private final DoubleSupplier[] measure;
    private final String[] names;
    private int bound;

    /** Where the state machine wants each joint, or NaN for a joint it is not driving. */
    private final double[] target;
    private final Object[] claimant;
    /** Where each joint is held while there is no path to follow. */
    private final double[] hold;
    /** This loop's waypoint, per joint, while a path is being followed. */
    private final double[] wanted;

    private double[] request;
    private boolean following;
    private boolean refused;
    /** True once the joints have been latched in place for the refusal now in force. */
    private boolean latched;
    private boolean claimsChanged;
    private int loopsSincePlan;
    private int plans;
    private String note = "";

    /**
     * @param planner   routes the joints; its {@link ReachSpace} names them and sets their order
     * @param tolerance per joint in that order, how close counts as having passed a waypoint, in
     *                  the joint's own unit
     */
    public ReachGroup(ReachPlanner planner, double... tolerance) {
        this.planner = Objects.requireNonNull(planner, "planner");
        this.runner = new ReachRunner(planner, tolerance);
        this.space = planner.space();
        this.n = space.size();
        this.tolerance = tolerance.clone();
        this.measure = new DoubleSupplier[n];
        this.names = new String[n];
        this.target = new double[n];
        this.claimant = new Object[n];
        this.hold = new double[n];
        this.wanted = new double[n];
        Arrays.fill(target, Double.NaN);
        Arrays.fill(hold, Double.NaN);
        Arrays.fill(wanted, Double.NaN);
    }

    // ------------------------------------------------------------------ joints

    /** An elevator or slide as a joint of this group, in meters. The binding's key is the joint name. */
    public Actuator<LinearGoal> linear(String joint, LinearMechanism mechanism) {
        Objects.requireNonNull(mechanism, "mechanism");
        double[] limits = limitsOf(mechanism.describe());
        return joint(joint, Mechanisms.linear(joint, mechanism), mechanism::getPosition,
                goal -> {
                    double meters = goal.isPreset()
                            ? presetOf(mechanism.getNamedPositions().get(goal.preset()))
                            : goal.meters();
                    return clamp(meters, limits);
                },
                mechanism::track);
    }

    /** An arm, pivot or wrist as a joint of this group, in degrees. The binding's key is the joint name. */
    public Actuator<RotationalGoal> rotational(String joint, RotationalMechanism mechanism) {
        Objects.requireNonNull(mechanism, "mechanism");
        double[] limits = limitsOf(mechanism.describe());
        return joint(joint, Mechanisms.rotational(joint, mechanism), mechanism::getAngle,
                goal -> {
                    double degrees = goal.isPreset()
                            ? presetOf(mechanism.getNamedPositions().get(goal.preset()))
                            : goal.degrees();
                    return clamp(degrees, limits);
                },
                mechanism::track);
    }

    /**
     * Any position-controlled mechanism as a joint of this group.
     *
     * @param joint    the joint's name in the planner's {@link ReachSpace}
     * @param binding  the mechanism's ordinary binding; it still decides arrival, validates goals
     *                 and writes the telemetry, and it drives the mechanism for any goal that
     *                 {@code target} cannot turn into a number
     * @param position reads where the joint is, in the joint's own unit
     * @param target   the position a goal asks for, in the same unit, or NaN when the goal does not
     *                 name one
     * @param tracker  a command that keeps the mechanism chasing a setpoint that changes every
     *                 loop, such as {@code LinearMechanism::track}; it must return a new command on
     *                 each call and require only what {@code binding} requires
     */
    public <G> Actuator<G> joint(String joint, Actuator<G> binding, DoubleSupplier position,
            ToDoubleFunction<G> target, Function<DoubleSupplier, ? extends Command> tracker) {
        Objects.requireNonNull(binding, "binding");
        Objects.requireNonNull(position, "position");
        Objects.requireNonNull(target, "target");
        Objects.requireNonNull(tracker, "tracker");
        int i = space.indexOf(joint);
        if (i < 0) {
            throw new IllegalArgumentException("the reach space has no joint named '" + joint + "'");
        }
        if (measure[i] != null) {
            throw new IllegalArgumentException("joint '" + joint + "' is already in this reach group");
        }
        measure[i] = position;
        names[i] = joint;
        bound++;
        runner.joint(joint, position);
        return new Joint<>(this, i, binding, target, tracker);
    }

    // ------------------------------------------------------------------ the loop

    /**
     * Step the group: plan when the goals have changed, and work out this loop's waypoint.
     *
     * <p>{@code Superstructure} calls this once a loop, before any command runs. It never throws:
     * a planner or a position supplier that fails leaves the joints holding, with the failure as
     * the {@link #blocker()}.
     */
    public void update() {
        try {
            step();
        } catch (RuntimeException ex) {
            stop("reach planning failed: " + ex);
        }
    }

    private void step() {
        if (bound != n) {
            stop("joint '" + firstUnbound() + "' of the reach space is not bound to a mechanism");
            return;
        }
        boolean any = false;
        for (int i = 0; i < n; i++) {
            any |= claimant[i] != null;
        }
        if (!any) {
            // Nothing here is the state machine's to move: disabled, or every joint taken over.
            if (request != null) {
                runner.cancel();
                request = null;
            }
            following = false;
            refused = false;
            latched = false;
            note = "";
            return;
        }

        double[] now = runner.read();
        if (!ReachSpace.finite(now)) {
            stop("a joint position is not a finite number");
            return;
        }

        // A joint the machine is not driving is an obstacle wherever it happens to be.
        double[] desired = new double[n];
        boolean moved = false;
        for (int i = 0; i < n; i++) {
            boolean mine = claimant[i] != null;
            desired[i] = mine ? target[i] : now[i];
            if (request != null && !mine && Math.abs(desired[i] - request[i]) > tolerance[i]) {
                moved = true;
            }
        }
        loopsSincePlan++;
        boolean plan = request == null
                || claimsChanged
                || (moved && loopsSincePlan >= REPLAN_LOOPS)
                || (refused && loopsSincePlan >= RETRY_LOOPS);
        if (plan) {
            request = desired;
            claimsChanged = false;
            loopsSincePlan = 0;
            plans++;
            ReachPath path = runner.request(desired);
            refused = path == null || !path.found();
            if (refused) {
                holdAt(now);
                note = runner.blocker();
                return;
            }
        }
        if (refused) {
            return;
        }

        runner.periodic();
        ReachFollower.Step last = runner.lastStep();
        if (last == null || !runner.blocker().isEmpty()) {
            // Knocked off its path more often than the runner will plan again for one request.
            refused = true;
            loopsSincePlan = 0;
            holdAt(now);
            note = runner.blocker().isEmpty() ? "no path is being followed" : runner.blocker();
            return;
        }
        double[] setpoint = last.setpoint();
        System.arraycopy(setpoint, 0, wanted, 0, n);
        following = true;
        latched = false;
        note = "";
    }

    private void stop(String why) {
        try {
            runner.cancel();
        } catch (RuntimeException ignored) {
            // Already failing; the joints hold either way.
        }
        // The request is kept, so this is tried again on the retry period and not every loop.
        refused = true;
        loopsSincePlan = 0;
        if (following) {
            following = false;
            // Stop each joint where it is. One whose position cannot be read finishes the step it
            // was on instead: that waypoint was checked as clear from where it last was.
            for (int i = 0; i < n; i++) {
                double here = safePosition(i);
                hold[i] = Double.isFinite(here) ? here : wanted[i];
            }
        }
        note = why;
    }

    /**
     * Stop following and hold each joint where it is now. The positions are latched once for a
     * refusal, not on every retry, so a loaded arm does not creep down half a second at a time.
     */
    private void holdAt(double[] now) {
        if (!latched) {
            System.arraycopy(now, 0, hold, 0, n);
            latched = true;
        }
        following = false;
    }

    // ------------------------------------------------------------------ what a joint is told

    void claim(int joint, Object by, double value) {
        target[joint] = value;
        claimant[joint] = by;
        claimsChanged = true;
        latched = false;
        // Until the next update() has planned, finish the step already being taken rather than
        // start on a path that was planned for other goals.
        if (following) {
            following = false;
            System.arraycopy(wanted, 0, hold, 0, n);
        }
        double here = safePosition(joint);
        if (Double.isNaN(hold[joint]) && !Double.isNaN(here)) {
            hold[joint] = here;
        }
    }

    void unclaim(int joint, Object by) {
        if (claimant[joint] != by) {
            return;   // a newer goal has already taken the joint
        }
        claimant[joint] = null;
        target[joint] = Double.NaN;
        hold[joint] = Double.NaN;
        claimsChanged = true;
    }

    /** What joint {@code joint} should be commanded to this loop; NaN means "leave the last target". */
    double setpointOf(int joint) {
        return following ? wanted[joint] : hold[joint];
    }

    private double safePosition(int joint) {
        try {
            return measure[joint].getAsDouble();
        } catch (RuntimeException ex) {
            return Double.NaN;
        }
    }

    private String firstUnbound() {
        for (int i = 0; i < n; i++) {
            if (measure[i] == null) {
                return space.joint(i).name();
            }
        }
        return "";
    }

    // ------------------------------------------------------------------ queries

    /** Why the joints are being held instead of moved, or empty when nothing is wrong. */
    public String blocker() {
        return note;
    }

    /** True while the joints are following a planned path, including after it has arrived. */
    public boolean following() {
        return following;
    }

    /** The path being followed, or the refused one, or null before the first plan. */
    public ReachPath path() {
        return runner.path();
    }

    /** How many times the group has asked the planner for a path. */
    public int plans() {
        return plans;
    }

    /** The planner this group routes with. */
    public ReachPlanner planner() {
        return planner;
    }

    /**
     * The group {@code actuator} is a joint of, or null when it is an ordinary binding. This is how
     * {@code Superstructure} finds the groups it has to step.
     */
    public static ReachGroup of(Actuator<?> actuator) {
        return actuator instanceof Joint<?> joint ? joint.group : null;
    }

    // ------------------------------------------------------------------ helpers

    private static double presetOf(Double named) {
        return named == null ? Double.NaN : named;
    }

    private static double[] limitsOf(MechanismView view) {
        try {
            return new double[] {view.min(), view.max()};
        } catch (RuntimeException ex) {
            return new double[] {Double.NaN, Double.NaN};
        }
    }

    private static double clamp(double value, double[] limits) {
        if (Double.isNaN(value)) {
            return value;
        }
        if (!Double.isNaN(limits[0]) && value < limits[0]) {
            return limits[0];
        }
        if (!Double.isNaN(limits[1]) && value > limits[1]) {
            return limits[1];
        }
        return value;
    }

    // ------------------------------------------------------------------ the binding

    /**
     * One joint's binding. Everything the state machine asks about the mechanism is answered by the
     * mechanism's ordinary binding; only the command that moves it is replaced.
     */
    static final class Joint<G> implements Actuator<G> {

        private final ReachGroup group;
        private final int index;
        private final Actuator<G> inner;
        private final ToDoubleFunction<G> target;
        private final Function<DoubleSupplier, ? extends Command> tracker;

        Joint(ReachGroup group, int index, Actuator<G> inner, ToDoubleFunction<G> target,
                Function<DoubleSupplier, ? extends Command> tracker) {
            this.group = group;
            this.index = index;
            this.inner = inner;
            this.target = target;
            this.tracker = tracker;
        }

        @Override
        public Command pursueCommand(G goal) {
            double value;
            try {
                value = target.applyAsDouble(goal);
            } catch (RuntimeException ex) {
                value = Double.NaN;
            }
            if (!Double.isFinite(value)) {
                // Not a position this group can route to. The ordinary binding holds, and reports why.
                return inner.pursueCommand(goal);
            }
            final double to = value;
            final Object token = new Object();
            return CatalystCommand.of(tracker.apply(() -> group.setpointOf(index)))
                    .beforeStarting(() -> group.claim(index, token, to))
                    .finallyDo(() -> group.unclaim(index, token));
        }

        @Override
        public Command holdCommand(G goal) {
            // Keep tracking: at the goal the group's setpoint is the goal.
            return null;
        }

        @Override
        public Set<Mechanism> requirements() {
            return inner.requirements();
        }

        @Override
        public int reassertPeriodLoops() {
            return inner.reassertPeriodLoops();
        }

        @Override
        public String key() {
            return inner.key();
        }

        @Override
        public String kind() {
            return inner.kind();
        }

        @Override
        public String unit() {
            return inner.unit();
        }

        @Override
        public boolean atGoal(G goal, double secondsSinceApplied) {
            return inner.atGoal(goal, secondsSinceApplied);
        }

        @Override
        public double measured() {
            return inner.measured();
        }

        @Override
        public double error(G goal) {
            return inner.error(goal);
        }

        @Override
        public double tolerance(G goal) {
            return inner.tolerance(goal);
        }

        @Override
        public boolean observable(G goal) {
            return inner.observable(goal);
        }

        @Override
        public String label(G goal) {
            return inner.label(goal);
        }

        @Override
        public String detail(G goal) {
            return inner.detail(goal);
        }

        @Override
        public String note(G goal) {
            String why = group.blocker();
            return why.isEmpty() ? inner.note(goal) : "reach: " + why;
        }

        @Override
        public boolean zeroed() {
            return inner.zeroed();
        }

        @Override
        public void validate(G goal, Consumer<String> problems) {
            inner.validate(goal, problems);
        }

        @Override
        public void release() {
            inner.release();
        }
    }
}
