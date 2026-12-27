package frc.lib.catalyst.ghost;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.function.Predicate;

/**
 * Follows a {@link GhostPlan}. No hardware and no clock of its own.
 *
 * <p>The path and the actions share one clock, and that clock waits for the robot. When the robot
 * falls behind - a shove, a slow climb over the bump - the clock slows and then stops until it has
 * caught up, so the whole route is driven and an action happens where the driver did it. Every wait
 * has an end: an action that never becomes ready is skipped and reported, and a robot that stays
 * stuck ends the run.
 *
 * @since 2.5.0
 */
public final class GhostPlayback {

    /** Position error, metres, at which the clock starts to slow. */
    static final double SLOW_AT = 0.10;
    /** Position error, metres, at which the clock has stopped. */
    static final double STOP_AT = 0.50;
    /** Seconds the clock may be stopped by position error before the run is given up. */
    static final double STUCK_SECONDS = 1.5;
    /** Seconds to wait for an action that ends by itself to do so. */
    static final double FINISH_SECONDS = 2.0;
    /** An action starts once the robot is this close to where it was done, metres... */
    static final double PLACE_METERS = 0.15;
    /** ...or this much later, seconds, so a small lasting offset cannot lose it. */
    static final double PLACE_SECONDS = 0.4;
    /** Seconds a thing that cannot be waited for may be missing: a sensor flickers. */
    static final double NEED_SECONDS = 0.3;
    /** Seconds before an action that its live target takes over. */
    static final double APPROACH_SECONDS = 0.5;
    /** How close the robot must end to have finished, metres and degrees. */
    static final double END_METERS = 0.05;
    static final double END_DEGREES = 3.0;
    /** Seconds allowed at the end to get there. */
    static final double SETTLE_SECONDS = 1.0;
    /** Slower than this, metres and radians per second, the driver had the robot lined up. */
    private static final double SETTLED_SPEED = 0.1;
    private static final double SETTLED_TURN = Math.toRadians(10);
    /** An action with less than this left to run started on time, and is not worth stopping for. */
    private static final double LATE_SECONDS = 0.1;
    /** How fast the clock changes rate, per second: the robot cannot stop at once either. */
    private static final double CLOCK_SLEW = 5.0;
    /** How fast a live correction is applied, metres and radians per second. */
    private static final double CORRECTION_SPEED = 1.0;
    private static final double CORRECTION_TURN = Math.toRadians(90);

    /** How a run stands. */
    public enum Status { RUNNING, WAITING_FOR_ROBOT, WAITING_FOR_ACTION, DONE, STUCK }

    /**
     * What to do this loop. Velocities are in the field frame.
     *
     * @param starts actions to start now
     * @param stops  actions to cancel now, because the driver let go of them here
     * @param why    what is being waited for, or empty
     */
    public record Output(double vx, double vy, double omega, List<String> starts, List<String> stops,
                         Pose2d target, double errorMeters, Status status, String why) {}

    private enum Stage { PENDING, RUNNING, CLOSED }

    /** What an action is waiting for, and how long it may. */
    private record Wait(String why, double patience, boolean holds) {}

    private static final GhostRule NO_RULE = new GhostRule();

    private final GhostPlan plan;
    private final GhostLimits limits;
    private final double translationKp;
    private final double headingKp;
    private final Map<String, GhostRule> rules;

    private final Stage[] stage;
    /** When each action is due, seconds into the plan. */
    private final double[] due;
    private final double[] waited;
    private final double[] ranFor;
    private final List<String> ran = new ArrayList<>();
    private final List<String> problems = new ArrayList<>();
    private double clock = 0;
    private double rate = 1;
    private double stuck = 0;
    private double settling = 0;
    private double elapsed = 0;
    private double worst = 0;
    private double last = 0;
    private double offsetX = 0;
    private double offsetY = 0;
    private double offsetHeading = 0;
    private boolean ended = false;

    /**
     * @param translationKp metres per second of correction per metre of error
     * @param headingKp     radians per second of correction per radian of error
     * @param rules         by action name; an action without one starts as soon as the robot is there
     */
    public GhostPlayback(GhostPlan plan, GhostLimits limits, double translationKp, double headingKp,
                         Map<String, GhostRule> rules) {
        this.plan = plan;
        this.limits = limits;
        this.translationKp = translationKp;
        this.headingKp = headingKp;
        this.rules = Map.copyOf(rules);
        int n = plan.actions().size();
        this.stage = new Stage[n];
        Arrays.fill(stage, Stage.PENDING);
        this.due = new double[n];
        for (int i = 0; i < n; i++) {
            GhostRun.Action a = plan.actions().get(i);
            due[i] = rule(a).gated() ? settled(a) : a.start();
        }
        this.waited = new double[n];
        this.ranFor = new double[n];
    }

    /**
     * When the robot had come to rest within an action, or the action's start when it never did. Robot
     * code fires while the last of the turn is still running, because it knows the turn will end in
     * time. Waiting at that moment would hold the robot part-way round, aimed at nothing.
     */
    private double settled(GhostRun.Action a) {
        for (double t = a.start(); t <= a.end(); t += GhostPlan.STEP) {
            GhostPlan.State s = plan.at(t);
            if (Math.hypot(s.vx(), s.vy()) < SETTLED_SPEED && Math.abs(s.omega()) < SETTLED_TURN) {
                return t;
            }
        }
        return a.start();
    }

    /** Where in the plan the run is, seconds. */
    public double clock() {
        return clock;
    }

    /** Record something that went wrong outside, such as an action the scheduler refused. */
    public void problem(String what) {
        problems.add(what);
    }

    /**
     * One loop.
     *
     * @param dt      seconds since the last call; 0 on the first
     * @param pose    where the robot is
     * @param running whether a named action is still running
     */
    public Output step(double dt, Pose2d pose, Predicate<String> running) {
        elapsed += dt;
        Pose2d before = target(plan.at(clock).pose());
        double behind = before.getTranslation().getDistance(pose.getTranslation());
        double turned = Math.abs(before.getRotation().minus(pose.getRotation()).getDegrees());
        boolean over = clock >= plan.duration();

        List<String> starts = new ArrayList<>();
        List<String> stops = new ArrayList<>();
        String hold = null;
        boolean open = false;
        for (int i = 0; i < stage.length; i++) {
            GhostRun.Action a = plan.actions().get(i);
            GhostRule rule = rule(a);
            if (stage[i] == Stage.PENDING) {
                if (due[i] > clock) {
                    open = true;
                    continue;
                }
                Wait wait = blocker(i, a, rule, behind, turned, running);
                if (wait == null) {
                    // Pressed again before the last press was over: the same press, carried on.
                    if (!starts.contains(a.name()) && !running.test(a.name())) {
                        starts.add(a.name());
                    }
                    stops.remove(a.name());
                    closeEarlier(i, a.name());
                    stage[i] = Stage.RUNNING;
                    waited[i] = 0;
                    ran.add(a.name());
                } else if (waited[i] >= wait.patience()) {
                    stage[i] = Stage.CLOSED;
                    problems.add(a.name() + " skipped, " + wait.why());
                } else {
                    waited[i] += dt;
                    open = true;
                    if (wait.holds()) {
                        hold = a.name() + ": " + wait.why();
                    }
                }
            } else if (stage[i] == Stage.RUNNING) {
                ranFor[i] += dt;
                boolean pastEnd = a.end() <= clock;
                if (a.finished() && !running.test(a.name())) {
                    stage[i] = Stage.CLOSED;
                } else if (a.finished() && pastEnd && (over || rule.mustFinish)) {
                    if (waited[i] >= FINISH_SECONDS) {
                        stage[i] = Stage.CLOSED;
                        problems.add(String.format(Locale.ROOT, "%s was still running %.0f s after it should have ended",
                                a.name(), FINISH_SECONDS));
                    } else {
                        waited[i] += dt;
                        open = true;
                        hold = a.name() + ": finishing";
                    }
                } else if (!a.finished() && pastEnd && ranFor[i] >= a.end() - a.start() - 1e-6) {
                    // For as long as the driver held it, even when it started late.
                    stage[i] = Stage.CLOSED;
                    stops.add(a.name());
                } else {
                    open = true;
                    if (!a.finished() && pastEnd && rule.gated() && a.end() - a.start() - ranFor[i] > LATE_SECONDS) {
                        // It waited to start, so the robot waits for the rest of it before leaving.
                        hold = a.name() + ": finishing";
                    }
                }
            }
        }

        double follow = Math.clamp((STOP_AT - behind) / (STOP_AT - SLOW_AT), 0.0, 1.0);
        double wanted = hold != null ? 0 : follow;
        rate += Math.clamp(wanted - rate, -CLOCK_SLEW * dt, CLOCK_SLEW * dt);
        clock = Math.min(plan.duration(), clock + rate * dt);
        stuck = behind >= STOP_AT - 0.05 ? stuck + dt : 0;

        GhostPlan.State state = plan.at(clock);
        correct(state.pose(), dt);
        Pose2d target = target(state.pose());
        double ex = target.getX() - pose.getX();
        double ey = target.getY() - pose.getY();
        double eh = target.getRotation().minus(pose.getRotation()).getRadians();
        last = Math.hypot(ex, ey);
        worst = Math.max(worst, last);
        if (stuck > STUCK_SECONDS) {
            ended = true;
            problems.add(String.format(Locale.ROOT, "stuck %.2f m from the route at %.1f of %.1f s",
                    last, clock, plan.duration()));
            return new Output(0, 0, 0, List.of(), List.of(), target, last, Status.STUCK, "");
        }

        if (over && !open && starts.isEmpty()) {
            settling += dt;
            boolean there = last < END_METERS && Math.abs(eh) < Math.toRadians(END_DEGREES);
            if (there || settling >= SETTLE_SECONDS) {
                ended = true;
                if (!there) {
                    problems.add(String.format(Locale.ROOT, "stopped %.2f m and %.0f degrees from the end",
                            last, Math.abs(Math.toDegrees(eh))));
                }
                return new Output(0, 0, 0, starts, stops, target, last, Status.DONE, "");
            }
        }

        double vx = rate * state.vx() + translationKp * ex;
        double vy = rate * state.vy() + translationKp * ey;
        double speed = Math.hypot(vx, vy);
        if (speed > limits.maxSpeed()) {
            vx *= limits.maxSpeed() / speed;
            vy *= limits.maxSpeed() / speed;
        }
        double omega = Math.clamp(rate * state.omega() + headingKp * eh,
                -limits.maxAngularSpeed(), limits.maxAngularSpeed());
        Status status = hold != null ? Status.WAITING_FOR_ACTION
                : follow < 0.5 ? Status.WAITING_FOR_ROBOT : Status.RUNNING;
        return new Output(vx, vy, omega, starts, stops, target, last, status, hold == null ? "" : hold);
    }

    private GhostRule rule(GhostRun.Action action) {
        return rules.getOrDefault(action.name(), NO_RULE);
    }

    /** Why an action may not start yet, or null when it may. */
    private Wait blocker(int i, GhostRun.Action a, GhostRule rule, double behind, double turned,
                         Predicate<String> running) {
        for (int j = 0; j < i; j++) {
            GhostRun.Action earlier = plan.actions().get(j);
            if (stage[j] == Stage.RUNNING && earlier.finished() && earlier.name().equals(a.name())
                    && running.test(a.name())) {
                return new Wait("the one before is still running", FINISH_SECONDS, true);
            }
        }
        String missing = GhostRule.unmet(rule.needs);
        if (missing != null) {
            return new Wait("not true: " + missing, NEED_SECONDS, true);
        }
        String notYet = GhostRule.unmet(rule.ready);
        if (notYet != null) {
            return new Wait("not ready: " + notYet, rule.patienceSeconds, true);
        }
        if (!Double.isNaN(rule.alignMeters)) {
            return behind <= rule.alignMeters && turned <= rule.alignDegrees ? null
                    : new Wait(String.format(Locale.ROOT, "not aligned: %.2f m, %.1f degrees off", behind, turned),
                            rule.patienceSeconds, true);
        }
        return behind <= PLACE_METERS || waited[i] >= PLACE_SECONDS ? null
                : new Wait("not there yet", Double.POSITIVE_INFINITY, false);
    }

    private void closeEarlier(int i, String name) {
        for (int j = 0; j < i; j++) {
            if (stage[j] == Stage.RUNNING && plan.actions().get(j).name().equals(name)) {
                stage[j] = Stage.CLOSED;
            }
        }
    }

    private Pose2d target(Pose2d recorded) {
        return new Pose2d(recorded.getX() + offsetX, recorded.getY() + offsetY,
                recorded.getRotation().rotateBy(new Rotation2d(offsetHeading)));
    }

    /** Ease the target toward the live one around an action that has one, and back after it. */
    private void correct(Pose2d recorded, double dt) {
        double x = 0;
        double y = 0;
        double h = 0;
        for (int i = 0; i < stage.length; i++) {
            GhostRun.Action a = plan.actions().get(i);
            GhostRule rule = rule(a);
            boolean around = stage[i] == Stage.RUNNING
                    || stage[i] == Stage.PENDING && clock >= due[i] - APPROACH_SECONDS;
            if (rule.live == null || !around) {
                continue;
            }
            Optional<Pose2d> live = rule.live.apply(recorded);
            if (live.isPresent()) {
                double dx = live.get().getX() - recorded.getX();
                double dy = live.get().getY() - recorded.getY();
                double dh = live.get().getRotation().minus(recorded.getRotation()).getRadians();
                // Written so that a NaN is refused too.
                if (Math.hypot(dx, dy) <= GhostRule.MAX_CORRECTION_METERS
                        && Math.abs(dh) <= Math.toRadians(GhostRule.MAX_CORRECTION_DEGREES)) {
                    x = dx;
                    y = dy;
                    h = dh;
                }
            }
            break;
        }
        double gap = Math.hypot(x - offsetX, y - offsetY);
        double part = gap <= CORRECTION_SPEED * dt ? 1 : CORRECTION_SPEED * dt / gap;
        offsetX += part * (x - offsetX);
        offsetY += part * (y - offsetY);
        offsetHeading += Math.clamp(h - offsetHeading, -CORRECTION_TURN * dt, CORRECTION_TURN * dt);
    }

    /**
     * How the run went. Asked before the run has ended, it says the run was cut off and what never
     * happened.
     */
    public GhostResult result() {
        List<String> all = new ArrayList<>(problems);
        if (!ended) {
            all.add(String.format(Locale.ROOT, "cut off at %.1f of %.1f s", clock, plan.duration()));
        }
        for (int i = 0; i < stage.length; i++) {
            if (stage[i] == Stage.PENDING) {
                all.add(plan.actions().get(i).name() + " never ran");
            }
        }
        return new GhostResult(all.isEmpty(), elapsed, plan.duration(), worst, last, ran, all);
    }
}
