package frc.lib.catalyst.ghost;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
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
 * <p>RECOVERY (2026-12-27): with {@link GhostRecovery#REPLAN}, a robot knocked ahead of or beside where
 * it should be may instead be sent on a short new route ({@link GhostRejoin}) to a point further
 * along, never past the next action. The clock waits where it was knocked off while it drives that
 * route, and jumps to the rejoin point when it gets there.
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
    /**
     * RECOVERY (2026-12-27): with {@link GhostRecovery#REPLAN}, a robot this far ahead of or beside its
     * target, or beside its short route back, metres, has been knocked off it. Being behind is not
     * being knocked off: that is what the clock waits for.
     */
    static final double KNOCKED_AT = 0.30;

    /**
     * How a run stands. RECOVERY (2026-12-27): {@code REJOINING} is on a short new route back to the
     * plan after a hit, with {@link GhostRecovery#REPLAN}.
     */
    public enum Status { RUNNING, WAITING_FOR_ROBOT, WAITING_FOR_ACTION, DONE, STUCK, REJOINING }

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
    /** POSE GUARD (2026-12-28): seconds in a row without a usable pose. */
    private double blind = 0;
    private double settling = 0;
    private double elapsed = 0;
    private double worst = 0;
    private double last = 0;
    private double offsetX = 0;
    private double offsetY = 0;
    private double offsetHeading = 0;
    private boolean ended = false;

    // RECOVERY (2026-12-27): what a hit is answered with, and the short route back being driven, if any.
    private final GhostRecovery recovery;
    private GhostRejoin rejoin;
    /** Seconds into {@link #rejoin}. */
    private double rejoinClock = 0;
    private int replans = 0;
    /** The last command, field frame: a short route back starts from it, so the command never jumps. */
    private double lastVx = 0;
    private double lastVy = 0;
    private double lastOmega = 0;

    /**
     * Returns to the route after a hit ({@link GhostRecovery#RETURN}).
     *
     * @param translationKp metres per second of correction per metre of error
     * @param headingKp     radians per second of correction per radian of error
     * @param rules         by action name; an action without one starts as soon as the robot is there
     */
    public GhostPlayback(GhostPlan plan, GhostLimits limits, double translationKp, double headingKp,
                         Map<String, GhostRule> rules) {
        this(plan, limits, translationKp, headingKp, rules, GhostRecovery.RETURN);
    }

    /**
     * RECOVERY (2026-12-27): as {@link #GhostPlayback(GhostPlan, GhostLimits, double, double, Map)}, with
     * what a hit is answered with.
     *
     * @param recovery what to do when the robot is knocked off its route
     */
    public GhostPlayback(GhostPlan plan, GhostLimits limits, double translationKp, double headingKp,
                         Map<String, GhostRule> rules, GhostRecovery recovery) {
        this.plan = plan;
        this.limits = limits;
        this.translationKp = translationKp;
        this.headingKp = headingKp;
        this.rules = Map.copyOf(rules);
        this.recovery = Objects.requireNonNull(recovery);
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
        Output out = advance(dt, pose, running);
        // RECOVERY (2026-12-27): kept, because a short route back starts from it.
        lastVx = out.vx();
        lastVy = out.vy();
        lastOmega = out.omega();
        return out;
    }

    private Output advance(double dt, Pose2d pose, Predicate<String> running) {
        elapsed += dt;
        // POSE GUARD (2026-12-28): a pose that is not a number (a bad vision frame, an estimator
        // that has diverged) must not reach the clock, which would carry the NaN for the rest of the
        // run. Hold still with the clock paused; with no usable pose for STUCK_SECONDS, give up.
        if (pose == null || !Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
                || !Double.isFinite(pose.getRotation().getRadians())) {
            blind += dt;
            Pose2d target = target(plan.at(clock).pose());
            if (blind > STUCK_SECONDS) {
                ended = true;
                problems.add(String.format(Locale.ROOT, "no usable pose for %.1f s at %.1f of %.1f s",
                        blind, clock, plan.duration()));
                return new Output(0, 0, 0, List.of(), List.of(), target, last, Status.STUCK, "");
            }
            return new Output(0, 0, 0, List.of(), List.of(), target, last, Status.WAITING_FOR_ROBOT,
                    "no usable pose");
        }
        blind = 0;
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

        // RECOVERY (2026-12-27): with REPLAN, a hit may be answered with a short route to a point further
        // along. While the robot drives it, the clock waits where the robot was knocked off. Nothing
        // above can start, stop or hold while it does: the route ends before the next action is due and
        // before a running one ends.
        if (recovery == GhostRecovery.REPLAN) {
            recover(pose, before, hold != null || over);
        }
        if (rejoin != null) {
            return driveRejoin(dt, pose, starts, stops);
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

        Status status = hold != null ? Status.WAITING_FOR_ACTION
                : follow < 0.5 ? Status.WAITING_FOR_ROBOT : Status.RUNNING;
        // RECOVERY (2026-12-27): the command is worked out in drive(), shared with the short route back.
        return drive(state, ex, ey, eh, starts, stops, target, status, hold == null ? "" : hold);
    }

    /**
     * The state's velocity at the clock's rate, plus a correction for the error, within the top speeds.
     * RECOVERY (2026-12-27): taken out of step(), unchanged, for the short route back to use too.
     */
    private Output drive(GhostPlan.State state, double ex, double ey, double eh, List<String> starts,
                         List<String> stops, Pose2d target, Status status, String why) {
        double vx = rate * state.vx() + translationKp * ex;
        double vy = rate * state.vy() + translationKp * ey;
        double speed = Math.hypot(vx, vy);
        if (speed > limits.maxSpeed()) {
            vx *= limits.maxSpeed() / speed;
            vy *= limits.maxSpeed() / speed;
        }
        double omega = Math.clamp(rate * state.omega() + headingKp * eh,
                -limits.maxAngularSpeed(), limits.maxAngularSpeed());
        return new Output(vx, vy, omega, starts, stops, target, last, status, why);
    }

    // ---------------------------------------------------------------- RECOVERY (2026-12-27)

    /**
     * Start, keep, replace or drop the short route back. One is never planned from a pose that is not a
     * number, and one being driven is dropped for it, leaving the robot to return as with
     * {@link GhostRecovery#RETURN}.
     *
     * @param target  where the robot should be on the plan
     * @param holding whether the plan is held for an action, or over: no time to skip then
     */
    private void recover(Pose2d pose, Pose2d target, boolean holding) {
        if (!finite(pose)) {
            rejoin = null;
            return;
        }
        if (rejoin == null) {
            if (!holding && knockedOff(pose, target)) {
                replan(pose);
            }
            return;
        }
        GhostRejoin.Nearest near = rejoin.nearest(pose, rejoinClock);
        if (near.meters() >= KNOCKED_AT) {
            // Knocked off the short route too: plan again from here, or return.
            replan(pose);
        } else {
            // A push along the route carried it ahead: no reason to drive back for that.
            rejoinClock = Math.max(rejoinClock, near.t());
        }
    }

    /** Ahead of or beside where it should be. When the plan is at rest there is no ahead, only away. */
    private boolean knockedOff(Pose2d pose, Pose2d target) {
        double ex = pose.getX() - target.getX();
        double ey = pose.getY() - target.getY();
        GhostPlan.State s = plan.at(clock);
        double speed = Math.hypot(s.vx(), s.vy());
        if (speed < SETTLED_SPEED) {
            return Math.hypot(ex, ey) >= KNOCKED_AT;
        }
        double ahead = (ex * s.vx() + ey * s.vy()) / speed;
        double beside = Math.abs(ex * s.vy() - ey * s.vx()) / speed;
        return ahead >= KNOCKED_AT || beside >= KNOCKED_AT;
    }

    /** A short route back from here to further along, or none (return) when nothing is clearly sooner. */
    private void replan(Pose2d pose) {
        rejoin = GhostRejoin.plan(plan, limits, clock, fence(),
                new GhostPlan.State(pose, lastVx, lastVy, lastOmega), this::target).orElse(null);
        if (rejoin != null) {
            rejoinClock = 0;
            // The route starts as the robot is moving, so it is followed at full rate from the start.
            rate = 1;
            replans++;
        }
    }

    /**
     * The furthest point of the plan, seconds, a short route may rejoin at without skipping or moving an
     * action: half a second before the next one is due, so the robot is back on the route and settled
     * when it is (the same half second in which a live target takes over), and not past where a running
     * one ends.
     */
    private double fence() {
        double fence = plan.duration();
        for (int i = 0; i < stage.length; i++) {
            if (stage[i] == Stage.PENDING) {
                fence = Math.min(fence, due[i] - APPROACH_SECONDS);
            } else if (stage[i] == Stage.RUNNING) {
                fence = Math.min(fence, plan.actions().get(i).end());
            }
        }
        return fence;
    }

    /** One loop on the short route back. It waits for the robot as the plan's clock does. */
    private Output driveRejoin(double dt, Pose2d pose, List<String> starts, List<String> stops) {
        double behind = rejoin.at(rejoinClock).pose().getTranslation().getDistance(pose.getTranslation());
        double follow = Math.clamp((STOP_AT - behind) / (STOP_AT - SLOW_AT), 0.0, 1.0);
        rate += Math.clamp(follow - rate, -CLOCK_SLEW * dt, CLOCK_SLEW * dt);
        rejoinClock = Math.min(rejoin.duration(), rejoinClock + rate * dt);
        stuck = behind >= STOP_AT - 0.05 ? stuck + dt : 0;

        GhostPlan.State state = rejoin.at(rejoinClock);
        Pose2d target = state.pose();
        double ex = target.getX() - pose.getX();
        double ey = target.getY() - pose.getY();
        double eh = target.getRotation().minus(pose.getRotation()).getRadians();
        last = Math.hypot(ex, ey);
        worst = Math.max(worst, last);
        if (stuck > STUCK_SECONDS) {
            ended = true;
            problems.add(String.format(Locale.ROOT, "stuck %.2f m from its way back to the route at %.1f of %.1f s",
                    last, clock, plan.duration()));
            return new Output(0, 0, 0, List.of(), List.of(), target, last, Status.STUCK, "");
        }
        Output out = drive(state, ex, ey, eh, starts, stops, target, Status.REJOINING, "");
        if (rejoinClock >= rejoin.duration()) {
            rejoined();
        }
        return out;
    }

    /** At the rejoin point: the plan carries on from there. */
    private void rejoined() {
        double skipped = rejoin.rejoinAt() - clock;
        for (int i = 0; i < stage.length; i++) {
            if (stage[i] == Stage.RUNNING && !plan.actions().get(i).finished()) {
                // An action the driver held still stops where they let go: the route it skipped counts.
                ranFor[i] += skipped;
            }
        }
        clock = rejoin.rejoinAt();
        rejoin = null;
    }

    /** What a hit is answered with. */
    public GhostRecovery recovery() {
        return recovery;
    }

    /** How many short routes back have been planned in this run: 0 with {@link GhostRecovery#RETURN}. */
    public int replans() {
        return replans;
    }

    /**
     * The short route back being driven, for a field view, as {@code points} poses; empty when the robot
     * is on the plan.
     */
    public Pose2d[] rejoinRoute(int points) {
        return rejoin == null ? new Pose2d[0] : rejoin.route(points);
    }

    private static boolean finite(Pose2d p) {
        return Double.isFinite(p.getX()) && Double.isFinite(p.getY()) && Double.isFinite(p.getRotation().getRadians());
    }

    // ---------------------------------------------------------------- actions and live targets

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
        // RECOVERY (2026-12-27): with how many short routes back were planned.
        return new GhostResult(all.isEmpty(), elapsed, plan.duration(), worst, last, ran, all, replans);
    }
}
