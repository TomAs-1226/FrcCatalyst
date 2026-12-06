package frc.lib.catalyst.placement.target;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.Objects;
import java.util.Optional;
import java.util.function.Predicate;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;

/**
 * Chooses which scoring target the robot goes for, and then keeps to it.
 *
 * <p>"Drive to the nearest open target" is two lines, and it loses matches in a specific way: a
 * robot roughly between two targets has two costs that differ by less than its pose noise, so the
 * answer alternates at loop rate, the drivetrain is steered at one and then the other, and it
 * arrives at neither. The same happens more slowly when the robot's own motion toward target A
 * makes B look nearer for a moment. This class does the choosing with the memory that needs:
 *
 * <ul>
 *   <li><b>Hysteresis.</b> Once a target is chosen, another replaces it only when it has been
 *       better by a margin, continuously, for a dwell time. Noise does not get through either
 *       test.</li>
 *   <li><b>Immediate switch when it has to.</b> If the chosen target stops being legal — a partner
 *       filled it, it was blocked, the query no longer allows it — waiting would mean driving at a
 *       target that cannot be scored on, so the switch happens in that call, and the reason says
 *       what happened.</li>
 *   <li><b>The operator outranks the arithmetic.</b> A preferred group or level is a large bias and
 *       takes effect in the call it changes in; an explicit target, when legal, wins outright; and
 *       {@link #lock} holds a target against everything except it becoming unscorable.</li>
 * </ul>
 *
 * <h2>Cost</h2>
 *
 * <p>Lowest wins. With the default distance weight one unit of cost is one metre of travel, and
 * every other term is expressed as the metres of driving it is worth:
 *
 * <pre>
 *   cost = distanceWeight * metres to the target
 *        + headingWeight  * |heading change|, rad
 *        - velocityWeight * (how directly the robot is already moving toward it, -1..1)
 *                         * min(1, speed / fullSpeed)
 *        - levelWeight    * level
 *        - valueWeight    * value
 *        - preferredGroupBonus, if the target is in the query's preferred group
 *        - preferredLevelBonus, if the target is at the query's preferred level
 * </pre>
 *
 * <p>Equal costs are broken by id, lowest first, so the same inputs always give the same answer.
 *
 * <h2>What is legal</h2>
 *
 * <p>A target is legal when it is in the map, {@link TargetOccupancy} has it
 * {@link TargetOccupancy.State#OPEN OPEN}, and the query's filters accept it. A lock ignores the
 * query but not the occupancy.
 *
 * <pre>{@code
 * TargetSelector selector = new TargetSelector(map.forAlliance(isRed), occupancy);
 *
 * // every loop
 * TargetSelector.Selection pick = selector.select(now, pose, fieldVelocity,
 *         TargetSelector.Query.any().onlyLevel(heldLevel).preferGroup(operatorFace));
 * if (pick.hasTarget()) {
 *     driveTo(pick.target().robotPose());
 * }
 * log(pick.reason());
 * }</pre>
 *
 * <p>Pure: no hardware, no NetworkTables, no clock. The pose, the velocity and the time arrive as
 * arguments, so a whole match of selections runs in a unit test. Not thread-safe.
 *
 * @since 2.5.0
 */
public final class TargetSelector {

    private static final double EPS = 1e-9;

    /** Tunable weights. Every setter returns the config, and the selector copies it when built. */
    public static final class Config {
        double distanceWeight = 1.0;
        double headingWeight = 0.25;
        double velocityWeight = 0.5;
        double velocityFullSpeed = 2.0;
        double levelWeight = 0.0;
        double valueWeight = 0.1;
        double preferredGroupBonus = 2.0;
        double preferredLevelBonus = 2.0;
        double switchMargin = 0.35;
        double switchDwellSeconds = 0.30;

        /** Cost per metre between the robot and the target. Default 1.0, which makes cost read as metres. */
        public Config distanceWeight(double costPerMeter) {
            distanceWeight = nonNegative("distanceWeight", costPerMeter);
            return this;
        }

        /**
         * Cost per radian between the robot's heading and the target's. Default 0.25: turning right
         * round is worth about 0.8 m of driving.
         */
        public Config headingWeight(double costPerRadian) {
            headingWeight = nonNegative("headingWeight", costPerRadian);
            return this;
        }

        /**
         * How much a target the robot is already driving straight at is favoured, and the speed at
         * which that reaches full strength. Defaults 0.5 cost at 2.0 m/s. Below full speed it fades
         * in proportion, so a stationary robot has no preference; a target directly behind a moving
         * robot is penalised by the same amount.
         */
        public Config velocityWeight(double cost, double fullSpeedMetersPerSecond) {
            velocityWeight = nonNegative("velocityWeight", cost);
            if (!(fullSpeedMetersPerSecond > 0) || !Double.isFinite(fullSpeedMetersPerSecond)) {
                throw new IllegalArgumentException("velocity full speed must be positive and finite m/s, got "
                        + fullSpeedMetersPerSecond);
            }
            velocityFullSpeed = fullSpeedMetersPerSecond;
            return this;
        }

        /**
         * Cost taken off per level. Default 0: no level is preferred. Positive prefers higher
         * levels, negative lower ones.
         */
        public Config levelWeight(double costPerLevel) {
            levelWeight = finite("levelWeight", costPerLevel);
            return this;
        }

        /** Cost taken off per unit of {@link ScoringTarget#value()}. Default 0.1: a point is worth 10 cm. */
        public Config valueWeight(double costPerValue) {
            valueWeight = finite("valueWeight", costPerValue);
            return this;
        }

        /** Cost taken off a target in the query's preferred group. Default 2.0. */
        public Config preferredGroupBonus(double cost) {
            preferredGroupBonus = nonNegative("preferredGroupBonus", cost);
            return this;
        }

        /** Cost taken off a target at the query's preferred level. Default 2.0. */
        public Config preferredLevelBonus(double cost) {
            preferredLevelBonus = nonNegative("preferredLevelBonus", cost);
            return this;
        }

        /**
         * What it takes to replace a legal choice: the challenger must be cheaper by more than
         * {@code margin} cost, on every call, for {@code dwellSeconds}. Defaults 0.35 and 0.30 s.
         * Zero for both is the two-line selector, flicker included.
         */
        public Config hysteresis(double margin, double dwellSeconds) {
            switchMargin = nonNegative("hysteresis margin", margin);
            switchDwellSeconds = nonNegative("hysteresis dwell seconds", dwellSeconds);
            return this;
        }

        private Config copy() {
            Config c = new Config();
            c.distanceWeight = distanceWeight;
            c.headingWeight = headingWeight;
            c.velocityWeight = velocityWeight;
            c.velocityFullSpeed = velocityFullSpeed;
            c.levelWeight = levelWeight;
            c.valueWeight = valueWeight;
            c.preferredGroupBonus = preferredGroupBonus;
            c.preferredLevelBonus = preferredLevelBonus;
            c.switchMargin = switchMargin;
            c.switchDwellSeconds = switchDwellSeconds;
            return c;
        }

        private static double nonNegative(String name, double v) {
            if (!(v >= 0) || !Double.isFinite(v)) {
                throw new IllegalArgumentException(name + " must be finite and not negative, got " + v);
            }
            return v;
        }

        private static double finite(String name, double v) {
            if (!Double.isFinite(v)) {
                throw new IllegalArgumentException(name + " must be finite, got " + v);
            }
            return v;
        }
    }

    /**
     * What may be chosen this call, and what the operator would like. Immutable; every method
     * returns a new query, so one can be kept as a constant and refined per loop.
     *
     * <p>{@code only...} and {@link #where} are filters: a target that fails one is not legal.
     * {@code prefer...} is a bias: it makes a target cheaper but never illegal.
     */
    public static final class Query {
        private static final Query ANY = new Query(null, null, -1, null);

        private final Predicate<ScoringTarget> filter;
        private final String preferredGroup;
        private final int preferredLevel;
        private final String preferredId;

        private Query(Predicate<ScoringTarget> filter, String preferredGroup, int preferredLevel,
                String preferredId) {
            this.filter = filter;
            this.preferredGroup = preferredGroup;
            this.preferredLevel = preferredLevel;
            this.preferredId = preferredId;
        }

        /** Every open target, no preference. */
        public static Query any() {
            return ANY;
        }

        /** Only targets this accepts are legal. Filters add up: all of them must accept. */
        public Query where(Predicate<ScoringTarget> accept) {
            Objects.requireNonNull(accept, "accept");
            return new Query(filter == null ? accept : filter.and(accept), preferredGroup, preferredLevel,
                    preferredId);
        }

        /** Only targets at this level are legal, such as the one the mechanism is set up for. */
        public Query onlyLevel(int level) {
            return where(t -> t.level() == level);
        }

        /** Only targets in this group are legal. */
        public Query onlyGroup(String group) {
            Objects.requireNonNull(group, "group");
            return where(t -> t.group().equals(group));
        }

        /** Favour this group by the config's bonus. Null removes the preference. */
        public Query preferGroup(String group) {
            return new Query(filter, group, preferredLevel, preferredId);
        }

        /** Favour this level by the config's bonus. A negative level removes the preference. */
        public Query preferLevel(int level) {
            return new Query(filter, preferredGroup, Math.max(level, -1), preferredId);
        }

        /**
         * The operator asked for this exact target. If it is legal it is chosen in this call
         * regardless of cost; if it is not, the selection falls back to cost and the reason says
         * why. Null removes the request.
         */
        public Query preferTarget(String id) {
            return new Query(filter, preferredGroup, preferredLevel, id);
        }

        boolean accepts(ScoringTarget t) {
            return filter == null || filter.test(t);
        }
    }

    /**
     * One call's answer.
     *
     * @param target       the chosen target, or null when nothing is legal
     * @param cost         its cost this call; NaN when there is no target or the inputs were unusable
     * @param runnerUp     the cheapest other legal target, or null
     * @param runnerUpCost its cost; NaN when there is none
     * @param reason       one line for the log saying why this is the answer
     * @param changed      true when the target differs from the previous call's, including to or
     *                     from none
     * @param locked       true when the target is held by {@link TargetSelector#lock}
     */
    public record Selection(ScoringTarget target, double cost, ScoringTarget runnerUp, double runnerUpCost,
            String reason, boolean changed, boolean locked) {

        public boolean hasTarget() {
            return target != null;
        }

        /** The chosen target's id, or "" when there is none; convenient for logging. */
        public String targetId() {
            return target == null ? "" : target.id();
        }
    }

    private record Scored(ScoringTarget target, double cost) {}

    private static final Comparator<Scored> BY_COST_THEN_ID =
            Comparator.comparingDouble(Scored::cost).thenComparing(s -> s.target().id());

    private final TargetOccupancy occupancy;
    private final Config config;
    private ScoringMap map;

    private String currentId;
    private String lockedId;
    private String pendingId;
    private double pendingSince = Double.NaN;
    private boolean hasLastPreference;
    private String lastPreferredGroup;
    private int lastPreferredLevel = -1;

    /** A selector with the default weights. */
    public TargetSelector(ScoringMap map, TargetOccupancy occupancy) {
        this(map, occupancy, new Config());
    }

    /**
     * @param map       the targets for this robot's alliance; see {@link ScoringMap#forAlliance}
     * @param occupancy what is filled, blocked or reserved; read on every call, so mark it anywhere
     * @param config    the weights; copied, so later changes to it do not reach this selector
     */
    public TargetSelector(ScoringMap map, TargetOccupancy occupancy, Config config) {
        if (map == null) {
            throw new IllegalArgumentException("a selector needs a map, got null");
        }
        if (occupancy == null) {
            throw new IllegalArgumentException("a selector needs an occupancy, got null");
        }
        if (config == null) {
            throw new IllegalArgumentException("a selector needs a config, got null");
        }
        this.map = map;
        this.occupancy = occupancy;
        this.config = config.copy();
    }

    /**
     * Choose a target for this loop.
     *
     * @param nowSeconds    any monotonic clock, s
     * @param robotPose     where the robot is, in the same frame as the map
     * @param fieldVelocity field-relative velocity, m/s; null or non-finite counts as standing still
     * @param query         what is allowed and preferred; null is {@link Query#any()}
     */
    public Selection select(double nowSeconds, Pose2d robotPose, Translation2d fieldVelocity, Query query) {
        Query q = query == null ? Query.any() : query;
        String previousId = currentId;

        if (!Double.isFinite(nowSeconds) || !ScoringTarget.isFinite(robotPose)) {
            // Nothing can be costed. Keeping the last answer is the only choice that cannot make
            // a bad reading steer the robot somewhere new.
            clearPending();
            ScoringTarget held = currentId == null ? null : map.find(currentId).orElse(null);
            currentId = held == null ? null : held.id();
            return new Selection(held, Double.NaN, null, Double.NaN,
                    "time or robot pose is not finite; holding " + (held == null ? "nothing" : held.id()),
                    !Objects.equals(previousId, currentId), held != null && held.id().equals(lockedId));
        }

        boolean preferenceChanged = hasLastPreference
                && (!Objects.equals(lastPreferredGroup, q.preferredGroup)
                        || lastPreferredLevel != q.preferredLevel);
        hasLastPreference = true;
        lastPreferredGroup = q.preferredGroup;
        lastPreferredLevel = q.preferredLevel;

        List<Scored> legal = new ArrayList<>();
        int occupied = 0;
        int filteredOut = 0;
        for (ScoringTarget t : map.targets()) {
            if (!occupancy.isOpen(t.id(), nowSeconds)) {
                occupied++;
            } else if (!q.accepts(t)) {
                filteredOut++;
            } else {
                legal.add(new Scored(t, cost(t, robotPose, fieldVelocity, q)));
            }
        }
        legal.sort(BY_COST_THEN_ID);

        String note = "";

        // 1. A lock holds against cost and against the query, but not against the target being taken.
        if (lockedId != null) {
            ScoringTarget locked = map.find(lockedId).orElse(null);
            if (locked != null && occupancy.isOpen(lockedId, nowSeconds)) {
                clearPending();
                return commit(previousId, new Scored(locked, cost(locked, robotPose, fieldVelocity, q)),
                        legal, "locked on " + lockedId, true);
            }
            note = "locked target " + lockedId + " is " + whyIllegal(lockedId, nowSeconds, q)
                    + ", lock released; ";
            lockedId = null;
        }

        // 2. The operator's explicit choice wins outright when it can be scored on.
        if (q.preferredId != null) {
            Scored asked = find(legal, q.preferredId);
            if (asked != null) {
                clearPending();
                return commit(previousId, asked, legal, note + "operator chose " + q.preferredId, false);
            }
            note += "operator's choice " + q.preferredId + " is "
                    + whyIllegal(q.preferredId, nowSeconds, q) + "; ";
        }

        // 3. Nothing to choose from.
        if (legal.isEmpty()) {
            clearPending();
            currentId = null;
            String why = map.isEmpty()
                    ? "the map has no targets"
                    : "no legal target: of " + map.size() + ", " + occupied + " occupied and "
                            + filteredOut + " filtered out";
            return new Selection(null, Double.NaN, null, Double.NaN, note + why, previousId != null, false);
        }

        Scored best = legal.get(0);
        Scored current = currentId == null ? null : find(legal, currentId);

        // 4. No usable current choice: take the best now.
        if (current == null) {
            clearPending();
            String why = currentId == null
                    ? "chose " + best.target().id()
                    : currentId + " is " + whyIllegal(currentId, nowSeconds, q) + "; switched to "
                            + best.target().id();
            return commit(previousId, best, legal, note + why, false);
        }

        if (best == current) {
            clearPending();
            return commit(previousId, current, legal, note + "keeping " + currentId + ": still the best", false);
        }

        // 5. The operator moved the preference. That is a decision, not noise; do not make it wait.
        if (preferenceChanged) {
            clearPending();
            return commit(previousId, best, legal,
                    note + "operator preference changed; switched to " + best.target().id(), false);
        }

        // 6. Hysteresis. A challenger has to stay ahead by the margin for the whole dwell.
        if (pendingId != null) {
            Scored pending = find(legal, pendingId);
            if (pending == null || !(current.cost() - pending.cost() > config.switchMargin)) {
                clearPending();
            }
        }
        double advantage = current.cost() - best.cost();
        if (pendingId == null) {
            if (!(advantage > config.switchMargin)) {
                return commit(previousId, current, legal, note + "keeping " + currentId + ": "
                        + best.target().id() + " is better by " + fmt(advantage) + ", needs more than "
                        + fmt(config.switchMargin), false);
            }
            pendingId = best.target().id();
            pendingSince = nowSeconds;
        }
        if (nowSeconds < pendingSince) {
            pendingSince = nowSeconds; // the clock went backwards; start the dwell again
        }
        Scored pending = find(legal, pendingId);
        double held = nowSeconds - pendingSince;
        if (held >= config.switchDwellSeconds - EPS) {
            String why = pendingId + " better than " + currentId + " by "
                    + fmt(current.cost() - pending.cost()) + " for " + fmt(held) + " s; switched";
            clearPending();
            return commit(previousId, pending, legal, note + why, false);
        }
        return commit(previousId, current, legal, note + "keeping " + currentId + ": " + pendingId
                + " is better by " + fmt(current.cost() - pending.cost()) + " but only for " + fmt(held)
                + " of " + fmt(config.switchDwellSeconds) + " s", false);
    }

    /**
     * The driver commits: hold this target against cost, the query and the operator's preferences
     * until {@link #unlock()}. The lock is released by itself, and the reason says so, if the target
     * stops being open, because holding a robot on a target that cannot be scored on is the one
     * thing a lock must not do.
     *
     * @return false, changing nothing, when the id is not in the map
     */
    public boolean lock(String id) {
        if (!map.contains(id)) {
            return false;
        }
        lockedId = id;
        return true;
    }

    /**
     * Lock whatever is currently selected.
     *
     * @return false when nothing is selected
     */
    public boolean lockCurrent() {
        return currentId != null && lock(currentId);
    }

    /** Release the lock. The target stays selected and is defended by hysteresis as usual. */
    public void unlock() {
        lockedId = null;
    }

    public boolean isLocked() {
        return lockedId != null;
    }

    /** The target chosen by the last {@link #select}, if there was one. */
    public Optional<ScoringTarget> current() {
        return currentId == null ? Optional.empty() : map.find(currentId);
    }

    /**
     * Swap the map, for when the alliance becomes known after construction. Ids are the same on
     * both alliances, so the current choice and the lock carry over.
     */
    public void useMap(ScoringMap newMap) {
        if (newMap == null) {
            throw new IllegalArgumentException("a selector needs a map, got null");
        }
        map = newMap;
    }

    /** Forget the choice, the lock and any challenger; the next call chooses from scratch. */
    public void reset() {
        currentId = null;
        lockedId = null;
        hasLastPreference = false;
        lastPreferredGroup = null;
        lastPreferredLevel = -1;
        clearPending();
    }

    // --- internals ---------------------------------------------------------

    private Selection commit(String previousId, Scored chosen, List<Scored> legal, String reason,
            boolean locked) {
        currentId = chosen.target().id();
        Scored runnerUp = null;
        for (Scored s : legal) {
            if (!s.target().id().equals(currentId)) {
                runnerUp = s;
                break;
            }
        }
        return new Selection(chosen.target(), chosen.cost(),
                runnerUp == null ? null : runnerUp.target(),
                runnerUp == null ? Double.NaN : runnerUp.cost(),
                reason, !currentId.equals(previousId), locked);
    }

    private double cost(ScoringTarget t, Pose2d robot, Translation2d velocity, Query q) {
        Pose2d p = t.robotPose();
        double dx = p.getX() - robot.getX();
        double dy = p.getY() - robot.getY();
        double distance = Math.hypot(dx, dy);
        double turn = Math.abs(MathUtil.angleModulus(
                p.getRotation().getRadians() - robot.getRotation().getRadians()));

        double c = config.distanceWeight * distance + config.headingWeight * turn;

        if (velocity != null && config.velocityWeight > 0) {
            double vx = velocity.getX();
            double vy = velocity.getY();
            double speed = Math.hypot(vx, vy);
            if (Double.isFinite(speed) && speed > 1e-6 && distance > 1e-6) {
                double toward = (vx * dx + vy * dy) / (speed * distance);
                c -= config.velocityWeight * toward * Math.min(1.0, speed / config.velocityFullSpeed);
            }
        }

        c -= config.levelWeight * t.level();
        c -= config.valueWeight * t.value();
        if (q.preferredGroup != null && q.preferredGroup.equals(t.group())) {
            c -= config.preferredGroupBonus;
        }
        if (q.preferredLevel >= 0 && q.preferredLevel == t.level()) {
            c -= config.preferredLevelBonus;
        }
        return c;
    }

    private String whyIllegal(String id, double nowSeconds, Query q) {
        Optional<ScoringTarget> t = map.find(id);
        if (t.isEmpty()) {
            return "not in the map";
        }
        TargetOccupancy.State state = occupancy.state(id, nowSeconds);
        if (state != TargetOccupancy.State.OPEN) {
            return state.name().toLowerCase(Locale.ROOT);
        }
        return q.accepts(t.get()) ? "not available" : "filtered out by the query";
    }

    private static Scored find(List<Scored> list, String id) {
        for (Scored s : list) {
            if (s.target().id().equals(id)) {
                return s;
            }
        }
        return null;
    }

    private void clearPending() {
        pendingId = null;
        pendingSince = Double.NaN;
    }

    private static String fmt(double v) {
        return String.format(Locale.ROOT, "%.2f", v);
    }
}
