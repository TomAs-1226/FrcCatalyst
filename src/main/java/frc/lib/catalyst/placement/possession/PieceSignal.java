package frc.lib.catalyst.placement.possession;

/**
 * One source of evidence about whether a game piece is in a mechanism, sampled every loop.
 *
 * <p>Robot code usually reads a sensor as a bare boolean and acts on it the same loop. That fails in
 * three ordinary ways: a beam break chatters while a piece rolls past it, a time-of-flight sensor
 * returns a frozen or out-of-range number after its cable works loose and the robot keeps believing
 * it, and a motor's inrush current at start-up looks exactly like a piece arriving. Each kind of
 * signal here owns the filtering its sensor needs, and each can answer {@link Presence#UNKNOWN}
 * instead of guessing, so that {@link PossessionCore} can leave a broken sensor out of the vote.
 *
 * <p>A signal is fed with its kind's own {@code update} method once per loop and then read by the
 * core. It holds no hardware: every reading, and the clock, is an argument.
 *
 * <pre>{@code
 * PieceSignal.Binary beam = PieceSignal.beamBreak("intake beam", 0.04, 0.10);
 * PieceSignal.Current spike = PieceSignal.currentSpike("roller current", 25.0, 80.0, 0.5, 0.08, 0.20);
 *
 * beam.update(now, !beamBreakInput.get());
 * spike.update(now, commandedOutput, statorAmps, rollerRps);
 * }</pre>
 *
 * <p>A signal that has not been updated for {@value #STALE_AFTER_SECONDS} s reads as unknown, so a
 * signal whose update call was dropped from the loop cannot go on reporting its last answer.
 *
 * @since 2.5.0
 */
public abstract sealed class PieceSignal
        permits PieceSignal.Binary, PieceSignal.Range, PieceSignal.Current {

    /** What a signal says about the piece. */
    public enum Presence {
        /** The signal sees a piece. */
        PRESENT,
        /** The signal is healthy and sees no piece. */
        ABSENT,
        /** The signal is unhealthy, stale, or has not settled yet; it is left out of the vote. */
        UNKNOWN
    }

    /** How much a signal is allowed to decide on its own. */
    public enum Role {
        /**
         * A direct sensor that looks at the held piece. Present confirms possession by itself;
         * absent, sustained, un-confirms it.
         */
        TRUSTED,
        /** A direct sensor that only votes with its weight, in both directions. */
        SUPPORTING,
        /**
         * Evidence that exists only while the piece is arriving, such as a current spike or a stall.
         * Present counts toward acquisition while intake is commanded. Absent says nothing: the
         * current falls as soon as the piece is seated and the motor idles, so it can never
         * un-confirm a held piece.
         */
        ACQUIRE_ONLY
    }

    /** A signal not updated for this long is reported as {@link Presence#UNKNOWN}. */
    public static final double STALE_AFTER_SECONDS = 0.25;

    /** Slack for clocks built by repeatedly adding 0.02. */
    static final double EPSILON = 1e-9;

    private final String name;
    private Role role;
    private double weight;

    private Presence presence = Presence.UNKNOWN;
    private double updatedAt = Double.NaN;

    private PieceSignal(String name, Role role, double weight) {
        if (name == null || name.isBlank()) {
            throw new IllegalArgumentException("a piece signal needs a name, got '" + name + "'");
        }
        this.name = name;
        setRole(role, weight);
    }

    // ------------------------------------------------------------------ factories

    /**
     * A beam break or any other boolean sensor that looks directly at the piece. Trusted, weight 1.
     *
     * @param riseSeconds how long it must read blocked before the piece counts as present
     * @param fallSeconds how long it must read clear before the piece counts as absent
     */
    public static Binary beamBreak(String name, double riseSeconds, double fallSeconds) {
        return new Binary(name, Role.TRUSTED, 1.0, riseSeconds, fallSeconds);
    }

    /**
     * A mechanism's own stall flag, for example a claw that closed on something. Acquire-only,
     * weight 0.6: a stall proves something stopped the motor, not that it is still there.
     *
     * @param debounceSeconds how long the stall must persist before it counts
     */
    public static Binary stall(String name, double debounceSeconds) {
        return new Binary(name, Role.ACQUIRE_ONLY, 0.6, debounceSeconds, 0.0);
    }

    /**
     * A distance sensor (time-of-flight, CANrange) pointed at where the piece sits. Trusted,
     * weight 1. The piece is present once the distance falls below {@code presentBelowMeters} and
     * stays present until it rises above {@code presentBelowMeters + hysteresisMeters}.
     *
     * <p>Defaults, changeable on the returned signal: valid range 0 to 4 m, maximum age 0.1 s,
     * debounce 0.04 s to appear and 0.08 s to disappear.
     */
    public static Range distance(String name, double presentBelowMeters, double hysteresisMeters) {
        return new Range(name, presentBelowMeters, hysteresisMeters);
    }

    /**
     * Sensorless detection from a roller motor: the piece is arriving when the current is above
     * {@code thresholdAmps} while the motor is commanded to run and its speed has dipped below
     * {@code dipFraction} of {@code freeSpeed}, for {@code debounceSeconds}. Acquire-only,
     * weight 0.6.
     *
     * <p>Current alone is not enough, which is why the speed dip is required: a motor starting from
     * rest draws its stall current for a few loops with nothing in the intake. That inrush also has
     * a low speed, so the signal additionally ignores everything for {@code blankingSeconds} after
     * the command goes from stopped to running or changes direction.
     *
     * @param thresholdAmps   stator current that a loaded roller exceeds and a free one does not
     * @param freeSpeed       the roller's measured speed at the intake command with no piece, in
     *                        whatever unit {@link Current#update} is given
     * @param dipFraction     fraction of {@code freeSpeed} the roller falls below when loaded, 0..1
     * @param debounceSeconds how long current and dip must persist together
     * @param blankingSeconds how long after the motor is commanded on to ignore both
     */
    public static Current currentSpike(String name, double thresholdAmps, double freeSpeed,
            double dipFraction, double debounceSeconds, double blankingSeconds) {
        return new Current(name, thresholdAmps, freeSpeed, dipFraction, debounceSeconds,
                blankingSeconds);
    }

    // ------------------------------------------------------------------ shared surface

    /** The name used in reasons and telemetry. */
    public final String name() {
        return name;
    }

    /** How much this signal may decide on its own. */
    public final Role role() {
        return role;
    }

    /** This signal's share of the weighted vote, greater than 0 and at most 1. */
    public final double weight() {
        return weight;
    }

    /**
     * What this signal says now. Unknown when it is unhealthy, has not settled, or was last updated
     * more than {@value #STALE_AFTER_SECONDS} s before {@code nowSeconds}.
     */
    public final Presence presence(double nowSeconds) {
        if (Double.isNaN(updatedAt) || nowSeconds - updatedAt > STALE_AFTER_SECONDS + EPSILON) {
            return Presence.UNKNOWN;
        }
        return presence;
    }

    final void setRole(Role newRole, double newWeight) {
        if (newRole == null) {
            throw new IllegalArgumentException("signal '" + name + "' needs a role, got null");
        }
        if (!(newWeight > 0.0 && newWeight <= 1.0)) {
            throw new IllegalArgumentException(
                    "signal '" + name + "' weight must be in (0, 1], got " + newWeight);
        }
        this.role = newRole;
        this.weight = newWeight;
    }

    final void publish(double nowSeconds, Presence value) {
        updatedAt = nowSeconds;
        presence = value;
    }

    static double requireNonNegative(String what, double value) {
        if (!(value >= 0.0) || Double.isInfinite(value)) {
            throw new IllegalArgumentException(what + " must be finite and >= 0, got " + value);
        }
        return value;
    }

    static double requirePositive(String what, double value) {
        if (!(value > 0.0) || Double.isInfinite(value)) {
            throw new IllegalArgumentException(what + " must be finite and > 0, got " + value);
        }
        return value;
    }

    // ------------------------------------------------------------------ debounce

    /**
     * Asymmetric debounce that starts, and restarts after any unhealthy sample, at unknown: a
     * sensor coming back from a dropout has to hold a value for its debounce time before that value
     * is believed.
     */
    static final class Debounce {
        private final double riseSeconds;
        private final double fallSeconds;
        private Presence stable = Presence.UNKNOWN;
        private boolean candidate;
        private double candidateSince = Double.NaN;

        Debounce(double riseSeconds, double fallSeconds) {
            this.riseSeconds = riseSeconds;
            this.fallSeconds = fallSeconds;
        }

        Presence sample(double nowSeconds, boolean raw) {
            Presence rawPresence = raw ? Presence.PRESENT : Presence.ABSENT;
            if (stable == rawPresence) {
                candidateSince = Double.NaN;
                return stable;
            }
            if (Double.isNaN(candidateSince) || candidate != raw) {
                candidate = raw;
                candidateSince = nowSeconds;
            }
            if (nowSeconds - candidateSince >= (raw ? riseSeconds : fallSeconds) - EPSILON) {
                stable = rawPresence;
                candidateSince = Double.NaN;
            }
            return stable;
        }

        void reset() {
            stable = Presence.UNKNOWN;
            candidateSince = Double.NaN;
        }
    }

    // ------------------------------------------------------------------ kinds

    /** A boolean signal: a beam break, a limit switch, or a mechanism's stall flag. */
    public static final class Binary extends PieceSignal {
        private final Debounce debounce;

        private Binary(String name, Role role, double weight, double riseSeconds,
                double fallSeconds) {
            super(name, role, weight);
            this.debounce = new Debounce(
                    requireNonNegative("signal '" + name + "' rise debounce seconds", riseSeconds),
                    requireNonNegative("signal '" + name + "' fall debounce seconds", fallSeconds));
        }

        /** Change the role and weight; returns this signal. */
        public Binary as(Role role, double weight) {
            setRole(role, weight);
            return this;
        }

        /**
         * Sample a healthy sensor.
         *
         * @param active true when the sensor sees a piece, already inverted if the input is
         *               active-low
         */
        public void update(double nowSeconds, boolean active) {
            update(nowSeconds, active, true);
        }

        /**
         * Sample a sensor that can report its own health, for example a CAN device's connected
         * flag. An unhealthy sample makes the signal unknown and restarts its debounce.
         */
        public void update(double nowSeconds, boolean active, boolean healthy) {
            if (!healthy) {
                debounce.reset();
                publish(nowSeconds, Presence.UNKNOWN);
                return;
            }
            publish(nowSeconds, debounce.sample(nowSeconds, active));
        }
    }

    /** A distance signal; see {@link PieceSignal#distance}. */
    public static final class Range extends PieceSignal {
        private final double presentBelowMeters;
        private final double hysteresisMeters;
        private double minValidMeters = 0.0;
        private double maxValidMeters = 4.0;
        private double maxAgeSeconds = 0.1;
        private Debounce debounce = new Debounce(0.04, 0.08);

        private boolean near;
        private double newestValidAt = Double.NaN;

        private Range(String name, double presentBelowMeters, double hysteresisMeters) {
            super(name, Role.TRUSTED, 1.0);
            this.presentBelowMeters = requirePositive(
                    "signal '" + name + "' present-below distance", presentBelowMeters);
            this.hysteresisMeters = requireNonNegative(
                    "signal '" + name + "' hysteresis", hysteresisMeters);
        }

        /** Change the role and weight; returns this signal. */
        public Range as(Role role, double weight) {
            setRole(role, weight);
            return this;
        }

        /**
         * Readings outside this range are rejected as invalid rather than taken as "far away".
         * Make the maximum large enough to include what the sensor reads with no piece.
         */
        public Range validRange(double minMeters, double maxMeters) {
            requireNonNegative("signal '" + name() + "' minimum valid distance", minMeters);
            if (!(maxMeters > minMeters) || Double.isInfinite(maxMeters)) {
                throw new IllegalArgumentException("signal '" + name()
                        + "' valid range must have max > min, got " + minMeters + " to " + maxMeters);
            }
            this.minValidMeters = minMeters;
            this.maxValidMeters = maxMeters;
            return this;
        }

        /** How old the newest valid reading may be before the signal becomes unknown. */
        public Range maxAge(double seconds) {
            this.maxAgeSeconds = requireNonNegative("signal '" + name() + "' max age", seconds);
            return this;
        }

        /** Debounce times to appear and to disappear. Restarts the debounce. */
        public Range debounce(double riseSeconds, double fallSeconds) {
            this.debounce = new Debounce(
                    requireNonNegative("signal '" + name() + "' rise debounce seconds", riseSeconds),
                    requireNonNegative("signal '" + name() + "' fall debounce seconds", fallSeconds));
            return this;
        }

        /** Sample a reading taken this loop. Pass NaN when the sensor flags it invalid. */
        public void update(double nowSeconds, double distanceMeters) {
            update(nowSeconds, distanceMeters, nowSeconds);
        }

        /**
         * Sample a reading with the time the sensor took it.
         *
         * <p>The signal is only as good as its newest valid reading. A NaN, infinite or
         * out-of-range distance is not a reading at all, so one bad frame changes nothing; but once
         * the newest valid reading is older than the maximum age - bad frames in a row, or a
         * disconnected sensor repeating one timestamp - the signal becomes unknown. A reading whose
         * timestamp is not newer than the newest one already seen is a repeat and is ignored.
         *
         * @param distanceMeters    the measured distance, NaN if the sensor flags it invalid
         * @param measuredAtSeconds when the sensor took it, on the same clock as {@code nowSeconds}
         */
        public void update(double nowSeconds, double distanceMeters, double measuredAtSeconds) {
            boolean valid = Double.isFinite(distanceMeters) && Double.isFinite(measuredAtSeconds)
                    && distanceMeters >= minValidMeters && distanceMeters <= maxValidMeters;
            if (valid && (Double.isNaN(newestValidAt) || measuredAtSeconds > newestValidAt)) {
                newestValidAt = measuredAtSeconds;
                if (distanceMeters < presentBelowMeters) {
                    near = true;
                } else if (distanceMeters > presentBelowMeters + hysteresisMeters) {
                    near = false;
                }
            }
            if (Double.isNaN(newestValidAt)
                    || nowSeconds - newestValidAt > maxAgeSeconds + EPSILON) {
                debounce.reset();
                publish(nowSeconds, Presence.UNKNOWN);
                return;
            }
            publish(nowSeconds, debounce.sample(nowSeconds, near));
        }
    }

    /** A sensorless current-and-speed-dip signal; see {@link PieceSignal#currentSpike}. */
    public static final class Current extends PieceSignal {
        /** Commands smaller than this count as the motor being off. */
        private static final double COMMAND_DEADBAND = 1e-3;

        private final double thresholdAmps;
        private final double dipSpeed;
        private final double blankingSeconds;
        private final Debounce debounce;

        private double lastDirection;
        private double runningSince = Double.NaN;

        private Current(String name, double thresholdAmps, double freeSpeed, double dipFraction,
                double debounceSeconds, double blankingSeconds) {
            super(name, Role.ACQUIRE_ONLY, 0.6);
            this.thresholdAmps = requirePositive(
                    "signal '" + name + "' current threshold", thresholdAmps);
            requirePositive("signal '" + name + "' free speed", freeSpeed);
            if (!(dipFraction > 0.0 && dipFraction < 1.0)) {
                throw new IllegalArgumentException("signal '" + name
                        + "' dip fraction must be in (0, 1), got " + dipFraction);
            }
            this.dipSpeed = freeSpeed * dipFraction;
            this.blankingSeconds = requireNonNegative(
                    "signal '" + name + "' blanking seconds", blankingSeconds);
            this.debounce = new Debounce(
                    requireNonNegative("signal '" + name + "' debounce seconds", debounceSeconds),
                    0.0);
        }

        /** Change the role and weight; returns this signal. */
        public Current as(Role role, double weight) {
            setRole(role, weight);
            return this;
        }

        /**
         * Sample the motor.
         *
         * @param commandedOutput what the motor is told to do, in any unit; zero means stopped and
         *                        the sign is the direction
         * @param currentAmps     stator current; the sign is ignored
         * @param measuredSpeed   measured roller speed in the unit {@code freeSpeed} was given in;
         *                        the sign is ignored
         */
        public void update(double nowSeconds, double commandedOutput, double currentAmps,
                double measuredSpeed) {
            if (!Double.isFinite(commandedOutput) || !Double.isFinite(currentAmps)
                    || !Double.isFinite(measuredSpeed)) {
                debounce.reset();
                lastDirection = 0.0;
                runningSince = Double.NaN;
                publish(nowSeconds, Presence.UNKNOWN);
                return;
            }
            double direction = Math.abs(commandedOutput) < COMMAND_DEADBAND
                    ? 0.0 : Math.signum(commandedOutput);
            if (direction != lastDirection) {
                runningSince = direction == 0.0 ? Double.NaN : nowSeconds;
                lastDirection = direction;
            }
            boolean blanked = direction == 0.0
                    || nowSeconds - runningSince < blankingSeconds - EPSILON;
            boolean loaded = !blanked && Math.abs(currentAmps) > thresholdAmps
                    && Math.abs(measuredSpeed) < dipSpeed;
            publish(nowSeconds, debounce.sample(nowSeconds, loaded));
        }
    }
}
