package frc.lib.catalyst.placement.possession;

/**
 * Sequences the transfer of a game piece from one mechanism (the giver) to another (the receiver).
 *
 * <p>The usual handoff is two commands run for a fixed time: the intake feeds out, the claw feeds
 * in, and after half a second the code assumes it worked. When it did not, the robot finds out at
 * the scoring position. The piece was pushed out of an intake whose arm had not arrived and fell on
 * the floor; or it wedged between the two and both sensors still read "holding", so neither
 * mechanism would let go or move; or the receiver never gripped it and the giver, already stopped,
 * let it roll away.
 *
 * <p>This sequences the transfer from what is actually observed each loop - who holds the piece and
 * who is in position - and never from elapsed time alone:
 *
 * <ul>
 *   <li>{@code POSITIONING}: both hold still until both are in position.
 *   <li>{@code TRANSFERRING}: giver feeds out, receiver feeds in. Only ever commanded on a loop in
 *       which both are in position; if either leaves, it goes back to positioning.
 *   <li>{@code CONFIRMING}: the receiver has the piece. It is done only when the receiver holds
 *       <em>and</em> the giver is empty, continuously, for {@code confirmDwellSeconds}.
 *   <li>{@code RESEATING}: an attempt failed and retries remain, so both briefly run backwards to
 *       pull the piece back into the giver before trying again.
 * </ul>
 *
 * <p>It ends in {@code DONE} or in a named failure: {@code TIMED_OUT}, {@code JAMMED} (both report
 * holding for {@code jamSeconds}: the piece is bridging the gap), {@code PIECE_LOST} (neither holds
 * for {@code gapSeconds}) or {@code ABORTED}. Time spent in each phase is added up per attempt, so
 * flickering inputs cannot restart a timeout and every handoff ends. After any ending, and before
 * any start, the actions returned are the passive ones: hold what you hold, stop if you hold
 * nothing.
 *
 * <p>All state is here and every input is an argument, including the clock. The two mechanisms are
 * known only as four booleans, typically {@link Possession#holding()} from each one's
 * {@link PossessionCore}.
 *
 * @since 2.5.0
 */
public final class HandoffCore {

    /** Where the handoff is. */
    public enum Phase {
        /** Not started. */
        IDLE,
        /** Waiting for both mechanisms to reach their handoff positions. */
        POSITIONING,
        /** Feeding the piece across. */
        TRANSFERRING,
        /** The receiver has it; waiting for the giver to be empty and the grip to last. */
        CONFIRMING,
        /** Running backwards briefly before another attempt. */
        RESEATING,
        /** The receiver holds the piece and the giver is empty. */
        DONE,
        /** A phase ran out of time and no retries remain. */
        TIMED_OUT,
        /** Neither mechanism holds the piece any more. */
        PIECE_LOST,
        /** Both report holding: the piece is stuck across the gap, and no retries remain. */
        JAMMED,
        /** {@link HandoffCore#abort()} was called. */
        ABORTED
    }

    /** What one mechanism should do this loop. */
    public enum Action {
        /** Keep gripping the piece without moving it. */
        HOLD,
        /** Giver: push the piece toward the receiver. */
        FEED_OUT,
        /** Receiver: pull the piece in from the giver. */
        FEED_IN,
        /** Run opposite to your handoff direction, moving the piece back toward the giver. */
        REVERSE,
        /** Motor off; there is nothing to hold. */
        STOP
    }

    /**
     * What to command this loop.
     *
     * @param phase    where the handoff is
     * @param giver    what the giver should do
     * @param receiver what the receiver should do
     * @param attempt  which attempt this is, from 1; 0 before the first start
     * @param reason   a short human-readable explanation, published as telemetry
     */
    public record Step(Phase phase, Action giver, Action receiver, int attempt, String reason) {

        /** True once the handoff has ended, well or badly. */
        public boolean finished() {
            return succeeded() || failed();
        }

        /** True when the receiver holds the piece and the giver is empty. */
        public boolean succeeded() {
            return phase == Phase.DONE;
        }

        /** True when the handoff ended any other way. */
        public boolean failed() {
            return phase == Phase.TIMED_OUT || phase == Phase.PIECE_LOST || phase == Phase.JAMMED
                    || phase == Phase.ABORTED;
        }
    }

    /**
     * Times are per attempt and count only loops spent in that phase.
     *
     * @param positionTimeoutSeconds how long to wait for both to be in position; not retried
     * @param transferTimeoutSeconds how long to feed before the receiver must report holding
     * @param confirmTimeoutSeconds  how long the receiver may hold without the handoff completing
     * @param confirmDwellSeconds    how long "receiver holds, giver empty" must last to be done
     * @param jamSeconds             how long both may report holding before it is a jam
     * @param gapSeconds             how long neither may report holding before the piece is lost;
     *                               covers the moment the piece is between the two sensors
     * @param reseatSeconds          how long to run backwards before a retry
     * @param maxRetries             automatic retries after the first attempt; 0 disables them
     */
    public record Config(double positionTimeoutSeconds, double transferTimeoutSeconds,
            double confirmTimeoutSeconds, double confirmDwellSeconds, double jamSeconds,
            double gapSeconds, double reseatSeconds, int maxRetries) {

        public Config {
            PieceSignal.requirePositive("position timeout seconds", positionTimeoutSeconds);
            PieceSignal.requirePositive("transfer timeout seconds", transferTimeoutSeconds);
            PieceSignal.requirePositive("confirm timeout seconds", confirmTimeoutSeconds);
            PieceSignal.requireNonNegative("confirm dwell seconds", confirmDwellSeconds);
            PieceSignal.requirePositive("jam seconds", jamSeconds);
            PieceSignal.requireNonNegative("gap seconds", gapSeconds);
            PieceSignal.requireNonNegative("reseat seconds", reseatSeconds);
            if (maxRetries < 0) {
                throw new IllegalArgumentException("max retries must be >= 0, got " + maxRetries);
            }
            if (confirmDwellSeconds >= confirmTimeoutSeconds) {
                throw new IllegalArgumentException("confirm dwell (" + confirmDwellSeconds
                        + "s) must be shorter than the confirm timeout (" + confirmTimeoutSeconds
                        + "s), or no handoff could ever finish");
            }
        }

        /**
         * Position 2 s, transfer 1 s, confirm within 1 s after a 0.1 s dwell, jam after 0.4 s, lost
         * after 0.2 s, reseat for 0.15 s, one retry.
         */
        public static Config defaults() {
            return new Config(2.0, 1.0, 1.0, 0.10, 0.4, 0.2, 0.15, 1);
        }

        /** These settings with different timeouts for positioning, transferring and confirming. */
        public Config withTimeouts(double positionSeconds, double transferSeconds, double confirmSeconds) {
            return new Config(positionSeconds, transferSeconds, confirmSeconds, confirmDwellSeconds, jamSeconds, gapSeconds, reseatSeconds, maxRetries);
        }

        /** These settings with a different time the receiver must hold alone before it counts. */
        public Config withConfirmDwell(double seconds) {
            return new Config(positionTimeoutSeconds, transferTimeoutSeconds, confirmTimeoutSeconds, seconds, jamSeconds, gapSeconds, reseatSeconds, maxRetries);
        }

        /** These settings with a different time both may report holding before it is a jam. */
        public Config withJamAfter(double seconds) {
            return new Config(positionTimeoutSeconds, transferTimeoutSeconds, confirmTimeoutSeconds, confirmDwellSeconds, seconds, gapSeconds, reseatSeconds, maxRetries);
        }

        /** These settings with a different time neither may report holding before the piece is lost. */
        public Config withLostAfter(double seconds) {
            return new Config(positionTimeoutSeconds, transferTimeoutSeconds, confirmTimeoutSeconds, confirmDwellSeconds, jamSeconds, seconds, reseatSeconds, maxRetries);
        }

        /** These settings with a different re-seat: how long to reverse, and how many times to try. */
        public Config withReseat(double seconds, int retries) {
            return new Config(positionTimeoutSeconds, transferTimeoutSeconds, confirmTimeoutSeconds, confirmDwellSeconds, jamSeconds, gapSeconds, seconds, retries);
        }
    }

    private static final double EPSILON = PieceSignal.EPSILON;

    private final Config config;

    private Phase phase = Phase.IDLE;
    private int attempt;
    private String reason = "idle";
    private double lastNow = Double.NaN;

    // Time spent per phase in this attempt. Accumulated rather than measured from phase entry, so
    // an input that flickers a phase in and out cannot keep resetting its timeout.
    private double positionSpent;
    private double transferSpent;
    private double confirmSpent;
    private double reseatSpent;
    // Continuous conditions; these do reset when the condition breaks.
    private double neitherFor;
    private double bothFor;
    private double settledFor;

    /** A handoff with {@link Config#defaults()}. */
    public HandoffCore() {
        this(Config.defaults());
    }

    public HandoffCore(Config config) {
        if (config == null) {
            throw new IllegalArgumentException("handoff needs a config, got null");
        }
        this.config = config;
    }

    /**
     * Begin a handoff. Ignored while one is running.
     *
     * @return true if a handoff was started, false if one was already in progress
     */
    public boolean start() {
        if (active()) {
            return false;
        }
        attempt = 1;
        beginAttempt();
        // Whatever time passed before this start belongs to no phase.
        lastNow = Double.NaN;
        reason = "started";
        return true;
    }

    /**
     * Stop now. From the next {@link #update} on, only passive actions are returned. Does nothing
     * unless a handoff is running.
     */
    public void abort() {
        if (active()) {
            phase = Phase.ABORTED;
            reason = "aborted on attempt " + attempt;
        }
    }

    /** Forget everything and return to {@link Phase#IDLE}, whatever was happening. */
    public void reset() {
        phase = Phase.IDLE;
        attempt = 0;
        reason = "idle";
    }

    /** The phase as of the last call. */
    public Phase phase() {
        return phase;
    }

    /**
     * Advance the handoff and say what to command this loop.
     *
     * @param nowSeconds         monotonic seconds
     * @param giverHolds         the giver has the piece
     * @param receiverHolds      the receiver has the piece
     * @param giverInPosition    the giver is where the handoff happens
     * @param receiverInPosition the receiver is where the handoff happens
     */
    public Step update(double nowSeconds, boolean giverHolds, boolean receiverHolds,
            boolean giverInPosition, boolean receiverInPosition) {
        double dt = Double.isNaN(lastNow) ? 0.0 : Math.max(0.0, nowSeconds - lastNow);
        lastNow = nowSeconds;
        boolean inPosition = giverInPosition && receiverInPosition;

        if (active()) {
            // Charge the loop that just ended to the phase it was spent in.
            switch (phase) {
                case POSITIONING -> positionSpent += dt;
                case TRANSFERRING -> transferSpent += dt;
                case CONFIRMING -> confirmSpent += dt;
                case RESEATING -> reseatSpent += dt;
                default -> { }
            }
            neitherFor = !giverHolds && !receiverHolds ? neitherFor + dt : 0.0;
            boolean confirming = phase == Phase.CONFIRMING;
            bothFor = confirming && giverHolds && receiverHolds ? bothFor + dt : 0.0;
            settledFor = confirming && receiverHolds && !giverHolds ? settledFor + dt : 0.0;
            advance(giverHolds, receiverHolds, inPosition);
        }

        // Actions come from the phase as it stands now, so a feed is never commanded on a loop
        // whose inputs do not allow it.
        Action passiveGiver = giverHolds ? Action.HOLD : Action.STOP;
        Action passiveReceiver = receiverHolds ? Action.HOLD : Action.STOP;
        Action giver = passiveGiver;
        Action receiver = passiveReceiver;
        if (inPosition) {
            if (phase == Phase.TRANSFERRING || (phase == Phase.CONFIRMING && giverHolds)) {
                // Confirming with the giver still holding is a piece part-way across: keep it moving.
                giver = Action.FEED_OUT;
                receiver = Action.FEED_IN;
            } else if (phase == Phase.RESEATING) {
                giver = Action.REVERSE;
                receiver = Action.REVERSE;
            }
        }
        return new Step(phase, giver, receiver, attempt, reason);
    }

    private void advance(boolean giverHolds, boolean receiverHolds, boolean inPosition) {
        if (phase == Phase.RESEATING) {
            if (reseatSpent >= config.reseatSeconds() - EPSILON) {
                attempt++;
                beginAttempt();
                reason = "re-seated, attempt " + attempt;
            }
            return;
        }

        // Timeouts are checked before any transition out of the phase, so inputs that flicker the
        // phase away every loop cannot dodge them.
        if (phase == Phase.TRANSFERRING
                && transferSpent >= config.transferTimeoutSeconds() - EPSILON) {
            fail(Phase.TIMED_OUT, String.format(
                    "receiver never held the piece in %.2fs of feeding", transferSpent));
            return;
        }
        if (phase == Phase.TRANSFERRING && !inPosition) {
            // The phase is never TRANSFERRING on a loop that is out of position.
            phase = Phase.POSITIONING;
            reason = "left position, feed paused";
        }

        if (!giverHolds && !receiverHolds) {
            if (neitherFor >= config.gapSeconds() - EPSILON) {
                phase = Phase.PIECE_LOST;
                reason = String.format("neither mechanism has held the piece for %.2fs", neitherFor);
            } else {
                reason = "piece between sensors";
            }
            return;
        }

        switch (phase) {
            case POSITIONING -> {
                if (receiverHolds && !giverHolds) {
                    phase = Phase.CONFIRMING;
                    reason = "receiver already holds, confirming";
                } else if (positionSpent >= config.positionTimeoutSeconds() - EPSILON) {
                    phase = Phase.TIMED_OUT;
                    reason = String.format("not in position after %.2fs", positionSpent);
                } else if (inPosition) {
                    phase = Phase.TRANSFERRING;
                    reason = "both in position, feeding";
                } else {
                    reason = "waiting for position";
                }
            }
            case TRANSFERRING -> {
                if (receiverHolds) {
                    phase = Phase.CONFIRMING;
                    reason = "receiver holds, confirming";
                } else {
                    reason = "feeding";
                }
            }
            case CONFIRMING -> {
                if (receiverHolds && !giverHolds
                        && settledFor >= config.confirmDwellSeconds() - EPSILON) {
                    phase = Phase.DONE;
                    reason = "receiver holds, giver empty";
                } else if (receiverHolds && giverHolds && bothFor >= config.jamSeconds() - EPSILON) {
                    fail(Phase.JAMMED, String.format("both held the piece for %.2fs", bothFor));
                } else if (confirmSpent >= config.confirmTimeoutSeconds() - EPSILON) {
                    fail(Phase.TIMED_OUT, String.format(
                            "handoff not confirmed after %.2fs", confirmSpent));
                } else if (!receiverHolds) {
                    phase = inPosition ? Phase.TRANSFERRING : Phase.POSITIONING;
                    reason = inPosition
                            ? "receiver let go, feeding again"
                            : "receiver let go and position lost";
                } else {
                    reason = giverHolds ? "piece part-way across" : "confirming the receiver's grip";
                }
            }
            default -> { }
        }
    }

    /** An attempt failed: re-seat and go again if retries remain, otherwise end with the outcome. */
    private void fail(Phase outcome, String why) {
        if (attempt <= config.maxRetries()) {
            phase = Phase.RESEATING;
            reseatSpent = 0.0;
            reason = "attempt " + attempt + " failed (" + why + "), re-seating";
        } else {
            phase = outcome;
            reason = why + ", gave up after " + attempt + (attempt == 1 ? " attempt" : " attempts");
        }
    }

    private void beginAttempt() {
        phase = Phase.POSITIONING;
        positionSpent = 0.0;
        transferSpent = 0.0;
        confirmSpent = 0.0;
        reseatSpent = 0.0;
        neitherFor = 0.0;
        bothFor = 0.0;
        settledFor = 0.0;
    }

    private boolean active() {
        return phase == Phase.POSITIONING || phase == Phase.TRANSFERRING
                || phase == Phase.CONFIRMING || phase == Phase.RESEATING;
    }
}
