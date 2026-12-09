package frc.lib.catalyst.placement.possession;

import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.placement.possession.PieceSignal.Presence;
import frc.lib.catalyst.placement.possession.PieceSignal.Role;
import frc.lib.catalyst.placement.possession.Possession.State;

/**
 * Whether a mechanism is holding a game piece, fused from any number of {@link PieceSignal}s.
 *
 * <p>Reading one sensor as "has piece" goes wrong in ways that cost matches. A sensorless intake
 * detects the piece by its current spike, then forgets it a moment later when the piece seats and
 * the current falls, so the robot drives to the scoring position believing it is empty. A beam
 * break that loses its cable reads "clear" and the robot throws away a piece it is holding. And
 * when a piece really is knocked out, nothing distinguishes that from having scored it, so the
 * autonomous routine carries on scoring air.
 *
 * <p>The rules, in the order they are applied each loop:
 *
 * <ul>
 *   <li><b>Unknown signals do not vote.</b> If <em>every</em> signal is unknown the state is
 *       retained and the result is flagged {@code degraded}.
 *   <li><b>Confirming.</b> A piece becomes {@code HELD} when a {@link Role#TRUSTED} signal sees it
 *       and no trusted signal denies it (at once: the signal has its own debounce), or when the
 *       weighted share of evidence saying "present" stays at or above {@code confirmThreshold} for
 *       {@code confirmDwellSeconds}. Until then, any evidence at all is {@code ACQUIRING}.
 *   <li><b>Sensorless evidence only arrives.</b> An {@link Role#ACQUIRE_ONLY} signal counts as
 *       "present" only while {@link #commandIntake()} is in force, so a current spike during an
 *       eject is not a pickup; and its "absent" is never counted, so by itself it can confirm a
 *       piece but can never un-confirm one. Possession is then remembered until a release is
 *       commanded or a direct sensor says otherwise.
 *   <li><b>Dropping.</b> A {@code HELD} piece becomes {@code LOST} when a trusted signal says
 *       absent with none saying present, or the weighted share saying "present" falls to
 *       {@code 1 - confirmThreshold} or below, for {@code absentDwellSeconds}. {@code LOST} is
 *       latched, with its time and reason, until {@link #acknowledgeLoss()}, {@link #seed} or a
 *       new confirmation.
 *   <li><b>Releasing.</b> {@link #commandRelease()} is the only way from {@code HELD} to
 *       {@code EMPTY} that is not a drop. The piece is gone once direct sensors say so for
 *       {@code absentDwellSeconds}, or, when no direct sensor can speak, after
 *       {@code releaseSeconds} of ejecting. A release withdrawn before then puts the piece back.
 * </ul>
 *
 * <p>All state is here and every input is an argument or a signal the caller updated, so a whole
 * match can be exercised in a unit test with a made-up clock. Nothing here touches hardware, the
 * scheduler or NetworkTables.
 *
 * @since 2.5.0
 */
public final class PossessionCore {

    /**
     * @param confirmThreshold    weighted share of "present" evidence needed to confirm, above 0.5
     *                            and at most 1; the share needed to un-confirm is its mirror image
     * @param confirmDwellSeconds how long weighted evidence must stay above the threshold
     * @param absentDwellSeconds  how long direct sensors must say "gone" before a held piece is
     *                            declared dropped, or a releasing one released
     * @param releaseSeconds      how long an eject takes when no direct sensor can watch it leave
     */
    public record Config(double confirmThreshold, double confirmDwellSeconds,
            double absentDwellSeconds, double releaseSeconds) {

        public Config {
            if (!(confirmThreshold > 0.5 && confirmThreshold <= 1.0)) {
                throw new IllegalArgumentException(
                        "confirm threshold must be in (0.5, 1], got " + confirmThreshold);
            }
            PieceSignal.requireNonNegative("confirm dwell seconds", confirmDwellSeconds);
            PieceSignal.requireNonNegative("absent dwell seconds", absentDwellSeconds);
            PieceSignal.requireNonNegative("release seconds", releaseSeconds);
        }

        /** Threshold 0.6, confirm after 0.06 s, gone after 0.10 s, blind release takes 0.5 s. */
        public static Config defaults() {
            return new Config(0.6, 0.06, 0.10, 0.5);
        }

        /** These settings with a different share of weighted evidence needed to confirm a piece. */
        public Config withConfirmThreshold(double threshold) {
            return new Config(threshold, confirmDwellSeconds, absentDwellSeconds, releaseSeconds);
        }

        /** These settings with different dwell times for confirming a piece and for calling it gone. */
        public Config withDwell(double confirmSeconds, double absentSeconds) {
            return new Config(confirmThreshold, confirmSeconds, absentSeconds, releaseSeconds);
        }

        /** These settings with a different time a release takes when no sensor can watch it. */
        public Config withBlindRelease(double seconds) {
            return new Config(confirmThreshold, confirmDwellSeconds, absentDwellSeconds, seconds);
        }
    }

    private enum Intent { IDLE, INTAKE, RELEASE }

    private static final double EPSILON = PieceSignal.EPSILON;

    private final Config config;
    private final PieceSignal[] signals;

    private State state = State.EMPTY;
    private double stateSince = Double.NaN;
    private Intent intent = Intent.IDLE;

    private double presentSince = Double.NaN;
    private double absentSince = Double.NaN;
    /** While releasing: since when no direct sensor has been able to watch the piece. */
    private double blindSince = Double.NaN;
    private boolean heldBeforeRelease;

    private int acquisitions;
    private int drops;
    private double lastDropSeconds = Double.NaN;
    private String lostReason = "";

    /** The telemetry keys, built once by {@link #publishAs}; null while this core publishes nothing. */
    private String[] keys;

    /** A core with {@link Config#defaults()}. */
    public PossessionCore(PieceSignal... signals) {
        this(Config.defaults(), signals);
    }

    /**
     * @param config  the thresholds and dwell times
     * @param signals the evidence to fuse; at least one, none null, each updated by the caller
     *                before {@link #update} every loop
     */
    public PossessionCore(Config config, PieceSignal... signals) {
        if (config == null) {
            throw new IllegalArgumentException("possession needs a config, got null");
        }
        if (signals == null || signals.length == 0) {
            throw new IllegalArgumentException("possession needs at least one signal, got none");
        }
        for (int i = 0; i < signals.length; i++) {
            if (signals[i] == null) {
                throw new IllegalArgumentException("possession signal " + i + " is null");
            }
        }
        this.config = config;
        this.signals = signals.clone();
    }

    // ------------------------------------------------------------------ telemetry

    /**
     * Publish every decision under {@code /Catalyst/Possession/<name>/}: {@code State},
     * {@code Holding}, {@code Confidence}, {@code Degraded}, {@code Reason}, {@code SecondsInState},
     * {@code Acquisitions} and {@code Drops}, written by each {@link #update}.
     *
     * <p>Off unless asked, so the core stays pure logic in tests. The Catalyst Linux handheld lists
     * every child of {@code Possession/} and shows what each mechanism holds, and a {@code LOST}
     * piece is the one thing a pit crew most wants to see between matches. The key names are API.
     *
     * @param name the mechanism's name, such as {@code "Intake"}; not blank and without {@code /}
     * @return this core
     */
    public PossessionCore publishAs(String name) {
        if (name == null || name.isBlank() || name.contains("/")) {
            throw new IllegalArgumentException("possession needs a plain name to publish under, got \"" + name + "\"");
        }
        String base = "Possession/" + name.strip() + "/";
        keys = new String[] {base + "State", base + "Holding", base + "Confidence", base + "Degraded",
                base + "Reason", base + "SecondsInState", base + "Acquisitions", base + "Drops"};
        return this;
    }

    private void publish(Possession p) {
        CatalystLog.log(keys[0], p.state().name());
        CatalystLog.log(keys[1], p.holding());
        CatalystLog.log(keys[2], p.confidence());
        CatalystLog.log(keys[3], p.degraded());
        CatalystLog.log(keys[4], p.reason());
        CatalystLog.log(keys[5], p.secondsInState());
        CatalystLog.log(keys[6], (long) p.acquisitions());
        CatalystLog.log(keys[7], (long) p.drops());
    }

    // ------------------------------------------------------------------ intents

    /**
     * The mechanism is trying to take a piece in. Stays in force until another intent replaces it.
     * Only while this is in force does sensorless evidence count.
     */
    public void commandIntake() {
        intent = Intent.INTAKE;
    }

    /**
     * The mechanism is ejecting, scoring or handing its piece away. Stays in force until another
     * intent replaces it; a piece that disappears meanwhile is released, not dropped.
     */
    public void commandRelease() {
        intent = Intent.RELEASE;
    }

    /** The mechanism is neither taking in nor ejecting: holding, stowed or stopped. */
    public void commandIdle() {
        intent = Intent.IDLE;
    }

    /**
     * State what is true without evidence, for a preload or after a manual fix. Clears a latched
     * loss and every pending timer. Sensors still have their say afterwards: a seeded piece that a
     * trusted sensor cannot see is reported lost.
     */
    public void seed(boolean held) {
        state = held ? State.HELD : State.EMPTY;
        stateSince = Double.NaN;
        clearTimers();
        lostReason = "";
    }

    /** Clear a latched {@link State#LOST} to {@link State#EMPTY}. Does nothing in other states. */
    public void acknowledgeLoss() {
        if (state == State.LOST) {
            state = State.EMPTY;
            stateSince = Double.NaN;
            lostReason = "";
        }
    }

    // ------------------------------------------------------------------ the loop

    /**
     * Decide this loop. Update every signal first.
     *
     * @param nowSeconds monotonic seconds, the same clock the signals were updated with
     */
    public Possession update(double nowSeconds) {
        // Tally. Sensorless signals speak only for "present", and only while intaking.
        double present = 0.0;
        double absent = 0.0;
        boolean trustedPresent = false;
        boolean trustedAbsent = false;
        boolean directKnown = false;
        int known = 0;
        StringBuilder seeing = new StringBuilder();
        StringBuilder clear = new StringBuilder();
        for (PieceSignal signal : signals) {
            Presence presence = signal.presence(nowSeconds);
            if (presence == Presence.UNKNOWN) {
                continue;
            }
            known++;
            if (signal.role() == Role.ACQUIRE_ONLY) {
                if (presence == Presence.PRESENT && intent == Intent.INTAKE) {
                    present += signal.weight();
                    append(seeing, signal.name());
                }
                continue;
            }
            directKnown = true;
            if (presence == Presence.PRESENT) {
                present += signal.weight();
                trustedPresent |= signal.role() == Role.TRUSTED;
                append(seeing, signal.name());
            } else {
                absent += signal.weight();
                trustedAbsent |= signal.role() == Role.TRUSTED;
                append(clear, signal.name());
            }
        }
        boolean degraded = known == 0;
        boolean informative = present + absent > 0.0;
        double belief = informative ? present / (present + absent) : Double.NaN;
        boolean trustedConfirms = trustedPresent && !trustedAbsent;
        boolean weightedConfirms = present > 0.0 && belief >= config.confirmThreshold() - EPSILON;
        boolean seesPiece = trustedConfirms || weightedConfirms;
        boolean seesNothing = !seesPiece && absent > 0.0
                && ((trustedAbsent && !trustedPresent)
                        || belief <= 1.0 - config.confirmThreshold() + EPSILON);

        if (Double.isNaN(stateSince)) {
            stateSince = nowSeconds;
        }

        String reason;
        if (intent == Intent.RELEASE) {
            reason = releasing(nowSeconds, present, directKnown, seesNothing, seeing, clear);
        } else if (state == State.RELEASING) {
            // The release was withdrawn before the piece was known to be gone.
            boolean stillHeld = directKnown
                    ? seesPiece || (!seesNothing && heldBeforeRelease)
                    : heldBeforeRelease;
            enter(stillHeld ? State.HELD : State.EMPTY, nowSeconds);
            clearTimers();
            reason = stillHeld ? "release withdrawn, piece kept" : "release withdrawn, nothing left";
        } else if (degraded) {
            presentSince = Double.NaN;
            absentSince = Double.NaN;
            reason = "all " + signals.length + " signals unknown, " + state + " retained";
        } else if (state == State.HELD) {
            reason = holding(nowSeconds, present, directKnown, seesNothing, seeing, clear);
        } else {
            reason = acquiring(nowSeconds, present, trustedConfirms, weightedConfirms, seeing, clear);
        }

        double confidence;
        if (!informative) {
            confidence = 0.5;
        } else if (state == State.EMPTY || state == State.LOST) {
            confidence = 1.0 - belief;
        } else {
            confidence = belief;
        }
        Possession decided = new Possession(state, confidence, degraded, nowSeconds - stateSince, reason,
                acquisitions, drops);
        if (keys != null) {
            publish(decided);
        }
        return decided;
    }

    private String releasing(double now, double present, boolean directKnown, boolean seesNothing,
            StringBuilder seeing, StringBuilder clear) {
        if (state != State.RELEASING) {
            boolean somethingToRelease =
                    state == State.HELD || state == State.ACQUIRING || present > 0.0;
            if (!somethingToRelease) {
                return state == State.LOST ? lostReason : "release commanded, nothing held";
            }
            heldBeforeRelease = state == State.HELD;
            enter(State.RELEASING, now);
            clearTimers();
        }
        if (!directKnown) {
            // Nothing can watch the piece leave, so the only evidence is how long we have ejected.
            absentSince = Double.NaN;
            if (Double.isNaN(blindSince)) {
                blindSince = now;
            }
            double blindFor = now - blindSince;
            if (blindFor >= config.releaseSeconds() - EPSILON) {
                enter(State.EMPTY, now);
                clearTimers();
                return String.format("released: no direct sensor, assumed gone after %.2fs", blindFor);
            }
            return String.format("releasing unseen, %.2f of %.2fs", blindFor, config.releaseSeconds());
        }
        blindSince = Double.NaN;
        if (!seesNothing) {
            absentSince = Double.NaN;
            return seeing.length() > 0
                    ? "releasing, piece still seen by " + seeing
                    : "releasing, evidence disputed";
        }
        if (Double.isNaN(absentSince)) {
            absentSince = now;
        }
        if (now - absentSince >= config.absentDwellSeconds() - EPSILON) {
            enter(State.EMPTY, now);
            clearTimers();
            return "released: " + clear + " clear";
        }
        return "releasing, " + clear + " clear";
    }

    private String holding(double now, double present, boolean directKnown, boolean seesNothing,
            StringBuilder seeing, StringBuilder clear) {
        if (seesNothing) {
            if (Double.isNaN(absentSince)) {
                absentSince = now;
            }
            double goneFor = now - absentSince;
            if (goneFor >= config.absentDwellSeconds() - EPSILON) {
                enter(State.LOST, now);
                clearTimers();
                drops++;
                lastDropSeconds = now;
                lostReason = String.format("dropped at t=%.2f: %s clear with no release commanded",
                        now, clear);
                return lostReason;
            }
            return String.format("held, but %s clear for %.2fs", clear, goneFor);
        }
        absentSince = Double.NaN;
        if (!directKnown) {
            return "held: remembered, no direct sensor can deny it";
        }
        return present > 0.0 ? "held: seen by " + seeing : "held: evidence disputed";
    }

    /** EMPTY, ACQUIRING and LOST: all three are waiting for a piece to be confirmed. */
    private String acquiring(double now, double present, boolean trustedConfirms,
            boolean weightedConfirms, StringBuilder seeing, StringBuilder clear) {
        boolean confirmed = trustedConfirms;
        if (!confirmed && weightedConfirms) {
            if (Double.isNaN(presentSince)) {
                presentSince = now;
            }
            confirmed = now - presentSince >= config.confirmDwellSeconds() - EPSILON;
        } else if (!weightedConfirms) {
            presentSince = Double.NaN;
        }
        if (confirmed) {
            boolean again = state == State.LOST;
            enter(State.HELD, now);
            clearTimers();
            lostReason = "";
            acquisitions++;
            return (again ? "re-acquired: seen by " : "acquired: seen by ") + seeing;
        }
        if (state == State.LOST) {
            // Latched: only a confirmed piece or an acknowledgement clears a loss.
            return lostReason;
        }
        if (present > 0.0) {
            enter(State.ACQUIRING, now);
            if (weightedConfirms) {
                return String.format("acquiring: %s present for %.2f of %.2fs", seeing,
                        now - presentSince, config.confirmDwellSeconds());
            }
            return "acquiring: " + seeing + " present, outweighed by " + clear;
        }
        enter(State.EMPTY, now);
        return "empty";
    }

    // ------------------------------------------------------------------ accessors

    /** The state as of the last {@link #update}, {@link #seed} or {@link #acknowledgeLoss()}. */
    public State state() {
        return state;
    }

    /** When the most recent drop was declared, or NaN if there has never been one. */
    public double lastDropSeconds() {
        return lastDropSeconds;
    }

    private void enter(State next, double now) {
        if (next != state) {
            state = next;
            stateSince = now;
        }
    }

    private void clearTimers() {
        presentSince = Double.NaN;
        absentSince = Double.NaN;
        blindSince = Double.NaN;
    }

    private static void append(StringBuilder names, String name) {
        if (names.length() > 0) {
            names.append(", ");
        }
        names.append(name);
    }
}
