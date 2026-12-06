package frc.lib.catalyst.placement.possession;

/**
 * What one mechanism knows about its game piece this loop, as decided by {@link PossessionCore}.
 *
 * <p>A bare {@code hasPiece} boolean cannot say the three things a sequence most needs to know: that
 * the piece was dropped rather than released, that the answer is a memory because every sensor is
 * down, or why the answer is what it is. This carries them.
 *
 * @param state          where the mechanism is in the life of a piece
 * @param confidence     how strongly this loop's evidence supports {@code state}, 0..1; 0.5 when no
 *                       signal can speak either way and the state is a memory
 * @param degraded       true when every signal is unknown, so the state is retained, not observed
 * @param secondsInState how long {@code state} has been held
 * @param reason         a short human-readable explanation, published as telemetry
 * @param acquisitions   how many pieces have been confirmed since construction
 * @param drops          how many pieces were lost without a commanded release
 * @since 2.5.0
 */
public record Possession(State state, double confidence, boolean degraded, double secondsInState,
        String reason, int acquisitions, int drops) {

    /** The life of a piece in one mechanism. */
    public enum State {
        /** No piece. */
        EMPTY,
        /** Some evidence of a piece, not yet confirmed. */
        ACQUIRING,
        /** A piece is confirmed. */
        HELD,
        /** The caller said it is ejecting, and the piece is not yet known to be gone. */
        RELEASING,
        /**
         * A held piece vanished without a commanded release. Latched until acknowledged, re-seeded
         * or a piece is confirmed again.
         */
        LOST
    }

    /**
     * True while a piece is in the mechanism as far as anyone knows: {@link State#HELD}, or
     * {@link State#RELEASING} because an ejecting piece is still there until it is seen to leave.
     * This is the boolean {@link HandoffCore} wants for "giver holds" and "receiver holds".
     */
    public boolean holding() {
        return state == State.HELD || state == State.RELEASING;
    }
}
