package frc.lib.catalyst.ghost;

import java.util.List;
import java.util.Locale;

/**
 * How a run went: whether the robot really finished it, and if not, what is missing.
 *
 * @param finished     true only when the robot reached the end of the route and every recorded action
 *                     ran
 * @param seconds      how long it took
 * @param planSeconds  how long it takes with nothing in the way
 * @param worstError   the furthest the robot was from its target, metres
 * @param finalError   how far from its last target it stopped, metres
 * @param ran          the actions that ran, in order
 * @param problems     what went wrong, in order; empty when {@code finished}
 * @param replans      RECOVERY (2026-12-27): how many times the robot, knocked off its route, was sent on
 *                     a short new route to rejoin it further along ({@link GhostRecovery#REPLAN}); 0 with
 *                     {@link GhostRecovery#RETURN}
 * @since 2.5.0
 */
public record GhostResult(boolean finished, double seconds, double planSeconds, double worstError,
                          double finalError, List<String> ran, List<String> problems, int replans) {

    public GhostResult {
        ran = List.copyOf(ran);
        problems = List.copyOf(problems);
    }

    /** RECOVERY (2026-12-27): a result with no short routes back, as before {@code replans} was added. */
    public GhostResult(boolean finished, double seconds, double planSeconds, double worstError,
                       double finalError, List<String> ran, List<String> problems) {
        this(finished, seconds, planSeconds, worstError, finalError, ran, problems, 0);
    }

    /** One line for a driver. */
    public String summary() {
        String what = finished ? "finished" : "NOT finished: " + String.join("; ", problems);
        // RECOVERY (2026-12-27): says so when the robot rejoined its route further along.
        String rejoined = replans == 0 ? "" : String.format(Locale.ROOT, ", replanned %d time%s",
                replans, replans == 1 ? "" : "s");
        return String.format(Locale.ROOT, "%s (%.1f s, planned %.1f s, at most %.2f m off, ended %.2f m off%s)",
                what, seconds, planSeconds, worstError, finalError, rejoined);
    }
}
