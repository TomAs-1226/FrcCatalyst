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
 * @since 2.5.0
 */
public record GhostResult(boolean finished, double seconds, double planSeconds, double worstError,
                          double finalError, List<String> ran, List<String> problems) {

    public GhostResult {
        ran = List.copyOf(ran);
        problems = List.copyOf(problems);
    }

    /** One line for a driver. */
    public String summary() {
        String what = finished ? "finished" : "NOT finished: " + String.join("; ", problems);
        return String.format(Locale.ROOT, "%s (%.1f s, planned %.1f s, at most %.2f m off, ended %.2f m off)",
                what, seconds, planSeconds, worstError, finalError);
    }
}
