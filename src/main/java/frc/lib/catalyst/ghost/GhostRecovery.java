package frc.lib.catalyst.ghost;

/**
 * <b>Added 2026-12-27.</b> What a {@link CatalystGhost} does when the robot is knocked off its route: go
 * back to where it left it, or plan a short way to a point further along. Chosen with
 * {@link CatalystGhost.Builder#recovery(GhostRecovery)}; {@link #RETURN} unless set.
 *
 * <p>Either way every action still happens where the driver did it, and a robot that cannot move
 * still ends the run as stuck.
 *
 * @since 2.5.0
 */
public enum GhostRecovery {

    /**
     * Drive back to the point on the route where the robot was knocked off, with the clock stopped,
     * and carry on from there. The whole route is driven. The default.
     */
    RETURN,

    /**
     * Plan a short new route from where the robot is to a point further along the recorded route,
     * drive it, and carry on from there, when that is back on schedule clearly sooner than returning.
     * The point is never past the next action, nor past the end of one that is running, so no action
     * is skipped or moved; when no such point is better, the robot returns as with {@link #RETURN}.
     * The new route keeps to the robot's {@link GhostLimits} and close to the recorded route. Nothing
     * on the field is sensed: the short route is only as clear as the ground beside the recorded one.
     */
    REPLAN
}
