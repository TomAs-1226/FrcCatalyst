package frc.lib.catalyst.placement.reach;

import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import org.wpilib.command3.Command;

/**
 * Turns a {@link ReachRunner} move into a command.
 *
 * <p>The runner decides what each joint should be chasing; the mechanisms do the chasing. This
 * puts the two together so that a collision-free move is one thing to bind to a button:
 *
 * <pre>{@code
 * ReachRunner reach = new ReachRunner(planner, new double[] {0.02, 2.0})
 *     .joint("elevator", elevator::getPosition)
 *     .joint("arm",      arm::getAngle);
 *
 * controller.y().onTrue(ReachCommands.moveTo(reach, new double[] {0.95, -35},
 *     elevator.track(reach.setpoint("elevator")),
 *     arm.track(reach.setpoint("arm"))));
 * }</pre>
 *
 * <p>The command requires whatever the tracking commands require, so it takes the elevator and the
 * arm away from anything else for as long as it runs.
 *
 * @since 2.5.0
 */
public final class ReachCommands {

    private ReachCommands() {}

    /**
     * Plan from where the joints are when the command starts, and run the tracking commands until
     * the move has {@linkplain ReachRunner#finished() finished}: arrived, refused, or held after
     * being knocked off its path too many times. Check {@link ReachRunner#arrived()} afterwards to
     * tell those apart - or use {@link #moveToOrElse} to act on the difference.
     *
     * <p>A refused request ends the command on its first loop without the mechanisms being given a
     * new target; {@link ReachRunner#blocker()} says why.
     *
     * @param runner   the runner bound to the mechanisms' positions
     * @param goal     one value per joint, in the runner's joint order and units
     * @param trackers one command per mechanism, each following {@link ReachRunner#setpoint(String)}
     */
    public static CatalystCommand moveTo(ReachRunner runner, double[] goal, Command... trackers) {
        if (runner == null || goal == null) {
            throw new IllegalArgumentException("moveTo needs a runner and a goal");
        }
        if (trackers == null || trackers.length == 0) {
            throw new IllegalArgumentException(
                    "moveTo needs at least one tracking command, or nothing will move");
        }
        final double[] target = goal.clone();
        Command[] all = new Command[trackers.length + 1];
        // The runner goes first so that, within one loop, the mechanisms read this loop's setpoint.
        all[0] = Commands.run(runner::periodic).withName("Reach.Follow");
        System.arraycopy(trackers, 0, all, 1, trackers.length);
        return Commands.parallel(all)
                .untilTrue(runner::finished)
                .beforeStarting(() -> runner.request(target))
                .withName("Reach.MoveTo");
    }

    /**
     * {@link #moveTo}, then {@code onArrived} if the move actually arrived and {@code onFailed} if
     * it was refused or gave up. The way to write "go there, then score" so that a refused move
     * does not score from wherever the mechanism happens to be. If the whole command is interrupted
     * neither runs.
     */
    public static CatalystCommand moveToOrElse(ReachRunner runner, double[] goal, Command onArrived,
            Command onFailed, Command... trackers) {
        if (onArrived == null || onFailed == null) {
            throw new IllegalArgumentException("moveToOrElse needs a command for each outcome");
        }
        return Commands.sequence(
                moveTo(runner, goal, trackers),
                Commands.either(onArrived, onFailed, runner::arrived))
                .withName("Reach.MoveToOrElse");
    }
}
