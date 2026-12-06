package frc.lib.catalyst.command;

import frc.lib.catalyst.core.CatalystFaults;
import java.util.Map;
import java.util.WeakHashMap;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.SchedulerEvent;

/**
 * Runs a scheduler so that a command Catalyst did not build cannot take the robot program down.
 *
 * <p>A {@link CatalystCommand} isolates its own failures. A command written against WPILib
 * directly, or scheduled by another library, has nothing around it: when it throws, the exception
 * leaves {@code Scheduler.run()}. WPILib has by then removed the command and cancelled the group it
 * was in, but the commands that had not run yet that loop are skipped, and uncaught the exception
 * restarts the robot program.
 *
 * <p>This is the net under all of that. It catches the exception, records it with
 * {@link CatalystFaults} as a bug under the name of the command that threw, and the loop goes on.
 * The commands that were skipped run again next loop, 20 ms later; they are not run a second time
 * in this loop, because that would also run every command that had already had its turn.
 *
 * <p>One case would repeat every loop: a mechanism's default command that throws is scheduled again
 * the next loop, throws again, and each time the commands after it are skipped. So when the command
 * that threw is a default command, it is registered again wrapped in a {@link CatalystCommand},
 * and from then on its failures are isolated like any other Catalyst command's and cost nobody
 * else a loop.
 *
 * <p>{@link frc.lib.catalyst.opmode.CatalystOpMode} runs its scheduler through this. A robot that
 * calls {@code Scheduler.getDefault().run()} itself can call {@link #run(Scheduler)} instead.
 *
 * @since 2.5.0
 */
public final class SchedulerGuard {

    // Weak, so a scheduler a test made is not kept alive by its guard. The guard holds no
    // reference back to the scheduler for the same reason.
    private static final Map<Scheduler, SchedulerGuard> GUARDS = new WeakHashMap<>();

    /** The command the scheduler last reported as ended by an exception, until it is read. */
    private Command failed;

    private SchedulerGuard(Scheduler scheduler) {
        scheduler.addEventListener(event -> {
            if (event instanceof SchedulerEvent.CompletedWithError error
                    && error.error() != CatalystCommand.Unwind.INSTANCE) {
                failed = error.command();
            }
        });
    }

    private static synchronized SchedulerGuard of(Scheduler scheduler) {
        return GUARDS.computeIfAbsent(scheduler, SchedulerGuard::new);
    }

    /**
     * Run one loop of {@code scheduler}. A failure that is safe to carry on from is recorded and
     * swallowed; the few that are not ({@link CatalystFaults#shouldIsolate}) are thrown as before.
     *
     * @return true when the loop ran without a command failing
     */
    public static boolean run(Scheduler scheduler) {
        return of(scheduler).step(scheduler);
    }

    private boolean step(Scheduler scheduler) {
        failed = null;
        try {
            scheduler.run();
            return true;
        } catch (Throwable failure) {
            if (!CatalystFaults.shouldIsolate(failure)) {
                throw failure;
            }
            if (failure == CatalystCommand.Unwind.INSTANCE) {
                // Already recorded where it happened; it only got this far because a command
                // that is not Catalyst's was the outermost one it passed through.
                return false;
            }
            Command culprit = failed;
            failed = null;
            if (culprit == null) {
                // Not a command: a trigger condition or a periodic callback threw.
                CatalystFaults.record("Scheduler", failure,
                        "the rest of this loop's triggers and commands were skipped; "
                                + "the scheduler runs again next loop");
                return false;
            }
            boolean guarded = guardDefault(scheduler, culprit);
            CatalystFaults.record("Command " + name(culprit), failure, guarded
                    ? "not a Catalyst command, so the commands after it missed this loop; it is a "
                            + "default command and is guarded from now on, so it cannot do that again"
                    : "not a Catalyst command, so the commands after it missed this loop; it was "
                            + "removed, with the group it was part of, and its mechanisms went back "
                            + "to their default commands");
            return false;
        }
    }

    /** Re-register {@code culprit} wrapped, wherever it is a mechanism's default command. */
    private static boolean guardDefault(Scheduler scheduler, Command culprit) {
        if (culprit instanceof CatalystCommand) {
            return false;
        }
        boolean guarded = false;
        try {
            for (Mechanism mechanism : culprit.requirements()) {
                if (scheduler.getDefaultCommandFor(mechanism) == culprit) {
                    scheduler.setDefaultCommand(mechanism, CatalystCommand.of(culprit));
                    guarded = true;
                }
            }
        } catch (RuntimeException refused) {
            // Left as it was: the net above still catches it, at a loop a time.
        }
        return guarded;
    }

    private static String name(Command command) {
        try {
            return command.name();
        } catch (RuntimeException unnamed) {
            return command.getClass().getName();
        }
    }
}
