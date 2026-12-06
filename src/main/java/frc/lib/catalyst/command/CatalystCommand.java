package frc.lib.catalyst.command;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;

import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

import static org.wpilib.units.Units.Seconds;

/**
 * A {@link Command} with the fluent decorators Catalyst has always used.
 *
 * <p><b>Why this exists.</b> WPILib 2027 replaced commands v2 with commands v3, and v3 deliberately
 * ships a much smaller surface: there is no {@code withName}, no {@code finallyDo}, no
 * {@code beforeStarting}. Those are not oversights — v3 expects a command to be named once, at
 * construction, through its builder.
 *
 * <p>Catalyst still needs them, for two reasons. Internally, they are used several hundred times.
 * Externally, Catalyst promised teams that upgrading the library would not mean relearning it. This
 * class keeps that promise: it is a {@code Command} in every sense the v3 scheduler cares about, and
 * it carries the decorators on top.
 *
 * <p>Every decorator returns a <em>new</em> instance; nothing here mutates. Instances are cheap —
 * a wrapper around another command plus, at most, a name override.
 *
 * <p><b>One caveat worth reading.</b> {@link #ignoringDisable(boolean)} is currently a no-op that
 * returns {@code this}. Commands v2 had an explicit run-while-disabled flag; v3's scheduler does not
 * expose an equivalent that could be verified against the alpha-6 jars, and guessing at disabled
 * behaviour is exactly the kind of assumption that gets a robot penalised. The method is kept so
 * call sites compile and intent stays visible in the code, and it is flagged for confirmation
 * against real hardware before anyone relies on it.
 *
 * @since 2.0.0
 */
public final class CatalystCommand implements Command {

    private final Command inner;
    private final String nameOverride;

    CatalystCommand(Command inner, String nameOverride) {
        // Every Catalyst command - every factory, every decorator - is built here, which makes this
        // the one place that can catch a JVM missing the continuation flags and say so at the line
        // that built the command, rather than several seconds later inside WPILib. See
        // CommandRuntime for what goes wrong without it.
        CommandRuntime.require();
        this.inner = inner;
        this.nameOverride = nameOverride;
    }

    /** Adopt an existing {@link Command} so the Catalyst decorators become available on it. */
    public static CatalystCommand of(Command command) {
        return command instanceof CatalystCommand cc ? cc : new CatalystCommand(command, null);
    }

    /**
     * Guard a command Catalyst was handed but did not build: a raw WPILib command, or one from
     * another library. Every Catalyst factory and decorator that takes a command passes it through
     * here, so a throw from it is isolated like a throw from one of Catalyst's own instead of
     * leaving the scheduler. A Catalyst command, and null, come back as they are.
     */
    static Command adopt(Command command) {
        return command == null || command instanceof CatalystCommand ? command : new CatalystCommand(command, null);
    }

    /** {@link #adopt(Command)} for each of {@code commands}, in a new array. */
    static Command[] adopt(Command... commands) {
        Command[] adopted = new Command[commands.length];
        for (int i = 0; i < commands.length; i++) {
            adopted[i] = adopt(commands[i]);
        }
        return adopted;
    }

    // --- Command contract ---------------------------------------------------

    /**
     * Runs the wrapped command. If it throws, the failure is isolated: recorded with
     * {@link frc.lib.catalyst.core.CatalystFaults}, and the whole command this one is part of is
     * cancelled. Without that the exception leaves {@code Scheduler.run()}, which skips every
     * command that had not run yet this loop and, uncaught, restarts the robot program.
     */
    @Override public void run(Coroutine coroutine) {
        try {
            inner.run(coroutine);
        } catch (Throwable failure) {
            if (failure == Unwind.INSTANCE) {
                // A command below this one failed and has been dealt with; this is the way out.
                if (guardedAbove()) {
                    throw failure;
                }
                return;
            }
            if (!frc.lib.catalyst.core.CatalystFaults.shouldIsolate(failure)) {
                throw failure;
            }
            // Running on top of the command that started this one: unwind it rather than cancel
            // from here. See Unwind.
            boolean unwind = guardedAbove();
            if (!isolate(coroutine, failure, !unwind)) {
                throw failure;
            }
            if (unwind) {
                throw Unwind.INSTANCE;
            }
        }
    }

    /**
     * Thrown after a failure has been isolated, to stop the commands this one is running inside.
     *
     * <p>A child started by {@code fork} or {@code await} runs its first loop at once, on top of
     * its parent's stack. Cancelling the group from there takes it out of the scheduler, and
     * suspends the child on the spot, but does not stop the parent's body, which is still in the
     * middle of that call: it carried on, ran the next step of a sequence, and started the rest of
     * a parallel group, which nothing would ever cancel because their parent was already gone. So
     * from there the failure is recorded and this is thrown instead. The scheduler cancels the
     * group as it passes the exception up, the parent's body is unwound out of the call it was
     * in, and the outermost Catalyst command on the stack catches this and ends quietly. It
     * carries no stack trace and is never recorded: the real failure already was.
     */
    static final class Unwind extends RuntimeException {
        static final Unwind INSTANCE = new Unwind();

        private Unwind() {
            super("a command below this one failed and was isolated", null, false, false);
        }
    }

    /**
     * Whether another Catalyst command further up this stack will catch what this one throws. Only
     * asked after a failure, so the cost of reading the stack is not paid in an ordinary loop.
     */
    private static boolean guardedAbove() {
        int guards = 0;
        for (StackTraceElement frame : new Throwable().getStackTrace()) {
            if ("run".equals(frame.getMethodName()) && GUARD.equals(frame.getClassName())) {
                guards++;
            }
        }
        return guards > 1;
    }

    private static final String GUARD = CatalystCommand.class.getName();

    /**
     * Cancel the outermost command this one is running inside, so a sequence stops at the step that
     * failed and every mechanism it held goes back to its default command. If the scheduler cannot
     * be asked, the failure is let out as before rather than half-handled.
     *
     * @return false when it could not be isolated and the caller should rethrow
     */
    private static boolean isolate(Coroutine coroutine, Throwable failure, boolean cancel) {
        org.wpilib.command3.Scheduler scheduler;
        Command root;
        try {
            scheduler = coroutine.scheduler();
            root = scheduler.currentCommand();
            if (root == null) {
                return false;
            }
            for (int depth = 0; depth < 64; depth++) {
                Command parent = scheduler.getParentOf(root);
                if (parent == null) {
                    break;
                }
                root = parent;
            }
        } catch (RuntimeException lookupFailed) {
            return false;
        }
        frc.lib.catalyst.core.CatalystFaults.record("Command " + root.name(), failure,
                "the command was cancelled, with the group it was part of, and its mechanisms went "
                        + "back to their default commands");
        if (!cancel) {
            return true;
        }
        try {
            scheduler.cancel(root);
        } catch (RuntimeException cancelFailed) {
            return false;
        }
        return true;
    }
    @Override public String name()                  { return nameOverride != null ? nameOverride : inner.name(); }
    @Override public Set<Mechanism> requirements()  { return inner.requirements(); }
    @Override public int priority()                 { return inner.priority(); }
    @Override public void onCancel()                { inner.onCancel(); }

    // --- Decorators ---------------------------------------------------------

    /**
     * Rename this command. v3 requires a name at construction; this overrides it afterwards, which
     * is what the several hundred existing {@code .withName(...)} call sites expect.
     */
    public CatalystCommand withName(String name) {
        return new CatalystCommand(inner, name);
    }

    /**
     * Run {@code action} when this command ends, whether it finished on its own or was interrupted.
     * The flag is {@code true} when the command was cancelled.
     */
    public CatalystCommand finallyDo(Consumer<Boolean> action) {
        Command base = inner;
        String name = name();
        return new CatalystCommand(new Command() {
            @Override public void run(Coroutine coroutine) {
                base.run(coroutine);
                action.accept(false);
            }
            @Override public void onCancel() {
                base.onCancel();
                action.accept(true);
            }
            @Override public String name() { return name; }
            @Override public Set<Mechanism> requirements() { return base.requirements(); }
            @Override public int priority() { return base.priority(); }
        }, null);
    }

    /**
     * Run {@code action} when this command ends, whether it finished or was interrupted.
     *
     * <p>The form for callers that do not care which of the two happened — the majority.
     */
    public CatalystCommand finallyDo(Runnable action) {
        return finallyDo(interrupted -> action.run());
    }

    /** Run {@code action} once, immediately before this command's body starts. */
    public CatalystCommand beforeStarting(Runnable action) {
        Command base = inner;
        String name = name();
        return new CatalystCommand(new Command() {
            @Override public void run(Coroutine coroutine) {
                action.run();
                base.run(coroutine);
            }
            @Override public void onCancel() { base.onCancel(); }
            @Override public String name() { return name; }
            @Override public Set<Mechanism> requirements() { return base.requirements(); }
            @Override public int priority() { return base.priority(); }
        }, null);
    }

    /**
     * End this command as soon as {@code condition} becomes true.
     *
     * <p>Named {@code untilTrue} rather than {@code until} because v3's {@code Command.until}
     * returns a group <em>builder</em>, and Java will not let an override narrow that to a finished
     * command. v3's own {@code until} is still inherited and still available.
     */
    public CatalystCommand untilTrue(BooleanSupplier condition) {
        return new CatalystCommand(
                // The condition is wrapped so that it is guarded too: the scheduler runs it as a
                // command of its own, and a throw from it would not pass through this one.
                Command.race(this, CatalystCommand.of(
                                Command.waitUntil(condition).named(name() + "/until")))
                        .named(name()),
                null);
    }

    /**
     * End this command after {@code seconds}, if it has not already finished.
     *
     * <p>This is the name it had before 2027 and the name to use. It survives where the other four
     * decorators did not, because v3's {@code withTimeout} is the one of the five that does
     * <em>not</em> clash: it takes a {@code Time} and returns a finished {@code Command}, where
     * {@code until}, {@code andThen}, {@code alongWith} and {@code raceWith} take exactly the
     * parameters Catalyst's versions take and return group <em>builders</em>. Different parameter
     * types make this an overload rather than an override, so both compile and neither hides the
     * other — {@code withTimeout(2.0)} lands here, {@code withTimeout(Seconds.of(2))} lands on v3's.
     *
     * <p>Read off the released alpha-6 sources rather than assumed, because it was assumed once:
     * this method shipped as {@code timeoutAfter} on the belief that all five names were taken, and
     * only four of them were.
     */
    public CatalystCommand withTimeout(double seconds) {
        return new CatalystCommand(
                Command.race(this, Command.waitFor(Seconds.of(seconds)).named(name() + "/timeout"))
                        .named(name()),
                null);
    }

    /**
     * End this command after {@code seconds}.
     *
     * @deprecated use {@link #withTimeout(double)}, which is the pre-2027 name and works again.
     *     Kept because this branch shipped it and code was written against it; it will be removed
     *     before 2.0.0 proper.
     */
    @Deprecated(since = "2.0.0-alpha.2", forRemoval = true)
    public CatalystCommand timeoutAfter(double seconds) {
        return withTimeout(seconds);
    }

    /** Run {@code next} after this command completes. See {@link #untilTrue} on the naming. */
    public CatalystCommand then(Command next) {
        return new CatalystCommand(
                Command.sequence(this, adopt(next)).named(name() + " -> " + next.name()), null);
    }

    /** Run {@code others} alongside this command, finishing when all are done. */
    public CatalystCommand together(Command... others) {
        Command[] all = new Command[others.length + 1];
        all[0] = this;
        System.arraycopy(adopt(others), 0, all, 1, others.length);
        return new CatalystCommand(Command.parallel(all).named(name()), null);
    }

    /** Run {@code others} alongside this command, finishing when any one is done. */
    public CatalystCommand racing(Command... others) {
        Command[] all = new Command[others.length + 1];
        all[0] = this;
        System.arraycopy(adopt(others), 0, all, 1, others.length);
        return new CatalystCommand(Command.race(all).named(name()), null);
    }

    /**
     * Kept so existing call sites compile and their intent stays readable.
     *
     * <p><b>Currently a no-op.</b> See the class javadoc — v3's disabled-mode behaviour could not be
     * confirmed against the alpha-6 jars, and this must be verified on hardware before any code
     * depends on it.
     */
    public CatalystCommand ignoringDisable(boolean ignore) {
        return this;
    }

    /** Schedule this command on the default v3 scheduler. */
    public void schedule() {
        org.wpilib.command3.Scheduler.getDefault().schedule(this);
    }

    /** Cancel this command on the default v3 scheduler. */
    public void cancel() {
        org.wpilib.command3.Scheduler.getDefault().cancel(this);
    }

    /** Whether the default scheduler currently has this command scheduled or running. */
    public boolean isScheduled() {
        return org.wpilib.command3.Scheduler.getDefault().isScheduledOrRunning(this);
    }
}
