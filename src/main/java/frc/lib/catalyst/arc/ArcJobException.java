package frc.lib.catalyst.arc;

/**
 * <b>Added 2026-12-28 for the Catalyst Arc (CatalystLinux 1.8.0).</b> Why an {@link ArcJobs} call did
 * not produce a result. Every call that does not succeed completes exceptionally with one of these, so a
 * caller always hears back and never waits on an Arc that is not there.
 *
 * @since 2.5.0
 */
public final class ArcJobException extends RuntimeException {

    private static final long serialVersionUID = 1L;

    /** What went wrong. */
    public enum Reason {
        /** The call's own arguments were not numbers: nothing was sent. */
        INVALID,
        /** The Arc was not there, or does not list the job: nothing was sent. */
        UNAVAILABLE,
        /** No answer within the call's timeout. */
        TIMEOUT,
        /** The Arc answered {@code "ok": false}; the message is its error text. */
        FAILED,
        /** The Arc's answer could not be read as the job's result. */
        MALFORMED,
        /** Too many calls were waiting, and this was the oldest. */
        EVICTED,
        /** The client was closed while the call waited. */
        CLOSED
    }

    private final Reason reason;
    private final String job;
    private final long id;

    ArcJobException(Reason reason, String job, long id, String message) {
        super("[ArcJobs] " + job + " #" + id + " " + reason.name().toLowerCase(java.util.Locale.ROOT)
                + (message == null || message.isEmpty() ? "" : ": " + message));
        this.reason = reason;
        this.job = job;
        this.id = id;
    }

    /** What went wrong. */
    public Reason reason() {
        return reason;
    }

    /** The job that was asked for. */
    public String job() {
        return job;
    }

    /** The request id, or 0 when nothing was sent. */
    public long id() {
        return id;
    }
}
