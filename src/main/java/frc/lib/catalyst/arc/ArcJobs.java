package frc.lib.catalyst.arc;

import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.util.MiniJson;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringArraySubscriber;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StringSubscriber;
import org.wpilib.system.Timer;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.DoubleSupplier;
import java.util.function.Function;

/**
 * <b>Arc jobs — added 2026-12-28 for the Catalyst Arc (CatalystLinux 1.8.0).</b> Hands work to a
 * Catalyst Arc's background job service and always lets the robot carry on without it.
 *
 * <p>The Arc is a coprocessor board on the robot network. Its {@code catalyst-jobs} service takes
 * requests over NetworkTables under {@link #DEFAULT_BASE} ({@code /Catalyst/Arc/Jobs}):
 * <ul>
 *   <li>{@code Request} (robot to Arc, {@code string}): {@code {"id": n, "job": "name", "args": {...}}},
 *       published with {@code SEND_ALL} and {@code KEEP_DUPLICATES} so back-to-back requests in one loop
 *       all arrive;</li>
 *   <li>{@code Response} (Arc to robot, {@code string}): {@code {"id": n, "ok": true, "result": {...},
 *       "ms": t}} or {@code {"id": n, "ok": false, "error": "text", "ms": t}}, subscribed with
 *       {@code SEND_ALL} and a poll queue so none is dropped, and matched by id, in any order;</li>
 *   <li>{@code Status} (Arc to robot, {@code double[]}): {@code [beat, queued, running, workers,
 *       cpu_temp_c]} every 100 ms;</li>
 *   <li>{@code Jobs} (Arc to robot, {@code string[]}): the job names it serves.</li>
 * </ul>
 * Units are SI and poses are {@code {"x": m, "y": m, "theta": rad}}.
 *
 * <p><b>The Arc may not be there.</b> It is {@link #available()} only while its {@code Status} beat has
 * changed within {@link #STALE_SECONDS}, and a job only while it is also listed in {@code Jobs}. A call
 * made when it is not fails at once with {@link ArcJobException.Reason#UNAVAILABLE} and sends nothing.
 * Every call that is sent ends: with the Arc's result, its error ({@code FAILED}), a {@code TIMEOUT}
 * (default {@link #DEFAULT_TIMEOUT_SECONDS}, {@link #PATH_PLAN_TIMEOUT_SECONDS} for {@code path.plan}),
 * {@code MALFORMED} when the answer cannot be read, or {@code EVICTED} when more than
 * {@link #MAX_PENDING} calls wait and it is the oldest. So robot code asks, carries on, and uses the
 * answer if one comes in time:
 *
 * <pre>{@code
 * ArcJobs arc = ArcJobs.connect();
 * arc.planPath(here, goal, obstacles, new ArcJobs.PathLimits(3.0, 4.0, 0.45))
 *    .thenAccept(path -> this.path = path)          // runs on the robot thread, in poll()
 *    .exceptionally(e -> { this.path = localPlan(); return null; });
 * }</pre>
 *
 * <p><b>Threading.</b> Nothing here blocks and nothing runs on another thread. Requests are published
 * when they are made; answers are read, timeouts are checked and futures are completed in
 * {@link #poll()}, on the thread that calls it, so a {@code thenAccept} runs on the robot thread
 * between commands and may touch robot state freely. A {@link frc.lib.catalyst.opmode.CatalystOpMode}
 * polls every open client at the start of every loop, enabled and disabled, through
 * {@link #pollAll()}; a robot that does not use one calls {@link #poll()} (or {@code pollAll()}) once
 * a loop itself. Never {@code join()} or {@code get()} a future on the robot thread: the answer is
 * completed by the next {@code poll()} on that same thread, so the robot would wait forever. A timeout
 * is seen at the first poll after it passes, so it is late by at most one loop. The methods are
 * synchronized, so a call from another thread is safe, but its future is still completed in
 * {@code poll()}.
 *
 * <p>Published under {@code /CatalystArc/Jobs/}: {@code Mode} ({@code WAITING}, {@code ONLINE} or
 * {@code LOST}), {@code Pending}, {@code Sent}, {@code Completed}, {@code Failed}, {@code Timeouts},
 * {@code Malformed}, {@code Late} (answers to calls already ended), {@code LatencyMs} (the last round
 * trip as the robot saw it), {@code ArcMs} (the last job's time on the Arc) and {@code ArcStatus}
 * ({@code [queued, running, workers, cpu_temp_c]}). Losing the Arc is a Driver Station warning, once
 * each time it goes.
 *
 * @since 2.5.0
 */
public final class ArcJobs implements AutoCloseable {

    // ------------------------------------------------------------------ contract

    /** Topic base the Arc's job service uses. */
    public static final String DEFAULT_BASE = "/Catalyst/Arc/Jobs";
    /** A {@code Status} beat older than this, seconds, means the Arc is gone. */
    public static final double STALE_SECONDS = 0.5;
    /** How long a call waits for its answer unless told otherwise, seconds. */
    public static final double DEFAULT_TIMEOUT_SECONDS = 0.5;
    /** How long {@link #planPath} waits, seconds: a path late by more is worse than a local one now. */
    public static final double PATH_PLAN_TIMEOUT_SECONDS = 0.3;
    /** The most calls that may wait at once; one more fails the oldest. */
    public static final int MAX_PENDING = 32;
    /** How many answers NetworkTables keeps between polls. */
    static final int RESPONSE_QUEUE = 128;

    private static final String LOG = "CatalystArc/Jobs/";

    /** Ids are unique for the program run, across every client. Seeded from the wall clock so a restarted
     *  program does not reuse the ids of the run before it; stays under 2^53, which JSON numbers hold. */
    private static final AtomicLong IDS = new AtomicLong(System.currentTimeMillis() * 1000L);
    /** Every open client, for {@link #pollAll()}. */
    private static final List<ArcJobs> OPEN = new CopyOnWriteArrayList<>();

    // ------------------------------------------------------------------ types

    /** Whether the Arc is there now. */
    public enum Mode {
        /** No {@code Status} beat has been seen yet. */
        WAITING,
        /** The beat is fresh. */
        ONLINE,
        /** The Arc was there and its beat has stopped. */
        LOST
    }

    /**
     * A round obstacle for {@code path.plan}.
     *
     * @param x      centre, metres, Blue Alliance origin
     * @param y      centre, metres
     * @param radius metres
     */
    public record Obstacle(double x, double y, double radius) {}

    /**
     * Limits for {@code path.plan}.
     *
     * @param maxVelocity     metres per second
     * @param maxAcceleration metres per second squared
     * @param robotRadius     metres, the robot's half-diagonal plus bumpers: obstacles are grown by this
     */
    public record PathLimits(double maxVelocity, double maxAcceleration, double robotRadius) {}

    /**
     * The Arc's last {@code Status}.
     *
     * @param beat     changes every publish
     * @param queued   jobs waiting on the Arc
     * @param running  jobs running on the Arc
     * @param workers  the Arc's worker count
     * @param cpuTempC the Arc's CPU temperature, degrees Celsius
     */
    public record Status(double beat, int queued, int running, int workers, double cpuTempC) {}

    /**
     * One device as the Arc's CAN monitor sees it.
     *
     * @param id           the full arbitration id
     * @param type         device type, as the Arc names it
     * @param manufacturer manufacturer, as the Arc names it
     * @param number       the device number on the bus
     * @param fps          frames per second from it
     * @param lastSeen     seconds since the Arc last saw it
     * @param flags        what the Arc thinks is wrong with it, empty when nothing
     */
    public record CanDevice(long id, String type, String manufacturer, int number, double fps,
                            double lastSeen, List<String> flags) {}

    /**
     * The Arc's view of the CAN bus.
     *
     * @param devices every device seen
     * @param busLoad bus load, 0 to 1
     * @param mode    the bus mode, as the Arc names it (for example {@code FD} or {@code CLASSIC})
     */
    public record CanHealth(List<CanDevice> devices, double busLoad, String mode) {}

    /** How requests leave and answers arrive: NetworkTables on a robot, a script in a test. */
    interface Link extends AutoCloseable {
        /** Publish one request. */
        void send(String json);

        /** Every answer that has arrived since the last call, oldest first. */
        String[] receive();

        /** The latest {@code Status}, or an empty array. */
        double[] status();

        /** The latest {@code Jobs}, or an empty array. */
        String[] jobs();

        @Override
        void close();
    }

    /** A call waiting for its answer. */
    private record Pending(long id, String job, double sentAt, double deadline,
                           CompletableFuture<Object> future, Function<Map<String, Object>, ?> parse) {}

    // ------------------------------------------------------------------ state

    private final Link link;
    private final DoubleSupplier clock;
    private final LinkedHashMap<Long, Pending> pending = new LinkedHashMap<>();

    private Mode mode = Mode.WAITING;
    private double lastBeat = Double.NaN;
    private double lastBeatAt = Double.NEGATIVE_INFINITY;
    private Status status;
    private List<String> jobs = List.of();
    private boolean closed;

    private long sent;
    private long completed;
    private long failed;
    private long timeouts;
    private long malformed;
    private long late;
    private long evicted;
    private double lastLatencyMs = Double.NaN;
    private double lastArcMs = Double.NaN;

    ArcJobs(Link link, DoubleSupplier clock) {
        this.link = Objects.requireNonNull(link);
        this.clock = Objects.requireNonNull(clock);
        OPEN.add(this);
    }

    /** A client on the default NetworkTables instance, at {@link #DEFAULT_BASE}. */
    public static ArcJobs connect() {
        return connect(NetworkTableInstance.getDefault());
    }

    /** A client on {@code nt}, at {@link #DEFAULT_BASE}. */
    public static ArcJobs connect(NetworkTableInstance nt) {
        return connect(nt, DEFAULT_BASE);
    }

    /** A client on {@code nt}, with the Arc's topics under {@code base}. */
    public static ArcJobs connect(NetworkTableInstance nt, String base) {
        return connect(nt, base, Timer::getTimestamp);
    }

    static ArcJobs connect(NetworkTableInstance nt, String base, DoubleSupplier clock) {
        return new ArcJobs(ntLink(nt, base), clock);
    }

    static Link ntLink(NetworkTableInstance nt, String base) {
        StringPublisher request = nt.getStringTopic(base + "/Request")
                .publish(PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES);
        StringSubscriber response = nt.getStringTopic(base + "/Response").subscribe("",
                PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES, PubSubOption.pollStorage(RESPONSE_QUEUE));
        DoubleArraySubscriber status = nt.getDoubleArrayTopic(base + "/Status").subscribe(new double[0]);
        StringArraySubscriber jobs = nt.getStringArrayTopic(base + "/Jobs").subscribe(new String[0]);
        return new Link() {
            @Override
            public void send(String json) {
                request.set(json);
            }

            @Override
            public String[] receive() {
                return response.readQueueValues();
            }

            @Override
            public double[] status() {
                return status.get();
            }

            @Override
            public String[] jobs() {
                return jobs.get();
            }

            @Override
            public void close() {
                request.close();
                response.close();
                status.close();
                jobs.close();
            }
        };
    }

    // ------------------------------------------------------------------ polling

    /**
     * Poll every open client. {@link frc.lib.catalyst.opmode.CatalystOpMode} calls this at the start of
     * every loop; a robot without one calls it (or {@link #poll()}) itself.
     */
    public static void pollAll() {
        for (ArcJobs jobs : OPEN) {
            jobs.poll();
        }
    }

    /**
     * Read the Arc's status and answers, end every call whose timeout has passed, and complete their
     * futures, on this thread. Cheap and safe to call more than once a loop.
     */
    public void poll() {
        List<Runnable> done = new ArrayList<>();
        synchronized (this) {
            if (closed) {
                return;
            }
            double now = clock.getAsDouble();
            refresh(now);
            // Answers first, so an answer that arrived in the same loop its timeout passed still counts.
            for (String text : link.receive()) {
                answer(text, now, done);
            }
            for (Iterator<Pending> it = pending.values().iterator(); it.hasNext(); ) {
                Pending p = it.next();
                if (now >= p.deadline()) {
                    it.remove();
                    timeouts++;
                    failed++;
                    done.add(fail(p, ArcJobException.Reason.TIMEOUT,
                            String.format(Locale.ROOT, "no answer in %.0f ms",
                                    (p.deadline() - p.sentAt()) * 1000)));
                }
            }
            publish();
        }
        // Completed outside the lock: a callback may make the next call.
        done.forEach(Runnable::run);
    }

    private void refresh(double now) {
        double[] s = link.status();
        if (s.length >= 1 && Double.isFinite(s[0]) && Double.compare(s[0], lastBeat) != 0) {
            lastBeat = s[0];
            lastBeatAt = now;
            status = new Status(s[0], s.length > 1 ? (int) s[1] : 0, s.length > 2 ? (int) s[2] : 0,
                    s.length > 3 ? (int) s[3] : 0, s.length > 4 ? s[4] : Double.NaN);
        }
        jobs = List.of(link.jobs());
        Mode next = now - lastBeatAt <= STALE_SECONDS ? Mode.ONLINE
                : mode == Mode.WAITING ? Mode.WAITING : Mode.LOST;
        if (next != mode) {
            if (next == Mode.LOST) {
                DriverStationErrors.reportWarning("[ArcJobs] Arc lost: " + pending.size()
                        + " job(s) waiting will time out; the robot carries on without it", false);
            }
            mode = next;
        }
    }

    private void answer(String text, double now, List<Runnable> done) {
        Map<String, Object> m;
        long id;
        try {
            m = MiniJson.readObject(text);
            if (!(m.get("id") instanceof Number n)) {
                throw new IllegalArgumentException("no id");
            }
            id = n.longValue();
        } catch (IllegalArgumentException e) {
            // Cannot say which call it answers: that call times out.
            malformed++;
            return;
        }
        Pending p = pending.remove(id);
        if (p == null) {
            late++;
            return;
        }
        lastLatencyMs = (now - p.sentAt()) * 1000;
        if (m.get("ms") instanceof Number ms) {
            lastArcMs = ms.doubleValue();
        }
        Object ok = m.get("ok");
        if (Boolean.TRUE.equals(ok)) {
            Object result = m.getOrDefault("result", Map.of());
            if (!(result instanceof Map<?, ?>)) {
                malformed++;
                failed++;
                done.add(fail(p, ArcJobException.Reason.MALFORMED, "result is not an object"));
                return;
            }
            @SuppressWarnings("unchecked")
            Map<String, Object> r = (Map<String, Object>) result;
            Object value;
            try {
                value = p.parse().apply(r);
            } catch (RuntimeException e) {
                malformed++;
                failed++;
                done.add(fail(p, ArcJobException.Reason.MALFORMED, e.getMessage()));
                return;
            }
            completed++;
            done.add(() -> p.future().complete(value));
        } else if (Boolean.FALSE.equals(ok)) {
            failed++;
            done.add(fail(p, ArcJobException.Reason.FAILED, String.valueOf(m.getOrDefault("error", ""))));
        } else {
            malformed++;
            failed++;
            done.add(fail(p, ArcJobException.Reason.MALFORMED, "no ok"));
        }
    }

    private static Runnable fail(Pending p, ArcJobException.Reason reason, String message) {
        ArcJobException e = new ArcJobException(reason, p.job(), p.id(), message);
        return () -> p.future().completeExceptionally(e);
    }

    private void publish() {
        CatalystLog.log(LOG + "Mode", mode.name());
        CatalystLog.log(LOG + "Pending", (long) pending.size());
        CatalystLog.log(LOG + "Sent", sent);
        CatalystLog.log(LOG + "Completed", completed);
        CatalystLog.log(LOG + "Failed", failed);
        CatalystLog.log(LOG + "Timeouts", timeouts);
        CatalystLog.log(LOG + "Malformed", malformed);
        CatalystLog.log(LOG + "Late", late);
        CatalystLog.log(LOG + "LatencyMs", lastLatencyMs);
        CatalystLog.log(LOG + "ArcMs", lastArcMs);
        if (status != null) {
            CatalystLog.log(LOG + "ArcStatus",
                    new double[] {status.queued(), status.running(), status.workers(), status.cpuTempC()});
        }
    }

    // ------------------------------------------------------------------ calls

    /**
     * Ask the Arc for {@code job} with {@code args}, waiting {@link #DEFAULT_TIMEOUT_SECONDS}. The future
     * completes with the job's {@code result} object, or exceptionally with an {@link ArcJobException}.
     */
    public CompletableFuture<Map<String, Object>> call(String job, Map<String, ?> args) {
        return call(job, args, DEFAULT_TIMEOUT_SECONDS);
    }

    /** As {@link #call(String, Map)}, waiting {@code timeoutSeconds}. */
    public CompletableFuture<Map<String, Object>> call(String job, Map<String, ?> args, double timeoutSeconds) {
        return submit(job, args, timeoutSeconds, r -> r);
    }

    /**
     * {@code path.plan}: a collision-free path from {@code from} to {@code to} around round
     * {@code obstacles}, waiting {@link #PATH_PLAN_TIMEOUT_SECONDS}. Completes with the poses, the first
     * near {@code from} and the last near {@code to}.
     */
    public CompletableFuture<List<Pose2d>> planPath(Pose2d from, Pose2d to, List<Obstacle> obstacles,
                                                    PathLimits limits) {
        return planPath(from, to, obstacles, limits, PATH_PLAN_TIMEOUT_SECONDS);
    }

    /** As {@link #planPath(Pose2d, Pose2d, List, PathLimits)}, waiting {@code timeoutSeconds}. */
    public CompletableFuture<List<Pose2d>> planPath(Pose2d from, Pose2d to, List<Obstacle> obstacles,
                                                    PathLimits limits, double timeoutSeconds) {
        List<Map<String, Object>> obs = new ArrayList<>();
        boolean finite = limits != null && finite(from) && finite(to) && Double.isFinite(limits.maxVelocity())
                && Double.isFinite(limits.maxAcceleration()) && Double.isFinite(limits.robotRadius());
        for (Obstacle o : obstacles == null ? List.<Obstacle>of() : obstacles) {
            finite &= Double.isFinite(o.x()) && Double.isFinite(o.y()) && Double.isFinite(o.radius());
            Map<String, Object> m = new LinkedHashMap<>();
            m.put("x", o.x());
            m.put("y", o.y());
            m.put("r", o.radius());
            obs.add(m);
        }
        if (!finite) {
            return CompletableFuture.failedFuture(new ArcJobException(ArcJobException.Reason.INVALID,
                    "path.plan", 0, "a pose, obstacle or limit is not a number"));
        }
        Map<String, Object> args = new LinkedHashMap<>();
        args.put("from", pose(from));
        args.put("to", pose(to));
        args.put("obstacles", obs);
        args.put("max_v", limits.maxVelocity());
        args.put("max_a", limits.maxAcceleration());
        args.put("robot_radius", limits.robotRadius());
        return submit("path.plan", args, timeoutSeconds, r -> poses(list(r, "poses")));
    }

    /** {@code can.health}: the Arc's view of the CAN bus. */
    public CompletableFuture<CanHealth> canHealth() {
        return submit("can.health", Map.of(), DEFAULT_TIMEOUT_SECONDS, r -> {
            List<CanDevice> devices = new ArrayList<>();
            for (Object o : list(r, "devices")) {
                Map<String, Object> d = map(o);
                List<String> flags = new ArrayList<>();
                if (d.get("flags") instanceof List<?> fl) {
                    fl.forEach(f -> flags.add(String.valueOf(f)));
                }
                devices.add(new CanDevice((long) number(d, "id"), text(d, "type"), text(d, "manufacturer"),
                        (int) optional(d, "number"), optional(d, "fps"), optional(d, "last_seen"),
                        List.copyOf(flags)));
            }
            return new CanHealth(List.copyOf(devices), optional(r, "bus_load"), text(r, "mode"));
        });
    }

    /** {@code log.start}: start recording a log on the Arc named {@code name}. Completes with its result. */
    public CompletableFuture<Map<String, Object>> startLog(String name) {
        return call("log.start", Map.of("name", name));
    }

    /** {@code log.stop}: stop the Arc's log. Completes with its result. */
    public CompletableFuture<Map<String, Object>> stopLog() {
        return call("log.stop", Map.of());
    }

    /** {@code log.list}: the Arc's logs. Completes with its result. */
    public CompletableFuture<Map<String, Object>> listLogs() {
        return call("log.list", Map.of());
    }

    /** {@code sys.status}: the Arc's own report on itself. Completes with its result. */
    public CompletableFuture<Map<String, Object>> sysStatus() {
        return call("sys.status", Map.of());
    }

    /**
     * {@code echo}: the Arc sends {@code payload} back after working {@code workMs}. For measuring the
     * round trip and checking the service. Completes with the result object.
     */
    public CompletableFuture<Map<String, Object>> echo(Object payload, double workMs) {
        Map<String, Object> args = new LinkedHashMap<>();
        args.put("payload", payload);
        args.put("work_ms", workMs);
        return call("echo", args);
    }

    @SuppressWarnings("unchecked")
    private <T> CompletableFuture<T> submit(String job, Map<String, ?> args, double timeoutSeconds,
                                            Function<Map<String, Object>, T> parse) {
        List<Runnable> done = new ArrayList<>();
        CompletableFuture<Object> future = new CompletableFuture<>();
        synchronized (this) {
            if (closed) {
                return CompletableFuture.failedFuture(
                        new ArcJobException(ArcJobException.Reason.CLOSED, job, 0, "the client is closed"));
            }
            double now = clock.getAsDouble();
            refresh(now);
            if (!availableNow(job)) {
                return CompletableFuture.failedFuture(new ArcJobException(ArcJobException.Reason.UNAVAILABLE, job, 0,
                        mode == Mode.ONLINE ? "the Arc does not list it"
                                : "the Arc is " + mode.name().toLowerCase(Locale.ROOT)));
            }
            while (pending.size() >= MAX_PENDING) {
                Iterator<Pending> it = pending.values().iterator();
                Pending oldest = it.next();
                it.remove();
                evicted++;
                failed++;
                done.add(fail(oldest, ArcJobException.Reason.EVICTED, "more than " + MAX_PENDING + " calls waiting"));
            }
            long id = IDS.incrementAndGet();
            Map<String, Object> request = new LinkedHashMap<>();
            request.put("id", id);
            request.put("job", job);
            request.put("args", args == null ? Map.of() : args);
            double timeout = Double.isFinite(timeoutSeconds) && timeoutSeconds > 0
                    ? timeoutSeconds : DEFAULT_TIMEOUT_SECONDS;
            pending.put(id, new Pending(id, job, now, now + timeout, future, parse));
            link.send(MiniJson.write(request));
            sent++;
        }
        // An evicted call is failed on the caller's thread, outside the lock.
        done.forEach(Runnable::run);
        return (CompletableFuture<T>) (CompletableFuture<?>) future;
    }

    // ------------------------------------------------------------------ state

    /** Whether the Arc's beat is fresh. */
    public synchronized boolean available() {
        refresh(clock.getAsDouble());
        return mode == Mode.ONLINE;
    }

    /** Whether the Arc's beat is fresh and it lists {@code job}. */
    public synchronized boolean available(String job) {
        refresh(clock.getAsDouble());
        return availableNow(job);
    }

    private boolean availableNow(String job) {
        return mode == Mode.ONLINE && jobs.contains(job);
    }

    /** Whether the Arc is there now, as of the last poll. */
    public synchronized Mode mode() {
        return mode;
    }

    /** The Arc's last status, if one has been seen. */
    public synchronized Optional<Status> status() {
        return Optional.ofNullable(status);
    }

    /** The jobs the Arc lists, as of the last poll. */
    public synchronized List<String> jobs() {
        return jobs;
    }

    /** Calls waiting for an answer. */
    public synchronized int pending() {
        return pending.size();
    }

    /** Calls that timed out. */
    public synchronized long timeouts() {
        return timeouts;
    }

    /** Answers that could not be read. */
    public synchronized long malformed() {
        return malformed;
    }

    /** Answers to calls that had already ended (timed out or evicted), or to another client. */
    public synchronized long late() {
        return late;
    }

    /** Calls failed because too many were waiting. */
    public synchronized long evicted() {
        return evicted;
    }

    /** The last round trip as the robot saw it, milliseconds, or NaN before the first. */
    public synchronized double lastLatencyMs() {
        return lastLatencyMs;
    }

    /** Fail every waiting call with {@code CLOSED}, stop polling and release the topics. */
    @Override
    public void close() {
        List<Runnable> done = new ArrayList<>();
        synchronized (this) {
            if (closed) {
                return;
            }
            closed = true;
            OPEN.remove(this);
            for (Pending p : pending.values()) {
                done.add(fail(p, ArcJobException.Reason.CLOSED, "the client was closed"));
            }
            pending.clear();
            link.close();
        }
        done.forEach(Runnable::run);
    }

    // ------------------------------------------------------------------ JSON helpers

    private static Map<String, Object> pose(Pose2d p) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("x", p.getX());
        m.put("y", p.getY());
        m.put("theta", p.getRotation().getRadians());
        return m;
    }

    private static List<Pose2d> poses(List<?> raw) {
        List<Pose2d> out = new ArrayList<>(raw.size());
        for (Object o : raw) {
            Map<String, Object> m = map(o);
            Pose2d p = new Pose2d(number(m, "x"), number(m, "y"), new Rotation2d(number(m, "theta")));
            out.add(p);
        }
        return List.copyOf(out);
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> map(Object o) {
        if (!(o instanceof Map<?, ?>)) {
            throw new IllegalArgumentException("expected an object, got " + o);
        }
        return (Map<String, Object>) o;
    }

    private static List<?> list(Map<String, Object> m, String key) {
        if (!(m.get(key) instanceof List<?> l)) {
            throw new IllegalArgumentException("'" + key + "' is not a list");
        }
        return l;
    }

    private static double number(Map<String, Object> m, String key) {
        if (!(m.get(key) instanceof Number n) || !Double.isFinite(n.doubleValue())) {
            throw new IllegalArgumentException("'" + key + "' is not a number");
        }
        return n.doubleValue();
    }

    private static double optional(Map<String, Object> m, String key) {
        return m.get(key) instanceof Number n ? n.doubleValue() : Double.NaN;
    }

    private static String text(Map<String, Object> m, String key) {
        Object v = m.get(key);
        return v == null ? "" : String.valueOf(v);
    }

    private static boolean finite(Pose2d p) {
        return p != null && Double.isFinite(p.getX()) && Double.isFinite(p.getY())
                && Double.isFinite(p.getRotation().getRadians());
    }
}
