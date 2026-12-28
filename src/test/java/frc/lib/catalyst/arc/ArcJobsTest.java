package frc.lib.catalyst.arc;

import frc.lib.catalyst.util.MiniJson;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StringSubscriber;

import java.io.IOException;
import java.net.ServerSocket;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.CompletionException;
import java.util.function.BooleanSupplier;
import java.util.function.Function;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

/**
 * ARC JOBS (2026-12-28): {@link ArcJobs} against an in-process fake Arc. The robot is a NetworkTables
 * server and the fake Arc a client of it on loopback, as on a robot, so the topics, the {@code SEND_ALL}
 * options and the response queue are the real ones. The client's clock is the test's: only delivery
 * waits on real time, and every wait is for a condition, never a fixed sleep.
 */
class ArcJobsTest {

    private static final String BASE = "/Test/Arc/Jobs";
    private static final List<String> ALL_JOBS =
            List.of("path.plan", "ghost.smooth", "can.health", "log.start", "log.stop", "log.list", "sys.status", "echo");

    private NetworkTableInstance robot;
    private NetworkTableInstance arcNt;
    private FakeArc arc;
    private ArcJobs jobs;
    private double now = 100.0;
    private Path persist;

    /** The Arc side of the contract: answers each request with what {@link #handler} returns. */
    private static final class FakeArc implements AutoCloseable {
        final StringSubscriber request;
        final StringPublisher response;
        final DoubleArrayPublisher status;
        final StringArrayPublisher jobsTopic;
        final List<Map<String, Object>> received = new ArrayList<>();
        /** A request to the answer to publish, or null for none. */
        Function<Map<String, Object>, String> handler = ArcJobsTest::echoBack;
        double beat;

        FakeArc(NetworkTableInstance nt) {
            request = nt.getStringTopic(BASE + "/Request").subscribe("",
                    PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES, PubSubOption.pollStorage(256));
            response = nt.getStringTopic(BASE + "/Response").publish(PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES);
            status = nt.getDoubleArrayTopic(BASE + "/Status").publish();
            jobsTopic = nt.getStringArrayTopic(BASE + "/Jobs").publish();
        }

        void beat(List<String> names) {
            beat++;
            status.set(new double[] {beat, 0, 0, 4, 51.5});
            jobsTopic.set(names.toArray(new String[0]));
        }

        /** Answer every request that has arrived. */
        void serve() {
            for (String text : request.readQueueValues()) {
                Map<String, Object> req = MiniJson.readObject(text);
                received.add(req);
                String answer = handler.apply(req);
                if (answer != null) {
                    response.set(answer);
                }
            }
        }

        @Override
        public void close() {
            request.close();
            response.close();
            status.close();
            jobsTopic.close();
        }
    }

    static String echoBack(Map<String, Object> req) {
        return ok(req, Map.of("payload", String.valueOf(argsOf(req).get("payload"))));
    }

    @SuppressWarnings("unchecked")
    static Map<String, Object> argsOf(Map<String, Object> req) {
        return (Map<String, Object>) req.get("args");
    }

    static String ok(Map<String, Object> req, Object result) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("id", ((Number) req.get("id")).longValue());
        m.put("ok", true);
        m.put("result", result);
        m.put("ms", 1.5);
        return MiniJson.write(m);
    }

    static String error(Map<String, Object> req, String text) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("id", ((Number) req.get("id")).longValue());
        m.put("ok", false);
        m.put("error", text);
        m.put("ms", 0.2);
        return MiniJson.write(m);
    }

    @BeforeEach
    void setUp() throws IOException {
        int port;
        try (ServerSocket s = new ServerSocket(0)) {
            port = s.getLocalPort();
        }
        persist = Files.createTempFile("arcjobs-nt", ".json");
        robot = NetworkTableInstance.create();
        robot.startServer(persist.toString(), "127.0.0.1", "", port);
        arcNt = NetworkTableInstance.create();
        arcNt.startClient("fake-arc");
        arcNt.setServer("127.0.0.1", port);
        jobs = ArcJobs.connect(robot, BASE, () -> now);
        arc = new FakeArc(arcNt);
        until("the fake Arc connects", arcNt::isConnected);
    }

    @AfterEach
    void tearDown() throws IOException {
        jobs.close();
        arc.close();
        arcNt.close();
        robot.close();
        Files.deleteIfExists(persist);
    }

    /** Run both sides until {@code done}, in real time, failing after five seconds. */
    private void until(String what, BooleanSupplier done) {
        long deadline = System.nanoTime() + 5_000_000_000L;
        while (!done.getAsBoolean()) {
            if (System.nanoTime() > deadline) {
                fail("timed out waiting for " + what);
            }
            robot.flush();
            arcNt.flush();
            arc.serve();
            jobs.poll();
            try {
                Thread.sleep(2);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                fail("interrupted");
            }
        }
    }

    private void arcOnline() {
        arc.beat(ALL_JOBS);
        until("the Arc's beat", () -> jobs.available("echo"));
    }

    private static ArcJobException.Reason reason(CompletableFuture<?> f) {
        assertTrue(f.isDone(), "not done");
        CompletionException e = assertThrows(CompletionException.class, f::join);
        return assertInstanceOf(ArcJobException.class, e.getCause()).reason();
    }

    // ------------------------------------------------------------------ tests

    @Test
    void echoRoundTripsAndCompletesInPoll() {
        arcOnline();
        CompletableFuture<Map<String, Object>> f = jobs.echo("hello", 0);
        assertFalse(f.isDone(), "completed before any poll");
        until("the answer", f::isDone);
        assertEquals("hello", f.join().get("payload"));
        Map<String, Object> req = arc.received.get(0);
        assertEquals("echo", req.get("job"));
        assertEquals(0.0, ((Number) argsOf(req).get("work_ms")).doubleValue());
        assertEquals(0, jobs.pending());
        assertTrue(jobs.lastLatencyMs() >= 0);
    }

    @Test
    void planPathSendsTheContractAndReadsPoses() {
        arcOnline();
        arc.handler = req -> ok(req, Map.of("duration", 1.2, "poses", List.of(
                Map.of("x", 1.0, "y", 2.0, "theta", 0.0),
                Map.of("x", 2.0, "y", 2.5, "theta", 0.5),
                Map.of("x", 3.0, "y", 3.0, "theta", 1.0))));
        CompletableFuture<List<Pose2d>> f = jobs.planPath(new Pose2d(1, 2, Rotation2d.ZERO),
                new Pose2d(3, 3, new Rotation2d(1.0)), List.of(new ArcJobs.Obstacle(2, 1, 0.3)),
                new ArcJobs.PathLimits(3.0, 4.0, 0.45));
        until("the path", f::isDone);
        List<Pose2d> path = f.join();
        assertEquals(3, path.size());
        assertEquals(2.5, path.get(1).getY(), 1e-12);
        assertEquals(1.0, path.get(2).getRotation().getRadians(), 1e-12);

        Map<String, Object> args = argsOf(arc.received.get(0));
        assertEquals("path.plan", arc.received.get(0).get("job"));
        assertEquals(Map.of("x", 3.0, "y", 3.0, "theta", 1.0), args.get("to"));
        assertEquals(List.of(Map.of("x", 2.0, "y", 1.0, "r", 0.3)), args.get("obstacles"));
        assertEquals(3.0, args.get("max_v"));
        assertEquals(4.0, args.get("max_a"));
        assertEquals(0.45, args.get("robot_radius"));
    }

    @Test
    void canHealthIsTyped() {
        arcOnline();
        arc.handler = req -> ok(req, Map.of("bus_load", 0.31, "mode", "FD", "devices", List.of(
                Map.of("id", 0x2040001, "type", "motor", "manufacturer", "CTRE", "number", 1, "fps", 100,
                        "last_seen", 0.01, "flags", List.of()),
                Map.of("id", 0x2040002, "type", "motor", "manufacturer", "CTRE", "number", 2, "fps", 0,
                        "last_seen", 3.2, "flags", List.of("silent")))));
        CompletableFuture<ArcJobs.CanHealth> f = jobs.canHealth();
        until("can health", f::isDone);
        ArcJobs.CanHealth h = f.join();
        assertEquals("FD", h.mode());
        assertEquals(0.31, h.busLoad(), 1e-12);
        assertEquals(2, h.devices().size());
        assertEquals(0x2040002L, h.devices().get(1).id());
        assertEquals(2, h.devices().get(1).number());
        assertEquals(List.of("silent"), h.devices().get(1).flags());
    }

    @Test
    void anArcErrorFailsTheCallWithItsText() {
        arcOnline();
        arc.handler = req -> error(req, "no route");
        CompletableFuture<Map<String, Object>> f = jobs.sysStatus();
        until("the error", f::isDone);
        assertEquals(ArcJobException.Reason.FAILED, reason(f));
        CompletionException e = assertThrows(CompletionException.class, f::join);
        assertTrue(e.getCause().getMessage().contains("no route"), e.getCause().getMessage());
    }

    @Test
    void noAnswerTimesOutAndALateAnswerIsIgnored() {
        arcOnline();
        List<Map<String, Object>> held = new ArrayList<>();
        arc.handler = req -> {
            held.add(req);
            return null;
        };
        CompletableFuture<List<Pose2d>> plan = jobs.planPath(new Pose2d(), new Pose2d(1, 0, Rotation2d.ZERO),
                List.of(), new ArcJobs.PathLimits(3, 4, 0.4));
        CompletableFuture<Map<String, Object>> echo = jobs.echo("x", 0);
        until("both requests reach the Arc", () -> held.size() == 2);

        now += ArcJobs.PATH_PLAN_TIMEOUT_SECONDS + 0.01;      // path.plan's 0.3 s passes, echo's 0.5 s not
        arc.beat(ALL_JOBS);
        until("the next beat", () -> plan.isDone() && jobs.available("echo"));
        assertEquals(ArcJobException.Reason.TIMEOUT, reason(plan));
        assertFalse(echo.isDone());

        now += 0.2;
        jobs.poll();
        assertEquals(ArcJobException.Reason.TIMEOUT, reason(echo));
        assertEquals(2, jobs.timeouts());
        assertEquals(0, jobs.pending());

        // The Arc answers after all: counted, and changes nothing.
        arc.response.set(ok(held.get(1), Map.of("payload", "x")));
        until("the late answer", () -> jobs.late() == 1);
        assertEquals(ArcJobException.Reason.TIMEOUT, reason(echo));
    }

    @Test
    void backToBackRequestsAllArriveAndOutOfOrderAnswersMatchById() {
        arcOnline();
        List<Map<String, Object>> held = new ArrayList<>();
        arc.handler = req -> {
            held.add(req);
            return null;
        };
        List<CompletableFuture<Map<String, Object>>> fs = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            fs.add(jobs.echo("p" + i, 0));                    // five in one loop
        }
        until("all five requests", () -> held.size() == 5);
        for (int i = 4; i >= 0; i--) {                        // answered last first
            arc.response.set(echoBack(held.get(i)));
        }
        until("all five answers", () -> fs.stream().allMatch(CompletableFuture::isDone));
        for (int i = 0; i < 5; i++) {
            assertEquals("p" + i, fs.get(i).join().get("payload"));
        }
        assertEquals(0, jobs.late());
    }

    @Test
    void anAbsentArcFailsAtOnceAndSendsNothingThenWorksWhenItArrives() {
        jobs.poll();
        assertEquals(ArcJobs.Mode.WAITING, jobs.mode());
        assertFalse(jobs.available());
        CompletableFuture<Map<String, Object>> early = jobs.echo("early", 0);
        assertEquals(ArcJobException.Reason.UNAVAILABLE, reason(early));

        arcOnline();
        assertEquals(ArcJobs.Mode.ONLINE, jobs.mode());
        assertEquals(51.5, jobs.status().orElseThrow().cpuTempC());
        CompletableFuture<Map<String, Object>> f = jobs.echo("later", 0);
        until("the answer", f::isDone);
        assertEquals("later", f.join().get("payload"));
        assertEquals(1, arc.received.size(), "the early call was sent");

        // The beat stops: the Arc is lost, and calls fail at once again.
        now += ArcJobs.STALE_SECONDS + 0.01;
        jobs.poll();
        assertEquals(ArcJobs.Mode.LOST, jobs.mode());
        assertEquals(ArcJobException.Reason.UNAVAILABLE, reason(jobs.echo("gone", 0)));

        // And it comes back.
        arc.beat(ALL_JOBS);
        until("the Arc's return", () -> jobs.mode() == ArcJobs.Mode.ONLINE);
    }

    @Test
    void aJobTheArcDoesNotListIsUnavailable() {
        arc.beat(List.of("echo"));
        until("the Arc's beat", () -> jobs.available("echo"));
        assertFalse(jobs.available("path.plan"));
        assertEquals(ArcJobException.Reason.UNAVAILABLE, reason(jobs.canHealth()));
    }

    @Test
    void malformedAnswersAreCountedAndNeverHang() {
        arcOnline();
        // Garbage: it cannot say which call it answers, so that call times out.
        arc.handler = req -> "{not json";
        CompletableFuture<Map<String, Object>> garbage = jobs.echo("a", 0);
        until("the garbage", () -> jobs.malformed() == 1);
        assertFalse(garbage.isDone());
        now += ArcJobs.DEFAULT_TIMEOUT_SECONDS + 0.01;
        arc.beat(ALL_JOBS);
        until("the next beat", () -> garbage.isDone() && jobs.available("echo"));
        assertEquals(ArcJobException.Reason.TIMEOUT, reason(garbage));

        // An id but no "ok": that call fails at once.
        arc.handler = req -> MiniJson.write(Map.of("id", ((Number) req.get("id")).longValue()));
        CompletableFuture<Map<String, Object>> noOk = jobs.echo("b", 0);
        until("no ok", noOk::isDone);
        assertEquals(ArcJobException.Reason.MALFORMED, reason(noOk));

        // ok, but a result that is not a path.
        arc.handler = req -> ok(req, Map.of("poses", List.of(Map.of("x", 1.0))));
        CompletableFuture<List<Pose2d>> badPath = jobs.planPath(new Pose2d(), new Pose2d(1, 1, Rotation2d.ZERO),
                List.of(), new ArcJobs.PathLimits(3, 4, 0.4));
        until("bad path", badPath::isDone);
        assertEquals(ArcJobException.Reason.MALFORMED, reason(badPath));
        assertEquals(3, jobs.malformed());
    }

    @Test
    void aPoseThatIsNotANumberIsNeverSent() {
        arcOnline();
        CompletableFuture<List<Pose2d>> f = jobs.planPath(new Pose2d(Double.NaN, 0, Rotation2d.ZERO),
                new Pose2d(1, 1, Rotation2d.ZERO), List.of(), new ArcJobs.PathLimits(3, 4, 0.4));
        assertEquals(ArcJobException.Reason.INVALID, reason(f));
        assertEquals(0, jobs.pending());
    }

    @Test
    void thePendingCapFailsTheOldest() {
        arcOnline();
        arc.handler = req -> null;
        List<CompletableFuture<Map<String, Object>>> fs = new ArrayList<>();
        for (int i = 0; i < ArcJobs.MAX_PENDING + 2; i++) {
            fs.add(jobs.echo(i, 0));
        }
        assertEquals(ArcJobs.MAX_PENDING, jobs.pending());
        assertEquals(2, jobs.evicted());
        assertEquals(ArcJobException.Reason.EVICTED, reason(fs.get(0)));
        assertEquals(ArcJobException.Reason.EVICTED, reason(fs.get(1)));
        assertFalse(fs.get(2).isDone());
        assertFalse(fs.get(fs.size() - 1).isDone());
    }

    @Test
    void closingFailsWhatWaitsAndPollAllSkipsIt() {
        arcOnline();
        arc.handler = req -> null;
        CompletableFuture<Map<String, Object>> f = jobs.echo("x", 0);
        jobs.close();
        assertEquals(ArcJobException.Reason.CLOSED, reason(f));
        assertEquals(ArcJobException.Reason.CLOSED, reason(jobs.echo("y", 0)));
        ArcJobs.pollAll();                                     // a closed client is not polled
    }

    @Test
    void aCallbackMayMakeTheNextCall() {
        arcOnline();
        List<CompletableFuture<Map<String, Object>>> second = new ArrayList<>();
        CompletableFuture<Map<String, Object>> first = jobs.echo("one", 0);
        first.thenAccept(r -> second.add(jobs.echo("two", 0)));
        until("the chain", () -> !second.isEmpty() && second.get(0).isDone());
        assertEquals("two", second.get(0).join().get("payload"));
    }
}
