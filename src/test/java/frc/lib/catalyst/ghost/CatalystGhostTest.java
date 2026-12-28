package frc.lib.catalyst.ghost;

import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.logging.RecordingSink;
import frc.lib.catalyst.util.AllianceFlipUtil;
import frc.lib.catalyst.util.RobotState;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.simulation.DriverStationSim;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * A drive recorded and run again, on the real scheduler. The robot that records is ideal, like a
 * simulation. The one that runs it answers late and can be held, pushed and started elsewhere.
 */
class CatalystGhostTest {

    private static final double DT = 0.02;

    /** What ran, and where the robot was. */
    private record Event(String what, double x, double y) {}

    @TempDir
    Path dir;

    private final Mechanism drive = new Mechanism() {
        @Override public String getName() { return "ghost test drive"; }
    };
    private final Mechanism intake = new Mechanism() {
        @Override public String getName() { return "ghost test intake"; }
    };
    private final Mechanism shooter = new Mechanism() {
        @Override public String getName() { return "ghost test shooter"; }
    };

    private double now = 100;
    private double x = 1;
    private double y = 2;
    private double h = 0;
    private double vx;
    private double vy;
    private double omega;
    /** Commanded velocity, and the share of the gap to it closed each loop: 1 is an ideal robot. */
    private double wantX;
    private double wantY;
    private double wantOmega;
    private double response = 1;
    /** What ground there is to drive on: 1 is carpet, 0 is stuck fast. */
    private double grip = 1;
    /** RECOVERY (2026-12-27): another robot pushing this one, metres per second on top of its own. */
    private double shoveX;
    private double shoveY;
    /** RECOVERY (2026-12-27): telemetry, for the tests that read it. */
    private RecordingSink sink;

    private boolean hasPiece = true;
    private boolean atSpeed = true;
    private double shotSeconds = 0.4;
    private Optional<Rotation2d> vision = Optional.empty();
    private final List<Event> events = new ArrayList<>();
    private CatalystGhost ghost;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        ghost = builder().build();
    }

    /** The ghost every test drives, up to build(). */
    private CatalystGhost.Builder builder() {
        return CatalystGhost.on(drive, this::pose, (a, b, c) -> {
                    wantX = a;
                    wantY = b;
                    wantOmega = c;
                }, 4.5, 10)
                .clock(() -> now)
                .directory(dir)
                .action("intake", Commands.startEnd(() -> note("intake on"), () -> note("intake off"), intake))
                .action("shoot", Commands.of("shot", co -> {
                    note("shot");
                    double began = now;
                    while (now - began < shotSeconds) {
                        co.yield();
                    }
                    note("shot over");
                }, shooter), shot -> shot
                        .onlyIf("has a piece", () -> hasPiece)
                        .whenReady("shooter at speed", () -> atSpeed)
                        .aligned(0.05, 1.5)
                        .facing(() -> vision)
                        .mustFinish());
    }

    @AfterEach
    void tidy() {
        if (sink != null) {
            sink.restore();
        }
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    private Pose2d pose() {
        return new Pose2d(x, y, new Rotation2d(h));
    }

    private void note(String what) {
        events.add(new Event(what, x, y));
    }

    private Event event(String what) {
        return events.stream().filter(e -> e.what().equals(what)).findFirst()
                .orElseThrow(() -> new AssertionError("no " + what + " in " + events));
    }

    private boolean happened(String what) {
        return events.stream().anyMatch(e -> e.what().equals(what));
    }

    private void loop() {
        now += DT;
        Scheduler.getDefault().run();
        vx += response * (wantX - vx);
        vy += response * (wantY - vy);
        omega += response * (wantOmega - omega);
        x += grip * vx * DT + shoveX * DT;
        y += grip * vy * DT + shoveY * DT;
        h += omega * DT;
    }

    private void loops(double seconds) {
        for (int i = 0; i < Math.round(seconds / DT); i++) {
            loop();
        }
    }

    /** Out 4 m with the intake on for the last part, back along a curve while turning, and shoot. */
    private List<Pose2d> driveAndRecord() {
        Command record = ghost.record("test");
        Command intaking = ghost.button("intake");
        Command shoot = ghost.button("shoot");
        Scheduler scheduler = Scheduler.getDefault();
        scheduler.schedule(record);
        loops(1);                                        // the driver thinks about it
        List<Pose2d> path = new ArrayList<>();
        for (int i = 0; i < 300; i++) {
            double t = i * DT;
            double ease = Math.sin(Math.PI * (t % 3) / 3);
            wantX = (t < 3 ? 2.1 : -1.5) * ease;
            wantY = t < 3 ? 0 : 0.6 * ease;
            wantOmega = t < 3 ? 0 : 0.5 * ease;
            if (i == 75) {
                scheduler.schedule(intaking);
            }
            if (i == 150) {
                scheduler.cancel(intaking);
            }
            loop();
            path.add(pose());
        }
        wantX = wantY = wantOmega = 0;
        loops(0.2);
        scheduler.schedule(shoot);
        loops(1);
        scheduler.cancel(record);
        loops(0.1);
        assertFalse(ghost.isRecording());
        assertEquals(List.of("test"), ghost.names());
        assertEquals(List.of(), ghost.check("test"));
        return path;
    }

    private void backToStart() {
        x = 1;
        y = 2;
        h = 0;
        vx = vy = omega = 0;
        events.clear();
    }

    private GhostResult run(double atMost) {
        Command auto = ghost.auto("test");
        Scheduler.getDefault().schedule(auto);
        loops(0.04);
        for (double t = 0; t < atMost && Scheduler.getDefault().isScheduledOrRunning(auto); t += DT) {
            loop();
        }
        Scheduler.getDefault().cancel(auto);
        loop();
        return ghost.lastResult().orElseThrow();
    }

    @Test
    void aDriveRunsAgainOnASlowerRobotWithEveryActionInItsPlace() {
        List<Pose2d> driven = driveAndRecord();
        Event on = event("intake on");
        Event off = event("intake off");
        Pose2d end = pose();
        backToStart();
        response = 0.25;                                  // a real drivetrain answers late

        GhostResult result = run(20);

        assertTrue(result.finished(), result.summary());
        assertEquals(List.of("intake", "shoot"), result.ran());
        assertEquals(end.getX(), x, 0.05);
        assertEquals(end.getY(), y, 0.05);
        assertEquals(end.getRotation().getRadians(), h, Math.toRadians(3));
        assertEquals(on.x(), event("intake on").x(), 0.2, "the intake starts where it did");
        assertEquals(off.x(), event("intake off").x(), 0.2, "and stops where it did");
        assertTrue(happened("shot over"));
        assertTrue(result.worstError() < 0.2, result.summary());
        assertTrue(result.seconds() < 9, "the second of waiting at the start is not replayed: " + result.summary());
        assertTrue(driven.size() > 200);
    }

    @Test
    void aRobotHeldUpOnTheBumpStillDrivesTheWholeRouteAndActsInTheRightPlace() {
        driveAndRecord();
        Event on = event("intake on");
        backToStart();
        Command auto = ghost.auto("test");
        Scheduler.getDefault().schedule(auto);
        loops(0.8);
        grip = 0.25;                                      // climbing
        loops(1.0);
        grip = 1;
        for (int i = 0; i < 1000 && Scheduler.getDefault().isScheduledOrRunning(auto); i++) {
            loop();
        }
        GhostResult result = ghost.lastResult().orElseThrow();
        assertTrue(result.finished(), result.summary());
        assertTrue(result.seconds() > result.planSeconds() + 0.2, "it took longer: " + result.summary());
        assertEquals(on.x(), event("intake on").x(), 0.2, "the intake waited for the robot");
    }

    @Test
    void aShotWaitsForTheFlywheelAndTheRobotDoesNotLeaveBeforeItIsOver() {
        driveAndRecord();
        backToStart();
        atSpeed = false;
        shotSeconds = 1.2;                                // three times as long as in the recording
        Command auto = ghost.auto("test");
        Scheduler.getDefault().schedule(auto);
        loops(8.0);
        assertFalse(happened("shot"), "not at speed, so no shot");
        assertTrue(Scheduler.getDefault().isScheduledOrRunning(auto), "and it is still waiting");
        atSpeed = true;
        loops(0.1);
        assertTrue(happened("shot"));
        loops(3);
        assertTrue(happened("shot over"));
        assertTrue(ghost.lastResult().orElseThrow().finished(), ghost.lastResult().orElseThrow().summary());
    }

    @Test
    void aShotWithoutAPieceIsSkippedAndTheRunIsNotCalledFinished() {
        driveAndRecord();
        backToStart();
        hasPiece = false;
        GhostResult result = run(20);
        assertFalse(happened("shot"));
        assertFalse(result.finished());
        assertEquals(List.of("shoot skipped, not true: has a piece"), result.problems());
        assertTrue(result.finalError() < 0.05, "the rest of the route was still driven: " + result.summary());
    }

    @Test
    void visionFinishesTheAimAndAWildReadingIsIgnored() {
        driveAndRecord();
        double recorded = h;
        for (double off : new double[] {8, 90}) {
            backToStart();
            vision = Optional.of(new Rotation2d(recorded + Math.toRadians(off)));
            double[] atShot = {Double.NaN};
            Command auto = ghost.auto("test");
            Scheduler.getDefault().schedule(auto);
            for (int i = 0; i < 1000; i++) {
                loop();
                if (Double.isNaN(atShot[0]) && happened("shot")) {
                    atShot[0] = h;
                }
            }
            assertEquals(recorded + Math.toRadians(off > 25 ? 0 : off), atShot[0], Math.toRadians(2));
            assertTrue(ghost.lastResult().orElseThrow().finished(), ghost.lastResult().orElseThrow().summary());
        }
    }

    @Test
    void aRobotThatCannotMoveGivesUpAndSaysWhere() {
        driveAndRecord();
        backToStart();
        Command auto = ghost.auto("test");
        Scheduler.getDefault().schedule(auto);
        loops(1);
        grip = 0;
        loops(5);
        assertFalse(Scheduler.getDefault().isScheduledOrRunning(auto));
        assertEquals(0, wantX, "and it is told to stop");
        GhostResult result = ghost.lastResult().orElseThrow();
        assertFalse(result.finished());
        assertTrue(result.summary().contains("stuck"), result.summary());
        assertTrue(result.summary().contains("shoot never ran"), result.summary());
    }

    @Test
    void anAutonomousThatIsCutOffSaysWhatItMissedAndLetsGoOfEverything() {
        driveAndRecord();
        backToStart();
        Command auto = ghost.auto("test");
        Scheduler.getDefault().schedule(auto);
        loops(2);
        assertTrue(happened("intake on"));
        Scheduler.getDefault().cancel(auto);
        loops(0.1);
        assertTrue(happened("intake off"), "the intake stops with the autonomous");
        assertEquals(0, wantX);
        GhostResult result = ghost.lastResult().orElseThrow();
        assertFalse(result.finished());
        assertTrue(result.summary().contains("cut off"), result.summary());
    }

    @Test
    void aRobotInTheWrongPlaceOrWithoutTheDriveStaysStill() {
        driveAndRecord();
        backToStart();
        x = 4;
        GhostResult result = run(1);
        assertFalse(result.finished());
        assertTrue(result.summary().contains("not started"), result.summary());
        assertEquals(4, x, 1e-9);

        Command missing = ghost.auto("never driven");
        Scheduler.getDefault().schedule(missing);
        loops(0.1);
        assertTrue(ghost.lastResult().orElseThrow().summary().contains("cannot run"));
        assertEquals(4, x, 1e-9);
    }

    @Test
    void aBadTakeDoesNotReplaceAGoodOneAndAnOldOneIsKept() throws Exception {
        driveAndRecord();
        String good = Files.readString(dir.resolve("test.ghost"));
        Command record = ghost.record("test");
        Scheduler.getDefault().schedule(record);
        loops(1);
        Scheduler.getDefault().cancel(record);
        loops(0.1);
        assertEquals(good, Files.readString(dir.resolve("test.ghost")), "nothing was driven, so nothing was saved");
        backToStart();
        driveAndRecord();
        assertEquals(good, Files.readString(dir.resolve("test.ghost.bak")));
    }

    @Test
    void anActionThatNeedsTheDrivetrainIsRefusedWhenItIsRegistered() {
        CatalystGhost.Builder b = CatalystGhost.on(drive, this::pose, (a, c, d) -> {}, 4, 10);
        assertThrows(IllegalArgumentException.class, () -> b.action("aim", Commands.run(() -> {}, drive)));
        assertThrows(IllegalArgumentException.class, () -> ghost.button("climb"));
        assertThrows(IllegalArgumentException.class, () -> ghost.record("../escape"));
    }

    // ------------------------------------------------ ARC ASSIST (2026-12-27)

    /**
     * Runs the recorded drive on a robot whose wheels slip (odometry sees 85% of the travel), with an
     * Arc publishing the true pose until {@code arcDiesAfter} seconds into the run.
     */
    private GhostResult runWithArc(double arcDiesAfter) {
        NetworkTableInstance nt = NetworkTableInstance.create();
        try (StructPublisher<Pose2d> arcPose = nt.getStructTopic("/Arc/Pose", Pose2d.struct).publish();
             DoubleArrayPublisher arcHealth = nt.getDoubleArrayTopic("/Arc/Health").publish();
             StringPublisher arcState = nt.getStringTopic("/Arc/State").publish()) {
            CatalystGhost assisted = CatalystGhost.on(drive,
                            () -> new Pose2d(1 + 0.85 * (x - 1), 2 + 0.85 * (y - 2), new Rotation2d(h)),
                            (a, b, c) -> {
                                wantX = a;
                                wantY = b;
                                wantOmega = c;
                            }, 4.5, 10)
                    .clock(() -> now)
                    .directory(dir)
                    .arcAssist(nt, "/Arc")
                    .action("intake", Commands.startEnd(() -> note("intake on"), () -> note("intake off"), intake))
                    .action("shoot", Commands.of("shot", co -> note("shot"), shooter))
                    .build();
            double began = now;
            double[] beat = {0};
            Runnable arc = () -> {
                if (now - began < arcDiesAfter) {
                    arcPose.set(pose());
                    arcHealth.set(new double[] {++beat[0], 1, 0.03, 0.5});
                    arcState.set("TRACKING");
                }
            };
            Command auto = assisted.auto("test");
            arc.run();
            Scheduler.getDefault().schedule(auto);
            for (double t = 0; t < 25 && (t < 0.1 || Scheduler.getDefault().isScheduledOrRunning(auto)); t += DT) {
                arc.run();
                loop();
            }
            Scheduler.getDefault().cancel(auto);
            loop();
            lastAssist = assisted.arcAssist().orElseThrow();
            return assisted.lastResult().orElseThrow();
        } finally {
            nt.close();
        }
    }

    private ArcAssist lastAssist;

    @Test
    void withTheArcAliveSlippingWheelsDoNotMoveTheEnd() {
        driveAndRecord();
        Pose2d end = pose();
        backToStart();

        GhostResult result = runWithArc(Double.POSITIVE_INFINITY);

        assertTrue(result.finished(), result.summary());
        assertEquals(ArcAssist.Mode.ARC, lastAssist.mode());
        assertEquals(end.getX(), x, 0.1);
        assertEquals(end.getY(), y, 0.1);
    }

    @Test
    void whenTheArcDiesMidRunTheGhostStillFinishesOnTheRobotsOwnPose() {
        driveAndRecord();
        Pose2d end = pose();
        backToStart();

        GhostResult result = runWithArc(2.0);

        assertTrue(result.finished(), "a dead Arc must not stop the auto: " + result.summary());
        assertEquals(ArcAssist.Mode.FALLBACK, lastAssist.mode());
        // Worse than with the Arc (odometry slips from 2 s on), but it gets there.
        assertTrue(Math.hypot(end.getX() - x, end.getY() - y) < 0.8,
                String.format("ended (%.2f, %.2f), recorded end (%.2f, %.2f)", x, y, end.getX(), end.getY()));
    }

    // ------------------------------------------------ RECOVERY (2026-12-27)

    /** Loops a shove lasts: 0.16 s, a hard hit from another robot. */
    private static final int SHOVE_LOOPS = 8;

    /** Another robot pushing this one {@code dx}, {@code dy} metres, once {@code when} holds. */
    private record Shove(BooleanSupplier when, double dx, double dy) {}

    /** The robot's x every loop from the end of the first shove until the intake stopped: its progress out. */
    private final List<Double> outward = new ArrayList<>();

    /** Runs the recorded drive, with the shoves given one after another. */
    private GhostResult runShoved(Shove... shoves) {
        outward.clear();
        Command auto = ghost.auto("test");
        Scheduler.getDefault().schedule(auto);
        loops(0.04);
        int given = 0;
        int pushing = 0;
        for (double t = 0; t < 20 && Scheduler.getDefault().isScheduledOrRunning(auto); t += DT) {
            if (pushing == 0 && given < shoves.length && shoves[given].when().getAsBoolean()) {
                shoveX = shoves[given].dx() / (SHOVE_LOOPS * DT);
                shoveY = shoves[given].dy() / (SHOVE_LOOPS * DT);
                pushing = SHOVE_LOOPS;
                given++;
            }
            loop();
            if (pushing > 0 && --pushing == 0) {
                shoveX = shoveY = 0;
            }
            if (given > 0 && pushing == 0 && !happened("intake off")) {
                outward.add(x);
            }
        }
        Scheduler.getDefault().cancel(auto);
        loop();
        assertEquals(shoves.length, given, "every shove was given");
        return ghost.lastResult().orElseThrow();
    }

    /** The recorded actions, where the driver did them. */
    private record Recorded(Event intakeOn, Event intakeOff, Event shot, Pose2d end) {

        void happenedAgainIn(List<Event> replayed, Pose2d endedAt, String what) {
            Event on = find(replayed, "intake on");
            Event off = find(replayed, "intake off");
            Event fired = find(replayed, "shot");
            assertEquals(intakeOn.x(), on.x(), 0.2, what + ": the intake starts where it did");
            assertEquals(intakeOff.x(), off.x(), 0.2, what + ": and stops where it did");
            assertEquals(intakeOff.y(), off.y(), 0.2, what + ": and stops where it did");
            assertEquals(0, Math.hypot(shot.x() - fired.x(), shot.y() - fired.y()), 0.08, what + ": the shot is where it was");
            assertEquals(0, Math.hypot(end.getX() - endedAt.getX(), end.getY() - endedAt.getY()), 0.05,
                    what + ": the drive ends where it did");
        }

        private static Event find(List<Event> events, String what) {
            return events.stream().filter(e -> e.what().equals(what)).findFirst()
                    .orElseThrow(() -> new AssertionError("no " + what + " in " + events));
        }
    }

    private Recorded recorded() {
        return new Recorded(event("intake on"), event("intake off"), event("shot"), pose());
    }

    private static double lowest(List<Double> values) {
        return Collections.min(values);
    }

    @Test
    void returnAShovedRobotGoesBackToWhereItWasKnockedOffAndStillDoesEverything() {
        driveAndRecord();
        Recorded driven = recorded();
        backToStart();
        response = 0.25;
        assertEquals(GhostRecovery.RETURN, ghost.recovery(), "unless set");

        GhostResult result = runShoved(new Shove(() -> x >= 3.4, 0.8, 0.3));

        assertTrue(result.finished(), result.summary());
        assertEquals(0, result.replans());
        assertEquals(List.of("intake", "shoot"), result.ran());
        assertTrue(lowest(outward) < outward.get(0) - 0.3,
                "it drove back toward where it was knocked off: " + outward.get(0) + " to " + lowest(outward));
        driven.happenedAgainIn(events, pose(), "returned");
    }

    @Test
    void replanAShovedRobotCarriesOnFromWhereItIsAndIsSoonerThanReturning() {
        driveAndRecord();
        Recorded driven = recorded();
        CatalystGhost returning = ghost;
        CatalystGhost replanning = builder().recovery(GhostRecovery.REPLAN).build();
        for (double[] push : new double[][] {{0.8, 0}, {0.6, 0.4}}) {
            String what = String.format("pushed %.1f m ahead and %.1f m aside", push[0], push[1]);
            ghost = returning;
            backToStart();
            response = 0.25;
            GhostResult returned = runShoved(new Shove(() -> x >= 3.4, push[0], push[1]));
            assertTrue(returned.finished(), what + ", returning: " + returned.summary());

            ghost = replanning;
            backToStart();
            response = 0.25;
            GhostResult replanned = runShoved(new Shove(() -> x >= 3.4, push[0], push[1]));

            assertTrue(replanned.finished(), what + ": " + replanned.summary());
            assertTrue(replanned.replans() >= 1, what + ": " + replanned.summary());
            assertEquals(List.of("intake", "shoot"), replanned.ran(), what);
            assertTrue(lowest(outward) >= outward.get(0) - 0.15,
                    what + ": it never drove back, from " + outward.get(0) + " to " + lowest(outward));
            assertTrue(replanned.seconds() < returned.seconds() - 0.3,
                    what + ": sooner than returning, " + replanned.summary() + " against " + returned.summary());
            driven.happenedAgainIn(events, pose(), what);
        }
    }

    @Test
    void replanNeverSkipsAnActionJustAheadAndReturnsForItInstead() {
        driveAndRecord();
        Recorded driven = recorded();
        ghost = builder().recovery(GhostRecovery.REPLAN).build();
        backToStart();
        response = 0.25;

        // Past where the intake starts, a third of a second of route before it is due.
        GhostResult result = runShoved(new Shove(() -> x >= 2.4, 1.0, 0));

        assertTrue(result.finished(), result.summary());
        assertEquals(0, result.replans(), "nothing ahead could be rejoined without skipping it: " + result.summary());
        assertTrue(lowest(outward) < outward.get(0) - 0.5, "so it went back for it");
        driven.happenedAgainIn(events, pose(), "pushed past the intake");
    }

    @Test
    void replanAHitOnTheWayBackIsReplannedFromWhereItLands() {
        driveAndRecord();
        Recorded driven = recorded();
        ghost = builder().recovery(GhostRecovery.REPLAN).build();
        sink = RecordingSink.install();
        backToStart();
        response = 0.25;
        int[] rejoining = {0};

        GhostResult result = runShoved(
                new Shove(() -> x >= 3.4, 0.6, 0.4),
                // Three loops into the short route back, pushed across it.
                new Shove(() -> "REJOINING".equals(sink.string("CatalystGhost/State")) && ++rejoining[0] >= 3,
                        0.2, -0.6));

        assertTrue(result.finished(), result.summary());
        assertTrue(result.replans() >= 2, "planned again after the second hit: " + result.summary());
        driven.happenedAgainIn(events, pose(), "hit twice");
    }

    @Test
    void replanSaysWhichRecoveryIsOnAndWhenItReplanned() {
        driveAndRecord();
        ghost = builder().recovery(GhostRecovery.REPLAN).build();
        assertEquals(GhostRecovery.REPLAN, ghost.recovery());
        sink = RecordingSink.install();
        backToStart();
        response = 0.25;

        GhostResult result = runShoved(new Shove(() -> x >= 3.4, 0.8, 0));

        assertEquals("REPLAN", sink.string("CatalystGhost/Recovery"));
        assertEquals((long) result.replans(), sink.value("CatalystGhost/Replans"));
        assertTrue(sink.history().stream().anyMatch(e -> e.key().equals("CatalystGhost/State")
                && "REJOINING".equals(e.value())), "State showed it rejoining");
        assertTrue(result.summary().contains("replanned 1 time"), result.summary());
    }

    @Test
    void replanWithoutAHitDrivesExactlyAsReturn() {
        driveAndRecord();
        backToStart();
        response = 0.25;
        GhostResult returned = run(20);
        Pose2d returnedEnd = pose();
        List<Event> returnedEvents = List.copyOf(events);

        ghost = builder().recovery(GhostRecovery.REPLAN).build();
        backToStart();
        response = 0.25;
        GhostResult replanned = run(20);

        assertTrue(replanned.finished(), replanned.summary());
        assertEquals(0, replanned.replans());
        assertEquals(returned.seconds(), replanned.seconds(), 1e-6);
        assertEquals(returned.worstError(), replanned.worstError(), 1e-6);
        assertEquals(returnedEnd.getX(), x, 1e-6);
        assertEquals(returnedEnd.getY(), y, 1e-6);
        assertEquals(returnedEvents.size(), events.size());
        for (int i = 0; i < events.size(); i++) {
            assertEquals(returnedEvents.get(i).what(), events.get(i).what());
            assertEquals(returnedEvents.get(i).x(), events.get(i).x(), 1e-6);
        }
    }

    @Test
    void replanARobotThatCannotMoveOnItsWayBackStillGivesUp() {
        driveAndRecord();
        ghost = builder().recovery(GhostRecovery.REPLAN).build();
        sink = RecordingSink.install();
        backToStart();
        response = 0.25;
        Command auto = ghost.auto("test");
        Scheduler.getDefault().schedule(auto);
        for (int i = 0; i < 500 && x < 3.4; i++) {
            loop();
        }
        shoveX = 0.6 / (SHOVE_LOOPS * DT);
        shoveY = 0.4 / (SHOVE_LOOPS * DT);
        for (int i = 0; i < SHOVE_LOOPS; i++) {
            loop();
        }
        shoveX = shoveY = 0;
        assertEquals("REJOINING", sink.string("CatalystGhost/State"));
        grip = 0;                                         // wedged against something on its way back
        loops(4);

        assertFalse(Scheduler.getDefault().isScheduledOrRunning(auto));
        assertEquals(0, wantX, "and it is told to stop");
        GhostResult result = ghost.lastResult().orElseThrow();
        assertFalse(result.finished());
        assertTrue(result.summary().contains("stuck"), result.summary());
        assertTrue(result.summary().contains("shoot never ran"), result.summary());
    }

    @Test
    void replanOnRedTurnsItsShortRouteBackAroundToo() {
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
        RobotState.refresh();
        driveAndRecord();
        Event off = event("intake off");
        ghost = builder().recovery(GhostRecovery.REPLAN).build();
        DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
        DriverStationSim.notifyNewData();
        RobotState.refresh();
        try {
            double length = AllianceFlipUtil.fieldLength();
            double width = AllianceFlipUtil.fieldWidth();
            backToStart();
            Pose2d start = ghost.startOf("test").orElseThrow();
            x = start.getX();
            y = start.getY();
            h = start.getRotation().getRadians();
            response = 0.25;

            GhostResult result = runShoved(new Shove(() -> x <= length - 3.4, -0.6, -0.4));

            assertTrue(result.finished(), result.summary());
            assertTrue(result.replans() >= 1, result.summary());
            assertEquals(length - off.x(), event("intake off").x(), 0.2, "the intake stops where it did, turned around");
            assertEquals(width - off.y(), event("intake off").y(), 0.2);
        } finally {
            DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
            DriverStationSim.notifyNewData();
            RobotState.refresh();
        }
    }
}
