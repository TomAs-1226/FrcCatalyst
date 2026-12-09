package frc.lib.catalyst.placement.target;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.command.CatalystCommand;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Whole scoring attempts against a simulated holonomic robot that drives wherever it is told at
 * 2 m/s and 4 rad/s, and a roller that ejects the piece 0.1 s after it is told to release.
 */
class ScorerTest {

    private static final double DT = 0.02;

    // Two targets on a wall at y = 3, scored facing +y (heading 90 degrees).
    private static final Pose2d LEFT = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(90));
    private static final Pose2d RIGHT = new Pose2d(3.0, 3.0, Rotation2d.fromDegrees(90));

    private ScoringMap map;
    private TargetOccupancy occupancy;
    private TargetSelector selector;
    private Scorer scorer;

    private double t;
    private Pose2d pose;
    private Translation2d velocity;
    private double yawRate;
    private boolean holding;
    private boolean ejecting;
    private double ejectingSince;
    /** When false, the roller never manages to push the piece out. */
    private boolean pieceCanLeave;
    private final List<Scorer.Step> steps = new ArrayList<>();
    /** Distance to the scored target at each loop the scorer asked for a release. */
    private final List<Double> releaseDistances = new ArrayList<>();

    @BeforeEach
    void setUp() {
        map = ScoringMap.builder().add("left", LEFT, 0, "wall", 1).add("right", RIGHT, 0, "wall", 1).build();
        occupancy = new TargetOccupancy();
        selector = new TargetSelector(map, occupancy);
        scorer = new Scorer(selector, occupancy, new PlacementGate(), ApproachPlanner.Limits.of(0.45));
        t = 0;
        // Two metres back from the left target, facing the wrong way.
        pose = new Pose2d(1.6, 1.0, Rotation2d.fromDegrees(-30));
        velocity = Translation2d.ZERO;
        yawRate = 0;
        holding = true;
        ejecting = false;
        ejectingSince = Double.NaN;
        pieceCanLeave = true;
        steps.clear();
        releaseDistances.clear();
    }

    /** The robot and the roller for one loop, given what was commanded. */
    private void physics(Pose2d goal, boolean release) {
        Pose2d before = pose;
        if (goal != null) {
            Translation2d to = goal.getTranslation().minus(pose.getTranslation());
            double d = to.getNorm();
            double step = Math.min(d, 2.0 * DT);
            Translation2d moved = d < 1e-9 ? pose.getTranslation() : pose.getTranslation().plus(to.times(step / d));
            double dh = goal.getRotation().minus(pose.getRotation()).getRadians();
            double turn = Math.max(-4.0 * DT, Math.min(4.0 * DT, dh));
            pose = new Pose2d(moved, pose.getRotation().plus(new Rotation2d(turn)));
        }
        velocity = pose.getTranslation().minus(before.getTranslation()).div(DT);
        yawRate = pose.getRotation().minus(before.getRotation()).getRadians() / DT;
        if (release && !ejecting) {
            ejecting = true;
            ejectingSince = t;
        } else if (!release) {
            ejecting = false;
        }
        if (ejecting && pieceCanLeave && t - ejectingSince >= 0.1) {
            holding = false;
        }
    }

    private Scorer.Step loop(TargetSelector.Query query, boolean mechanismReady) {
        t += DT;
        Scorer.Step step = scorer.update(t, pose, velocity, yawRate, query, mechanismReady, holding);
        steps.add(step);
        if (step.release()) {
            Pose2d target = map.find(step.targetId()).orElseThrow().robotPose();
            releaseDistances.add(pose.getTranslation().getDistance(target.getTranslation()));
        }
        physics(step.driveGoal().orElse(null), step.release());
        return step;
    }

    private Scorer.Step runAttempt(TargetSelector.Query query, boolean mechanismReady, int maxLoops) {
        scorer.start(t);
        Scorer.Step step = null;
        for (int i = 0; i < maxLoops; i++) {
            step = loop(query, mechanismReady);
            if (step.outcome().finished()) {
                break;
            }
        }
        return step;
    }

    @Test
    void itLinesUpDrivesInReleasesAndCallsTheTargetFilledOnlyOnceThePieceHasLeft() {
        Scorer.Step end = runAttempt(TargetSelector.Query.any().preferTarget("left"), true, 1000);

        assertEquals(Scorer.Outcome.SCORED, end.outcome(), end.reason());
        assertEquals("left", end.targetId());
        assertEquals(TargetOccupancy.State.FILLED, occupancy.state("left", t));
        assertEquals(TargetOccupancy.State.OPEN, occupancy.state("right", t));
        assertFalse(selector.isLocked(), "the lock is let go once the piece has left");
        assertTrue(end.reason().startsWith("scored on left in "), end.reason());

        // It came in along the target's own heading: pre-aligned first, then the final approach.
        int firstFinal = indexOfPhase(ApproachPlanner.Phase.FINAL);
        assertTrue(firstFinal > 0, "it went through PRE_ALIGN before FINAL");
        assertTrue(steps.subList(0, firstFinal).stream().allMatch(s -> s.phase() == ApproachPlanner.Phase.PRE_ALIGN));

        // It released only on the target, and kept releasing until the piece was gone.
        assertFalse(releaseDistances.isEmpty(), "it asked for a release");
        assertTrue(releaseDistances.stream().allMatch(d -> d < 0.02), "released off target: " + releaseDistances);
        int released = (int) steps.stream().filter(Scorer.Step::release).count();
        assertTrue(released >= 5, "the roller needs 0.1 s, so the release is held for at least 5 loops: " + released);
    }

    @Test
    void theSelectorCannotMoveTheRobotOffATargetItIsReleasingOn() {
        scorer.start(t);
        Scorer.Step step;
        do {
            step = loop(TargetSelector.Query.any().preferTarget("left"), true);
        } while (!step.release() && !step.outcome().finished());
        assertTrue(step.release(), step.reason());
        assertTrue(selector.isLocked());

        // The operator now asks for the other target. Mid-release, that must not move the robot.
        step = loop(TargetSelector.Query.any().preferTarget("right"), true);
        assertEquals("left", step.targetId());
        assertEquals(LEFT, step.driveGoal().orElseThrow());
    }

    @Test
    void noPieceIsAnAnswerOnTheFirstLoopAndNothingIsReleased() {
        holding = false;
        Scorer.Step end = runAttempt(TargetSelector.Query.any(), true, 10);
        assertEquals(Scorer.Outcome.NO_PIECE, end.outcome());
        assertEquals(1, steps.size());
        assertFalse(end.release());
        assertTrue(end.driveGoal().isEmpty(), "nowhere to drive with nothing to score");
    }

    @Test
    void aPieceLostOnTheWayInEndsTheAttemptWithoutFillingAnything() {
        scorer.start(t);
        for (int i = 0; i < 20; i++) {
            loop(TargetSelector.Query.any(), true);
        }
        holding = false;      // knocked out by a defender
        Scorer.Step end = loop(TargetSelector.Query.any(), true);
        assertEquals(Scorer.Outcome.NO_PIECE, end.outcome());
        assertEquals(0, occupancy.count(TargetOccupancy.State.FILLED, t));
    }

    @Test
    void aPieceThatWillNotLeaveIsJammedNotScored() {
        pieceCanLeave = false;
        Scorer.Step end = runAttempt(TargetSelector.Query.any().preferTarget("left"), true, 1000);
        assertEquals(Scorer.Outcome.JAMMED, end.outcome(), end.reason());
        assertEquals(TargetOccupancy.State.OPEN, occupancy.state("left", t), "a jam is not a score");
        assertFalse(selector.isLocked());
        assertFalse(end.release(), "the release stops when it gives up");
        assertTrue(end.reason().startsWith("still holding"), end.reason());
    }

    @Test
    void withEveryTargetFilledThereIsNowhereToGo() {
        occupancy.markFilled("left", 0);
        occupancy.markFilled("right", 0);
        Scorer.Step end = runAttempt(TargetSelector.Query.any(), true, 10);
        assertEquals(Scorer.Outcome.NO_TARGET, end.outcome());
        assertTrue(end.reason().startsWith("no target"), end.reason());
    }

    @Test
    void aMechanismThatNeverGetsThereTimesOutAndSaysWhy() {
        scorer = new Scorer(selector, occupancy, new PlacementGate(), ApproachPlanner.Limits.of(0.45),
                new Scorer.Limits(3.0, 1.0));
        Scorer.Step end = runAttempt(TargetSelector.Query.any(), false, 1000);
        assertEquals(Scorer.Outcome.TIMED_OUT, end.outcome());
        assertTrue(end.reason().contains("mechanism not ready"), end.reason());
        assertTrue(steps.stream().noneMatch(Scorer.Step::release));
        assertEquals(3.0, t, 0.05);
    }

    @Test
    void aFinishedAttemptAnswersTheSameUntilStartedAgain() {
        holding = false;
        Scorer.Step first = runAttempt(TargetSelector.Query.any(), true, 10);
        holding = true;
        assertEquals(first, scorer.update(t + 1, pose, velocity, 0, TargetSelector.Query.any(), true, true));
        scorer.start(t);
        assertEquals(Scorer.Outcome.RUNNING, scorer.outcome());
        assertThrows(IllegalStateException.class, () -> new Scorer(selector, occupancy, new PlacementGate(),
                ApproachPlanner.Limits.of(0.45)).update(0, pose, velocity, 0, TargetSelector.Query.any(), true, true));
    }

    // ------------------------------------------------------------------ the command

    private static final class Mech implements Mechanism {
        private final String name;
        Mech(String name) { this.name = name; }
        @Override public String getName() { return name; }
    }

    private CatalystCommand command(Mech drive, Mech claw, boolean[] releaseNow, List<Boolean> releaseCalls) {
        return PlacementCommands.score(PlacementCommands.Wiring.of(scorer)
                .pose(() -> pose).velocity(() -> velocity).yawRate(() -> yawRate)
                .query(() -> TargetSelector.Query.any().preferTarget("left"))
                .holding(() -> holding)
                .driveTo(goal -> physicsGoal[0] = goal)
                .release(r -> { releaseNow[0] = r; releaseCalls.add(r); })
                .clock(() -> t)
                .requiring(drive, claw));
    }

    private final Pose2d[] physicsGoal = new Pose2d[1];

    @Test
    void theCommandScoresAndEndsWithTheRollerStopped() {
        Scheduler scheduler = Scheduler.createIndependentScheduler();
        Mech drive = new Mech("drive");
        Mech claw = new Mech("claw");
        boolean[] releaseNow = {false};
        List<Boolean> calls = new ArrayList<>();
        CatalystCommand score = command(drive, claw, releaseNow, calls);
        assertTrue(score.requirements().contains(drive) && score.requirements().contains(claw));

        scheduler.schedule(score);
        int loops = 0;
        do {
            t += DT;
            physicsGoal[0] = null;
            scheduler.run();
            physics(physicsGoal[0], releaseNow[0]);
            loops++;
        } while (scheduler.isRunning(score) && loops < 1000);

        assertFalse(scheduler.isRunning(score));
        assertEquals(Scorer.Outcome.SCORED, scorer.outcome(), scorer.last().reason());
        assertEquals(Boolean.FALSE, calls.get(calls.size() - 1), "the roller is told to stop when it ends");
        assertTrue(calls.contains(Boolean.TRUE));

        // The same command runs again: the scorer starts over, and this time there is no piece.
        scheduler.schedule(score);
        t += DT;
        scheduler.run();
        assertEquals(Scorer.Outcome.NO_PIECE, scorer.outcome());
    }

    @Test
    void aCancelledAttemptStopsTheRoller() {
        Scheduler scheduler = Scheduler.createIndependentScheduler();
        boolean[] releaseNow = {false};
        List<Boolean> calls = new ArrayList<>();
        CatalystCommand score = command(new Mech("drive"), new Mech("claw"), releaseNow, calls);
        scheduler.schedule(score);
        for (int i = 0; i < 5; i++) {
            t += DT;
            scheduler.run();
        }
        releaseNow[0] = true;
        scheduler.cancel(score);
        assertFalse(releaseNow[0], "cancelled mid-attempt, the roller is told to stop");
    }

    @Test
    void missingWiringIsCaughtWhenTheCommandIsBuilt() {
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> PlacementCommands.score(PlacementCommands.Wiring.of(scorer).pose(() -> pose)));
        assertTrue(e.getMessage().contains("holding") && e.getMessage().contains("driveTo")
                && e.getMessage().contains("release"), e.getMessage());
    }

    private int indexOfPhase(ApproachPlanner.Phase phase) {
        for (int i = 0; i < steps.size(); i++) {
            if (steps.get(i).phase() == phase) {
                return i;
            }
        }
        return -1;
    }
}
