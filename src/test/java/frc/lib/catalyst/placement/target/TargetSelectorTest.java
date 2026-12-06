package frc.lib.catalyst.placement.target;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.placement.target.TargetSelector.Query;
import frc.lib.catalyst.placement.target.TargetSelector.Selection;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Choosing a target over a whole approach, on a made-up clock. The recurring layout is two targets,
 * {@code A} at x = -1 and {@code B} at x = +1, with the robot somewhere on the line between them.
 */
class TargetSelectorTest {

    private static final double DT = 0.02;
    private static final Translation2d STILL = new Translation2d(0, 0);

    private static Pose2d at(double x, double y) {
        return new Pose2d(x, y, new Rotation2d(0));
    }

    private static Pose2d at(double x, double y, double degrees) {
        return new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
    }

    /** A at (-1, 0) and B at (1, 0), same heading, level, group and value. */
    private static ScoringMap leftAndRight() {
        return ScoringMap.builder()
                .add("A", at(-1, 0), 0, "left", 0)
                .add("B", at(1, 0), 0, "right", 0)
                .build();
    }

    private final TargetOccupancy occupancy = new TargetOccupancy();

    private TargetSelector selector(ScoringMap map) {
        return new TargetSelector(map, occupancy);
    }

    // --- the plain choice --------------------------------------------------

    @Test
    void anEmptyMapSelectsNothingAndSaysSo() {
        Selection s = selector(ScoringMap.empty()).select(0, at(0, 0), STILL, Query.any());

        assertFalse(s.hasTarget());
        assertNull(s.target());
        assertNull(s.runnerUp());
        assertTrue(Double.isNaN(s.cost()));
        assertEquals("", s.targetId());
        assertEquals("the map has no targets", s.reason());
        assertFalse(s.changed(), "nothing before, nothing now");
    }

    @Test
    void aSingleTargetIsChosenWithNoRunnerUp() {
        ScoringMap map = ScoringMap.builder().add("only", at(3, 4), 0, "", 0).build();
        Selection s = selector(map).select(0, at(0, 0), STILL, Query.any());

        assertEquals("only", s.targetId());
        assertEquals(5.0, s.cost(), 1e-9, "with the default weights and no turn, cost is the distance");
        assertNull(s.runnerUp(), "there is nothing to be second");
        assertTrue(Double.isNaN(s.runnerUpCost()));
        assertTrue(s.changed(), "the first choice is a change from nothing");
        assertEquals("chose only", s.reason());
    }

    @Test
    void theNearerTargetWinsAndTheOtherIsTheRunnerUp() {
        Selection s = selector(leftAndRight()).select(0, at(0.4, 0), STILL, Query.any());

        assertEquals("B", s.targetId());
        assertEquals(0.6, s.cost(), 1e-9);
        assertEquals("A", s.runnerUp().id());
        assertEquals(1.4, s.runnerUpCost(), 1e-9);
    }

    @Test
    void anExactTieGoesToTheLowestId() {
        // Added in the other order, so it is the id deciding and not the order of insertion.
        ScoringMap map = ScoringMap.builder()
                .add("B", at(0, 1), 0, "", 0)
                .add("A", at(0, -1), 0, "", 0)
                .build();
        assertEquals("A", selector(map).select(0, at(0, 0), STILL, Query.any()).targetId());
    }

    @Test
    void theSameInputsAlwaysGiveTheSameAnswers() {
        ScoringMap map = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(4.5, 4.0), 1.3, 6).lateralOffsets(0.16, -0.16)
                        .valueByLevel(2, 3, 4, 5))
                .build();
        TargetSelector one = new TargetSelector(map, new TargetOccupancy());
        TargetSelector two = new TargetSelector(map, new TargetOccupancy());
        Random walk = new Random(5805);
        double x = 1.0;
        double y = 1.0;
        for (int i = 0; i < 400; i++) {
            x += 0.03 + 0.02 * walk.nextGaussian();
            y += 0.02 * walk.nextGaussian();
            Pose2d pose = at(x, y, 10 * i);
            Selection a = one.select(i * DT, pose, new Translation2d(1.5, 0), Query.any());
            Selection b = two.select(i * DT, pose, new Translation2d(1.5, 0), Query.any());
            assertEquals(a, b, "two selectors fed the same match diverged at loop " + i);
        }
    }

    // --- hysteresis --------------------------------------------------------

    @Test
    void aRobotBetweenTwoTargetsWithANoisyPoseDoesNotFlip() {
        // The failure this class exists for: two costs closer together than the pose noise.
        TargetSelector selector = selector(leftAndRight());
        Random noise = new Random(5805);
        String first = selector.select(0, at(0, 0), STILL, Query.any()).targetId();

        for (int i = 1; i <= 1000; i++) {
            Pose2d pose = at(0.05 * noise.nextGaussian(), 0.05 * noise.nextGaussian());
            Selection s = selector.select(i * DT, pose, STILL, Query.any());
            assertEquals(first, s.targetId(), "flipped at loop " + i + ": " + s.reason());
            assertFalse(s.changed());
        }
    }

    @Test
    void noiseBiggerThanTheMarginStillCannotFlipItWithoutLasting() {
        // 30 cm either side, alternating every loop: each sample on the far side clears the margin
        // easily, and none of them lasts.
        TargetSelector selector = selector(leftAndRight());
        selector.select(0, at(-0.3, 0), STILL, Query.any());

        for (int i = 1; i <= 500; i++) {
            double x = i % 2 == 0 ? -0.3 : 0.3;
            Selection s = selector.select(i * DT, at(x, 0), STILL, Query.any());
            assertEquals("A", s.targetId(), "flipped at loop " + i + ": " + s.reason());
        }
    }

    @Test
    void aBetterTargetWinsOnceItHasBeenBetterForTheDwell() {
        TargetSelector selector = selector(leftAndRight());
        assertEquals("A", selector.select(0, at(-0.5, 0), STILL, Query.any()).targetId());

        // The robot is carried across to B's side: B is now better by a full metre.
        Selection early = selector.select(1.00, at(0.5, 0), STILL, Query.any());
        assertEquals("A", early.targetId(), "better, but only just now");
        assertTrue(early.reason().contains("B is better by 1.00 but only for 0.00 of 0.30 s"), early.reason());
        assertEquals("B", early.runnerUp().id(), "the runner-up is the cheapest other target, even when cheaper");

        assertEquals("A", selector.select(1.28, at(0.5, 0), STILL, Query.any()).targetId(), "still inside the dwell");

        Selection late = selector.select(1.30, at(0.5, 0), STILL, Query.any());
        assertEquals("B", late.targetId(), "0.30 s of being better by more than the margin");
        assertTrue(late.changed());
        assertTrue(late.reason().contains("switched"), late.reason());
        assertFalse(selector.select(1.32, at(0.5, 0), STILL, Query.any()).changed(), "and it changes once");
    }

    @Test
    void anAdvantageInsideTheMarginNeverSwitchesHoweverLongItLasts() {
        TargetSelector selector = selector(leftAndRight());
        selector.select(0, at(-0.1, 0), STILL, Query.any());

        Selection s = null;
        for (int i = 1; i <= 500; i++) {
            s = selector.select(i * DT, at(0.1, 0), STILL, Query.any());   // B better by 0.2
        }
        assertEquals("A", s.targetId(), "10 s of being 20 cm better is not a reason to turn round");
        assertTrue(s.reason().contains("better by 0.20, needs more than 0.35"), s.reason());
    }

    @Test
    void theDwellStartsAgainWhenTheChallengerFallsBack() {
        TargetSelector selector = selector(leftAndRight());
        selector.select(0, at(-0.5, 0), STILL, Query.any());

        selector.select(1.00, at(0.5, 0), STILL, Query.any());      // B ahead
        selector.select(1.20, at(0.5, 0), STILL, Query.any());      // 0.20 s
        selector.select(1.25, at(0.0, 0), STILL, Query.any());      // level again: no longer ahead
        selector.select(1.30, at(0.5, 0), STILL, Query.any());      // ahead again, from now

        assertEquals("A", selector.select(1.55, at(0.5, 0), STILL, Query.any()).targetId(),
                "0.25 s since it came back, not 0.55 s since it first led");
        assertEquals("B", selector.select(1.60, at(0.5, 0), STILL, Query.any()).targetId());
    }

    @Test
    void withNoHysteresisItSwitchesTheMomentAnotherIsCheaper() {
        TargetSelector selector = new TargetSelector(leftAndRight(), occupancy,
                new TargetSelector.Config().hysteresis(0, 0));
        assertEquals("A", selector.select(0.00, at(-0.01, 0), STILL, Query.any()).targetId());
        assertEquals("B", selector.select(0.02, at(0.01, 0), STILL, Query.any()).targetId(),
                "the two-line selector, for anyone who wants it");
    }

    @Test
    void aClockThatJumpsBackRestartsTheDwellRatherThanSwitchingEarly() {
        TargetSelector selector = selector(leftAndRight());
        selector.select(100.0, at(-0.5, 0), STILL, Query.any());
        selector.select(100.1, at(0.5, 0), STILL, Query.any());

        assertEquals("A", selector.select(5.0, at(0.5, 0), STILL, Query.any()).targetId());
        assertEquals("A", selector.select(5.2, at(0.5, 0), STILL, Query.any()).targetId());
        assertEquals("B", selector.select(5.3, at(0.5, 0), STILL, Query.any()).targetId());
    }

    // --- the current target becomes illegal --------------------------------

    @Test
    void aFilledTargetIsLeftAtOnceAndTheReasonSaysWhy() {
        TargetSelector selector = selector(leftAndRight());
        assertEquals("A", selector.select(0, at(-0.9, 0), STILL, Query.any()).targetId());

        occupancy.markFilled("A", 0.01);   // a partner got there first
        Selection s = selector.select(0.02, at(-0.9, 0), STILL, Query.any());

        assertEquals("B", s.targetId(), "no dwell: A cannot be scored on");
        assertTrue(s.changed());
        assertEquals("A is filled; switched to B", s.reason());
        assertNull(s.runnerUp(), "and A is not offered as a runner-up either");
    }

    @Test
    void aBlockedOrReservedTargetIsNotChosenInTheFirstPlace() {
        TargetSelector selector = selector(leftAndRight());
        occupancy.markReserved("A", 0);
        assertEquals("B", selector.select(0, at(-0.9, 0), STILL, Query.any()).targetId());

        occupancy.markBlocked("B", 0.01);
        assertFalse(selector.select(0.02, at(-0.9, 0), STILL, Query.any()).hasTarget());
    }

    @Test
    void aTargetTheQueryStopsAllowingIsLeftAtOnce() {
        ScoringMap map = ScoringMap.builder()
                .add("low", at(-1, 0), 0, "", 0)
                .add("high", at(1, 0), 3, "", 0)
                .build();
        TargetSelector selector = selector(map);
        assertEquals("low", selector.select(0, at(-0.9, 0), STILL, Query.any()).targetId());

        // The elevator is now set for level 3.
        Selection s = selector.select(0.02, at(-0.9, 0), STILL, Query.any().onlyLevel(3));
        assertEquals("high", s.targetId());
        assertEquals("low is filtered out by the query; switched to high", s.reason());
    }

    @Test
    void whenEverythingIsFilledNothingIsSelected() {
        TargetSelector selector = selector(leftAndRight());
        selector.select(0, at(0, 0), STILL, Query.any());
        occupancy.markFilled("A", 0.01);
        occupancy.markFilled("B", 0.01);

        Selection s = selector.select(0.02, at(0, 0), STILL, Query.any());
        assertFalse(s.hasTarget());
        assertTrue(s.changed(), "losing the target is a change the drivetrain has to hear about");
        assertEquals("no legal target: of 2, 2 occupied and 0 filtered out", s.reason());
        assertTrue(selector.current().isEmpty());

        assertFalse(selector.select(0.04, at(0, 0), STILL, Query.any()).changed(), "and it is reported once");

        occupancy.clear("B");
        Selection back = selector.select(0.06, at(0, 0), STILL, Query.any());
        assertEquals("B", back.targetId(), "a target opening up is taken at once: there is nothing to defend");
        assertTrue(back.changed());
    }

    @Test
    void aBlockRunningOutBringsTheTargetBackThroughTheUsualDwell() {
        TargetSelector selector = selector(leftAndRight());
        occupancy.markBlocked("A", 0, 1.0);
        assertEquals("B", selector.select(0, at(-0.9, 0), STILL, Query.any()).targetId());
        assertEquals("B", selector.select(0.98, at(-0.9, 0), STILL, Query.any()).targetId());

        assertEquals("B", selector.select(1.00, at(-0.9, 0), STILL, Query.any()).targetId(),
                "A is open again and far better, but B is still legal, so A has to earn it");
        assertEquals("A", selector.select(1.30, at(-0.9, 0), STILL, Query.any()).targetId());
    }

    // --- the operator ------------------------------------------------------

    @Test
    void theOperatorsExplicitTargetWinsOutright() {
        TargetSelector selector = selector(leftAndRight());
        assertEquals("A", selector.select(0, at(-0.9, 0), STILL, Query.any()).targetId());

        Selection s = selector.select(0.02, at(-0.9, 0), STILL, Query.any().preferTarget("B"));
        assertEquals("B", s.targetId(), "nineteen times the distance, and no dwell");
        assertEquals("operator chose B", s.reason());
        assertTrue(s.changed());
    }

    @Test
    void anExplicitTargetThatCannotBeScoredOnFallsBackToCostAndSaysWhy() {
        TargetSelector selector = selector(leftAndRight());
        occupancy.markFilled("B", 0);

        Selection filled = selector.select(0, at(0.9, 0), STILL, Query.any().preferTarget("B"));
        assertEquals("A", filled.targetId());
        assertEquals("operator's choice B is filled; chose A", filled.reason());

        Selection unknown = selector.select(0.02, at(0.9, 0), STILL, Query.any().preferTarget("Z"));
        assertEquals("A", unknown.targetId());
        assertTrue(unknown.reason().startsWith("operator's choice Z is not in the map; "), unknown.reason());
    }

    @Test
    void aPreferredGroupOutweighsDistanceAndTakesEffectInTheCallItChangesIn() {
        TargetSelector selector = selector(leftAndRight());
        assertEquals("A", selector.select(0, at(-0.5, 0), STILL, Query.any()).targetId());

        // The operator points at the right-hand side. A button press is not noise.
        Selection s = selector.select(0.02, at(-0.5, 0), STILL, Query.any().preferGroup("right"));
        assertEquals("B", s.targetId());
        assertEquals("operator preference changed; switched to B", s.reason());
        assertEquals(1.5 - 2.0, s.cost(), 1e-9, "1.5 m away, less the 2.0 group bonus");

        Selection held = selector.select(0.04, at(-0.5, 0), STILL, Query.any().preferGroup("right"));
        assertEquals("B", held.targetId());
        assertFalse(held.changed());
    }

    @Test
    void aPreferenceIsABiasNotAFilter() {
        TargetSelector selector = selector(leftAndRight());
        occupancy.markFilled("B", 0);
        assertEquals("A", selector.select(0, at(0, 0), STILL, Query.any().preferGroup("right")).targetId(),
                "the preferred side is full, so the other side is still better than nothing");

        // And a bonus smaller than the extra driving loses on cost.
        TargetSelector modest = new TargetSelector(leftAndRight(), new TargetOccupancy(),
                new TargetSelector.Config().preferredGroupBonus(1.0));
        Selection s = modest.select(0, at(-0.9, 0), STILL, Query.any().preferGroup("right"));
        assertEquals("A", s.targetId(), "10 cm away against 1.9 m less a 1.0 bonus");
        assertEquals(0.9, s.runnerUpCost(), 1e-9);
    }

    @Test
    void aPreferredLevelBiasesTheChoiceBetweenLevelsOfOnePlace() {
        ScoringMap map = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(0, 0), 1.0, 4).levels(4))
                .build();
        TargetSelector selector = selector(map);

        assertEquals("face0.0.0", selector.select(0, at(2, 0, 180), STILL, Query.any()).targetId(),
                "four levels at the same pose cost the same, so the lowest id");
        assertEquals("face0.0.2", selector.select(0.02, at(2, 0, 180), STILL, Query.any().preferLevel(2)).targetId());
        assertEquals("face0.0.0", selector.select(0.04, at(2, 0, 180), STILL, Query.any().preferLevel(-1)).targetId(),
                "and taking the preference away is also the operator's decision");
    }

    @Test
    void filtersAddUp() {
        ScoringMap map = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(0, 0), 1.0, 4).levels(4))
                .build();
        Selection s = selector(map).select(0, at(2, 0, 180), STILL,
                Query.any().onlyGroup("face2").onlyLevel(3).where(t -> t.value() == 0));
        assertEquals("face2.0.3", s.targetId(), "the far face, because it is the only one allowed");
        assertNull(s.runnerUp());
    }

    // --- the lock ----------------------------------------------------------

    @Test
    void aLockHoldsAgainstCostTheQueryAndTheOperator() {
        TargetSelector selector = selector(leftAndRight());
        selector.select(0, at(-0.5, 0), STILL, Query.any());
        assertTrue(selector.lockCurrent());
        assertTrue(selector.isLocked());

        Selection s = null;
        for (int i = 1; i <= 100; i++) {
            s = selector.select(i * DT, at(0.9, 0), STILL,
                    Query.any().onlyGroup("right").preferTarget("B"));
        }
        assertEquals("A", s.targetId(), "2 s right next to B, with everything asking for B");
        assertTrue(s.locked());
        assertEquals("locked on A", s.reason());
        assertEquals("B", s.runnerUp().id());
    }

    @Test
    void aLockCanNameATargetOtherThanTheCurrentOne() {
        TargetSelector selector = selector(leftAndRight());
        selector.select(0, at(-0.5, 0), STILL, Query.any());

        assertTrue(selector.lock("B"));
        Selection s = selector.select(0.02, at(-0.5, 0), STILL, Query.any());
        assertEquals("B", s.targetId());
        assertTrue(s.changed());
    }

    @Test
    void aLockIsReleasedWhenItsTargetIsFilled() {
        TargetSelector selector = selector(leftAndRight());
        selector.select(0, at(-0.5, 0), STILL, Query.any());
        selector.lock("A");
        occupancy.markFilled("A", 0.01);

        Selection s = selector.select(0.02, at(-0.5, 0), STILL, Query.any());
        assertEquals("B", s.targetId(), "a lock must never hold the robot on a target it cannot score on");
        assertFalse(s.locked());
        assertFalse(selector.isLocked());
        assertEquals("locked target A is filled, lock released; A is filled; switched to B", s.reason());
    }

    @Test
    void lockingSomethingThatIsNotThereIsRefused() {
        TargetSelector selector = selector(leftAndRight());
        assertFalse(selector.lockCurrent(), "nothing has been selected yet");
        assertFalse(selector.lock("Z"), "not in the map");
        assertFalse(selector.lock(null));
        assertFalse(selector.isLocked());
    }

    @Test
    void unlockingLeavesTheChoiceDefendedByHysteresis() {
        TargetSelector selector = selector(leftAndRight());
        selector.select(0, at(-0.5, 0), STILL, Query.any());
        selector.lockCurrent();
        selector.select(1.0, at(0.5, 0), STILL, Query.any());

        selector.unlock();
        assertEquals("A", selector.select(1.02, at(0.5, 0), STILL, Query.any()).targetId(),
                "letting go of the button does not jerk the robot to the other target");
        assertEquals("B", selector.select(1.40, at(0.5, 0), STILL, Query.any()).targetId(),
                "it gets there the ordinary way");
    }

    // --- cost terms --------------------------------------------------------

    @Test
    void aMovingRobotPrefersTheTargetItIsAlreadyDrivingAt() {
        assertEquals("A", selector(leftAndRight()).select(0, at(0, 0), STILL, Query.any()).targetId(),
                "standing still in the middle it is a tie");

        Selection s = selector(leftAndRight()).select(0, at(0, 0), new Translation2d(2.0, 0), Query.any());
        assertEquals("B", s.targetId(), "at 2 m/s toward B, B is the one it will reach");
        assertEquals(1.0 - 0.5, s.cost(), 1e-9);
        assertEquals(1.0 + 0.5, s.runnerUpCost(), 1e-9, "and the one behind it costs a reversal");

        Selection slow = selector(leftAndRight()).select(0, at(0, 0), new Translation2d(0.5, 0), Query.any());
        assertEquals(1.0 - 0.125, slow.cost(), 1e-9, "the term fades in with speed: a quarter of full at 0.5 m/s");
    }

    @Test
    void aVelocityThatIsNotANumberCountsAsStandingStill() {
        Selection s = selector(leftAndRight()).select(0, at(0.2, 0),
                new Translation2d(Double.NaN, Double.POSITIVE_INFINITY), Query.any());
        assertEquals("B", s.targetId());
        assertEquals(0.8, s.cost(), 1e-9, "the cost stays a number");

        assertEquals("B", selector(leftAndRight()).select(0, at(0.2, 0), null, Query.any()).targetId());
    }

    @Test
    void theHeadingChangeIsMeasuredTheShortWayRoundThroughPi() {
        // The robot faces 179 degrees. "b" faces -179: two degrees away through the wrap, 358 the
        // long way. "a" faces 90 and would win a tie on id, so it is the heading term deciding.
        ScoringMap map = ScoringMap.builder()
                .add("a", at(0, 1, 90), 0, "", 0)
                .add("b", at(0, -1, -179), 0, "", 0)
                .build();
        Selection s = selector(map).select(0, at(0, 0, 179), STILL, Query.any());

        assertEquals("b", s.targetId());
        assertEquals(1.0 + 0.25 * Math.toRadians(2), s.cost(), 1e-9);
        assertEquals(1.0 + 0.25 * Math.toRadians(89), s.runnerUpCost(), 1e-9);
    }

    @Test
    void valueAndLevelWeightsMoveTheChoice() {
        ScoringMap map = ScoringMap.builder()
                .add("cheap", at(-1, 0), 0, "", 2)
                .add("rich", at(1, 0), 3, "", 5)
                .build();

        assertEquals("rich", new TargetSelector(map, occupancy).select(0, at(-0.1, 0), STILL, Query.any()).targetId(),
                "three more points at 10 cm a point outweighs 20 cm more driving");

        TargetSelector.Config ignoreValue = new TargetSelector.Config().valueWeight(0);
        assertEquals("cheap", new TargetSelector(map, occupancy, ignoreValue)
                .select(0, at(-0.1, 0), STILL, Query.any()).targetId());

        TargetSelector.Config preferLow = new TargetSelector.Config().valueWeight(0).levelWeight(-0.5);
        Selection low = new TargetSelector(map, occupancy, preferLow).select(0, at(0.5, 0), STILL, Query.any());
        assertEquals("cheap", low.targetId(), "a negative level weight prefers low");
        assertEquals(1.5, low.cost(), 1e-9);
        assertEquals(0.5 + 3 * 0.5, low.runnerUpCost(), 1e-9, "three levels up costs 1.5 on top of the 0.5 m");
    }

    @Test
    void changingTheConfigAfterBuildingDoesNotReachTheSelector() {
        TargetSelector.Config config = new TargetSelector.Config().hysteresis(0.35, 0.30);
        TargetSelector selector = new TargetSelector(leftAndRight(), occupancy, config);
        config.hysteresis(0, 0);

        selector.select(0.00, at(-0.01, 0), STILL, Query.any());
        assertEquals("A", selector.select(0.02, at(0.01, 0), STILL, Query.any()).targetId());
    }

    // --- bad input and housekeeping ----------------------------------------

    @Test
    void aPoseThatIsNotANumberHoldsTheLastChoice() {
        TargetSelector selector = selector(leftAndRight());
        selector.select(0, at(-0.5, 0), STILL, Query.any());

        Selection s = selector.select(0.02, at(Double.NaN, 0), STILL, Query.any());
        assertEquals("A", s.targetId(), "one bad pose does not send the robot anywhere new");
        assertFalse(s.changed());
        assertTrue(Double.isNaN(s.cost()));
        assertEquals("time or robot pose is not finite; holding A", s.reason());

        assertEquals("A", selector.select(Double.NaN, at(0.9, 0), STILL, Query.any()).targetId());

        Selection none = selector(leftAndRight()).select(0, at(0, Double.POSITIVE_INFINITY), STILL, Query.any());
        assertFalse(none.hasTarget(), "and with no last choice there is nothing to hold");
    }

    @Test
    void aNullQueryMeansAnything() {
        assertEquals("B", selector(leftAndRight()).select(0, at(0.5, 0), STILL, null).targetId());
    }

    @Test
    void swappingTheMapKeepsTheChoiceBecauseIdsSurviveTheFlip() {
        ScoringMap blue = leftAndRight();
        ScoringMap red = blue.transformed(p -> new Pose2d(-p.getX(), p.getY(), p.getRotation()));
        TargetSelector selector = selector(blue);
        assertEquals("A", selector.select(0, at(-0.9, 0), STILL, Query.any()).targetId());

        selector.useMap(red);   // the alliance arrived late
        Selection s = selector.select(0.02, at(0.9, 0), STILL, Query.any());
        assertEquals("A", s.targetId());
        assertEquals(1.0, s.target().robotPose().getX(), 1e-9, "and it is the red map's A that comes back");
        assertFalse(s.changed());
        assertEquals(1.0, selector.current().orElseThrow().robotPose().getX(), 1e-9);
    }

    @Test
    void resetForgetsTheChoiceAndTheLock() {
        TargetSelector selector = selector(leftAndRight());
        selector.select(0, at(-0.5, 0), STILL, Query.any());
        selector.lockCurrent();

        selector.reset();
        assertTrue(selector.current().isEmpty());
        assertFalse(selector.isLocked());
        Selection s = selector.select(0.02, at(0.5, 0), STILL, Query.any());
        assertEquals("B", s.targetId(), "chosen from scratch, with nothing to defend");
        assertTrue(s.changed());
    }

    @Test
    void aSelectorCannotBeBuiltFromNothingOrWithNonsenseWeights() {
        assertThrows(IllegalArgumentException.class, () -> new TargetSelector(null, occupancy));
        assertThrows(IllegalArgumentException.class, () -> new TargetSelector(leftAndRight(), null));
        assertThrows(IllegalArgumentException.class, () -> new TargetSelector(leftAndRight(), occupancy, null));
        assertThrows(IllegalArgumentException.class, () -> selector(leftAndRight()).useMap(null));

        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> new TargetSelector.Config().hysteresis(-0.1, 0.3));
        assertTrue(e.getMessage().contains("-0.1"), "the message carries the bad value: " + e.getMessage());
        assertThrows(IllegalArgumentException.class, () -> new TargetSelector.Config().distanceWeight(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new TargetSelector.Config().headingWeight(-1));
        assertThrows(IllegalArgumentException.class, () -> new TargetSelector.Config().velocityWeight(0.5, 0));
        assertThrows(IllegalArgumentException.class,
                () -> new TargetSelector.Config().valueWeight(Double.POSITIVE_INFINITY));
        assertThrows(IllegalArgumentException.class, () -> new TargetSelector.Config().preferredGroupBonus(-1));
    }
}
