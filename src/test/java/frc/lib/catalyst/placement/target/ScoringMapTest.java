package frc.lib.catalyst.placement.target;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.util.AllianceFlipUtil;
import java.util.List;
import java.util.function.UnaryOperator;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** The targets themselves: validation, lookup, the ring generator's geometry, and the alliance flip. */
class ScoringMapTest {

    private static final double EPS = 1e-9;

    /** A 180 degree rotation about the middle of a 16 x 8 field, with no global configuration. */
    private static final UnaryOperator<Pose2d> ROTATE_FIELD = p -> new Pose2d(
            16.0 - p.getX(), 8.0 - p.getY(), p.getRotation().rotateBy(new Rotation2d(Math.PI)));

    private static Pose2d pose(double x, double y, double degrees) {
        return new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
    }

    private static void assertPose(double x, double y, double degrees, Pose2d actual, String what) {
        assertEquals(x, actual.getX(), EPS, what + ": x");
        assertEquals(y, actual.getY(), EPS, what + ": y");
        // Compare headings as an angle difference, so 180 and -180 are the same heading.
        assertEquals(0.0, actual.getRotation().minus(Rotation2d.fromDegrees(degrees)).getRadians(), EPS,
                what + ": heading was " + actual.getRotation().getDegrees() + " deg");
    }

    // --- ScoringTarget -----------------------------------------------------

    @Test
    void aTargetRefusesABlankIdAndSaysWhatItGot() {
        IllegalArgumentException blank = assertThrows(IllegalArgumentException.class,
                () -> new ScoringTarget("  ", pose(1, 1, 0), 0, "", 1));
        assertTrue(blank.getMessage().contains("\"  \""), blank.getMessage());

        IllegalArgumentException missing = assertThrows(IllegalArgumentException.class,
                () -> new ScoringTarget(null, pose(1, 1, 0), 0, "", 1));
        assertTrue(missing.getMessage().contains("null"), missing.getMessage());
    }

    @Test
    void aTargetRefusesNumbersNothingCouldDriveTo() {
        IllegalArgumentException level = assertThrows(IllegalArgumentException.class,
                () -> new ScoringTarget("a", pose(1, 1, 0), -1, "", 1));
        assertTrue(level.getMessage().contains("-1"), level.getMessage());

        assertThrows(IllegalArgumentException.class,
                () -> new ScoringTarget("a", pose(Double.NaN, 1, 0), 0, "", 1),
                "a NaN pose would poison every cost it is compared in");
        assertThrows(IllegalArgumentException.class,
                () -> new ScoringTarget("a", null, 0, "", 1));
        assertThrows(IllegalArgumentException.class,
                () -> new ScoringTarget("a", pose(1, 1, 0), 0, null, 1),
                "no group is the empty string, never null");
        assertThrows(IllegalArgumentException.class,
                () -> new ScoringTarget("a", pose(1, 1, 0), 0, "", Double.POSITIVE_INFINITY));
    }

    // --- building and lookup -----------------------------------------------

    @Test
    void aSecondTargetWithTheSameIdIsRefused() {
        ScoringMap.Builder builder = ScoringMap.builder().add("a", pose(1, 1, 0), 0, "", 1);
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> builder.add("a", pose(2, 2, 0), 1, "", 1));
        assertTrue(e.getMessage().contains("\"a\""), "the message names the id: " + e.getMessage());
    }

    @Test
    void targetsAreFoundByIdGroupAndLevel() {
        ScoringMap map = ScoringMap.builder()
                .add("near-low", pose(1, 1, 0), 0, "near", 2)
                .add("near-high", pose(1, 1, 0), 1, "near", 4)
                .add("far-low", pose(5, 1, 0), 0, "far", 2)
                .add("loose", pose(3, 3, 0), 0, "", 1)
                .build();

        assertEquals(4, map.size());
        assertEquals(4.0, map.find("near-high").orElseThrow().value());
        assertTrue(map.find("nope").isEmpty(), "an unknown id is empty, not an exception");
        assertTrue(map.find(null).isEmpty(), "and so is null, which is what an unset operator choice is");
        assertTrue(map.contains("loose"));
        assertFalse(map.contains("nope"));

        assertEquals(List.of("near-low", "near-high"), ids(map.inGroup("near")));
        assertEquals(List.of("loose"), ids(map.inGroup("")), "the empty group is a group like any other");
        assertEquals(List.of(), ids(map.inGroup("elsewhere")));
        assertEquals(List.of("near-low", "far-low", "loose"), ids(map.atLevel(0)));
        assertEquals(List.of(), ids(map.atLevel(7)));
    }

    @Test
    void aMapCannotBeChangedThroughWhatItHandsOut() {
        ScoringMap.Builder builder = ScoringMap.builder().add("a", pose(1, 1, 0), 0, "g", 1);
        ScoringMap map = builder.build();
        builder.add("b", pose(2, 2, 0), 0, "g", 1);

        assertEquals(1, map.size(), "adding to the builder afterwards does not reach a built map");
        assertThrows(UnsupportedOperationException.class, () -> map.targets().clear());
        assertThrows(UnsupportedOperationException.class, () -> map.inGroup("g").clear());
    }

    @Test
    void anEmptyMapIsAllowed() {
        assertTrue(ScoringMap.empty().isEmpty());
        assertTrue(ScoringMap.builder().build().isEmpty());
        assertEquals(0, ScoringMap.empty().forAlliance(true).size(), "and flipping nothing is still nothing");
    }

    // --- rings -------------------------------------------------------------

    @Test
    void aRingPutsTheRobotOnTheRadiusFacingTheCentre() {
        ScoringMap map = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(4, 4), 1.0, 4))
                .build();

        assertEquals(4, map.size());
        assertPose(5, 4, 180, map.find("face0.0.0").orElseThrow().robotPose(), "face 0, on +X, looks back along -X");
        assertPose(4, 5, -90, map.find("face1.0.0").orElseThrow().robotPose(), "face 1 is a quarter turn counter-clockwise");
        assertPose(3, 4, 0, map.find("face2.0.0").orElseThrow().robotPose(), "face 2, on -X, looks along +X");
        assertPose(4, 3, 90, map.find("face3.0.0").orElseThrow().robotPose(), "face 3, below, looks up");
    }

    @Test
    void aSixFaceRingHasItsFacesSixtyDegreesApart() {
        ScoringMap map = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(4.5, 4.0), 1.3, 6).idPrefix("reef"))
                .build();

        double c = Math.cos(Math.PI / 3);
        double s = Math.sin(Math.PI / 3);
        assertPose(4.5 + 1.3 * c, 4.0 + 1.3 * s, -120, map.find("reef1.0.0").orElseThrow().robotPose(), "face 1");
        assertPose(4.5 - 1.3 * c, 4.0 + 1.3 * s, -60, map.find("reef2.0.0").orElseThrow().robotPose(), "face 2");
        assertPose(4.5 - 1.3, 4.0, 0, map.find("reef3.0.0").orElseThrow().robotPose(), "face 3");
        assertPose(4.5 + 1.3 * c, 4.0 - 1.3 * s, 120, map.find("reef5.0.0").orElseThrow().robotPose(), "face 5");

        for (ScoringTarget t : map.targets()) {
            assertEquals(1.3, t.robotPose().getTranslation().getDistance(new Translation2d(4.5, 4.0)), EPS,
                    t.id() + " is on the radius");
        }
    }

    @Test
    void aLateralOffsetSlidesAlongTheFaceToTheRobotsLeft() {
        ScoringMap map = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(4, 4), 1.0, 4).lateralOffsets(0.2, -0.2))
                .build();

        // Face 0: the robot is at (5, 4) looking along -X, so its left is -Y.
        assertPose(5, 3.8, 180, map.find("face0.0.0").orElseThrow().robotPose(), "face 0, +0.2 is left");
        assertPose(5, 4.2, 180, map.find("face0.1.0").orElseThrow().robotPose(), "face 0, -0.2 is right");
        // Face 1: the robot is at (4, 5) looking along -Y, so its left is +X.
        assertPose(4.2, 5, -90, map.find("face1.0.0").orElseThrow().robotPose(), "face 1, +0.2 is left");
        assertPose(3.8, 5, -90, map.find("face1.1.0").orElseThrow().robotPose(), "face 1, -0.2 is right");
    }

    @Test
    void theFirstFaceBearingTurnsTheWholeRing() {
        ScoringMap map = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(4, 4), 2.0, 4)
                        .firstFaceBearing(Rotation2d.fromDegrees(180)))
                .build();

        assertPose(2, 4, 0, map.find("face0.0.0").orElseThrow().robotPose(),
                "face 0 now faces the blue driver station side");
        assertPose(4, 2, 90, map.find("face1.0.0").orElseThrow().robotPose(), "and face 1 follows it round");
    }

    @Test
    void aRingNamesItsTargetsByFaceSlotAndLevel() {
        ScoringMap map = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(4, 4), 1.3, 6)
                        .idPrefix("reef").lateralOffsets(0.16, -0.16).valueByLevel(2, 3, 4, 5))
                .build();

        assertEquals(6 * 2 * 4, map.size(), "faces x slots x levels");
        ScoringTarget t = map.find("reef3.1.2").orElseThrow();
        assertEquals("reef3", t.group());
        assertEquals(2, t.level());
        assertEquals(4.0, t.value(), "the value comes from the level");
        assertEquals(8, map.inGroup("reef3").size(), "a face is a group: 2 slots x 4 levels");
        assertEquals(12, map.atLevel(3).size(), "6 faces x 2 slots at each level");
        assertEquals(map.find("reef3.1.0").orElseThrow().robotPose(), t.robotPose(),
                "every level of a slot is scored from the same place");
    }

    @Test
    void levelsWithoutValuesAreWorthNothing() {
        ScoringMap map = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(0, 0), 1.0, 3).levels(2))
                .build();
        assertEquals(6, map.size());
        assertEquals(0.0, map.find("face2.0.1").orElseThrow().value());
    }

    @Test
    void aRingThatCannotExistIsRefusedWithTheBadValue() {
        IllegalArgumentException radius = assertThrows(IllegalArgumentException.class,
                () -> ScoringMap.ring(new Translation2d(0, 0), -1.5, 6));
        assertTrue(radius.getMessage().contains("-1.5"), radius.getMessage());

        IllegalArgumentException faces = assertThrows(IllegalArgumentException.class,
                () -> ScoringMap.ring(new Translation2d(0, 0), 1.0, 0));
        assertTrue(faces.getMessage().contains("got 0"), faces.getMessage());

        ScoringMap.Ring ring = ScoringMap.ring(new Translation2d(0, 0), 1.0, 6);
        assertThrows(IllegalArgumentException.class, () -> ring.lateralOffsets());
        assertThrows(IllegalArgumentException.class, () -> ring.lateralOffsets(0.1, Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> ring.levels(0));
        assertThrows(IllegalArgumentException.class, () -> ring.idPrefix(""));
    }

    @Test
    void twoRingsWithTheSamePrefixCollideRatherThanSilentlyMerging() {
        ScoringMap.Builder builder = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(4, 4), 1.0, 4));
        assertThrows(IllegalArgumentException.class,
                () -> builder.addRing(ScoringMap.ring(new Translation2d(12, 4), 1.0, 4)));
    }

    // --- alliance ----------------------------------------------------------

    @Test
    void aFlipMovesThePosesAndKeepsEverythingElse() {
        ScoringMap blue = ScoringMap.builder()
                .add("a", pose(1, 2, 30), 2, "left", 5)
                .add("b", pose(3, 1, -90), 0, "", 1)
                .build();
        ScoringMap red = blue.transformed(ROTATE_FIELD);

        assertEquals(ids(blue.targets()), ids(red.targets()), "same ids, same order");
        ScoringTarget a = red.find("a").orElseThrow();
        assertPose(15, 6, -150, a.robotPose(), "a, rotated about the field centre");
        assertEquals(2, a.level());
        assertEquals("left", a.group());
        assertEquals(5.0, a.value());
        assertPose(1, 2, 30, blue.find("a").orElseThrow().robotPose(), "and the blue map is untouched");
    }

    @Test
    void flippingTwiceGivesBackTheOriginal() {
        ScoringMap blue = ScoringMap.builder()
                .addRing(ScoringMap.ring(new Translation2d(4.489, 4.026), 1.3, 6).lateralOffsets(0.164, -0.164)
                        .levels(4))
                .build();
        ScoringMap back = blue.transformed(ROTATE_FIELD).transformed(ROTATE_FIELD);

        for (ScoringTarget t : blue.targets()) {
            Pose2d p = t.robotPose();
            assertPose(p.getX(), p.getY(), p.getRotation().getDegrees(),
                    back.find(t.id()).orElseThrow().robotPose(), t.id() + " after a round trip");
        }
    }

    @Test
    void blueIsTheMapItselfAndRedGoesThroughAllianceFlipUtil() {
        ScoringMap blue = ScoringMap.builder().add("a", pose(1, 2, 30), 0, "", 1).build();

        assertSame(blue, blue.forAlliance(false), "blue coordinates are what the map was written in");

        // Compared with AllianceFlipUtil itself rather than with numbers, so this holds whatever
        // field another test has configured.
        Pose2d expected = AllianceFlipUtil.flip(pose(1, 2, 30));
        Pose2d red = blue.forAlliance(true).find("a").orElseThrow().robotPose();
        assertPose(expected.getX(), expected.getY(), expected.getRotation().getDegrees(), red, "red");

        Pose2d again = blue.forAlliance(true).forAlliance(true).find("a").orElseThrow().robotPose();
        assertPose(1, 2, 30, again, "both of its symmetries are their own inverse");
    }

    @Test
    void aPoseFunctionThatReturnsGarbageIsRefused() {
        ScoringMap map = ScoringMap.builder().add("a", pose(1, 2, 30), 0, "", 1).build();

        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> map.transformed(p -> new Pose2d(Double.NaN, 0, p.getRotation())));
        assertTrue(e.getMessage().contains("target a"), "it names the target: " + e.getMessage());
        assertThrows(IllegalArgumentException.class, () -> map.transformed(p -> null));
        assertThrows(IllegalArgumentException.class, () -> map.transformed(null));
    }

    private static List<String> ids(List<ScoringTarget> targets) {
        return targets.stream().map(ScoringTarget::id).toList();
    }
}
