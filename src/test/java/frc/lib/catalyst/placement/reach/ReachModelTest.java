package frc.lib.catalyst.placement.reach;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;

/** The side-view geometry, on shapes simple enough that every distance can be checked by hand. */
class ReachModelTest {

    /** One arm pivoting at (0, 0.5), zero pointing forward, valued in degrees. */
    private static ReachModel.Builder oneArm() {
        return ReachModel.builder()
                .at(0, 0.5)
                .revoluteDegrees("arm", -180, 180, 1, 180)
                .link("arm", 0.4, 0.05);
    }

    private static ReachModel.Shape shape(ReachModel model, String name, double... q) {
        for (ReachModel.Shape s : model.shapes(q)) {
            if (s.name().equals(name)) {
                return s;
            }
        }
        throw new AssertionError("no shape named " + name);
    }

    @Test
    void aHorizontalBarIsItsHeightMinusItsThicknessAboveTheFloor() {
        ReachModel model = oneArm().floor(0).build();

        assertEquals(0.45, model.clearance(new double[] {0}), 1e-9);
        ReachModel.Contact c = model.nearest(new double[] {0});
        assertEquals("arm", c.a());
        assertEquals("floor", c.b());
    }

    @Test
    void anglesAreCounterClockwiseFromForwardAndInTheUnitsAsked() {
        ReachModel model = oneArm().build();

        ReachModel.Shape up = shape(model, "arm", 90);
        assertEquals(0.0, up.bx(), 1e-9);
        assertEquals(0.9, up.by(), 1e-9, "90 degrees points straight up");

        ReachModel.Shape down = shape(model, "arm", -90);
        assertEquals(0.1, down.by(), 1e-9, "-90 degrees points straight down");

        ReachModel radians = ReachModel.builder().at(0, 0.5)
                .revolute("arm", -Math.PI, Math.PI, 0.02, 3).link("arm", 0.4, 0.05).build();
        assertEquals(0.9, shape(radians, "arm", Math.PI / 2).by(), 1e-9);
    }

    @Test
    void anArmPointedAtTheFloorTouchesIt() {
        ReachModel model = oneArm().floor(0).build();

        assertEquals(0.05, model.clearance(new double[] {-90}), 1e-9,
                "tip at 0.1 m, less the 0.05 m half-thickness");
        ReachModel longer = ReachModel.builder().at(0, 0.5)
                .revoluteDegrees("arm", -180, 180, 1, 180).link("arm", 0.6, 0.05).floor(0).build();
        assertTrue(longer.clearance(new double[] {-90}) <= 0, "a 0.6 m arm from 0.5 m up is in the floor");
        assertFalse(longer.isFree(new double[] {-90}, 0.0));
    }

    @Test
    void anElevatorCarriesTheArmUpWithIt() {
        ReachModel model = ReachModel.builder()
                .at(0, 0.2).facingDegrees(90)
                .prismatic("elevator", 0, 1.0, 0.02, 1.5)
                .turnDegrees(-90)
                .revoluteDegrees("arm", -90, 90, 2, 180)
                .link("arm", 0.5, 0.03)
                .floor(0)
                .build();

        ReachModel.Shape low = shape(model, "arm", 0.0, 0);
        assertEquals(0.2, low.ay(), 1e-9);
        assertEquals(0.5, low.bx(), 1e-9);

        ReachModel.Shape high = shape(model, "arm", 0.6, 0);
        assertEquals(0.8, high.ay(), 1e-9, "the pivot rose by the elevator's travel");
        assertEquals(0.8 - 0.03, model.clearance(new double[] {0.6, 0}), 1e-9);
        assertEquals(2, model.space().size());
        assertEquals("elevator", model.space().joint(0).name());
    }

    @Test
    void aBarPassingThroughABoxIsInContactEvenWhenBothEndsAreOutside() {
        ReachModel model = oneArm().box("post", 0.18, 0.4, 0.22, 0.6).build();

        assertTrue(model.clearance(new double[] {0}) <= 0, "the bar crosses the post");
        assertEquals("post", model.nearest(new double[] {0}).b());
        assertTrue(model.clearance(new double[] {90}) > 0.1, "pointing up, it is well clear");
    }

    @Test
    void distanceToABoxCornerIsMeasuredToTheCorner() {
        // Bar along y = 0.5 from x = 0 to 0.4. Box corner at (0.7, 0.9): 0.3 across, 0.4 up = 0.5.
        ReachModel model = oneArm().box("shelf", 0.7, 0.9, 1.0, 1.2).build();

        assertEquals(0.5 - 0.05, model.clearance(new double[] {0}), 1e-9);
    }

    @Test
    void aDiscIsCarriedAtItsOffsetAndCollidesAtItsRadius() {
        ReachModel model = oneArm().disc("claw", 0.1, 0.0, 0.08).floor(0).build();

        ReachModel.Shape claw = shape(model, "claw", 0);
        assertEquals(0.5, claw.ax(), 1e-9, "0.4 m of arm plus 0.1 m beyond its tip");
        assertEquals(0.5, claw.ay(), 1e-9);
        // Straight down: the claw's centre is at 0.5 - 0.5 = 0.0, so it is 0.08 into the floor.
        assertEquals(-0.08, model.clearance(new double[] {-90}), 1e-9);
        assertEquals("claw", model.nearest(new double[] {-90}).a());
    }

    @Test
    void leavingTheKeepInRectangleIsAContactNamedKeepIn() {
        ReachModel model = oneArm().keepIn(-0.3, 0.0, 0.42, 1.0).build();

        assertEquals(0.42 - 0.4 - 0.05, model.clearance(new double[] {0}), 1e-9,
                "the tip plus its half-thickness is 3 cm past the front limit");
        assertEquals("keep-in", model.nearest(new double[] {0}).b());
        assertTrue(model.clearance(new double[] {90}) > 0, "pointing up it is inside");
    }

    @Test
    void aFoldedBackForearmHitsTheLinkTwoJointsUp() {
        ReachModel model = ReachModel.builder()
                .at(0, 0.5)
                .revoluteDegrees("shoulder", -180, 180, 5, 180)
                .link("upper", 0.4, 0.02)
                .revoluteDegrees("elbow", -180, 180, 5, 180)
                .link("fore", 0.1, 0.02)
                .revoluteDegrees("wrist", -180, 180, 5, 180)
                .link("hand", 0.3, 0.02)
                .build();

        assertEquals(0.1 - 0.04, model.clearance(new double[] {0, 0, 0}), 1e-9,
                "stretched out, the hand and the upper arm are the forearm's length apart");
        // Elbow and wrist both at 90: the hand comes back parallel to the upper arm, 0.1 m off it.
        assertEquals(0.1 - 0.04, model.clearance(new double[] {0, 90, 90}), 1e-9);
        ReachModel.Contact c = model.nearest(new double[] {0, 90, 90});
        assertEquals("hand", c.a());
        assertEquals("upper", c.b());
        // Fold a little further and the hand swings into the upper arm.
        assertTrue(model.clearance(new double[] {0, 90, 120}) <= 0);
    }

    @Test
    void neighbouringLinksAreNotCheckedAgainstEachOther() {
        ReachModel model = ReachModel.builder().at(0, 0.5)
                .revoluteDegrees("shoulder", -180, 180, 2, 180).link("upper", 0.4, 0.02)
                .revoluteDegrees("elbow", -180, 180, 2, 180).link("fore", 0.3, 0.02)
                .build();

        assertTrue(model.clearance(new double[] {0, 179}) > 0,
                "links joined at a joint touch there by construction and are never a collision");
    }

    @Test
    void anAllowedPairIsNeverReported() {
        ReachModel strict = oneArm().box("tower", -0.1, 0.0, 0.1, 1.0).build();
        ReachModel relaxed = oneArm().box("tower", -0.1, 0.0, 0.1, 1.0)
                .allowContact("arm", "tower").build();

        assertTrue(strict.clearance(new double[] {0}) <= 0, "the pivot sits inside the tower box");
        assertTrue(relaxed.clearance(new double[] {0}) > 0);
        assertThrows(IllegalArgumentException.class,
                () -> oneArm().allowContact("arm", "tower").build(),
                "naming something that is not in the model is a typo worth catching");
    }

    @Test
    void aTelescopingStageIsItselfSomethingThatCanCollide() {
        ReachModel model = ReachModel.builder().at(0, 0.5)
                .revoluteDegrees("pivot", -90, 90, 2, 180)
                .prismatic("extend", 0, 1.0, 0.02, 1.0, 0.04)
                .floor(0)
                .build();

        assertEquals(0.5 - 0.04, model.clearance(new double[] {-90, 0.0}), 1e-9, "retracted: just the pivot");
        assertEquals(0.5 - 0.3 - 0.04, model.clearance(new double[] {-90, 0.3}), 1e-9,
                "extended 0.3 m straight down");
        assertEquals("extend", model.nearest(new double[] {-90, 0.3}).a());
    }

    @Test
    void thePaddingIsHowFarHalfACellOfMotionCanCarryTheTip() {
        ReachModel fine = ReachModel.builder().at(0, 0.2).facingDegrees(90)
                .prismatic("elevator", 0, 1.0, 0.02, 1.5).turnDegrees(-90)
                .revoluteDegrees("arm", -90, 90, 2, 180).link("arm", 0.5, 0.03).build();
        ReachModel coarse = ReachModel.builder().at(0, 0.2).facingDegrees(90)
                .prismatic("elevator", 0, 1.0, 0.04, 1.5).turnDegrees(-90)
                .revoluteDegrees("arm", -90, 90, 4, 180).link("arm", 0.5, 0.03).build();

        // Half of 0.02 m, plus half of 2 degrees swept at 0.5 m.
        assertEquals(0.01 + Math.toRadians(1) * 0.5, fine.discretisationPadding(), 1e-9);
        assertEquals(2 * fine.discretisationPadding(), coarse.discretisationPadding(), 1e-9);
    }

    @Test
    void theBuilderRefusesThingsThatCannotBeMeant() {
        assertThrows(IllegalArgumentException.class, () -> ReachModel.builder().build(), "no joints");
        assertThrows(IllegalArgumentException.class,
                () -> ReachModel.builder().revoluteDegrees("arm", -90, 90, 2, 180).build(),
                "a joint with nothing on it has nothing to collide");
        assertThrows(IllegalArgumentException.class,
                () -> oneArm().link("arm", 0.2, 0.01), "two parts with one name");
        assertThrows(IllegalArgumentException.class, () -> oneArm().link("fore", -0.2, 0.01));
        assertThrows(IllegalArgumentException.class, () -> oneArm().disc("claw", 0, 0, 0));
        assertThrows(IllegalStateException.class, () -> oneArm().at(1, 1),
                "moving the base after the chain has started would silently move everything");
    }

    @Test
    void shapesAreReportedInChainOrderForDrawing() {
        ReachModel model = oneArm().disc("claw", 0, 0, 0.08).build();
        List<ReachModel.Shape> shapes = model.shapes(new double[] {0});

        assertEquals(2, shapes.size());
        assertEquals("arm", shapes.get(0).name());
        assertEquals("claw", shapes.get(1).name());
        assertEquals(0.08, shapes.get(1).radius(), 1e-9);
    }
}
