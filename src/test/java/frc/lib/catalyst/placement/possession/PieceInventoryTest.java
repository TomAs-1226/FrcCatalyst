package frc.lib.catalyst.placement.possession;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.placement.possession.PieceInventory.Change;
import frc.lib.catalyst.placement.possession.Possession.State;
import org.junit.jupiter.api.Test;

/**
 * A robot that may carry three pieces: one in the intake, two in the hopper, one in the shooter,
 * moving intake to hopper to shooter. Every refusal here is a miscount a plain integer would have
 * accepted.
 */
class PieceInventoryTest {

    private final PieceInventory inventory = new PieceInventory(3)
            .station("intake", 1)
            .station("hopper", 2)
            .station("shooter", 1)
            .path("intake", "hopper")
            .path("hopper", "shooter");

    @Test
    void piecesAreCountedAsTheyMoveThroughTheRobot() {
        assertEquals(0, inventory.total());

        assertTrue(inventory.add("intake").accepted());
        assertTrue(inventory.move("intake", "hopper").accepted());
        assertTrue(inventory.add("intake").accepted());
        assertEquals(1, inventory.count("intake"));
        assertEquals(1, inventory.count("hopper"));
        assertEquals(2, inventory.total());
        assertFalse(inventory.full());

        assertTrue(inventory.move("hopper", "shooter").accepted());
        assertTrue(inventory.remove("shooter").accepted(), "scored");
        assertEquals(1, inventory.total());
        assertEquals(0, inventory.count("shooter"));
    }

    @Test
    void aStationCannotOverflow() {
        inventory.add("intake");
        Change again = inventory.add("intake");

        assertFalse(again.accepted(), "the intake sensor double-counted one piece");
        assertEquals("refused: 'intake' is full at 1", again.reason());
        assertEquals(1, inventory.count("intake"), "a refusal changes nothing");
    }

    @Test
    void theRobotCannotCarryMoreThanItsLimit() {
        inventory.seed("hopper", 2);
        inventory.seed("shooter", 1);
        assertTrue(inventory.full());

        Change fourth = inventory.add("intake");
        assertFalse(fourth.accepted(), "the intake has room but the robot does not");
        assertEquals("refused: robot is full at 3", fourth.reason());
        assertEquals(3, inventory.total());
    }

    @Test
    void aStationCannotGoNegative() {
        Change scoredNothing = inventory.remove("shooter");

        assertFalse(scoredNothing.accepted());
        assertEquals("refused: 'shooter' is already empty", scoredNothing.reason());
        assertEquals(0, inventory.count("shooter"));
        assertEquals(0, inventory.total());
    }

    @Test
    void aMoveNeedsAPieceToMoveAndRoomToPutIt() {
        Change fromEmpty = inventory.move("intake", "hopper");
        assertFalse(fromEmpty.accepted());
        assertEquals("refused: 'intake' has nothing to give", fromEmpty.reason());

        inventory.seed("hopper", 2);
        inventory.add("intake");
        Change intoFull = inventory.move("intake", "hopper");
        assertFalse(intoFull.accepted());
        assertEquals("refused: 'hopper' is full at 2", intoFull.reason());
        assertEquals(1, inventory.count("intake"), "the piece stays where it was");
        assertEquals(2, inventory.count("hopper"));
    }

    @Test
    void piecesOnlyMoveAlongDeclaredPaths() {
        inventory.add("intake");

        Change skipped = inventory.move("intake", "shooter");
        assertFalse(skipped.accepted(), "nothing connects the intake to the shooter directly");
        assertEquals("refused: no path from 'intake' to 'shooter'", skipped.reason());

        inventory.move("intake", "hopper");
        Change backwards = inventory.move("hopper", "intake");
        assertFalse(backwards.accepted(), "a path is one-way unless the other way is declared too");
        assertEquals(1, inventory.count("hopper"));
    }

    @Test
    void anUnknownStationIsRefusedNotInvented() {
        assertEquals("refused: no station 'turret'", inventory.add("turret").reason());
        assertEquals("refused: no station 'turret'", inventory.remove("turret").reason());
        assertEquals("refused: no station 'turret'", inventory.move("intake", "turret").reason());
        assertEquals("refused: no station 'turret'", inventory.seed("turret", 1).reason());
        assertEquals(0, inventory.count("turret"));
        assertEquals(0, inventory.total());
    }

    @Test
    void seedingIsHeldToTheSameLimits() {
        assertTrue(inventory.seed("hopper", 2).accepted(), "two preloads");
        assertEquals(2, inventory.total());

        assertFalse(inventory.seed("hopper", 3).accepted(), "more than the hopper holds");
        assertFalse(inventory.seed("hopper", -1).accepted());
        assertEquals(2, inventory.count("hopper"));

        assertTrue(inventory.seed("hopper", 0).accepted(), "a correction downward is fine");
        assertEquals(0, inventory.total());
    }

    @Test
    void seedingCannotExceedTheRobotLimitAcrossStations() {
        PieceInventory two = new PieceInventory(2).station("a", 2).station("b", 2);
        assertTrue(two.seed("a", 2).accepted());
        Change over = two.seed("b", 1);
        assertFalse(over.accepted());
        assertEquals("refused: robot holds at most 2, this would make 3", over.reason());
        assertTrue(two.seed("a", 1).accepted(), "re-seeding a station replaces its count");
        assertTrue(two.seed("b", 1).accepted());
    }

    @Test
    void itIsDrivenByPossessionEdges() {
        // The intended wiring: a pickup counter going up adds, a drop removes. A beam break that
        // reports the same piece twice is refused by the capacity, and the refusal says so.
        PieceSignal.Binary beam = PieceSignal.beamBreak("intake beam", 0.0, 0.0);
        PossessionCore intake = new PossessionCore(beam);
        int seenAcquisitions = 0;
        int seenDrops = 0;
        double t = 0;

        boolean[] blocked = {false, true, true, true, false, false, false, false, false, false, false};
        for (boolean b : blocked) {
            t += 0.02;
            beam.update(t, b);
            Possession p = intake.update(t);
            if (p.acquisitions() > seenAcquisitions) {
                seenAcquisitions = p.acquisitions();
                assertTrue(inventory.add("intake").accepted());
            }
            if (p.drops() > seenDrops) {
                seenDrops = p.drops();
                assertEquals(State.LOST, p.state());
                assertTrue(inventory.remove("intake").accepted());
            }
        }
        assertEquals(1, seenAcquisitions);
        assertEquals(1, seenDrops);
        assertEquals(0, inventory.total(), "picked up, dropped, and the count followed");
    }

    @Test
    void badSetupIsRefusedWithTheValueInTheMessage() {
        assertTrue(assertThrows(IllegalArgumentException.class, () -> new PieceInventory(0))
                .getMessage().contains("got 0"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new PieceInventory(2).station("a", 0)).getMessage().contains("got 0"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new PieceInventory(2).station("a", 1).station("a", 1))
                .getMessage().contains("'a' is already declared"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new PieceInventory(2).station("a", 1).path("a", "b"))
                .getMessage().contains("'a' -> 'b'"));
        assertTrue(assertThrows(IllegalArgumentException.class,
                () -> new PieceInventory(2).station("a", 1).path("a", "a"))
                .getMessage().contains("itself"));
    }
}
