package frc.lib.catalyst.placement.target;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.placement.target.TargetOccupancy.State;
import org.junit.jupiter.api.Test;

/** What is filled, blocked or claimed, on a made-up clock. */
class TargetOccupancyTest {

    @Test
    void everythingStartsOpen() {
        TargetOccupancy occupancy = new TargetOccupancy();
        assertEquals(State.OPEN, occupancy.state("anything", 0.0));
        assertTrue(occupancy.isOpen("anything", 0.0));
        assertEquals(State.OPEN, occupancy.state(null, 0.0), "no id is not a marked target");
        assertEquals(0, occupancy.revision());
    }

    @Test
    void aFilledTargetStaysFilledUntilItIsCleared() {
        TargetOccupancy occupancy = new TargetOccupancy();
        occupancy.markFilled("a", 10.0);

        assertEquals(State.FILLED, occupancy.state("a", 10.0));
        assertEquals(State.FILLED, occupancy.state("a", 160.0), "a scored piece does not evaporate");
        assertTrue(occupancy.isOpen("b", 10.0), "and it says nothing about its neighbour");

        occupancy.clear("a");
        assertTrue(occupancy.isOpen("a", 160.0), "until someone knocks it off and says so");
    }

    @Test
    void aTimedBlockLiftsItself() {
        // The block nobody remembers to lift: a defender who left a minute ago.
        TargetOccupancy occupancy = new TargetOccupancy();
        occupancy.markBlocked("a", 10.0, 3.0);

        assertEquals(State.BLOCKED, occupancy.state("a", 10.0));
        assertEquals(State.BLOCKED, occupancy.state("a", 12.99));
        assertEquals(State.OPEN, occupancy.state("a", 13.0), "open from the instant the time is up");
        assertEquals(State.OPEN, occupancy.state("a", 20.0));
    }

    @Test
    void anUntimedBlockStaysUntilCleared() {
        TargetOccupancy occupancy = new TargetOccupancy();
        occupancy.markBlocked("a", 10.0);
        assertEquals(State.BLOCKED, occupancy.state("a", 1000.0));
        occupancy.clear("a");
        assertEquals(State.OPEN, occupancy.state("a", 1000.0));
    }

    @Test
    void markingATargetReplacesWhatItWas() {
        TargetOccupancy occupancy = new TargetOccupancy();
        occupancy.markReserved("a", 1.0, 5.0);
        assertEquals(State.RESERVED, occupancy.state("a", 2.0));

        occupancy.markFilled("a", 3.0);
        assertEquals(State.FILLED, occupancy.state("a", 100.0),
                "the partner scored: the reservation's expiry no longer applies");
    }

    @Test
    void aReservationRefreshedWhileItStandsOutlivesItsFirstExpiry() {
        TargetOccupancy occupancy = new TargetOccupancy();
        for (int i = 0; i <= 20; i++) {
            occupancy.markReserved("a", i * 0.1, 0.5);   // the last refresh is at 2.0
        }
        assertEquals(State.RESERVED, occupancy.state("a", 2.2), "still claimed 0.3 s after the last refresh");
        assertEquals(State.OPEN, occupancy.state("a", 2.5), "and released once the partner goes quiet");
    }

    @Test
    void theRevisionMovesOnlyWhenAnAnswerChanges() {
        TargetOccupancy occupancy = new TargetOccupancy();

        occupancy.markFilled("a", 1.0);
        assertEquals(1, occupancy.revision());
        occupancy.markFilled("a", 2.0);
        assertEquals(1, occupancy.revision(), "filled again is not news");

        occupancy.markBlocked("b", 2.0, 1.0);
        assertEquals(2, occupancy.revision());
        occupancy.markBlocked("b", 2.5, 1.0);
        assertEquals(2, occupancy.revision(), "a refreshed block is the same block");

        occupancy.state("b", 3.0);
        assertEquals(2, occupancy.revision(), "not expired yet at 3.0: the refresh moved it to 3.5");
        occupancy.state("b", 3.5);
        assertEquals(3, occupancy.revision(), "the block expiring is a change, seen when it is asked about");
        occupancy.state("b", 4.0);
        assertEquals(3, occupancy.revision(), "and it is counted once");

        occupancy.clear("never-marked");
        assertEquals(3, occupancy.revision(), "clearing what is already open changes nothing");
        occupancy.clear("a");
        assertEquals(4, occupancy.revision());
        occupancy.clearAll();
        assertEquals(4, occupancy.revision(), "and neither does clearing when nothing is marked");

        occupancy.markFilled("a", 5.0);
        occupancy.markReserved("a", 6.0);
        assertEquals(6, occupancy.revision(), "a different state on the same target is a change");
    }

    @Test
    void timeInAStateCountsFromTheFirstMarkNotTheRefresh() {
        TargetOccupancy occupancy = new TargetOccupancy();
        assertEquals(0.0, occupancy.secondsInState("a", 5.0), "an open target has been nothing for no time");

        occupancy.markReserved("a", 1.0, 1.0);
        occupancy.markReserved("a", 1.5, 1.0);
        assertEquals(1.0, occupancy.secondsInState("a", 2.0), 1e-9, "claimed since 1.0, whatever the refreshes");

        occupancy.markFilled("a", 2.0);
        assertEquals(0.5, occupancy.secondsInState("a", 2.5), 1e-9, "a new state starts its own clock");
    }

    @Test
    void countingSeesExpiryToo() {
        TargetOccupancy occupancy = new TargetOccupancy();
        occupancy.markFilled("a", 0.0);
        occupancy.markFilled("b", 0.0);
        occupancy.markBlocked("c", 0.0, 2.0);
        occupancy.markReserved("d", 0.0);

        assertEquals(2, occupancy.count(State.FILLED, 1.0));
        assertEquals(1, occupancy.count(State.BLOCKED, 1.0));
        assertEquals(1, occupancy.count(State.RESERVED, 1.0));

        long before = occupancy.revision();
        assertEquals(0, occupancy.count(State.BLOCKED, 2.0), "the block has run out");
        assertEquals(before + 1, occupancy.revision());

        occupancy.clearAll();
        assertEquals(0, occupancy.count(State.FILLED, 2.0));
        assertEquals(before + 2, occupancy.revision(), "clearing a marked field is one change");
    }

    @Test
    void anExpiredMarkDoesNotLendItsStartTimeToANewOne() {
        TargetOccupancy occupancy = new TargetOccupancy();
        occupancy.markBlocked("a", 0.0, 1.0);
        // Never asked about in between, so the expired mark is still stored when the new one arrives.
        occupancy.markBlocked("a", 10.0, 1.0);
        assertEquals(0.5, occupancy.secondsInState("a", 10.5), 1e-9,
                "the second block began at 10, not at 0");
    }

    @Test
    void marksThatMeanNothingAreRefused() {
        TargetOccupancy occupancy = new TargetOccupancy();

        assertThrows(IllegalArgumentException.class, () -> occupancy.markFilled("", 0.0));
        assertThrows(IllegalArgumentException.class, () -> occupancy.markFilled(null, 0.0));
        assertThrows(IllegalArgumentException.class, () -> occupancy.markFilled("a", Double.NaN));

        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> occupancy.markBlocked("a", 0.0, -2.0));
        assertTrue(e.getMessage().contains("-2.0"), "the message carries the bad duration: " + e.getMessage());
        assertThrows(IllegalArgumentException.class, () -> occupancy.markReserved("a", 0.0, 0.0));
        assertThrows(IllegalArgumentException.class,
                () -> occupancy.markReserved("a", 0.0, Double.POSITIVE_INFINITY),
                "forever is the overload with no duration");

        assertEquals(0, occupancy.revision(), "and a refused mark changes nothing");
    }
}
