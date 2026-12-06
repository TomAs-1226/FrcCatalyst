package frc.lib.catalyst.placement.reach;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

/**
 * The planner against obstacles drawn directly in joint space, where the right answer can be worked
 * out by hand. Two joints, each 0..10 in steps of 1, both moving at 1 unit per second unless a test
 * says otherwise.
 */
class ReachPlannerTest {

    private static ReachSpace grid(double speedX, double speedY) {
        return ReachSpace.builder()
                .joint("x", 0, 10, 1, speedX)
                .joint("y", 0, 10, 1, speedY)
                .build();
    }

    /** A wall at x = 5 from the bottom up to y = 7, with a gap above it. */
    private static final ReachChecker WALL = q -> !(Math.round(q[0]) == 5 && q[1] <= 7.5);

    /** Asserts the promise a found path makes: the box between consecutive waypoints is free. */
    private static void assertBoxesFree(ReachPlanner planner, double[] start, ReachPath path) {
        double[] prev = start;
        for (double[] w : path.waypoints()) {
            assertTrue(planner.boxFree(prev, w),
                    "the box from " + java.util.Arrays.toString(prev) + " to "
                            + java.util.Arrays.toString(w) + " holds a blocked cell");
            prev = w;
        }
    }

    @Test
    void anEmptySpaceIsOneStraightMove() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), q -> true);
        ReachPath path = planner.plan(new double[] {0, 0}, new double[] {10, 10});

        assertTrue(path.found());
        assertEquals(1, path.size(), "nothing is in the way, so the goal is the only waypoint");
        assertArrayEquals(new double[] {10, 10}, path.waypoint(0), 1e-9);
        assertEquals(10.0, path.seconds(), 1e-9, "both joints run together; the slower one sets the time");
    }

    @Test
    void itGoesOverAWallAndEveryBoxOnTheWayIsFree() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), WALL);
        double[] start = {0, 0};
        ReachPath path = planner.plan(start, new double[] {10, 0});

        assertTrue(path.found(), path.reason());
        assertBoxesFree(planner, start, path);
        assertArrayEquals(new double[] {10, 0}, path.waypoint(path.size() - 1), 1e-9);
        // Up 8 to clear the wall, across 2, down 8. With joints that race each other there is no
        // cutting the corner: x may not cross 5 until y has reached 8.
        assertEquals(18.0, path.seconds(), 1e-6);
        assertEquals(3, path.size(), "up, across, down");
    }

    @Test
    void theStraightLineBeingClearIsNotEnough() {
        // Blocked only in the corner region x >= 6, y <= 3. The diagonal from (0,0) to (10,10)
        // never touches it - but a fast x joint and a slow y joint would sweep right through.
        ReachChecker corner = q -> !(q[0] >= 5.5 && q[1] <= 3.5);
        ReachPlanner planner = new ReachPlanner(grid(1, 1), corner);
        double[] start = {0, 0};
        ReachPath path = planner.plan(start, new double[] {10, 10});

        assertTrue(path.found());
        assertTrue(path.size() >= 2, "one move would let x race ahead into the blocked corner");
        assertBoxesFree(planner, start, path);
    }

    @Test
    void aBlockedGoalIsRefusedWithTheCheckersReason() {
        ReachChecker checker = new ReachChecker() {
            @Override
            public boolean isFree(double[] q) {
                return q[0] < 8.5;
            }

            @Override
            public String describe(double[] q) {
                return isFree(q) ? "" : "arm would be inside the intake";
            }
        };
        ReachPath path = new ReachPlanner(grid(1, 1), checker)
                .plan(new double[] {0, 0}, new double[] {9, 5});

        assertEquals(ReachPath.Status.GOAL_BLOCKED, path.status());
        assertTrue(path.reason().contains("arm would be inside the intake"), path.reason());
        assertFalse(path.found());
        assertEquals(0, path.size());
    }

    @Test
    void aGoalWalledOffOnEverySideHasNoRoute() {
        // A closed ring of blocked cells around (5,5).
        ReachChecker ring = q -> {
            long x = Math.round(q[0]);
            long y = Math.round(q[1]);
            boolean onRing = Math.max(Math.abs(x - 5), Math.abs(y - 5)) == 2;
            return !onRing;
        };
        ReachPath path = new ReachPlanner(grid(1, 1), ring)
                .plan(new double[] {0, 0}, new double[] {5, 5});

        assertEquals(ReachPath.Status.NO_ROUTE, path.status());
    }

    @Test
    void aStartJustInsideAnObstacleEscapesToTheNearestFreeCell() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), WALL);
        ReachPath path = planner.plan(new double[] {5, 2}, new double[] {0, 0});

        assertTrue(path.found(), path.reason());
        assertTrue(path.escapedStart(), "the start cell is inside the wall");
        assertEquals(1.0, Math.abs(path.waypoint(0)[0] - 5), 1e-9,
                "the way out is one cell sideways, not somewhere far away");
    }

    @Test
    void aStartDeepInsideAnObstacleIsRefused() {
        ReachChecker slab = q -> q[0] >= 7.5;
        ReachPath path = new ReachPlanner(grid(1, 1), slab)
                .plan(new double[] {2, 5}, new double[] {9, 5});

        assertEquals(ReachPath.Status.START_BLOCKED, path.status());
    }

    @Test
    void escapingCanBeTurnedOff() {
        ReachPath path = new ReachPlanner(grid(1, 1), WALL).escapeCells(0)
                .plan(new double[] {5, 2}, new double[] {0, 0});

        assertEquals(ReachPath.Status.START_BLOCKED, path.status());
    }

    @Test
    void itWillNotSqueezeDiagonallyBetweenTwoBlockedCells() {
        // (4,5) and (5,4) are blocked. The diagonal from (4,4) to (5,5) passes between them, which
        // is only possible if both joints move in exact step.
        ReachChecker pinch = q -> {
            long x = Math.round(q[0]);
            long y = Math.round(q[1]);
            return !((x == 4 && y == 5) || (x == 5 && y == 4));
        };
        ReachPlanner planner = new ReachPlanner(grid(1, 1), pinch);
        double[] start = {4, 4};
        ReachPath path = planner.plan(start, new double[] {5, 5});

        assertTrue(path.found());
        assertBoxesFree(planner, start, path);
        assertTrue(path.seconds() > 1.5, "the one-second diagonal is not allowed; it has to go round");
    }

    @Test
    void routesAreRankedByTimeSoAFastJointIsCheapToMove() {
        // y is ten times faster than x. Going over the wall costs almost nothing in y.
        ReachPlanner planner = new ReachPlanner(grid(1, 10), WALL);
        ReachPath path = planner.plan(new double[] {0, 0}, new double[] {10, 0});

        assertTrue(path.found());
        // x has 10 units to cover at 1 unit/s whatever happens, and y can get over the wall and
        // back inside that time. The slow version of this route - stop, go up, across, come down -
        // would be 0.8 + 10 + 0.8.
        assertTrue(path.seconds() >= 10.0 - 1e-6, "x alone needs 10 s, got " + path.seconds());
        assertTrue(path.seconds() <= 10.8 + 1e-6,
                "the fast joint should move alongside the slow one, got " + path.seconds());
    }

    @Test
    void valuesOutsideARangeAreClampedIntoIt() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), q -> true);
        ReachPath path = planner.plan(new double[] {-3, 0}, new double[] {40, 5});

        assertTrue(path.found());
        assertArrayEquals(new double[] {10, 5}, path.waypoint(path.size() - 1), 1e-9);
    }

    @Test
    void anOffGridGoalIsReachedExactly() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), q -> true);
        ReachPath path = planner.plan(new double[] {0.2, 0.4}, new double[] {7.3, 2.6});

        assertArrayEquals(new double[] {7.3, 2.6}, path.waypoint(path.size() - 1), 1e-9,
                "the last waypoint is the goal asked for, not the centre of its cell");
    }

    @Test
    void startingAtTheGoalIsAPathOfOne() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), q -> true);
        ReachPath path = planner.plan(new double[] {3, 3}, new double[] {3.2, 3.1});

        assertTrue(path.found());
        assertEquals(1, path.size());
        assertEquals(0, path.expanded());
    }

    @Test
    void aNonFiniteInputIsInvalidRatherThanACrash() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), q -> true);

        assertEquals(ReachPath.Status.INVALID,
                planner.plan(new double[] {Double.NaN, 0}, new double[] {1, 1}).status());
        assertEquals(ReachPath.Status.INVALID,
                planner.plan(new double[] {0, 0}, new double[] {1, Double.POSITIVE_INFINITY}).status());
        assertFalse(planner.isFree(new double[] {Double.NaN, 0}));
        assertFalse(planner.boxFree(new double[] {0, 0}, new double[] {Double.NaN, 0}));
    }

    @Test
    void theWrongNumberOfJointValuesIsAnErrorThatSaysSo() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), q -> true);
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> planner.plan(new double[] {0}, new double[] {1, 1}));
        assertTrue(e.getMessage().contains("expected 2"), e.getMessage());
    }

    @Test
    void eachCellIsCheckedOnceAndRemembered() {
        AtomicInteger calls = new AtomicInteger();
        ReachPlanner planner = new ReachPlanner(grid(1, 1), q -> {
            calls.incrementAndGet();
            return WALL.isFree(q);
        });
        planner.plan(new double[] {0, 0}, new double[] {10, 0});
        int first = calls.get();
        planner.plan(new double[] {0, 0}, new double[] {10, 0});

        assertTrue(first > 0);
        assertTrue(first <= 121, "at most one check per cell, and there are 121 cells");
        assertEquals(first, calls.get(), "the second plan asked the checker nothing new");
        assertEquals(first, planner.checksPerformed());
    }

    @Test
    void invalidateMakesItLookAgain() {
        boolean[] wallUp = {true};
        ReachPlanner planner = new ReachPlanner(grid(1, 1),
                q -> !wallUp[0] || WALL.isFree(q));
        assertEquals(3, planner.plan(new double[] {0, 0}, new double[] {10, 0}).size());

        wallUp[0] = false;
        assertEquals(3, planner.plan(new double[] {0, 0}, new double[] {10, 0}).size(),
                "the planner still remembers the wall");
        planner.invalidate();
        assertEquals(1, planner.plan(new double[] {0, 0}, new double[] {10, 0}).size(),
                "after invalidate it sees the wall is gone");
    }

    @Test
    void aSearchBudgetStopsARunawaySearch() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), WALL).maxExpansions(5);
        ReachPath path = planner.plan(new double[] {0, 0}, new double[] {10, 0});

        assertEquals(ReachPath.Status.BUDGET_EXCEEDED, path.status());
        assertFalse(path.found());
    }

    @Test
    void repeatedPlansFromDifferentStartsDoNotLeakStateBetweenSearches() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), WALL);
        ReachChecker ring = q -> Math.max(Math.abs(Math.round(q[0]) - 5), Math.abs(Math.round(q[1]) - 5)) != 2;
        ReachPlanner ringed = new ReachPlanner(grid(1, 1), ring);

        // A search that reaches the centre from inside the ring, then one that cannot from outside.
        assertTrue(ringed.plan(new double[] {5, 6}, new double[] {5, 5}).found());
        assertEquals(ReachPath.Status.NO_ROUTE,
                ringed.plan(new double[] {0, 0}, new double[] {5, 5}).status(),
                "the earlier success must not leave a parent pointer that fakes a route");

        for (int i = 0; i < 20; i++) {
            double[] start = {i % 5, (i * 3) % 11};
            ReachPath path = planner.plan(start, new double[] {10, 0});
            assertTrue(path.found());
            assertBoxesFree(planner, start, path);
        }
    }

    @Test
    void threeJointsPlanTheSameWay() {
        ReachSpace space = ReachSpace.builder()
                .joint("elevator", 0, 1.0, 0.1, 1.0)
                .joint("arm", -90, 90, 10, 180)
                .joint("wrist", -90, 90, 10, 360)
                .build();
        // The wrist must be tucked (below 0) whenever the elevator is under 0.45 with the arm down.
        ReachChecker rule = q -> !(q[0] < 0.45 && q[1] < -25 && q[2] > 5);
        ReachPlanner planner = new ReachPlanner(space, rule);
        double[] start = {0.0, 60, 40};
        ReachPath path = planner.plan(start, new double[] {0.0, -80, -40});

        assertTrue(path.found(), path.reason());
        assertBoxesFree(planner, start, path);
        assertTrue(path.size() >= 2, "the wrist has to tuck before the arm comes down");
    }

    @Test
    void aSpaceTooFineToTabulateIsRefusedWithAdvice() {
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> ReachSpace.builder()
                        .joint("a", 0, 1, 0.0005, 1)
                        .joint("b", 0, 1, 0.0005, 1)
                        .build());
        assertTrue(e.getMessage().contains("coarsen"), e.getMessage());
    }

    @Test
    void aSpaceDescribesItself() {
        ReachSpace space = grid(2, 4);
        assertEquals(2, space.size());
        assertEquals(11, space.cells(0));
        assertEquals(121, space.totalCells());
        assertEquals(1, space.indexOf("y"));
        assertEquals(-1, space.indexOf("wrist"));
        assertEquals(2.5, space.travelSeconds(new double[] {0, 0}, new double[] {5, 4}), 1e-9);
        assertThrows(IllegalArgumentException.class,
                () -> ReachSpace.builder().joint("x", 0, 1, 0.1, 1).joint("x", 0, 1, 0.1, 1).build());
        assertThrows(IllegalArgumentException.class,
                () -> ReachSpace.builder().joint("x", 1, 1, 0.1, 1).build());
        assertThrows(IllegalArgumentException.class, () -> ReachSpace.builder().build());
    }

    @Test
    void waypointsHandedOutAreCopies() {
        ReachPlanner planner = new ReachPlanner(grid(1, 1), q -> true);
        ReachPath path = planner.plan(new double[] {0, 0}, new double[] {4, 4});
        List<double[]> first = path.waypoints();
        first.get(0)[0] = 99;

        assertEquals(4.0, path.waypoint(0)[0], 1e-9, "editing a returned waypoint must not change the path");
    }
}
