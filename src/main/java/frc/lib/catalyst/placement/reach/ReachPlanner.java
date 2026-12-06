package frc.lib.catalyst.placement.reach;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Finds a collision-free way to move a superstructure from one configuration to another.
 *
 * <p>Before this, the order mechanisms moved in was something a person wrote down per transition:
 * "raise the elevator, <em>then</em> deploy the arm". That works until someone adds a state and
 * forgets an edge, or the arm gets longer, or a new intake goes where the wrist used to swing. The
 * robot then finds the collision for you. This asks the geometry instead: give it where the
 * mechanisms are and where they should be, and it returns the setpoints to pass through.
 *
 * <h2>What it guarantees</h2>
 *
 * <p>The search runs on a grid over the {@link ReachSpace}. Between consecutive waypoints of a
 * found path, <b>every grid cell in the box they span is free</b> - not just the cells on the
 * straight line. Catalyst mechanisms each run their own motion profile, so two joints sent to new
 * setpoints together do not move in proportion; the box is the set of everywhere they can be on the
 * way, provided neither overshoots. A path that is only safe along its centre line is a path that
 * is only safe on a robot whose arm and elevator happen to be equally quick.
 *
 * <p>What it does not guarantee: anything narrower than a cell, overshoot past a setpoint, or
 * anything the {@link ReachChecker} does not know about. Leave margin for those.
 *
 * <h2>Cost</h2>
 *
 * <p>Each cell is checked once and remembered, so the first plan through a region pays for the
 * geometry and later plans do not. Tables are allocated on the first plan and reused, so a plan
 * allocates little beyond its result. Call {@link #plan} from robot init for the moves you know about if the
 * first one must not cost a loop overrun. Not thread-safe.
 *
 * @since 2.5.0
 */
public final class ReachPlanner {

    private static final byte UNKNOWN = 0;
    private static final byte FREE = 1;
    private static final byte BLOCKED = 2;

    /** Fraction of the summed joint times added to a step's cost so ties prefer moving fewer joints. */
    private static final double TIE_BREAK = 1e-3;

    private final ReachSpace space;
    private final ReachChecker checker;
    private final int n;
    private final int[][] offsets;
    private final float[] offsetCost;

    private byte[] freeCache;
    private float[] gScore;
    private int[] parent;
    private int[] stamp;
    private int epoch;
    private final Heap open = new Heap();

    private int maxExpansions = Integer.MAX_VALUE;
    private int escapeCells = 2;
    private int checks;

    // Scratch, so a plan does not allocate per cell.
    private final int[] ca;
    private final int[] cb;
    private final int[] cc;
    private final int[] lo;
    private final int[] hi;
    private final double[] q;
    private final int[] boxLo;
    private final int[] boxHi;
    private final int[] boxCur;
    private final int[] fillCoords;

    /**
     * @param space   the joints, their ranges, resolutions and speeds
     * @param checker which configurations are safe
     */
    public ReachPlanner(ReachSpace space, ReachChecker checker) {
        if (space == null || checker == null) {
            throw new IllegalArgumentException("a planner needs a space and a checker");
        }
        this.space = space;
        this.checker = checker;
        this.n = space.size();
        ca = new int[n];
        cb = new int[n];
        cc = new int[n];
        lo = new int[n];
        hi = new int[n];
        q = new double[n];
        boxLo = new int[n];
        boxHi = new int[n];
        boxCur = new int[n];
        fillCoords = new int[n];

        // Every neighbour that differs by at most one cell per joint: 3^n - 1 of them.
        int count = 1;
        for (int i = 0; i < n; i++) {
            count *= 3;
        }
        offsets = new int[count - 1][n];
        offsetCost = new float[count - 1];
        int k = 0;
        for (int code = 0; code < count; code++) {
            int c = code;
            boolean any = false;
            double max = 0;
            double sum = 0;
            int[] off = new int[n];
            for (int i = 0; i < n; i++) {
                off[i] = c % 3 - 1;
                c /= 3;
                if (off[i] != 0) {
                    any = true;
                    double t = space.joint(i).resolution() / space.joint(i).maxSpeed();
                    max = Math.max(max, t);
                    sum += t;
                }
            }
            if (any) {
                offsets[k] = off;
                offsetCost[k] = (float) (max + TIE_BREAK * sum);
                k++;
            }
        }
    }

    /**
     * A planner for a geometric model, keeping {@code marginMeters} of clearance on top of the
     * distance half a grid cell of motion can cover.
     *
     * @param model         the mechanism and what it can hit
     * @param marginMeters  extra clearance to keep; cover overshoot, flex and build tolerance here
     */
    public static ReachPlanner forModel(ReachModel model, double marginMeters) {
        if (!Double.isFinite(marginMeters) || marginMeters < 0) {
            throw new IllegalArgumentException("margin must be zero or more, got " + marginMeters);
        }
        final double keep = marginMeters + model.discretisationPadding();
        return new ReachPlanner(model.space(), new ReachChecker() {
            @Override
            public boolean isFree(double[] q) {
                return model.clearance(q) > keep;
            }

            @Override
            public String describe(double[] q) {
                ReachModel.Contact c = model.nearest(q);
                return c.distance() > keep ? ""
                        : String.format("%s within %.3f m of %s (keeping %.3f m)",
                                c.a(), c.distance(), c.b(), keep);
            }
        });
    }

    /** The space this plans in. */
    public ReachSpace space() {
        return space;
    }

    /**
     * Stop a search after this many expanded cells and report {@code BUDGET_EXCEEDED}. The default
     * is no limit, which is bounded anyway by the size of the space.
     */
    public ReachPlanner maxExpansions(int cells) {
        if (cells < 1) {
            throw new IllegalArgumentException("max expansions must be at least 1, got " + cells);
        }
        this.maxExpansions = cells;
        return this;
    }

    /**
     * How many cells away to look for a free configuration when the start is in collision. A robot
     * that is asked to move while a sensor reads a few millimetres inside the margin should move,
     * not refuse. 0 disables escaping.
     */
    public ReachPlanner escapeCells(int cells) {
        if (cells < 0) {
            throw new IllegalArgumentException("escape cells must be zero or more, got " + cells);
        }
        this.escapeCells = cells;
        return this;
    }

    /** Forget every remembered check. Call when what the checker knows has changed. */
    public void invalidate() {
        if (freeCache != null) {
            Arrays.fill(freeCache, UNKNOWN);
        }
    }

    /** How many times the checker has been asked, in total. For tests and telemetry. */
    public int checksPerformed() {
        return checks;
    }

    /** Whether the grid cell nearest {@code q} is free. Values outside a range are clamped. */
    public boolean isFree(double[] q) {
        space.requireSize(q);
        if (!ReachSpace.finite(q)) {
            return false;
        }
        cellsOf(q, ca);
        return cellFree(space.index(ca));
    }

    /**
     * Whether every grid cell in the box spanned by {@code a} and {@code b} is free: the condition
     * under which joints may be sent from one to the other with no coordination between them.
     */
    public boolean boxFree(double[] a, double[] b) {
        space.requireSize(a);
        space.requireSize(b);
        if (!ReachSpace.finite(a) || !ReachSpace.finite(b)) {
            return false;
        }
        cellsOf(a, ca);
        cellsOf(b, cb);
        return boxFreeCells(ca, cb);
    }

    /**
     * Plan from {@code start} to {@code goal}. Values outside a joint's range are clamped to it.
     * Always returns a path object; check {@link ReachPath#found()}.
     */
    public ReachPath plan(double[] start, double[] goal) {
        space.requireSize(start);
        space.requireSize(goal);
        if (!ReachSpace.finite(start) || !ReachSpace.finite(goal)) {
            return ReachPath.failed(ReachPath.Status.INVALID, 0,
                    "start or goal has a value that is not a finite number");
        }
        ensureTables();
        double[] goalQ = space.clamp(goal);
        double[] startQ = space.clamp(start);

        cellsOf(goalQ, ca);
        int goalCell = space.index(ca);
        if (!cellFree(goalCell)) {
            return ReachPath.failed(ReachPath.Status.GOAL_BLOCKED, 0,
                    "goal is not reachable: " + describeCell(goalCell));
        }

        cellsOf(startQ, ca);
        int startCell = space.index(ca);
        boolean escaped = false;
        if (!cellFree(startCell)) {
            int out = nearestFree(startCell);
            if (out < 0) {
                return ReachPath.failed(ReachPath.Status.START_BLOCKED, 0,
                        "start is in collision with no free configuration within " + escapeCells
                                + " cells: " + describeCell(startCell));
            }
            startCell = out;
            escaped = true;
        }

        int expanded = search(startCell, goalCell);
        if (expanded < 0) {
            return ReachPath.failed(ReachPath.Status.BUDGET_EXCEEDED, -expanded,
                    "search stopped after " + (-expanded) + " cells");
        }
        if (startCell != goalCell && (stamp[goalCell] != epoch || parent[goalCell] < 0)) {
            return ReachPath.failed(ReachPath.Status.NO_ROUTE, expanded,
                    "start and goal are both free but nothing connects them");
        }

        // Walk back from the goal, then merge runs of cells whose whole box is free.
        List<Integer> chain = new ArrayList<>();
        for (int c = goalCell; c != startCell; c = parent[c]) {
            chain.add(c);
        }
        chain.add(startCell);
        java.util.Collections.reverse(chain);

        List<double[]> way = new ArrayList<>();
        if (escaped) {
            way.add(centre(startCell));
        }
        int i = 0;
        while (i < chain.size() - 1) {
            int j = i + 1;
            space.coords(chain.get(i), cc);
            int[] from = cc.clone();
            while (j + 1 < chain.size()) {
                space.coords(chain.get(j + 1), cb);
                if (!boxFreeCells(from, cb)) {
                    break;
                }
                j++;
            }
            way.add(centre(chain.get(j)));
            i = j;
        }
        // The goal's own cell is free and the goal lies inside it, so finish on the exact value.
        if (way.isEmpty() || chain.size() == 1) {
            way.add(goalQ);
        } else {
            way.set(way.size() - 1, goalQ);
        }

        double seconds = 0;
        double[] prev = startQ;
        for (double[] w : way) {
            seconds += space.travelSeconds(prev, w);
            prev = w;
        }
        String reason = way.size() + (way.size() == 1 ? " waypoint" : " waypoints")
                + (escaped ? ", after leaving a start that was in collision" : "");
        return new ReachPath(ReachPath.Status.FOUND, way, seconds, expanded, escaped, reason);
    }

    // ------------------------------------------------------------------------------------------

    /** A*. Returns cells expanded, or minus that when the budget ran out. */
    private int search(int startCell, int goalCell) {
        epoch++;
        if (epoch == Integer.MAX_VALUE) {
            Arrays.fill(stamp, 0);
            epoch = 1;
        }
        open.clear();
        touch(startCell);
        gScore[startCell] = 0f;
        parent[startCell] = -1;
        space.coords(goalCell, cb);
        final int[] goalCoords = cb.clone();
        open.push(heuristic(startCell, goalCoords), startCell);

        int expanded = 0;
        while (!open.isEmpty()) {
            float f = open.peekKey();
            int cell = open.pop();
            space.coords(cell, ca);
            // A cell can be queued more than once; only its best entry is worth expanding.
            if (f > gScore[cell] + heuristicCoords(ca, goalCoords) + 1e-4f) {
                continue;
            }
            if (cell == goalCell) {
                return expanded;
            }
            if (++expanded > maxExpansions) {
                return -expanded;
            }
            float g = gScore[cell];
            for (int o = 0; o < offsets.length; o++) {
                int[] off = offsets[o];
                boolean inside = true;
                for (int i = 0; i < n; i++) {
                    int v = ca[i] + off[i];
                    if (v < 0 || v >= space.cells(i)) {
                        inside = false;
                        break;
                    }
                    cb[i] = v;
                }
                if (!inside) {
                    continue;
                }
                int next = space.index(cb);
                float ng = g + offsetCost[o];
                touch(next);
                if (ng >= gScore[next]) {
                    continue;
                }
                // A diagonal step is only legal if the joints may take it in either order.
                if (!boxFreeCells(ca, cb)) {
                    continue;
                }
                gScore[next] = ng;
                parent[next] = cell;
                open.push(ng + heuristicCoords(cb, goalCoords), next);
            }
        }
        return expanded;
    }

    private void touch(int cell) {
        if (stamp[cell] != epoch) {
            stamp[cell] = epoch;
            gScore[cell] = Float.POSITIVE_INFINITY;
            parent[cell] = -1;
        }
    }

    private float heuristic(int cell, int[] goalCoords) {
        space.coords(cell, ca);
        return heuristicCoords(ca, goalCoords);
    }

    /** The slowest joint's time to the goal: never more than the true cost, so A* stays optimal. */
    private float heuristicCoords(int[] coords, int[] goalCoords) {
        double h = 0;
        for (int i = 0; i < n; i++) {
            ReachSpace.Joint jt = space.joint(i);
            h = Math.max(h, Math.abs(goalCoords[i] - coords[i]) * jt.resolution() / jt.maxSpeed());
        }
        return (float) h;
    }

    /** The nearest free cell within {@link #escapeCells} of a blocked one, by travel time; or -1. */
    private int nearestFree(int cell) {
        if (escapeCells == 0) {
            return -1;
        }
        space.coords(cell, cc);
        int[] origin = cc.clone();
        int best = -1;
        double bestT = Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            lo[i] = Math.max(0, origin[i] - escapeCells);
            hi[i] = Math.min(space.cells(i) - 1, origin[i] + escapeCells);
            cc[i] = lo[i];
        }
        while (true) {
            int idx = space.index(cc);
            if (cellFree(idx)) {
                double t = 0;
                for (int i = 0; i < n; i++) {
                    ReachSpace.Joint jt = space.joint(i);
                    t = Math.max(t, Math.abs(cc[i] - origin[i]) * jt.resolution() / jt.maxSpeed());
                }
                if (t < bestT) {
                    bestT = t;
                    best = idx;
                }
            }
            int d = 0;
            while (d < n && ++cc[d] > hi[d]) {
                cc[d] = lo[d];
                d++;
            }
            if (d == n) {
                return best;
            }
        }
    }

    /** Every cell in the box between two cells, corners included. */
    private boolean boxFreeCells(int[] a, int[] b) {
        final int[] cur = boxCur;
        final int[] l = boxLo;
        final int[] h = boxHi;
        for (int i = 0; i < n; i++) {
            l[i] = Math.min(a[i], b[i]);
            h[i] = Math.max(a[i], b[i]);
            cur[i] = l[i];
        }
        while (true) {
            if (!cellFree(space.index(cur))) {
                return false;
            }
            int d = 0;
            while (d < n && ++cur[d] > h[d]) {
                cur[d] = l[d];
                d++;
            }
            if (d == n) {
                return true;
            }
        }
    }

    private boolean cellFree(int index) {
        ensureCache();
        byte known = freeCache[index];
        if (known == UNKNOWN) {
            fill(index, q);
            checks++;
            known = checker.isFree(q) ? FREE : BLOCKED;
            freeCache[index] = known;
        }
        return known == FREE;
    }

    private String describeCell(int index) {
        double[] at = centre(index);
        String why = checker.describe(at);
        return (why == null || why.isEmpty() ? "blocked" : why) + " at " + Arrays.toString(at);
    }

    private double[] centre(int index) {
        double[] out = new double[n];
        fill(index, out);
        return out;
    }

    private void fill(int index, double[] out) {
        space.coords(index, fillCoords);
        for (int i = 0; i < n; i++) {
            out[i] = space.valueOf(i, fillCoords[i]);
        }
    }

    private void cellsOf(double[] point, int[] out) {
        for (int i = 0; i < n; i++) {
            out[i] = space.cellOf(i, point[i]);
        }
    }

    private void ensureCache() {
        if (freeCache == null) {
            freeCache = new byte[space.totalCells()];
        }
    }

    private void ensureTables() {
        ensureCache();
        if (gScore == null) {
            gScore = new float[space.totalCells()];
            parent = new int[space.totalCells()];
            stamp = new int[space.totalCells()];
        }
    }

    /** A binary min-heap of cells keyed by float, with no boxing. */
    private static final class Heap {
        private float[] keys = new float[256];
        private int[] vals = new int[256];
        private int size;

        void clear() {
            size = 0;
        }

        boolean isEmpty() {
            return size == 0;
        }

        float peekKey() {
            return keys[0];
        }

        void push(float key, int val) {
            if (size == keys.length) {
                keys = Arrays.copyOf(keys, size * 2);
                vals = Arrays.copyOf(vals, size * 2);
            }
            int i = size++;
            while (i > 0) {
                int p = (i - 1) >>> 1;
                if (keys[p] <= key) {
                    break;
                }
                keys[i] = keys[p];
                vals[i] = vals[p];
                i = p;
            }
            keys[i] = key;
            vals[i] = val;
        }

        int pop() {
            int top = vals[0];
            size--;
            if (size > 0) {
                float key = keys[size];
                int val = vals[size];
                int i = 0;
                while (true) {
                    int c = 2 * i + 1;
                    if (c >= size) {
                        break;
                    }
                    if (c + 1 < size && keys[c + 1] < keys[c]) {
                        c++;
                    }
                    if (keys[c] >= key) {
                        break;
                    }
                    keys[i] = keys[c];
                    vals[i] = vals[c];
                    i = c;
                }
                keys[i] = key;
                vals[i] = val;
            }
            return top;
        }
    }
}
