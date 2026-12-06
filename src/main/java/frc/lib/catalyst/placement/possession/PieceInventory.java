package frc.lib.catalyst.placement.possession;

import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;

/**
 * How many game pieces a robot is carrying, and where, for robots that carry more than one.
 *
 * <p>A bare counter incremented on "intake saw a piece" and decremented on "shooter fired" drifts
 * the first time a sensor double-counts, and then goes negative or past what the robot can hold;
 * every decision made from it afterwards (stop intaking, we are full; shoot three) is wrong for the
 * rest of the match. Here each named station has a capacity, the robot has a total capacity, and
 * pieces move only along declared paths. A change that cannot be true is refused with a reason and
 * changes nothing, so the count stays inside what is physically possible and the refusal itself
 * says which sensor to distrust.
 *
 * <p>Drive it from possession edges: {@link #add} when a station confirms a piece from outside the
 * robot, {@link #move} when a handoff completes, {@link #remove} when a piece is scored or dropped.
 *
 * @since 2.5.0
 */
public final class PieceInventory {

    /**
     * Whether a change was applied.
     *
     * @param accepted true if the counts changed
     * @param reason   what happened, or why it could not have
     */
    public record Change(boolean accepted, String reason) {}

    private final int totalCapacity;
    private final Map<String, int[]> stations = new LinkedHashMap<>();
    private final Map<String, Integer> capacities = new LinkedHashMap<>();
    private final Set<String> paths = new HashSet<>();

    /**
     * @param totalCapacity the most pieces the robot may carry at once, for example the game's
     *                      possession limit; at least one
     */
    public PieceInventory(int totalCapacity) {
        if (totalCapacity < 1) {
            throw new IllegalArgumentException(
                    "total capacity must be at least 1, got " + totalCapacity);
        }
        this.totalCapacity = totalCapacity;
    }

    /** Declare a place a piece can be. Returns this inventory. */
    public PieceInventory station(String name, int capacity) {
        if (name == null || name.isBlank()) {
            throw new IllegalArgumentException("a station needs a name, got '" + name + "'");
        }
        if (capacity < 1) {
            throw new IllegalArgumentException(
                    "station '" + name + "' capacity must be at least 1, got " + capacity);
        }
        if (stations.containsKey(name)) {
            throw new IllegalArgumentException("station '" + name + "' is already declared");
        }
        stations.put(name, new int[1]);
        capacities.put(name, capacity);
        return this;
    }

    /** Declare that a piece can pass directly from one station to another. Returns this inventory. */
    public PieceInventory path(String from, String to) {
        if (!stations.containsKey(from) || !stations.containsKey(to)) {
            throw new IllegalArgumentException(
                    "a path needs two declared stations, got '" + from + "' -> '" + to + "'");
        }
        if (from.equals(to)) {
            throw new IllegalArgumentException("a path cannot lead from '" + from + "' to itself");
        }
        paths.add(key(from, to));
        return this;
    }

    /** A piece entered the robot at this station. */
    public Change add(String station) {
        int[] count = stations.get(station);
        if (count == null) {
            return refuse("no station '" + station + "'");
        }
        if (count[0] >= capacities.get(station)) {
            return refuse("'" + station + "' is full at " + count[0]);
        }
        if (total() >= totalCapacity) {
            return refuse("robot is full at " + totalCapacity);
        }
        count[0]++;
        return new Change(true, "added to '" + station + "', now " + count[0]);
    }

    /** A piece left the robot from this station: scored, ejected or dropped. */
    public Change remove(String station) {
        int[] count = stations.get(station);
        if (count == null) {
            return refuse("no station '" + station + "'");
        }
        if (count[0] <= 0) {
            return refuse("'" + station + "' is already empty");
        }
        count[0]--;
        return new Change(true, "removed from '" + station + "', now " + count[0]);
    }

    /** A piece passed from one station to another along a declared path. */
    public Change move(String from, String to) {
        int[] source = stations.get(from);
        int[] target = stations.get(to);
        if (source == null || target == null) {
            return refuse("no station '" + (source == null ? from : to) + "'");
        }
        if (!paths.contains(key(from, to))) {
            return refuse("no path from '" + from + "' to '" + to + "'");
        }
        if (source[0] <= 0) {
            return refuse("'" + from + "' has nothing to give");
        }
        if (target[0] >= capacities.get(to)) {
            return refuse("'" + to + "' is full at " + target[0]);
        }
        source[0]--;
        target[0]++;
        return new Change(true, "moved '" + from + "' -> '" + to + "'");
    }

    /** State how many pieces a station holds, for preloads and manual corrections. */
    public Change seed(String station, int count) {
        int[] current = stations.get(station);
        if (current == null) {
            return refuse("no station '" + station + "'");
        }
        if (count < 0 || count > capacities.get(station)) {
            return refuse("'" + station + "' holds 0 to " + capacities.get(station) + ", not " + count);
        }
        if (total() - current[0] + count > totalCapacity) {
            return refuse("robot holds at most " + totalCapacity + ", this would make "
                    + (total() - current[0] + count));
        }
        current[0] = count;
        return new Change(true, "'" + station + "' set to " + count);
    }

    /** Pieces at a station; 0 for a station that was never declared. */
    public int count(String station) {
        int[] count = stations.get(station);
        return count == null ? 0 : count[0];
    }

    /** Pieces on the robot. */
    public int total() {
        int sum = 0;
        for (int[] count : stations.values()) {
            sum += count[0];
        }
        return sum;
    }

    /** True when the robot can take no more pieces. */
    public boolean full() {
        return total() >= totalCapacity;
    }

    private static Change refuse(String why) {
        return new Change(false, "refused: " + why);
    }

    private static String key(String from, String to) {
        return from + " -> " + to;
    }
}
