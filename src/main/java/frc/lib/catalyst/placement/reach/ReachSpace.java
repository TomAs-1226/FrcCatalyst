package frc.lib.catalyst.placement.reach;

import java.util.ArrayList;
import java.util.List;

/**
 * The joint space of a superstructure: which joints there are, how far each travels, how finely
 * the planner looks at it, and how fast it moves.
 *
 * <p>A point in this space is a {@code double[]} with one value per joint, in the order the joints
 * were added and in <b>the units the robot code already uses for that mechanism</b> - metres for an
 * elevator, degrees for an arm if that is what the arm's setpoint takes. The planner never converts
 * units; it only needs each joint's range, a resolution in the same unit, and a top speed in that
 * unit per second so it can prefer routes that take less time.
 *
 * <p>The resolution is the honest part of this class. The planner treats each grid cell as "free"
 * or "blocked" by testing its centre, so anything narrower than a cell can be missed. Choose a
 * resolution the mechanism can actually hold (a centimetre or two, a degree or two) and let
 * {@link ReachModel#discretisationPadding()} add the distance a half-cell of motion can cover.
 *
 * @since 2.5.0
 */
public final class ReachSpace {

    /** The most joints one space can hold. Search cost grows as 3^joints per cell. */
    public static final int MAX_JOINTS = 4;

    /** The most grid cells one space can hold; beyond this the planner's tables do not fit. */
    public static final int MAX_CELLS = 2_000_000;

    /**
     * One joint.
     *
     * @param name       the joint's name, unique within the space
     * @param min        lowest reachable value
     * @param max        highest reachable value
     * @param resolution grid spacing, in the joint's own unit
     * @param maxSpeed   top speed in the joint's unit per second, used only to compare routes
     */
    public record Joint(String name, double min, double max, double resolution, double maxSpeed) {
        public Joint {
            if (name == null || name.isBlank()) {
                throw new IllegalArgumentException("a joint needs a name");
            }
            if (!Double.isFinite(min) || !Double.isFinite(max) || !(max > min)) {
                throw new IllegalArgumentException(
                        "joint '" + name + "' needs max > min, got [" + min + ", " + max + "]");
            }
            if (!Double.isFinite(resolution) || !(resolution > 0)) {
                throw new IllegalArgumentException(
                        "joint '" + name + "' needs a positive resolution, got " + resolution);
            }
            if (!Double.isFinite(maxSpeed) || !(maxSpeed > 0)) {
                throw new IllegalArgumentException(
                        "joint '" + name + "' needs a positive max speed, got " + maxSpeed);
            }
        }
    }

    private final Joint[] joints;
    private final int[] cells;
    private final int[] stride;
    private final int total;

    private ReachSpace(List<Joint> list) {
        if (list.isEmpty()) {
            throw new IllegalArgumentException("a reach space needs at least one joint");
        }
        if (list.size() > MAX_JOINTS) {
            throw new IllegalArgumentException("a reach space holds at most " + MAX_JOINTS
                    + " joints, got " + list.size() + "; plan the fast joints separately");
        }
        joints = list.toArray(new Joint[0]);
        cells = new int[joints.length];
        stride = new int[joints.length];
        long product = 1;
        for (int i = 0; i < joints.length; i++) {
            for (int j = 0; j < i; j++) {
                if (joints[j].name().equals(joints[i].name())) {
                    throw new IllegalArgumentException(
                            "two joints are both named '" + joints[i].name() + "'");
                }
            }
            Joint jt = joints[i];
            cells[i] = (int) Math.floor((jt.max() - jt.min()) / jt.resolution() + 1e-9) + 1;
            stride[i] = (int) Math.min(product, Integer.MAX_VALUE);
            product *= cells[i];
            if (product > MAX_CELLS) {
                throw new IllegalArgumentException("this reach space has more than " + MAX_CELLS
                        + " cells; coarsen a resolution (joint '" + jt.name() + "' alone has "
                        + cells[i] + ")");
            }
        }
        total = (int) product;
    }

    /** Start describing a space. */
    public static Builder builder() {
        return new Builder();
    }

    /** Collects joints, in the order their values appear in every {@code double[]}. */
    public static final class Builder {
        private final List<Joint> joints = new ArrayList<>();

        private Builder() {}

        /** Add a joint. See {@link Joint} for what each number means. */
        public Builder joint(String name, double min, double max, double resolution, double maxSpeed) {
            joints.add(new Joint(name, min, max, resolution, maxSpeed));
            return this;
        }

        public ReachSpace build() {
            return new ReachSpace(joints);
        }
    }

    /** How many joints, which is the length of every point in this space. */
    public int size() {
        return joints.length;
    }

    public Joint joint(int index) {
        return joints[index];
    }

    /** The position of the named joint in a point, or -1 when there is no such joint. */
    public int indexOf(String name) {
        for (int i = 0; i < joints.length; i++) {
            if (joints[i].name().equals(name)) {
                return i;
            }
        }
        return -1;
    }

    /** Grid cells along one joint. */
    public int cells(int joint) {
        return cells[joint];
    }

    /** Grid cells in the whole space. */
    public int totalCells() {
        return total;
    }

    /** A copy of {@code q} with every joint pulled inside its range. */
    public double[] clamp(double[] q) {
        requireSize(q);
        double[] out = new double[q.length];
        for (int i = 0; i < q.length; i++) {
            out[i] = Math.max(joints[i].min(), Math.min(joints[i].max(), q[i]));
        }
        return out;
    }

    /**
     * How long the move from {@code a} to {@code b} takes when every joint starts together and runs
     * at its top speed: the slowest joint sets the time. Acceleration is ignored, so this ranks
     * routes rather than predicting a stopwatch.
     */
    public double travelSeconds(double[] a, double[] b) {
        requireSize(a);
        requireSize(b);
        double t = 0;
        for (int i = 0; i < joints.length; i++) {
            t = Math.max(t, Math.abs(b[i] - a[i]) / joints[i].maxSpeed());
        }
        return t;
    }

    /** True when every value is a finite number. */
    public static boolean finite(double[] q) {
        for (double v : q) {
            if (!Double.isFinite(v)) {
                return false;
            }
        }
        return true;
    }

    void requireSize(double[] q) {
        if (q == null || q.length != joints.length) {
            throw new IllegalArgumentException("expected " + joints.length + " joint values, got "
                    + (q == null ? "null" : String.valueOf(q.length)));
        }
    }

    /** The cell along one joint whose centre is nearest {@code value}. */
    int cellOf(int joint, double value) {
        Joint jt = joints[joint];
        int c = (int) Math.round((value - jt.min()) / jt.resolution());
        return Math.max(0, Math.min(cells[joint] - 1, c));
    }

    /** The centre of a cell along one joint. */
    double valueOf(int joint, int cell) {
        return joints[joint].min() + cell * joints[joint].resolution();
    }

    int index(int[] coords) {
        int idx = 0;
        for (int i = 0; i < coords.length; i++) {
            idx += coords[i] * stride[i];
        }
        return idx;
    }

    void coords(int index, int[] out) {
        for (int i = joints.length - 1; i >= 0; i--) {
            out[i] = index / stride[i];
            index -= out[i] * stride[i];
        }
    }

    int stride(int joint) {
        return stride[joint];
    }
}
