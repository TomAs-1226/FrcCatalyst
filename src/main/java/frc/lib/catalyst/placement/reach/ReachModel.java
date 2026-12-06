package frc.lib.catalyst.placement.reach;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * A side-view model of a superstructure and the things it can hit.
 *
 * <p>Almost every FRC superstructure - elevator with an arm, arm with a wrist, telescoping arm,
 * double-jointed arm - moves in one vertical plane. This describes it there: a chain of sliding and
 * rotating joints carrying rounded bars and discs, plus the boxes it must not touch (bumpers, the
 * intake, the floor, a crossbar) and the rectangle it must stay inside (the extension limit and the
 * height limit). From that it can answer, for any set of joint values, how close the nearest
 * contact is and between which two named things.
 *
 * <h2>Frame</h2>
 *
 * <p>Metres, with {@code x} forward and {@code y} up, origin wherever is convenient - usually the
 * robot's centre on the floor. Angles are counter-clockwise from {@code +x}, so a bar at 90 degrees
 * points straight up. The chain is built like a turtle drawing: it has a position and a heading,
 * and each element moves or turns it.
 *
 * <pre>{@code
 * ReachModel model = ReachModel.builder()
 *     .at(0.10, 0.20).facingDegrees(90)                       // elevator base, pointing up
 *     .prismatic("elevator", 0.0, 1.20, 0.02, 1.5)            // metres, m/s
 *     .turnDegrees(-90)                                       // arm zero is horizontal, forward
 *     .revoluteDegrees("arm", -80, 100, 2.0, 220)             // degrees, deg/s
 *     .link("arm", 0.55, 0.03)                                // 55 cm bar, 3 cm half-thickness
 *     .disc("claw", 0.0, 0.0, 0.09)                           // end effector at the bar's tip
 *     .box("intake", 0.30, 0.00, 0.50, 0.40)
 *     .floor(0.0)
 *     .keepIn(-0.60, 0.0, 0.85, 1.95)
 *     .build();
 *
 * ReachPlanner planner = ReachPlanner.forModel(model, 0.03);
 * }</pre>
 *
 * <p>Joint values are in the units the builder was given: a joint added with
 * {@link Builder#revoluteDegrees} takes degrees everywhere, so the numbers match the arm's own
 * setpoints.
 *
 * <p>What a 2D model cannot see is anything off the plane - a mechanism that passes <em>beside</em>
 * another rather than through it. Leave those pairs out with {@link Builder#allowContact}. Rigid
 * bodies joined by a joint are never checked against each other, since they touch at the joint by
 * construction. Not thread-safe: a query reuses internal buffers.
 *
 * @since 2.5.0
 */
public final class ReachModel {

    /**
     * The closest approach in one configuration.
     *
     * @param a        the moving part
     * @param b        what it is closest to: another part, an obstacle, or {@code "keep-in"}
     * @param distance metres between their surfaces; zero or negative means contact
     */
    public record Contact(String a, String b, double distance) {}

    /**
     * One part's outline in a configuration, for drawing: a segment with a radius. A disc is a
     * segment whose two ends coincide.
     */
    public record Shape(String name, double ax, double ay, double bx, double by, double radius) {}

    private enum Kind { TURN, MOVE, PRISMATIC, REVOLUTE, LINK, DISC }

    private record Element(Kind kind, int joint, double a, double b, double c, String name) {}

    private record Box(String name, double minX, double minY, double maxX, double maxY) {}

    private static final double DEG = Math.PI / 180.0;

    private final ReachSpace space;
    private final Element[] elements;
    private final double baseX;
    private final double baseY;
    private final double baseAngle;
    private final Box[] boxes;
    private final boolean hasKeepIn;
    private final double keepMinX;
    private final double keepMinY;
    private final double keepMaxX;
    private final double keepMaxY;

    // One entry per LINK / DISC / sliding stage, in chain order.
    private final String[] shapeName;
    private final int[] shapeBody;
    private final double[] shapeRadius;
    private final double[] sax;
    private final double[] say;
    private final double[] sbx;
    private final double[] sby;
    /** allowed[i][j]: the pair is never checked. Shapes first, then boxes. */
    private final boolean[][] allowed;
    private final double padding;

    private ReachModel(Builder b) {
        this.space = b.space.build();
        this.elements = b.elements.toArray(new Element[0]);
        this.baseX = b.baseX;
        this.baseY = b.baseY;
        this.baseAngle = b.baseAngle;
        this.boxes = b.boxes.toArray(new Box[0]);
        this.hasKeepIn = b.hasKeepIn;
        this.keepMinX = b.keepMinX;
        this.keepMinY = b.keepMinY;
        this.keepMaxX = b.keepMaxX;
        this.keepMaxY = b.keepMaxY;

        List<String> names = new ArrayList<>();
        List<Integer> bodies = new ArrayList<>();
        List<Double> radii = new ArrayList<>();
        int body = 0;
        for (Element e : elements) {
            switch (e.kind()) {
                case PRISMATIC -> {
                    body++;
                    if (e.b() > 0) {
                        names.add(e.name());
                        bodies.add(body);
                        radii.add(e.b());
                    }
                }
                case REVOLUTE -> body++;
                case LINK -> {
                    names.add(e.name());
                    bodies.add(body);
                    radii.add(e.b());
                }
                case DISC -> {
                    names.add(e.name());
                    bodies.add(body);
                    radii.add(e.c());
                }
                default -> { }
            }
        }
        int s = names.size();
        if (s == 0) {
            throw new IllegalArgumentException(
                    "a reach model needs at least one link or disc; there is nothing to collide");
        }
        shapeName = names.toArray(new String[0]);
        shapeBody = new int[s];
        shapeRadius = new double[s];
        for (int i = 0; i < s; i++) {
            shapeBody[i] = bodies.get(i);
            shapeRadius[i] = radii.get(i);
        }
        sax = new double[s];
        say = new double[s];
        sbx = new double[s];
        sby = new double[s];

        allowed = new boolean[s][s + boxes.length];
        Set<String> known = new HashSet<>(names);
        for (Box box : boxes) {
            known.add(box.name());
        }
        for (String[] pair : b.allowedPairs) {
            for (String name : pair) {
                if (!known.contains(name)) {
                    throw new IllegalArgumentException("allowContact names '" + name
                            + "', which is not a link, disc or box in this model");
                }
            }
            for (int i = 0; i < s; i++) {
                for (int j = 0; j < s + boxes.length; j++) {
                    String other = j < s ? shapeName[j] : boxes[j - s].name();
                    if ((shapeName[i].equals(pair[0]) && other.equals(pair[1]))
                            || (shapeName[i].equals(pair[1]) && other.equals(pair[0]))) {
                        allowed[i][j] = true;
                    }
                }
            }
        }
        padding = computePadding();
    }

    /** Start describing a model. */
    public static Builder builder() {
        return new Builder();
    }

    /** The joint space this model defines: its joints in the order they were added. */
    public ReachSpace space() {
        return space;
    }

    /**
     * The furthest any point of the mechanism can move when every joint moves half a grid cell at
     * once. A planner that only tests cell centres must keep at least this much clearance for the
     * cell as a whole to be safe; {@link ReachPlanner#forModel} adds it for you.
     */
    public double discretisationPadding() {
        return padding;
    }

    /**
     * Metres between the two closest surfaces in configuration {@code q}, counting obstacles, the
     * mechanism against itself, and the keep-in rectangle. Zero or negative means contact.
     */
    public double clearance(double[] q) {
        return evaluate(q, null);
    }

    /** The closest approach in configuration {@code q}, with the names of the two things involved. */
    public Contact nearest(double[] q) {
        String[] who = new String[2];
        double d = evaluate(q, who);
        return new Contact(who[0], who[1], d);
    }

    /** True when nothing is within {@code margin} metres of anything it must not touch. */
    public boolean isFree(double[] q, double margin) {
        return clearance(q) > margin;
    }

    /** The outline of every part in configuration {@code q}, for a dashboard or a test. */
    public List<Shape> shapes(double[] q) {
        solve(q);
        List<Shape> out = new ArrayList<>(shapeName.length);
        for (int i = 0; i < shapeName.length; i++) {
            out.add(new Shape(shapeName[i], sax[i], say[i], sbx[i], sby[i], shapeRadius[i]));
        }
        return out;
    }

    // ------------------------------------------------------------------------------------------

    private void solve(double[] q) {
        space.requireSize(q);
        double px = baseX;
        double py = baseY;
        double ang = baseAngle;
        int s = 0;
        for (Element e : elements) {
            double cos = Math.cos(ang);
            double sin = Math.sin(ang);
            switch (e.kind()) {
                case TURN -> ang += e.a();
                case MOVE -> {
                    px += cos * e.a() - sin * e.b();
                    py += sin * e.a() + cos * e.b();
                }
                case PRISMATIC -> {
                    double d = q[e.joint()] * e.a();
                    double nx = px + cos * d;
                    double ny = py + sin * d;
                    if (e.b() > 0) {
                        sax[s] = px;
                        say[s] = py;
                        sbx[s] = nx;
                        sby[s] = ny;
                        s++;
                    }
                    px = nx;
                    py = ny;
                }
                case REVOLUTE -> ang += q[e.joint()] * e.a();
                case LINK -> {
                    sax[s] = px;
                    say[s] = py;
                    px += cos * e.a();
                    py += sin * e.a();
                    sbx[s] = px;
                    sby[s] = py;
                    s++;
                }
                case DISC -> {
                    double x = px + cos * e.a() - sin * e.b();
                    double y = py + sin * e.a() + cos * e.b();
                    sax[s] = x;
                    say[s] = y;
                    sbx[s] = x;
                    sby[s] = y;
                    s++;
                }
                default -> { }
            }
        }
    }

    private double evaluate(double[] q, String[] who) {
        solve(q);
        int s = shapeName.length;
        double best = Double.POSITIVE_INFINITY;
        for (int i = 0; i < s; i++) {
            // Fixed parts of the robot cannot run into fixed obstacles.
            if (shapeBody[i] > 0) {
                for (int k = 0; k < boxes.length; k++) {
                    if (allowed[i][s + k]) {
                        continue;
                    }
                    Box box = boxes[k];
                    double d = segmentBox(sax[i], say[i], sbx[i], sby[i], box) - shapeRadius[i];
                    if (d < best) {
                        best = d;
                        if (who != null) {
                            who[0] = shapeName[i];
                            who[1] = box.name();
                        }
                    }
                }
                if (hasKeepIn) {
                    double r = shapeRadius[i];
                    double d = Math.min(
                            Math.min(Math.min(sax[i], sbx[i]) - r - keepMinX,
                                    keepMaxX - Math.max(sax[i], sbx[i]) - r),
                            Math.min(Math.min(say[i], sby[i]) - r - keepMinY,
                                    keepMaxY - Math.max(say[i], sby[i]) - r));
                    if (d < best) {
                        best = d;
                        if (who != null) {
                            who[0] = shapeName[i];
                            who[1] = "keep-in";
                        }
                    }
                }
            }
            for (int j = i + 1; j < s; j++) {
                // Bodies sharing a joint touch there by construction.
                if (Math.abs(shapeBody[i] - shapeBody[j]) < 2 || allowed[i][j] || allowed[j][i]) {
                    continue;
                }
                double d = segmentSegment(sax[i], say[i], sbx[i], sby[i],
                        sax[j], say[j], sbx[j], sby[j]) - shapeRadius[i] - shapeRadius[j];
                if (d < best) {
                    best = d;
                    if (who != null) {
                        who[0] = shapeName[j];
                        who[1] = shapeName[i];
                    }
                }
            }
        }
        if (who != null && who[0] == null) {
            who[0] = "";
            who[1] = "";
        }
        return best;
    }

    private double computePadding() {
        // Reach beyond each joint: how far the furthest downstream point can be from that joint.
        double total = 0;
        for (int j = 0; j < space.size(); j++) {
            boolean after = false;
            boolean revolute = false;
            double scale = 1;
            double reach = 0;
            double furthestDisc = 0;
            for (Element e : elements) {
                if (!after) {
                    if ((e.kind() == Kind.PRISMATIC || e.kind() == Kind.REVOLUTE) && e.joint() == j) {
                        after = true;
                        revolute = e.kind() == Kind.REVOLUTE;
                        scale = Math.abs(e.a());
                    }
                    continue;
                }
                switch (e.kind()) {
                    case MOVE -> reach += Math.hypot(e.a(), e.b());
                    case LINK -> reach += Math.abs(e.a());
                    case PRISMATIC -> {
                        ReachSpace.Joint jt = space.joint(e.joint());
                        reach += Math.max(Math.abs(jt.min()), Math.abs(jt.max())) * Math.abs(e.a());
                    }
                    case DISC -> furthestDisc = Math.max(furthestDisc, reach + Math.hypot(e.a(), e.b()));
                    default -> { }
                }
            }
            double half = space.joint(j).resolution() * scale / 2.0;
            total += revolute ? half * Math.max(reach, furthestDisc) : half;
        }
        return total;
    }

    // ---- geometry ----------------------------------------------------------------------------

    static double pointSegment(double px, double py, double ax, double ay, double bx, double by) {
        double dx = bx - ax;
        double dy = by - ay;
        double len2 = dx * dx + dy * dy;
        double t = len2 < 1e-18 ? 0 : ((px - ax) * dx + (py - ay) * dy) / len2;
        t = Math.max(0, Math.min(1, t));
        return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
    }

    private static double cross(double ox, double oy, double ax, double ay, double bx, double by) {
        return (ax - ox) * (by - oy) - (ay - oy) * (bx - ox);
    }

    static double segmentSegment(double ax, double ay, double bx, double by,
            double cx, double cy, double dx, double dy) {
        double o1 = cross(ax, ay, bx, by, cx, cy);
        double o2 = cross(ax, ay, bx, by, dx, dy);
        double o3 = cross(cx, cy, dx, dy, ax, ay);
        double o4 = cross(cx, cy, dx, dy, bx, by);
        if (o1 * o2 < 0 && o3 * o4 < 0) {
            return 0;
        }
        // Touching and collinear cases fall out of the endpoint distances as zero.
        return Math.min(
                Math.min(pointSegment(ax, ay, cx, cy, dx, dy), pointSegment(bx, by, cx, cy, dx, dy)),
                Math.min(pointSegment(cx, cy, ax, ay, bx, by), pointSegment(dx, dy, ax, ay, bx, by)));
    }

    private static double segmentBox(double ax, double ay, double bx, double by, Box box) {
        if (ax >= box.minX() && ax <= box.maxX() && ay >= box.minY() && ay <= box.maxY()) {
            return 0;
        }
        double d = segmentSegment(ax, ay, bx, by, box.minX(), box.minY(), box.maxX(), box.minY());
        d = Math.min(d, segmentSegment(ax, ay, bx, by, box.maxX(), box.minY(), box.maxX(), box.maxY()));
        d = Math.min(d, segmentSegment(ax, ay, bx, by, box.maxX(), box.maxY(), box.minX(), box.maxY()));
        d = Math.min(d, segmentSegment(ax, ay, bx, by, box.minX(), box.maxY(), box.minX(), box.minY()));
        return d;
    }

    // ---- builder -----------------------------------------------------------------------------

    /** Describes the chain from its base outward, then the obstacles. */
    public static final class Builder {
        private final ReachSpace.Builder space = ReachSpace.builder();
        private final List<Element> elements = new ArrayList<>();
        private final List<Box> boxes = new ArrayList<>();
        private final List<String[]> allowedPairs = new ArrayList<>();
        private final Set<String> names = new HashSet<>();
        private int joints;
        private double baseX;
        private double baseY;
        private double baseAngle;
        private boolean hasKeepIn;
        private double keepMinX;
        private double keepMinY;
        private double keepMaxX;
        private double keepMaxY;

        private Builder() {}

        /** Where the chain starts, in metres. Call before adding elements. */
        public Builder at(double x, double y) {
            requireEmpty("at");
            baseX = finite(x, "base x");
            baseY = finite(y, "base y");
            return this;
        }

        /** Which way the chain starts out pointing; 90 is straight up. Call before adding elements. */
        public Builder facingDegrees(double degrees) {
            requireEmpty("facingDegrees");
            baseAngle = finite(degrees, "base angle") * DEG;
            return this;
        }

        /** Turn the chain by a fixed angle, counter-clockwise positive. */
        public Builder turnDegrees(double degrees) {
            elements.add(new Element(Kind.TURN, -1, finite(degrees, "turn") * DEG, 0, 0, ""));
            return this;
        }

        /** Shift the chain by a fixed offset: {@code along} its heading and {@code left} of it. */
        public Builder move(double along, double left) {
            elements.add(new Element(Kind.MOVE, -1, finite(along, "move along"),
                    finite(left, "move left"), 0, ""));
            return this;
        }

        /**
         * A sliding joint along the current heading, valued in metres. The slide itself has no
         * outline; add a {@link #link} for the carriage or what it carries.
         */
        public Builder prismatic(String name, double min, double max, double resolution,
                double maxSpeed) {
            return prismatic(name, min, max, resolution, maxSpeed, 0);
        }

        /**
         * A sliding joint whose extended section is itself something that can collide, as on a
         * telescoping arm: a rounded bar of {@code stageRadius} from where the slide starts to
         * where it currently ends.
         */
        public Builder prismatic(String name, double min, double max, double resolution,
                double maxSpeed, double stageRadius) {
            if (!(stageRadius >= 0)) {
                throw new IllegalArgumentException(
                        "stage radius must be zero or more, got " + stageRadius);
            }
            if (stageRadius > 0) {
                claim(name);
            }
            space.joint(name, min, max, resolution, maxSpeed);
            elements.add(new Element(Kind.PRISMATIC, joints++, 1.0, stageRadius, 0, name));
            return this;
        }

        /** A rotating joint valued in radians, counter-clockwise positive. */
        public Builder revolute(String name, double min, double max, double resolution,
                double maxSpeed) {
            space.joint(name, min, max, resolution, maxSpeed);
            elements.add(new Element(Kind.REVOLUTE, joints++, 1.0, 0, 0, name));
            return this;
        }

        /**
         * A rotating joint valued in degrees, counter-clockwise positive, so its values are the
         * same numbers the arm's own setpoints use.
         */
        public Builder revoluteDegrees(String name, double min, double max, double resolution,
                double maxSpeed) {
            space.joint(name, min, max, resolution, maxSpeed);
            elements.add(new Element(Kind.REVOLUTE, joints++, DEG, 0, 0, name));
            return this;
        }

        /**
         * A rounded bar from the current position along the current heading; the chain continues
         * from its far end.
         *
         * @param length metres
         * @param radius half the bar's thickness, in metres
         */
        public Builder link(String name, double length, double radius) {
            claim(name);
            if (!(length > 0) || !Double.isFinite(length)) {
                throw new IllegalArgumentException(
                        "link '" + name + "' needs a positive length, got " + length);
            }
            if (!(radius >= 0) || !Double.isFinite(radius)) {
                throw new IllegalArgumentException(
                        "link '" + name + "' needs a radius of zero or more, got " + radius);
            }
            elements.add(new Element(Kind.LINK, -1, length, radius, 0, name));
            return this;
        }

        /**
         * A disc fixed to the chain at an offset from the current position, without moving the
         * chain on: an end effector, a game piece being carried, a motor that sticks out.
         */
        public Builder disc(String name, double along, double left, double radius) {
            claim(name);
            if (!(radius > 0) || !Double.isFinite(radius)) {
                throw new IllegalArgumentException(
                        "disc '" + name + "' needs a positive radius, got " + radius);
            }
            elements.add(new Element(Kind.DISC, -1, finite(along, "disc along"),
                    finite(left, "disc left"), radius, name));
            return this;
        }

        /** A fixed rectangle nothing moving may touch. */
        public Builder box(String name, double x1, double y1, double x2, double y2) {
            claim(name);
            boxes.add(new Box(name, Math.min(x1, x2), Math.min(y1, y2),
                    Math.max(x1, x2), Math.max(y1, y2)));
            return this;
        }

        /** Everything at or below this height is floor. */
        public Builder floor(double y) {
            return box("floor", -1e3, y - 1e3, 1e3, y);
        }

        /**
         * The rectangle every moving part must stay inside: the extension limit front and back,
         * and the height limit.
         */
        public Builder keepIn(double x1, double y1, double x2, double y2) {
            hasKeepIn = true;
            keepMinX = Math.min(x1, x2);
            keepMinY = Math.min(y1, y2);
            keepMaxX = Math.max(x1, x2);
            keepMaxY = Math.max(y1, y2);
            return this;
        }

        /**
         * Never report contact between these two named things - for parts that pass beside each
         * other out of the plane, or a part that legitimately sits inside a box.
         */
        public Builder allowContact(String a, String b) {
            allowedPairs.add(new String[] {a, b});
            return this;
        }

        public ReachModel build() {
            if (joints == 0) {
                throw new IllegalArgumentException("a reach model needs at least one joint");
            }
            return new ReachModel(this);
        }

        private void claim(String name) {
            if (name == null || name.isBlank()) {
                throw new IllegalArgumentException("every link, disc and box needs a name");
            }
            if (name.equals("keep-in")) {
                throw new IllegalArgumentException("'keep-in' is reserved for the keep-in rectangle");
            }
            if (!names.add(name)) {
                throw new IllegalArgumentException("two parts are both named '" + name + "'");
            }
        }

        private void requireEmpty(String what) {
            if (!elements.isEmpty()) {
                throw new IllegalStateException(what + "() must be called before any joint or link");
            }
        }

        private static double finite(double v, String what) {
            if (!Double.isFinite(v)) {
                throw new IllegalArgumentException(what + " must be a finite number, got " + v);
            }
            return v;
        }
    }
}
