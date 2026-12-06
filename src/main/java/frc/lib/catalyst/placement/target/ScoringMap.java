package frc.lib.catalyst.placement.target;

import frc.lib.catalyst.util.AllianceFlipUtil;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.UnaryOperator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Every place a robot can score in one game, as an immutable set.
 *
 * <p>A pick-and-place game has dozens of scoring locations, and robot code that keeps them as
 * loose constants ends up with a red copy and a blue copy that drift apart, and with ids that mean
 * different things in the selector, the operator console and the log. A map is built once in blue
 * coordinates, every target in it has one id, and {@link #forAlliance(boolean)} gives the red view
 * with the same ids.
 *
 * <p>Scoring structures are very often radially symmetric, so {@link #ring} generates one from a
 * centre, a radius and a face count rather than making a team type 36 poses.
 *
 * <pre>{@code
 * ScoringMap blue = ScoringMap.builder()
 *         .addRing(ScoringMap.ring(new Translation2d(4.489, 4.026), 1.30, 6)
 *                 .idPrefix("reef")
 *                 .firstFaceBearing(Rotation2d.fromDegrees(180))
 *                 .lateralOffsets(0.164, -0.164)
 *                 .valueByLevel(2, 3, 4, 5))
 *         .add("processor", new Pose2d(6.0, 0.6, Rotation2d.fromDegrees(-90)), 0, "", 6)
 *         .build();
 * ScoringMap mine = blue.forAlliance(isRed);
 * }</pre>
 *
 * <p>Immutable, so one map can be shared by the selector, the dashboard and the tests.
 *
 * @since 2.5.0
 */
public final class ScoringMap {

    private static final ScoringMap EMPTY = new ScoringMap(new LinkedHashMap<>());

    private final Map<String, ScoringTarget> byId;
    private final List<ScoringTarget> targets;

    private ScoringMap(LinkedHashMap<String, ScoringTarget> byId) {
        this.byId = Collections.unmodifiableMap(byId);
        this.targets = List.copyOf(byId.values());
    }

    /** A map with nothing in it. A selector given one reports that there is nothing to choose. */
    public static ScoringMap empty() {
        return EMPTY;
    }

    public static Builder builder() {
        return new Builder();
    }

    /**
     * Start describing a ring of faces around a scoring structure.
     *
     * @param centre       the middle of the structure, blue coordinates, m
     * @param radiusMeters from the centre to where the robot's centre is when it scores, m
     * @param faceCount    how many faces, evenly spaced, counter-clockwise
     */
    public static Ring ring(Translation2d centre, double radiusMeters, int faceCount) {
        return new Ring(centre, radiusMeters, faceCount);
    }

    // --- lookup ------------------------------------------------------------

    /** Every target, in the order it was added. */
    public List<ScoringTarget> targets() {
        return targets;
    }

    public int size() {
        return targets.size();
    }

    public boolean isEmpty() {
        return targets.isEmpty();
    }

    /** The target with this id, or empty. A null id is simply not in the map. */
    public Optional<ScoringTarget> find(String id) {
        return id == null ? Optional.empty() : Optional.ofNullable(byId.get(id));
    }

    public boolean contains(String id) {
        return id != null && byId.containsKey(id);
    }

    /** The targets of one group, in the order they were added; empty when there are none. */
    public List<ScoringTarget> inGroup(String group) {
        List<ScoringTarget> out = new ArrayList<>();
        for (ScoringTarget t : targets) {
            if (t.group().equals(group)) {
                out.add(t);
            }
        }
        return Collections.unmodifiableList(out);
    }

    /** The targets at one level, in the order they were added; empty when there are none. */
    public List<ScoringTarget> atLevel(int level) {
        List<ScoringTarget> out = new ArrayList<>();
        for (ScoringTarget t : targets) {
            if (t.level() == level) {
                out.add(t);
            }
        }
        return Collections.unmodifiableList(out);
    }

    // --- alliance ----------------------------------------------------------

    /**
     * The same targets with every pose passed through a function, ids, levels, groups and values
     * untouched.
     *
     * <p>This is the form to use in tests and anywhere the flip must not depend on global state:
     * the result is decided by the argument alone.
     *
     * @throws IllegalArgumentException when the function returns null or a pose that is not finite
     */
    public ScoringMap transformed(UnaryOperator<Pose2d> poseFunction) {
        if (poseFunction == null) {
            throw new IllegalArgumentException("transformed needs a pose function, got null");
        }
        LinkedHashMap<String, ScoringTarget> out = new LinkedHashMap<>();
        for (ScoringTarget t : targets) {
            Pose2d moved = poseFunction.apply(t.robotPose());
            if (!ScoringTarget.isFinite(moved)) {
                throw new IllegalArgumentException("the pose function turned target " + t.id() + " into "
                        + moved);
            }
            out.put(t.id(), t.withPose(moved));
        }
        return new ScoringMap(out);
    }

    /**
     * This map for one alliance: itself for blue, and flipped by {@link AllianceFlipUtil#flip(Pose2d)}
     * for red.
     *
     * <p>The flip reads the field size and symmetry {@link AllianceFlipUtil} is configured with
     * <b>at the moment of the call</b>, and the result does not follow later changes. Call it after
     * {@code AllianceFlipUtil.configure}, and again when the alliance becomes known; the alliance
     * is an argument rather than read from the driver station so that calling it early cannot
     * silently bake in the wrong side.
     */
    public ScoringMap forAlliance(boolean red) {
        return red ? transformed(AllianceFlipUtil::flip) : this;
    }

    @Override
    public String toString() {
        return "ScoringMap" + byId.keySet();
    }

    // --- building ----------------------------------------------------------

    /** Collects targets, refusing a second one with an id already used. */
    public static final class Builder {
        private final LinkedHashMap<String, ScoringTarget> byId = new LinkedHashMap<>();

        private Builder() {}

        /** @throws IllegalArgumentException when the id is already in the map */
        public Builder add(ScoringTarget target) {
            if (target == null) {
                throw new IllegalArgumentException("cannot add a null scoring target");
            }
            if (byId.putIfAbsent(target.id(), target) != null) {
                throw new IllegalArgumentException("two scoring targets share the id \"" + target.id() + "\"");
            }
            return this;
        }

        public Builder add(String id, Pose2d robotPose, int level, String group, double value) {
            return add(new ScoringTarget(id, robotPose, level, group, value));
        }

        /** Add every target of a ring; see {@link ScoringMap#ring}. */
        public Builder addRing(Ring ring) {
            if (ring == null) {
                throw new IllegalArgumentException("cannot add a null ring");
            }
            for (ScoringTarget t : ring.targets()) {
                add(t);
            }
            return this;
        }

        public ScoringMap build() {
            return new ScoringMap(new LinkedHashMap<>(byId));
        }
    }

    /**
     * A radially symmetric scoring structure: {@code faceCount} faces around a centre, each with
     * the same scoring slots at the same levels.
     *
     * <h2>Geometry</h2>
     *
     * <p>Face {@code f} is at bearing {@code firstFaceBearing + f * 360° / faceCount} from the
     * centre, counter-clockwise. The robot scores at {@code radius} out along that bearing,
     * <b>facing the centre</b>, so its heading is the bearing plus 180°. A lateral offset slides it
     * along the face: positive is to the robot's <b>left</b> as it faces the structure.
     *
     * <h2>Names</h2>
     *
     * <p>A target is {@code <prefix><face>.<slot>.<level>}, all 0-based, and its group is
     * {@code <prefix><face>}. With the prefix {@code "reef"}, {@code reef3.1.2} is face 3, the
     * second lateral offset, level 2, in group {@code reef3}.
     */
    public static final class Ring {
        private final Translation2d centre;
        private final double radiusMeters;
        private final int faceCount;
        private Rotation2d firstFaceBearing = new Rotation2d(0);
        private double[] lateralOffsetsMeters = {0.0};
        private int levels = 1;
        private double[] valueByLevel = {};
        private String idPrefix = "face";

        private Ring(Translation2d centre, double radiusMeters, int faceCount) {
            if (centre == null || !Double.isFinite(centre.getX()) || !Double.isFinite(centre.getY())) {
                throw new IllegalArgumentException("a ring needs a finite centre, got " + centre);
            }
            if (!(radiusMeters > 0) || !Double.isFinite(radiusMeters)) {
                throw new IllegalArgumentException("a ring needs a positive finite radius, got " + radiusMeters);
            }
            if (faceCount < 1) {
                throw new IllegalArgumentException("a ring needs at least one face, got " + faceCount);
            }
            this.centre = centre;
            this.radiusMeters = radiusMeters;
            this.faceCount = faceCount;
        }

        /** The bearing of face 0 from the centre. Default 0: face 0 is on the +X side. */
        public Ring firstFaceBearing(Rotation2d bearing) {
            if (bearing == null || !Double.isFinite(bearing.getRadians())) {
                throw new IllegalArgumentException("firstFaceBearing must be finite, got " + bearing);
            }
            firstFaceBearing = bearing;
            return this;
        }

        /**
         * Where along each face the robot can score, m; positive is to the robot's left as it faces
         * the structure. Default one slot in the middle of the face.
         */
        public Ring lateralOffsets(double... offsetsMeters) {
            if (offsetsMeters == null || offsetsMeters.length == 0) {
                throw new IllegalArgumentException("a ring needs at least one lateral offset per face");
            }
            for (double o : offsetsMeters) {
                if (!Double.isFinite(o)) {
                    throw new IllegalArgumentException("lateral offsets must be finite, got " + o);
                }
            }
            lateralOffsetsMeters = offsetsMeters.clone();
            return this;
        }

        /** How many height tiers every slot has. Default 1. Every level is worth 0. */
        public Ring levels(int count) {
            if (count < 1) {
                throw new IllegalArgumentException("a ring needs at least one level, got " + count);
            }
            levels = count;
            valueByLevel = new double[0];
            return this;
        }

        /** One value per level, lowest first; this also sets the number of levels. */
        public Ring valueByLevel(double... values) {
            if (values == null || values.length == 0) {
                throw new IllegalArgumentException("valueByLevel needs at least one level");
            }
            for (double v : values) {
                if (!Double.isFinite(v)) {
                    throw new IllegalArgumentException("level values must be finite, got " + v);
                }
            }
            levels = values.length;
            valueByLevel = values.clone();
            return this;
        }

        /** What every id and group in the ring starts with. Default {@code "face"}. */
        public Ring idPrefix(String prefix) {
            if (prefix == null || prefix.isBlank()) {
                throw new IllegalArgumentException("a ring needs a non-blank id prefix, got "
                        + (prefix == null ? "null" : "\"" + prefix + "\""));
            }
            idPrefix = prefix;
            return this;
        }

        List<ScoringTarget> targets() {
            List<ScoringTarget> out = new ArrayList<>(faceCount * lateralOffsetsMeters.length * levels);
            for (int face = 0; face < faceCount; face++) {
                double bearing = firstFaceBearing.getRadians() + face * 2.0 * Math.PI / faceCount;
                double cos = Math.cos(bearing);
                double sin = Math.sin(bearing);
                // Facing the centre is (-cos, -sin); the robot's left of that is (sin, -cos).
                Rotation2d heading = new Rotation2d(bearing).rotateBy(new Rotation2d(Math.PI));
                String group = idPrefix + face;
                for (int slot = 0; slot < lateralOffsetsMeters.length; slot++) {
                    double offset = lateralOffsetsMeters[slot];
                    Pose2d pose = new Pose2d(
                            centre.getX() + radiusMeters * cos + offset * sin,
                            centre.getY() + radiusMeters * sin - offset * cos,
                            heading);
                    for (int level = 0; level < levels; level++) {
                        double value = level < valueByLevel.length ? valueByLevel[level] : 0.0;
                        out.add(new ScoringTarget(group + "." + slot + "." + level, pose, level, group, value));
                    }
                }
            }
            return out;
        }
    }
}
