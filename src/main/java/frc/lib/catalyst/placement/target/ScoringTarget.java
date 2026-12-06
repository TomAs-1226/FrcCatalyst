package frc.lib.catalyst.placement.target;

import org.wpilib.math.geometry.Pose2d;

/**
 * One place a game piece can be scored: where the robot has to stand, how high, and what it is
 * worth.
 *
 * <p>The pose is the <b>robot's</b> pose when it scores, not the position of the peg or slot, and its
 * heading is the direction the robot faces while scoring. That is the only form every consumer here
 * can use without knowing the robot's dimensions: the selector measures travel to it, the approach
 * planner backs off along its heading, and the release gate splits the error into along that heading
 * and across it.
 *
 * <p>Author poses in <b>blue-alliance</b> coordinates and get the red ones from
 * {@link ScoringMap#forAlliance(boolean)}. The id is what occupancy, the operator and the logs all
 * refer to, so it survives the flip unchanged: "the left branch of face 3 at level 2" has one name
 * on both alliances.
 *
 * @param id        stable, unique within a map, never blank
 * @param robotPose where the robot stands to score, heading included; metres and finite
 * @param level     0-based height tier; 0 is the lowest
 * @param group     what the target belongs to, such as a reef face; empty when it belongs to nothing
 * @param value     points or priority weight; larger is more worth scoring, and it may be negative
 * @since 2.5.0
 */
public record ScoringTarget(String id, Pose2d robotPose, int level, String group, double value) {

    public ScoringTarget {
        if (id == null || id.isBlank()) {
            throw new IllegalArgumentException("a scoring target needs a non-blank id, got "
                    + (id == null ? "null" : "\"" + id + "\""));
        }
        if (robotPose == null) {
            throw new IllegalArgumentException("scoring target " + id + " needs a pose, got null");
        }
        if (!isFinite(robotPose)) {
            throw new IllegalArgumentException("scoring target " + id + " needs a finite pose, got "
                    + robotPose);
        }
        if (level < 0) {
            throw new IllegalArgumentException("scoring target " + id + " needs a level of 0 or more, got "
                    + level);
        }
        if (group == null) {
            throw new IllegalArgumentException("scoring target " + id
                    + " needs a group; use \"\" for none, got null");
        }
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException("scoring target " + id + " needs a finite value, got " + value);
        }
    }

    /** The same target, standing somewhere else. Used for the alliance flip; the id does not change. */
    ScoringTarget withPose(Pose2d pose) {
        return new ScoringTarget(id, pose, level, group, value);
    }

    /** True when every number in the pose can be used in arithmetic. */
    static boolean isFinite(Pose2d pose) {
        return pose != null
                && Double.isFinite(pose.getX())
                && Double.isFinite(pose.getY())
                && Double.isFinite(pose.getRotation().getRadians());
    }
}
