package frc.lib.catalyst.placement.reach;

/**
 * Says whether one configuration of the superstructure is safe to be in.
 *
 * <p>{@link ReachModel} is the geometric answer. This interface exists so a team that already knows
 * its rule ("the arm may not be below 30 degrees while the elevator is under 0.3 m") can hand the
 * planner that rule directly and skip the geometry. Either way the planner asks about the centre of
 * each grid cell at most once and remembers the answer, so the check may be as slow as it needs to
 * be - but it must give the same answer every time, until {@link ReachPlanner#invalidate()}.
 *
 * @since 2.5.0
 */
@FunctionalInterface
public interface ReachChecker {

    /**
     * @param q one value per joint, in the order and units of the {@link ReachSpace}
     * @return true when the superstructure may be in this configuration
     */
    boolean isFree(double[] q);

    /** Why {@code q} is not free, for logs and refusals. Empty when it is free. */
    default String describe(double[] q) {
        return isFree(q) ? "" : "blocked";
    }
}
