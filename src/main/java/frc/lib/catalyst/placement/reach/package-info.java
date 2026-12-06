/**
 * Collision-free motion for a superstructure: describe the mechanism and what it can hit, and ask
 * for a safe way from where it is to where it should be.
 *
 * <ul>
 *   <li>{@link frc.lib.catalyst.placement.reach.ReachModel} - a side-view model of the joints,
 *       bars and obstacles, answering "how close is the nearest contact, and between what?"</li>
 *   <li>{@link frc.lib.catalyst.placement.reach.ReachPlanner} - finds the setpoints to pass
 *       through, such that independently profiled joints stay in free space between them.</li>
 *   <li>{@link frc.lib.catalyst.placement.reach.ReachFollower} - each loop, picks the furthest
 *       waypoint that is safe to head for from where the joints actually are.</li>
 *   <li>{@link frc.lib.catalyst.placement.reach.ReachRunner} - binds all of that to position
 *       getters and setpoint setters, and replans when the mechanism is knocked off its path.</li>
 * </ul>
 *
 * <p>Nothing in this package touches hardware or the scheduler. It complements
 * {@code statemachine.robot.Superstructure}, which decides <em>which</em> state the robot should
 * be in and whether that transition is legal; this decides <em>how the joints get there</em>.
 *
 * @since 2.5.0
 */
package frc.lib.catalyst.placement.reach;
