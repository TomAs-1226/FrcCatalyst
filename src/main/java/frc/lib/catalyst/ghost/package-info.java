/**
 * Catalyst Ghost: drive the robot once, in simulation or on a practice field, and run that drive as
 * the autonomous.
 *
 * <p>Original idea: Louis Sheng, FRC team 5805.
 *
 * <p>{@link frc.lib.catalyst.ghost.CatalystGhost} is the class a robot uses. The other types are the
 * pure steps behind it, with the clock and every measurement passed in:
 * {@link frc.lib.catalyst.ghost.GhostRun} is what was driven,
 * {@link frc.lib.catalyst.ghost.GhostPlan} is that drive made smooth and drivable, and
 * {@link frc.lib.catalyst.ghost.GhostPlayback} follows a plan.
 *
 * @since 2.5.0
 */
package frc.lib.catalyst.ghost;
