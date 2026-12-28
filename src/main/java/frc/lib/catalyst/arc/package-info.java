/**
 * The Catalyst Arc, a coprocessor board on the robot network. Added 2026-12-28 for the Catalyst Arc
 * (CatalystLinux 1.8.0).
 *
 * <p>{@link frc.lib.catalyst.arc.ArcJobs} hands work to the Arc's background job service (path planning,
 * CAN health, logging) and always lets the robot carry on without it. The Arc's pose assist for Catalyst
 * Ghost is {@link frc.lib.catalyst.ghost.ArcAssist}.
 *
 * @since 2.5.0
 */
package frc.lib.catalyst.arc;
