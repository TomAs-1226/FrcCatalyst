/**
 * Catalyst React: reflexes, so a robot answers its own faults and events by itself, safely and
 * visibly.
 *
 * <p>Catalyst already notices a great deal: a motor running hot, a battery sagging, vision gone
 * stale, a piece lost from an intake, a part of the program that threw. What happens next has been
 * left to each team, usually as an {@code if} in {@code periodic()} with no debounce, no way back,
 * and nothing in the log to say it happened. A reflex is that {@code if} done once:
 *
 * <ul>
 *   <li>{@link frc.lib.catalyst.react.Reflex} - a condition, how long it must hold before acting
 *       and be gone before undoing, a cooldown, a time limit, a group and a priority.
 *   <li>{@link frc.lib.catalyst.react.Response} - what it does: engage, hold, release.
 *   <li>{@link frc.lib.catalyst.react.Reflexes} - runs them every loop, one per group, releasing
 *       before engaging, and records every engagement in telemetry and the run report.
 *   <li>{@link frc.lib.catalyst.react.Conditions} - ready-made conditions over readings Catalyst
 *       has: thresholds, a stale reading, a lost piece, a new fault.
 * </ul>
 *
 * <p>Logic only, with the clock passed in, like {@code frc.lib.catalyst.placement}: nothing is
 * published until {@code Reflexes.publish()} is called, so a whole match of reflexes runs in a unit
 * test.
 *
 * @since 2.5.0
 */
package frc.lib.catalyst.react;
