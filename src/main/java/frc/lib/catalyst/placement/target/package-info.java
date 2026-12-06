/**
 * Choosing where to score in a pick-and-place game, keeping to the choice, and knowing when to let
 * go.
 *
 * <p>Games with many discrete scoring locations at several heights ask three things of a robot that
 * are easy to get nearly right: pick one of dozens of targets without flickering between two that
 * cost about the same, approach it without scraping along the structure, and release only when the
 * robot is actually still and actually lined up. Everything here is pure logic with the clock passed
 * in, so each of those can be tested for a whole match without a robot.
 *
 * <ul>
 *   <li>{@link frc.lib.catalyst.placement.target.ScoringTarget} and
 *       {@link frc.lib.catalyst.placement.target.ScoringMap} — the places, authored once in blue
 *       coordinates.</li>
 *   <li>{@link frc.lib.catalyst.placement.target.TargetOccupancy} — which are filled, blocked or
 *       claimed by a partner.</li>
 *   <li>{@link frc.lib.catalyst.placement.target.TargetSelector} — which to go for, with hysteresis,
 *       operator bias and a driver lock.</li>
 *   <li>{@link frc.lib.catalyst.placement.target.ApproachPlanner} — line up backed off first, then
 *       drive in.</li>
 *   <li>{@link frc.lib.catalyst.placement.target.PlacementGate} — "may I release now?", with one
 *       named blocker.</li>
 * </ul>
 *
 * <pre>{@code
 * // once
 * ScoringMap map = ScoringMap.builder()
 *         .addRing(ScoringMap.ring(new Translation2d(4.489, 4.026), 1.30, 6)
 *                 .idPrefix("reef").lateralOffsets(0.164, -0.164).valueByLevel(2, 3, 4, 5))
 *         .build()
 *         .forAlliance(isRed);
 * TargetOccupancy occupancy = new TargetOccupancy();
 * TargetSelector selector = new TargetSelector(map, occupancy);
 * PlacementGate gate = new PlacementGate();
 * ApproachPlanner.Limits limits = ApproachPlanner.Limits.of(0.45);
 * ApproachPlanner.Phase phase = ApproachPlanner.Phase.PRE_ALIGN;
 *
 * // every loop, with a piece in hand
 * TargetSelector.Selection pick = selector.select(now, pose, fieldVelocity,
 *         TargetSelector.Query.any().onlyLevel(elevatorLevel).preferGroup(operatorFace));
 * if (pick.changed()) {
 *     phase = ApproachPlanner.Phase.PRE_ALIGN;
 *     gate.reset();
 * }
 * if (pick.hasTarget()) {
 *     Pose2d goal = pick.target().robotPose();
 *     ApproachPlanner.Step step = ApproachPlanner.plan(phase, pose, goal, limits);
 *     phase = step.phase();
 *     drive.driveTo(step.goal());
 *
 *     if (gate.update(now, pose, fieldVelocity, yawRate, goal, elevator.atGoal(), claw.hasPiece()).ready()) {
 *         claw.release();
 *         occupancy.markFilled(pick.target().id(), now);
 *     }
 * }
 * }</pre>
 *
 * @since 2.5.0
 */
package frc.lib.catalyst.placement.target;
