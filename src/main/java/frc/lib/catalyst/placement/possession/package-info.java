/**
 * Knowing whether the robot holds a game piece, and passing one between mechanisms without
 * dropping it.
 *
 * <p>Everything here is logic only: no hardware, no scheduler, no NetworkTables, and the clock is
 * an argument. Robot code reads its sensors, feeds them in, and commands its mechanisms from what
 * comes back.
 *
 * <ul>
 *   <li>{@link frc.lib.catalyst.placement.possession.PieceSignal} - one filtered source of
 *       evidence: a beam break, a distance sensor, a motor's current spike, a stall flag.
 *   <li>{@link frc.lib.catalyst.placement.possession.PossessionCore} - fuses signals into
 *       {@code EMPTY}, {@code ACQUIRING}, {@code HELD}, {@code RELEASING} or {@code LOST}.
 *   <li>{@link frc.lib.catalyst.placement.possession.HandoffCore} - sequences a transfer between
 *       two mechanisms and names the way it failed when it does.
 *   <li>{@link frc.lib.catalyst.placement.possession.PieceInventory} - counts pieces across
 *       stations for robots that carry several.
 * </ul>
 *
 * <p>A roller intake with a beam break and a current signal, handing off to a claw:
 *
 * <pre>{@code
 * // Once.
 * PieceSignal.Binary intakeBeam = PieceSignal.beamBreak("intake beam", 0.04, 0.10);
 * PieceSignal.Current intakeSpike =
 *         PieceSignal.currentSpike("intake current", 25.0, 80.0, 0.5, 0.08, 0.20);
 * PossessionCore intakePiece = new PossessionCore(intakeBeam, intakeSpike);
 *
 * PieceSignal.Binary clawGrip = PieceSignal.stall("claw stall", 0.10);
 * PossessionCore clawPiece = new PossessionCore(clawGrip);
 *
 * HandoffCore handoff = new HandoffCore();
 *
 * // Every loop: sensors in...
 * intakeBeam.update(now, !intakeBeamInput.get());
 * intakeSpike.update(now, rollerCommand, roller.getCurrent(), rollerRps);
 * clawGrip.update(now, clawStalled);
 * Possession inIntake = intakePiece.update(now);
 * Possession inClaw = clawPiece.update(now);
 *
 * // ...decisions out.
 * if (inIntake.state() == Possession.State.LOST) {
 *     log(inIntake.reason());          // "dropped at t=41.20: intake beam clear ..."
 * }
 * HandoffCore.Step step = handoff.update(now, inIntake.holding(), inClaw.holding(),
 *         intakeArmAtHandoff, clawAtHandoff);
 * switch (step.giver()) {
 *     case FEED_OUT -> { intakePiece.commandRelease(); runRoller(-0.4); }
 *     case REVERSE -> { intakePiece.commandIntake(); runRoller(0.4); }
 *     default -> { intakePiece.commandIdle(); runRoller(0.0); }
 * }
 * switch (step.receiver()) {
 *     case FEED_IN -> { clawPiece.commandIntake(); closeClaw(); }
 *     case REVERSE -> { clawPiece.commandRelease(); openClaw(); }
 *     default -> clawPiece.commandIdle();
 * }
 *
 * // When the driver asks for it and the intake holds a piece:
 * handoff.start();
 * }</pre>
 *
 * @since 2.5.0
 */
package frc.lib.catalyst.placement.possession;
