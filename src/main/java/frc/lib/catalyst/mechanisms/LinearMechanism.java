package frc.lib.catalyst.mechanisms;

import frc.lib.catalyst.command.CatalystCommand;
import com.ctre.phoenix6.signals.GravityTypeValue;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.framework.RobotBase;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import frc.lib.catalyst.hardware.CatalystMotor;
import frc.lib.catalyst.hardware.CatalystMotor.FollowerSpec;
import frc.lib.catalyst.hardware.MotorType;

import java.util.ArrayList;
import java.util.List;
import frc.lib.catalyst.io.LinearMechanismInputs;
import frc.lib.catalyst.util.FeedforwardGains;
import frc.lib.catalyst.util.HealthCheck;
import frc.lib.catalyst.util.HealthMonitor;
import frc.lib.catalyst.util.PositionEnum;
import frc.lib.catalyst.util.TunableGains;

import java.util.HashMap;
import java.util.Map;
import java.util.function.DoubleSupplier;

/**
 * Generic linear motion mechanism. Use for elevators, linear slides,
 * telescoping arms, or any mechanism that moves in a straight line.
 *
 * <p>Features:
 * <ul>
 *   <li>Motion Magic position control with gravity compensation</li>
 *   <li>Named position presets</li>
 *   <li>Built-in simulation</li>
 *   <li>Automatic telemetry</li>
 *   <li>Pre-built command factories</li>
 * </ul>
 *
 * <p>Example usage:
 * <pre>{@code
 * LinearMechanism elevator = new LinearMechanism(
 *     LinearMechanism.Config.builder()
 *         .name("Elevator")
 *         .motor(13)
 *         .follower(14, true)
 *         .gearRatio(10.0)
 *         .drumRadius(0.0254)
 *         .range(0.0, 1.2)
 *         .mass(5.0)
 *         .pid(50, 0, 0.5)
 *         .motionMagic(2.0, 4.0, 20.0)
 *         .currentLimit(40)
 *         .position("STOW", 0.0)
 *         .position("HIGH", 1.1)
 *         .build());
 * }</pre>
 */
public class LinearMechanism extends CatalystMechanism {

    private final Config config;
    private final CatalystMotor motor;
    private final DigitalInput forwardLimitSwitch;
    private final DigitalInput reverseLimitSwitch;

    // Simulation
    private ElevatorSim sim;

    // WPILib ProfiledPID (alternative to Motion Magic)
    private final ProfiledPIDController profiledPID;
    private final FeedforwardGains feedforwardGains;
    private final boolean useWPILibProfile;

    // State
    private double setpointMeters = 0;
    // Previous limit-switch states, so auto-zero fires on the edge rather than while held.
    private boolean reverseLimitWasPressed = false;
    private boolean forwardLimitWasPressed = false;
    private boolean hasBeenZeroed = false;

    // Reusable inputs snapshot — populated every periodic, forwarded to the
    // active LogSink via CatalystMechanism.processInputs(). Reused across
    // loops to avoid GC pressure.
    private final LinearMechanismInputs inputs = new LinearMechanismInputs();

    // Live-tunable Slot 0 + Motion Magic gains. Publishes every gain under
    // Catalyst/Tuning/<name>/... and re-applies on change. Disabled globally
    // via TunableNumber.disableTuning() for competition builds.
    private final TunableGains tunableGains;

    public LinearMechanism(Config config) {
        super(config.name);
        this.config = config;

        // Build motor with appropriate configuration
        CatalystMotor.Builder motorBuilder = CatalystMotor.builder(config.motorCanId)
                .name(config.name + "Motor")
                .canBus(config.canBus)
                .inverted(config.inverted)
                .brakeMode(config.brakeMode)
                .currentLimit(config.currentLimit)
                .statorCurrentLimit(config.statorCurrentLimit)
                .gearRatio(config.gearRatio)
                .pid(config.kP, config.kI, config.kD)
                .feedforward(config.kS, config.kV, config.kA)
                .gravityGain(config.kG, GravityTypeValue.Elevator_Static)
                .motionMagic(config.motionMagicCruiseVelocity,
                        config.motionMagicAcceleration,
                        config.motionMagicJerk);

        // Convert range from meters to rotations for soft limits
        double minRotations = metersToRotations(config.minPosition);
        double maxRotations = metersToRotations(config.maxPosition);
        motorBuilder.softLimits(minRotations, maxRotations);

        // Attach every follower the builder collected. The list is additive,
        // so .follower(11, true).follower(12, false) attaches both — same
        // semantics as Claw/Flywheel since v0.3.5.
        for (FollowerSpec spec : config.followers) {
            motorBuilder.withFollower(spec.canId(), spec.oppose());
        }

        this.motor = motorBuilder.build();

        // Live-tunable PID + Motion Magic. Globally disabled via
        // TunableNumber.disableTuning() in competition robotInit().
        this.tunableGains = new TunableGains(
                config.name,
                config.kP, config.kI, config.kD,
                config.kS, config.kV, config.kA, config.kG,
                config.motionMagicCruiseVelocity,
                config.motionMagicAcceleration,
                config.motionMagicJerk);

        // Total motor count = leader + all configured followers. Used for sim.
        int motorCount = 1 + motor.getFollowerCount();

        // Set starting position
        if (config.startingPosition != 0) {
            motor.setEncoderPosition(metersToRotations(config.startingPosition));
            setpointMeters = config.startingPosition;
        }

        // Limit switches
        forwardLimitSwitch = config.forwardLimitPort >= 0 ? new DigitalInput(config.forwardLimitPort) : null;
        reverseLimitSwitch = config.reverseLimitPort >= 0 ? new DigitalInput(config.reverseLimitPort) : null;

        // WPILib ProfiledPID setup (alternative to Motion Magic)
        this.useWPILibProfile = config.useWPILibProfile;
        if (config.useWPILibProfile && config.profileMaxVelocity > 0) {
            profiledPID = new ProfiledPIDController(
                    config.profileKP, config.profileKI, config.profileKD,
                    new TrapezoidProfile.Constraints(config.profileMaxVelocity, config.profileMaxAcceleration));
            feedforwardGains = FeedforwardGains.elevator(config.kS, config.kV, config.kA, config.kG);
        } else {
            profiledPID = null;
            feedforwardGains = null;
        }

        // Set up simulation with proper motor model
        if (RobotBase.isSimulation()) {
            DCMotor motorModel = config.motorType.getDCMotor(motorCount);
            sim = new ElevatorSim(
                    motorModel,
                    config.gearRatio,
                    config.mass,
                    // The carriage moves `stages` times the cable: through 2.0.0 the sim used the bare
                    // drum, so a two-stage cascade ran at half speed and twice the force in sim.
                    config.drumRadius * config.stages,
                    config.minPosition,
                    config.maxPosition,
                    true,
                    config.minPosition);
        }

        registerHealthChecks();
    }

    private void registerHealthChecks() {
        HealthMonitor.standardMotorChecks(name, motor, config.statorCurrentLimit, config.maxTemperatureC);

        HealthCheck.builder(name, "Stall")
                .severity(HealthCheck.Severity.WARN)
                .description("Output applied but mechanism not moving")
                .when(() -> Math.abs(motor.getAppliedVoltage()) > 3.0
                        && Math.abs(getVelocity()) < 0.005
                        && Math.abs(getPosition() - setpointMeters) > config.positionToleranceMeters * 4)
                .detail(() -> String.format("%.1fV out, %.3fm/s", motor.getAppliedVoltage(), getVelocity()))
                .debounce(0.75)
                .clearAfter(0.25)
                .register();

        HealthCheck.builder(name, "NotZeroed")
                .severity(HealthCheck.Severity.INFO)
                .description("Mechanism has not been zeroed since boot")
                .when(() -> !hasBeenZeroed)
                .debounce(2.0)
                .clearAfter(0.0)
                .register();
    }

    // --- Position Conversions ---
    // For multi-stage elevators, each stage multiplies the carriage travel.
    // effectiveDrumCircumference = 2*PI*drumRadius * stages

    private double metersToRotations(double meters) {
        return meters / (2.0 * Math.PI * config.drumRadius * config.stages);
    }

    private double rotationsToMeters(double rotations) {
        return rotations * (2.0 * Math.PI * config.drumRadius * config.stages);
    }

    // --- Getters ---

    /** Get current position in meters. */
    public double getPosition() {
        return rotationsToMeters(motor.getPosition());
    }

    /** Get current velocity in meters per second. */
    public double getVelocity() {
        return rotationsToMeters(motor.getVelocity());
    }

    /** Get the current setpoint in meters. */
    public double getSetpoint() {
        return setpointMeters;
    }

    /** Get current draw in amps. */
    public double getCurrent() {
        return motor.getStatorCurrent();
    }

    /** Check if the mechanism is at a given position within tolerance. */
    public boolean atPosition(double meters, double toleranceMeters) {
        return Math.abs(getPosition() - meters) < toleranceMeters;
    }

    /** Check if the mechanism is at its setpoint within tolerance. */
    public boolean atSetpoint(double toleranceMeters) {
        return atPosition(setpointMeters, toleranceMeters);
    }

    /**
     * Check if the mechanism is at a named position within the configured
     * position tolerance (set via {@link Config.Builder#positionTolerance(double)},
     * default 2&nbsp;cm).
     */
    public boolean atPosition(String positionName) {
        Double target = config.namedPositions.get(positionName);
        if (target == null) return false;
        return atPosition(target, config.positionToleranceMeters);
    }

    // --- Limit Switches ---

    /** Check if the forward (top) limit switch is pressed. */
    public boolean isForwardLimitPressed() {
        return forwardLimitSwitch != null && !forwardLimitSwitch.get();
    }

    /** Check if the reverse (bottom) limit switch is pressed. */
    public boolean isReverseLimitPressed() {
        return reverseLimitSwitch != null && !reverseLimitSwitch.get();
    }

    /** Check if the mechanism has been zeroed (either manually or via limit switch). */
    public boolean hasBeenZeroed() {
        return hasBeenZeroed;
    }

    // --- Triggers ---

    /** Trigger that fires when at the given position within the configured tolerance. */
    public Trigger atPositionTrigger(double meters) {
        return atPositionTrigger(meters, config.positionToleranceMeters);
    }

    /** Trigger that fires when at the given position within tolerance. */
    public Trigger atPositionTrigger(double meters, double toleranceMeters) {
        return new Trigger(() -> atPosition(meters, toleranceMeters));
    }

    /** Trigger that fires when at a named position within the configured tolerance. */
    public Trigger atPositionTrigger(String positionName) {
        return new Trigger(() -> atPosition(positionName));
    }

    /** Trigger that fires when the forward limit switch is pressed. */
    public Trigger forwardLimitTrigger() {
        return new Trigger(this::isForwardLimitPressed);
    }

    /** Trigger that fires when the reverse limit switch is pressed. */
    public Trigger reverseLimitTrigger() {
        return new Trigger(this::isReverseLimitPressed);
    }

    // --- Command Factories ---

    /**
     * Command to move to a position in meters using Motion Magic.
     *
     * <p><b>Fire-and-forget:</b> this sets the Motion Magic target and ends after
     * one tick, so {@code andThen(...)} off it runs immediately, before the
     * mechanism has moved. When a superstructure transition must wait for arrival,
     * use {@link #goToAndWait(double, double)} (or gate on
     * {@link #atPositionTrigger(double)}) instead.
     */
    public CatalystCommand goTo(double meters) {
        return runOnce(() -> {
            setpointMeters = Math.clamp(meters, config.minPosition, config.maxPosition);
            motor.setMotionMagicPosition(metersToRotations(setpointMeters));
            setState("GoTo " + String.format("%.2f", setpointMeters) + "m");
        }).withName(name + ".GoTo(" + String.format("%.2f", meters) + ")");
    }

    /**
     * Continuously track a position that can change every loop (meters) - for a setpoint that is
     * computed rather than fixed, such as the waypoint a
     * {@link frc.lib.catalyst.placement.reach.ReachRunner} currently wants. Unlike
     * {@link #goTo(double)} (one fixed setpoint, then it ends), the target is re-read from
     * {@code metersSupplier} each loop and the command runs until something ends it. The elevator
     * keeps holding the last target afterwards.
     *
     * <p>The value is clamped to the configured travel. A supplier that returns NaN is ignored for
     * that loop and the previous target stands.
     *
     * @since 2.5.0
     */
    public CatalystCommand track(DoubleSupplier metersSupplier) {
        return run(() -> {
            double wanted = metersSupplier.getAsDouble();
            if (Double.isNaN(wanted)) {
                return;
            }
            setpointMeters = Math.clamp(wanted, config.minPosition, config.maxPosition);
            motor.setMotionMagicPosition(metersToRotations(setpointMeters));
            setState("Track");
        }).withName(name + ".Track");
    }

    /**
     * Command to move to a named position using Motion Magic.
     * @throws IllegalArgumentException if the position name is not defined
     */
    public CatalystCommand goTo(String positionName) {
        Double target = config.namedPositions.get(positionName);
        if (target == null) {
            throw new IllegalArgumentException(
                    "Unknown position '" + positionName + "' for " + name
                            + ". Available: " + config.namedPositions.keySet());
        }
        return goTo(target).withName(name + ".GoTo(" + positionName + ")");
    }

    /**
     * Type-safe variant of {@link #goTo(String)} for enums implementing
     * {@link PositionEnum} — no name strings to misspell.
     */
    public CatalystCommand goTo(PositionEnum pos) {
        return goTo(pos.getTarget())
                .withName(name + ".GoTo(" + ((Enum<?>) pos).name() + ")");
    }

    /**
     * Command to move to a position and wait until it arrives (within tolerance).
     */
    public CatalystCommand goToAndWait(double meters, double toleranceMeters) {
        // Waits for the clamped target, the one the motor is sent to. Through 2.0.0 it waited for
        // the raw one, and a target outside the range never arrived.
        double target = Math.clamp(meters, config.minPosition, config.maxPosition);
        return run(() -> {
            setpointMeters = target;
            motor.setMotionMagicPosition(metersToRotations(setpointMeters));
            setState("GoTo " + String.format("%.2f", setpointMeters) + "m");
        }).untilTrue(() -> atPosition(target, toleranceMeters))
                .withName(name + ".GoToAndWait(" + String.format("%.2f", meters) + ")");
    }

    /**
     * Command to move to a named position and wait until it arrives.
     */
    public CatalystCommand goToAndWait(String positionName, double toleranceMeters) {
        Double target = config.namedPositions.get(positionName);
        if (target == null) {
            throw new IllegalArgumentException(
                    "Unknown position '" + positionName + "' for " + name);
        }
        return goToAndWait(target, toleranceMeters)
                .withName(name + ".GoToAndWait(" + positionName + ")");
    }

    /**
     * Command that continuously holds the current position.
     * Good as a default command.
     */
    public CatalystCommand holdPosition() {
        return run(() -> {
            motor.setMotionMagicPosition(metersToRotations(setpointMeters));
            setState("Hold " + String.format("%.2f", setpointMeters) + "m");
        }).withName(name + ".HoldPosition");
    }

    /** Command to jog upward at a given voltage. */
    public CatalystCommand jogUp(double volts) {
        return run(() -> {
            motor.setVoltage(Math.abs(volts));
            setpointMeters = getPosition();
            setState("JogUp");
        }).finallyDo(() -> {
            setpointMeters = getPosition();
            motor.setMotionMagicPosition(metersToRotations(setpointMeters));
        }).withName(name + ".JogUp");
    }

    /** Command to jog downward at a given voltage. */
    public CatalystCommand jogDown(double volts) {
        return run(() -> {
            motor.setVoltage(-Math.abs(volts));
            setpointMeters = getPosition();
            setState("JogDown");
        }).finallyDo(() -> {
            setpointMeters = getPosition();
            motor.setMotionMagicPosition(metersToRotations(setpointMeters));
        }).withName(name + ".JogDown");
    }

    /** Command to jog with a dynamic speed supplier (e.g., joystick). */
    public CatalystCommand jog(DoubleSupplier voltsSupplier) {
        return run(() -> {
            double volts = voltsSupplier.getAsDouble();
            if (Math.abs(volts) < 0.1) {
                motor.setMotionMagicPosition(metersToRotations(setpointMeters));
            } else {
                motor.setVoltage(volts);
                setpointMeters = getPosition();
            }
            setState("Jog");
        }).finallyDo(() -> {
            setpointMeters = getPosition();
            motor.setMotionMagicPosition(metersToRotations(setpointMeters));
        }).withName(name + ".Jog");
    }

    /**
     * Command to move to a position using WPILib ProfiledPID + feedforward.
     * Alternative to Motion Magic — runs the trapezoidal profile on the roboRIO.
     * Requires {@code useWPILibProfile(true)} in config.
     * Runs continuously until cancelled or another command takes over.
     */
    public CatalystCommand goToProfiled(double meters) {
        if (profiledPID == null) {
            throw new IllegalStateException(
                    name + ": WPILib profile not configured. Use .useWPILibProfile(true) in config.");
        }
        return run(() -> {
            setpointMeters = Math.clamp(meters, config.minPosition, config.maxPosition);
            double output = profiledPID.calculate(getPosition(), setpointMeters);
            // Converted to drum rotations per second. The profile runs in metres, but kV is volts
            // per drum rotation per second - the same field is handed to Phoenix's Slot0.kV, which
            // fixes that unit. Passing m/s straight in made the velocity feedforward roughly 6x too
            // small on a 1-inch drum, so a profiled move lagged its own trapezoid and arrived late
            // with the timing guarantees of the profile meaning nothing.
            double ff = feedforwardGains.calculateElevator(
                    metersToRotations(profiledPID.getSetpoint().velocity));
            motor.setVoltage(output + ff);
            setState("ProfiledGoTo " + String.format("%.2f", setpointMeters) + "m");
        }).beforeStarting(() -> profiledPID.reset(getPosition(), getVelocity()))
                .withName(name + ".ProfiledGoTo(" + String.format("%.2f", meters) + ")");
    }

    /**
     * Command to move to a named position using WPILib ProfiledPID.
     */
    public CatalystCommand goToProfiled(String positionName) {
        Double target = config.namedPositions.get(positionName);
        if (target == null) {
            throw new IllegalArgumentException(
                    "Unknown position '" + positionName + "' for " + name);
        }
        return goToProfiled(target).withName(name + ".ProfiledGoTo(" + positionName + ")");
    }

    /**
     * Command that holds position using WPILib ProfiledPID.
     * Alternative to the Motion Magic holdPosition() command.
     */
    public CatalystCommand holdPositionProfiled() {
        if (profiledPID == null) {
            throw new IllegalStateException(
                    name + ": WPILib profile not configured. Use .useWPILibProfile(true) in config.");
        }
        return run(() -> {
            double output = profiledPID.calculate(getPosition(), setpointMeters);
            // Converted to drum rotations per second. The profile runs in metres, but kV is volts
            // per drum rotation per second - the same field is handed to Phoenix's Slot0.kV, which
            // fixes that unit. Passing m/s straight in made the velocity feedforward roughly 6x too
            // small on a 1-inch drum, so a profiled move lagged its own trapezoid and arrived late
            // with the timing guarantees of the profile meaning nothing.
            double ff = feedforwardGains.calculateElevator(
                    metersToRotations(profiledPID.getSetpoint().velocity));
            motor.setVoltage(output + ff);
            setState("ProfiledHold " + String.format("%.2f", setpointMeters) + "m");
        }).beforeStarting(() -> profiledPID.reset(getPosition(), getVelocity()))
                .withName(name + ".ProfiledHoldPosition");
    }

    /** Command to zero the encoder at the current position. */
    public CatalystCommand zero() {
        return runOnce(() -> {
            motor.zeroEncoder();
            setpointMeters = 0;
            hasBeenZeroed = true;
            setState("Zeroed");
        }).withName(name + ".Zero");
    }

    /**
     * Home against a hard stop by current spike: drive at {@code volts} (signed,
     * toward the stop) until the stator current reaches {@code currentThresholdAmps},
     * then seed the encoder to {@code seedMeters}, hold there, and mark the
     * mechanism zeroed. Useful when there is no limit switch. Bound it with
     * {@code .timeoutAfter(...)} as a safety net in case the spike never arrives.
     */
    public CatalystCommand homeOnCurrent(double volts, double currentThresholdAmps, double seedMeters) {
        return run(() -> {
            // Past the soft limits: through 2.0.0 a mechanism that booted away from its stop read 0,
            // sat on the reverse limit at 0, never spiked, and ran until its timeout.
            motor.setVoltageIgnoringSoftLimits(volts);
            setState("Homing");
        }).untilTrue(() -> getCurrent() >= currentThresholdAmps)
          .finallyDo(interrupted -> {
            if (!interrupted) {
                motor.setEncoderPosition(metersToRotations(seedMeters));
                setpointMeters = seedMeters;
                hasBeenZeroed = true;
                motor.setMotionMagicPosition(metersToRotations(seedMeters));
                setState("Homed");
            } else {
                motor.setVoltage(0);
                setState("Idle");
            }
        }).withName(name + ".HomeOnCurrent");
    }

    /** Home against a hard stop by current spike, seeding the encoder to 0. */
    public CatalystCommand homeOnCurrent(double volts, double currentThresholdAmps) {
        return homeOnCurrent(volts, currentThresholdAmps, 0.0);
    }

    // --- Internals ---

    @Override
    protected void stop() {
        motor.stop();
        setState("Stopped");
    }

    @Override
    protected void updateTelemetry() {
        motor.updateTelemetry();
        tunableGains.checkAndApply(motor);

        // Populate the structured inputs snapshot. This is what replay tooling
        // and the AdvantageKit bridge consume; the per-key log() calls below
        // mirror the same data for backwards compatibility with v0.2 dashboards.
        inputs.positionMeters = getPosition();
        inputs.velocityMPS = getVelocity();
        inputs.statorCurrentAmps = motor.getStatorCurrent();
        inputs.supplyCurrentAmps = motor.getSupplyCurrent();
        inputs.appliedVolts = motor.getAppliedVoltage();
        inputs.temperatureC = motor.getTemperature();
        inputs.followerStatorCurrentAmps = motor.getFollowerStatorCurrents();
        inputs.followerTemperatureC = motor.getFollowerTemperatures();
        inputs.setpointMeters = setpointMeters;
        inputs.atSetpoint = atSetpoint(config.positionToleranceMeters);
        inputs.hasBeenZeroed = hasBeenZeroed;
        inputs.forwardLimitPressed = isForwardLimitPressed();
        inputs.reverseLimitPressed = isReverseLimitPressed();
        processInputs(inputs);

        // Per-key telemetry (v0.2 compatible) — same data, different shape.
        log("PositionMeters", getPosition());
        log("VelocityMPS", getVelocity());
        log("SetpointMeters", setpointMeters);
        log("CurrentAmps", getCurrent());
        log("AtSetpoint", atSetpoint(config.positionToleranceMeters));
        log("HasBeenZeroed", hasBeenZeroed);
        if (forwardLimitSwitch != null) log("ForwardLimit", isForwardLimitPressed());
        if (reverseLimitSwitch != null) log("ReverseLimit", isReverseLimitPressed());

        // Auto-zero, on the EDGE of the limit switch rather than while it is held.
        //
        // These blocks used to be bare `if (pressed)`, which ran every loop the switch stayed
        // closed - and each run wrote minPosition back into setpointMeters. A limit switch is held
        // for as long as the mechanism is at its stop, so a command to move away was overwritten on
        // the very next telemetry tick, before the motor could leave the switch. The mechanism sat
        // at home, drawing current against a setpoint it kept re-issuing to itself, with no error
        // and no fault: setEncoderPosition was writing the truth, and the setpoint was the lie.
        //
        // Two guards, and both are needed. The edge guard stops the re-assertion. The !hasBeenZeroed
        // guard covers the case the edge guard cannot: a mechanism that boots on its stop, is zeroed
        // there, and later returns home mid-match legitimately re-triggers the edge - and on that
        // edge, claiming the setpoint would fight a command that is deliberately driving through.
        // Zeroing the encoder is always right; owning the setpoint is only right before the first
        // zero, when there is no meaningful setpoint to preserve.
        boolean reversePressed = isReverseLimitPressed();
        if (config.autoZeroOnReverseLimit && reversePressed && !reverseLimitWasPressed) {
            motor.setEncoderPosition(metersToRotations(config.minPosition));
            if (!hasBeenZeroed) setpointMeters = config.minPosition;
            hasBeenZeroed = true;
        }
        reverseLimitWasPressed = reversePressed;

        // Same, for mechanisms whose home is at the top of travel (e.g. spring-loaded climbers
        // that rest extended).
        boolean forwardPressed = isForwardLimitPressed();
        if (config.autoZeroOnForwardLimit && forwardPressed && !forwardLimitWasPressed) {
            motor.setEncoderPosition(metersToRotations(config.maxPosition));
            if (!hasBeenZeroed) setpointMeters = config.maxPosition;
            hasBeenZeroed = true;
        }
        forwardLimitWasPressed = forwardPressed;

        HealthMonitor.getInstance().update();
    }

    @Override
    public void simulationPeriodic() {
        if (sim != null) {
            var simState = motor.getTalonFX().getSimState();
            sim.setInput(simState.getMotorVoltage());
            sim.update(0.02);
            simState.setRawRotorPosition(metersToRotations(sim.getPosition()) * config.gearRatio);
            simState.setRotorVelocity(metersToRotations(sim.getVelocity()) * config.gearRatio);
        }
    }

    @Override
    public MechanismView describe() {
        return MechanismView.of(name, "linear")
                .value(getPosition(), "m").setpoint(getSetpoint())
                .range(config.minPosition, config.maxPosition)
                .velocity(getVelocity()).current(getCurrent())
                .extra("zeroed", hasBeenZeroed())
                .extra("fwdLimit", isForwardLimitPressed())
                .extra("revLimit", isReverseLimitPressed())
                .build();
    }

    /** Get the underlying motor for advanced use. */
    public CatalystMotor getMotor() {
        return motor;
    }

    /**
     * The named position presets configured on this mechanism, as an immutable map.
     *
     * <p>Added in 1.2.0 so tooling outside this package — notably
     * {@link frc.lib.catalyst.statemachine.mech.LinearBinding} — can resolve a preset name to
     * metres <em>at build time</em> and report an unknown name as a configuration error, rather
     * than throwing from inside a command factory during a match.
     *
     * @return preset name to position in metres; empty when none were configured
     * @since 1.2.0
     */
    public java.util.Map<String, Double> getNamedPositions() {
        return config.namedPositions;
    }

    /**
     * The configured position tolerance in metres — the band used by
     * {@link #atPosition(String)} and the default for state-machine arrival tests.
     *
     * @since 1.2.0
     */
    public double getPositionTolerance() {
        return config.positionToleranceMeters;
    }

    @Override
    protected CatalystMotor primaryMotorForSysId() {
        return motor;
    }

    // ===========================================
    //                  CONFIG
    // ===========================================

    public static class Config {
        final String name;
        final int motorCanId;
        final String canBus;
        final boolean inverted;
        final boolean brakeMode;
        final List<FollowerSpec> followers;
        final MotorType motorType;
        final double gearRatio;
        final int stages;
        final double drumRadius;
        final double minPosition;
        final double maxPosition;
        final double startingPosition;
        final double mass;
        final double currentLimit;
        final double statorCurrentLimit;
        final double kP, kI, kD;
        final double kS, kV, kA, kG;
        final double motionMagicCruiseVelocity;
        final double motionMagicAcceleration;
        final double motionMagicJerk;
        final Map<String, Double> namedPositions;
        final int forwardLimitPort;
        final int reverseLimitPort;
        final boolean autoZeroOnReverseLimit;
        final boolean autoZeroOnForwardLimit;
        final double maxTemperatureC;
        final double positionToleranceMeters;

        // WPILib ProfiledPID (alternative to Motion Magic)
        final boolean useWPILibProfile;
        final double profileKP, profileKI, profileKD;
        final double profileMaxVelocity;     // m/s
        final double profileMaxAcceleration; // m/s^2

        private Config(Builder b) {
            this.name = b.name;
            this.motorCanId = b.motorCanId;
            this.canBus = b.canBus;
            this.inverted = b.inverted;
            this.brakeMode = b.brakeMode;
            this.followers = List.copyOf(b.followers);
            this.motorType = b.motorType;
            this.gearRatio = b.gearRatio;
            this.stages = b.stages;
            this.drumRadius = b.drumRadius;
            this.minPosition = b.minPosition;
            this.maxPosition = b.maxPosition;
            this.startingPosition = b.startingPosition;
            this.mass = b.mass;
            this.currentLimit = b.currentLimit;
            this.statorCurrentLimit = b.statorCurrentLimit;
            this.kP = b.kP; this.kI = b.kI; this.kD = b.kD;
            this.kS = b.kS; this.kV = b.kV; this.kA = b.kA; this.kG = b.kG;
            this.motionMagicCruiseVelocity = b.motionMagicCruiseVelocity;
            this.motionMagicAcceleration = b.motionMagicAcceleration;
            this.motionMagicJerk = b.motionMagicJerk;
            this.namedPositions = Map.copyOf(b.namedPositions);
            this.forwardLimitPort = b.forwardLimitPort;
            this.reverseLimitPort = b.reverseLimitPort;
            this.autoZeroOnReverseLimit = b.autoZeroOnReverseLimit;
            this.autoZeroOnForwardLimit = b.autoZeroOnForwardLimit;
            this.maxTemperatureC = b.maxTemperatureC;
            this.positionToleranceMeters = b.positionToleranceMeters;
            this.useWPILibProfile = b.useWPILibProfile;
            this.profileKP = b.profileKP;
            this.profileKI = b.profileKI;
            this.profileKD = b.profileKD;
            this.profileMaxVelocity = b.profileMaxVelocity;
            this.profileMaxAcceleration = b.profileMaxAcceleration;
        }

        /** Get the total travel distance. */
        public double getTravelDistance() {
            return maxPosition - minPosition;
        }

        /**
         * Estimate the gravity feedforward voltage needed to hold the mechanism.
         * Accounts for multi-stage factor, motor type, gear ratio, drum radius, and mass.
         */
        public double estimateGravityFF() {
            double force = mass * 9.81; // N
            // Multi-stage MULTIPLIES the torque the drum must supply, it does not divide it.
            // Power balance: the carriage travels `stages` times further than the cable pays out,
            // so cable tension is `stages` times the carriage force. Dividing understated the
            // holding torque by stages squared relative to the truth - a 3-stage elevator asked for
            // a third of the feedforward it needed and sagged, and the usual response to that is to
            // add kG by hand until it stops, which hides the bug and leaves the derived
            // acceleration limits wrong too.
            double torqueAtDrum = force * drumRadius * stages; // Nm
            return motorType.holdingVoltage(torqueAtDrum, gearRatio);
        }

        /**
         * Estimate max mechanism speed in meters per second.
         * Accounts for multi-stage multiplication.
         */
        public double estimateMaxSpeed() {
            double maxMotorRPS = motorType.freeSpeedRPS();
            double maxMechanismRPS = maxMotorRPS / gearRatio;
            return maxMechanismRPS * (2.0 * Math.PI * drumRadius * stages);
        }

        public static Builder builder() {
            return new Builder();
        }

        public static class Builder {
            private String name = "LinearMechanism";
            private int motorCanId = 0;
            private String canBus = "";
            private boolean inverted = false;
            // Brake mode default true — anything load-bearing (elevator,
            // climber, telescope) needs brake to hold position on disable.
            // Override to false for coast-friendly mechanisms.
            private boolean brakeMode = true;
            private final List<FollowerSpec> followers = new ArrayList<>();
            private MotorType motorType = MotorType.KRAKEN_X60;
            private double gearRatio = 1.0;
            private int stages = 1;
            private double drumRadius = 0.0254; // 1 inch default
            private double minPosition = 0;
            private double maxPosition = 1.0;
            private double startingPosition = 0;
            private double mass = 5.0;
            private double currentLimit = 40;
            private double statorCurrentLimit = 80;
            private double kP = 0, kI = 0, kD = 0;
            private double kS = 0, kV = 0, kA = 0, kG = 0;
            private double motionMagicCruiseVelocity = 0;
            private double motionMagicAcceleration = 0;
            private double motionMagicJerk = 0;
            private final Map<String, Double> namedPositions = new HashMap<>();
            private int forwardLimitPort = -1;
            private int reverseLimitPort = -1;
            private boolean autoZeroOnReverseLimit = false;
            private boolean autoZeroOnForwardLimit = false;
            private double maxTemperatureC = 70;
            private double positionToleranceMeters = 0.02;
            private boolean useWPILibProfile = false;
            private double profileKP = 0, profileKI = 0, profileKD = 0;
            private double profileMaxVelocity = 0;
            private double profileMaxAcceleration = 0;

            public Builder name(String name) { this.name = name; return this; }
            public Builder motor(int canId) { this.motorCanId = canId; return this; }
            public Builder canBus(String canBus) { this.canBus = canBus; return this; }
            public Builder inverted(boolean inverted) { this.inverted = inverted; return this; }

            /** Brake mode on disable (default {@code true}). Pass {@code false} for coast — note that any load-bearing mechanism will drift down. */
            public Builder brakeMode(boolean brakeMode) { this.brakeMode = brakeMode; return this; }

            /**
             * Attach a follower motor that mirrors the primary. This method
             * is <b>additive</b> — call it once per follower for setups with
             * three or more motors ganged on the elevator shaft.
             *
             * @param canId  CAN id of the follower TalonFX
             * @param oppose true if it should run in the opposite direction
             */
            public Builder follower(int canId, boolean oppose) {
                this.followers.add(new FollowerSpec(canId, oppose));
                return this;
            }

            /** Convenience: follower with {@code oppose = false}. */
            public Builder follower(int canId) { return follower(canId, false); }

            /** Add several followers in one call. */
            public Builder followers(FollowerSpec... specs) {
                for (FollowerSpec s : specs) this.followers.add(s);
                return this;
            }

            /** Set the motor type for accurate simulation and physics calculations. */
            public Builder motorType(MotorType type) { this.motorType = type; return this; }

            public Builder gearRatio(double ratio) { this.gearRatio = ratio; return this; }
            public Builder drumRadius(double meters) { this.drumRadius = meters; return this; }

            /**
             * Number of cascading elevator stages (default 1).
             * Multi-stage elevators multiply the carriage travel per spool rotation.
             * A 2-stage elevator moves the carriage twice as far per motor rotation.
             */
            public Builder stages(int numStages) { this.stages = numStages; return this; }

            /** Set min and max position in meters. */
            public Builder range(double minMeters, double maxMeters) {
                this.minPosition = minMeters;
                this.maxPosition = maxMeters;
                return this;
            }

            /**
             * Starting position of the mechanism in meters (default 0).
             * The encoder is seeded to this position on construction.
             */
            public Builder startingPosition(double meters) { this.startingPosition = meters; return this; }

            /** Mass of the moving carriage/stage in kg. Used for gravity FF and simulation. */
            public Builder mass(double kg) { this.mass = kg; return this; }

            public Builder currentLimit(double amps) { this.currentLimit = amps; return this; }
            public Builder statorCurrentLimit(double amps) { this.statorCurrentLimit = amps; return this; }

            public Builder pid(double kP, double kI, double kD) {
                this.kP = kP; this.kI = kI; this.kD = kD; return this;
            }

            public Builder feedforward(double kS, double kV) {
                this.kS = kS; this.kV = kV; return this;
            }

            public Builder feedforward(double kS, double kV, double kA) {
                this.kS = kS; this.kV = kV; this.kA = kA; return this;
            }

            /** Gravity compensation gain. */
            public Builder gravityGain(double kG) { this.kG = kG; return this; }

            /** Motion Magic cruise velocity (mechanism rot/s), acceleration (rot/s^2), jerk (rot/s^3). */
            public Builder motionMagic(double cruiseVelocity, double acceleration, double jerk) {
                this.motionMagicCruiseVelocity = cruiseVelocity;
                this.motionMagicAcceleration = acceleration;
                this.motionMagicJerk = jerk;
                return this;
            }

            /** Add a named position preset in meters. */
            public Builder position(String name, double meters) {
                this.namedPositions.put(name, meters);
                return this;
            }

            /**
             * Bulk-register every constant of a {@link PositionEnum} as a
             * named position. Each constant's {@code name()} becomes the
             * position label and {@code getTarget()} the value in meters.
             *
             * @param <E> enum type implementing {@link PositionEnum}
             * @param enumClass class object for the enum (e.g. {@code MyPos.class})
             */
            public <E extends Enum<E> & PositionEnum> Builder addPositionsFromEnum(Class<E> enumClass) {
                for (E e : enumClass.getEnumConstants()) {
                    this.namedPositions.put(e.name(), e.getTarget());
                }
                return this;
            }

            /**
             * Add a forward (top) limit switch on a DIO port.
             * The mechanism will not auto-zero on this limit. Use
             * {@link #forwardLimitSwitch(int, boolean)} if you want auto-zero behavior.
             *
             * @param dioPort roboRIO DIO channel for the switch
             */
            public Builder forwardLimitSwitch(int dioPort) {
                this.forwardLimitPort = dioPort;
                return this;
            }

            /**
             * Add a forward (top) limit switch on a DIO port with optional auto-zero.
             * When {@code autoZero} is true, the encoder is reset to {@link #range(double, double) max position}
             * every cycle the switch is pressed.
             *
             * @param dioPort roboRIO DIO channel for the switch
             * @param autoZero if true, seed the encoder to the max position when pressed
             */
            public Builder forwardLimitSwitch(int dioPort, boolean autoZero) {
                this.forwardLimitPort = dioPort;
                this.autoZeroOnForwardLimit = autoZero;
                return this;
            }

            /**
             * Add a reverse (bottom) limit switch on a DIO port with optional auto-zero.
             * When {@code autoZero} is true, the encoder is reset to {@link #range(double, double) min position}
             * every cycle the switch is pressed.
             *
             * @param dioPort roboRIO DIO channel for the switch
             * @param autoZero if true, seed the encoder to the min position when pressed
             */
            public Builder reverseLimitSwitch(int dioPort, boolean autoZero) {
                this.reverseLimitPort = dioPort;
                this.autoZeroOnReverseLimit = autoZero;
                return this;
            }

            /** @deprecated since v0.3.6.1 — {@link #follower(int, boolean)} is now additive. */
            @Deprecated
            public Builder additionalFollower(int canId, boolean oppose) {
                return follower(canId, oppose);
            }

            /** @deprecated since v0.3.6.1 — use {@link #follower(int)}. */
            @Deprecated
            public Builder additionalFollower(int canId) {
                return follower(canId);
            }

            /** Set the temperature threshold for fault alerts (default 70C). */
            public Builder maxTemperature(double celsius) { this.maxTemperatureC = celsius; return this; }

            /** Set the position tolerance for atPosition checks (default 0.02m / 2cm). */
            public Builder positionTolerance(double meters) { this.positionToleranceMeters = meters; return this; }

            /**
             * Enable WPILib ProfiledPID as an alternative to CTRE Motion Magic.
             * This runs the trapezoidal profile on the roboRIO instead of on the TalonFX.
             * Useful for non-CTRE motors or when you want WPILib-native control.
             * Use the goToProfiled() and holdPositionProfiled() commands when enabled.
             *
             * @param kP proportional gain (volts per meter of error)
             * @param kI integral gain
             * @param kD derivative gain
             * @param maxVelocityMPS max velocity in meters per second
             * @param maxAccelerationMPSS max acceleration in meters per second squared
             */
            public Builder useWPILibProfile(double kP, double kI, double kD,
                                             double maxVelocityMPS, double maxAccelerationMPSS) {
                this.useWPILibProfile = true;
                this.profileKP = kP;
                this.profileKI = kI;
                this.profileKD = kD;
                this.profileMaxVelocity = maxVelocityMPS;
                this.profileMaxAcceleration = maxAccelerationMPSS;
                return this;
            }

            public Config build() {
                if (motorCanId == 0) {
                    throw new IllegalStateException("Motor CAN ID must be set");
                }
                return new Config(this);
            }
        }
    }
}
