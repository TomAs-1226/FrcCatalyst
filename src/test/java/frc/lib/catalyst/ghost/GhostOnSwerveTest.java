package frc.lib.catalyst.ghost;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;

import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * A drive recorded and run again on a real {@link SwerveSubsystem}, with Phoenix's own simulation of
 * the motors and modules under it. Phoenix simulates in real time, so this takes as long as it looks.
 */
class GhostOnSwerveTest {

    private static SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain() {
        Slot0Configs steer = new Slot0Configs().withKP(100).withKD(0.5).withKS(0.1).withKV(2.66);
        Slot0Configs drive = new Slot0Configs().withKP(0.1).withKV(0.124);
        var factory = new SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
                .withDriveMotorGearRatio(6.75)
                .withSteerMotorGearRatio(21.43)
                .withCouplingGearRatio(0)
                .withWheelRadius(0.0508)
                .withSteerMotorGains(steer)
                .withDriveMotorGains(drive)
                .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
                .withDriveMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
                .withSlipCurrent(120)
                .withSpeedAt12Volts(4.7)
                .withSteerInertia(0.01)
                .withDriveInertia(0.01)
                .withSteerFrictionVoltage(0.2)
                .withDriveFrictionVoltage(0.2);
        SwerveModuleConstants<?, ?, ?>[] modules = new SwerveModuleConstants<?, ?, ?>[4];
        double r = 0.27;
        double[][] at = {{r, r}, {r, -r}, {-r, r}, {-r, -r}};
        for (int i = 0; i < 4; i++) {
            modules[i] = factory.createModuleConstants(10 + i, 20 + i, 30 + i, 0, at[i][0], at[i][1],
                    i % 2 == 1, true, false);
        }
        return new SwerveDrivetrain<>(TalonFX::new, TalonFX::new, CANcoder::new,
                new SwerveDrivetrainConstants().withNetwork(new CANBus("sim")).withPigeon2Id(40), modules);
    }

    @Test
    void aDriveInThePhoenixSimulationRunsAgainInIt(@TempDir Path dir) throws Exception {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        SwerveSubsystem swerve = new SwerveSubsystem(drivetrain(), 4.5);
        CatalystGhost ghost = CatalystGhost.on(swerve).directory(dir).build();
        Scheduler scheduler = Scheduler.getDefault();
        Pose2d start = new Pose2d(2, 3, Rotation2d.ZERO);
        loop(0.5);
        swerve.resetPose(start);

        Command record = ghost.record("sim");
        scheduler.schedule(record);
        double[] stick = new double[3];
        Command teleop = swerve.fieldCentricDrive(() -> stick[0], () -> stick[1], () -> stick[2]);
        scheduler.schedule(teleop);
        for (int i = 0; i < 125; i++) {
            double ease = Math.sin(Math.PI * i / 125);
            stick[0] = 0.5 * ease;
            stick[1] = 0.25 * Math.sin(2 * Math.PI * i / 125);
            stick[2] = 0.05 * ease;
            loop(0.02);
        }
        stick[0] = stick[1] = stick[2] = 0;
        loop(0.6);
        scheduler.cancel(record);
        scheduler.cancel(teleop);
        loop(0.1);
        Pose2d end = swerve.getPose();
        assertTrue(end.getX() > 3.5, "the driver got to " + end);

        swerve.resetPose(start);
        loop(0.1);
        Command auto = ghost.auto("sim");
        scheduler.schedule(auto);
        for (int i = 0; i < 60 && (i < 2 || scheduler.isScheduledOrRunning(auto)); i++) {
            loop(0.1);
        }
        GhostResult result = ghost.lastResult().orElseThrow();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        swerve.disableInternalSim();
        assertTrue(result.finished(), result.summary());
        assertTrue(result.worstError() < 0.25, result.summary());
        assertEquals(0, end.getTranslation().getDistance(swerve.getPose().getTranslation()), 0.08);
    }

    private static void loop(double seconds) throws InterruptedException {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            DriverStationSim.notifyNewData();
            Scheduler.getDefault().run();
            Thread.sleep(20);
        }
    }
}
