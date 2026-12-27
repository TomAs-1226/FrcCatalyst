package frc.lib.catalyst.ghost;

import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.util.AllianceFlipUtil;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;

import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * A file written by Catalyst Sim (MO), run by the robot side. The two are separate programs in two
 * languages, and this file is all they share.
 *
 * <p>{@code catalyst-sim.ghost} was written by the simulator's own recorder and control policy, on a
 * plain kinematic robot in place of its Unity physics: out through the trench, across with the intake
 * running, back over the bump, and shoot.
 */
class CatalystSimGhostTest {

    private static final double DT = 0.02;

    private final Mechanism drive = mechanism("sim ghost drive");
    private final Mechanism intake = mechanism("sim ghost intake");
    private final Mechanism flywheel = mechanism("sim ghost flywheel");
    private final Mechanism feeder = mechanism("sim ghost feeder");

    private double now = 100;
    private Pose2d pose = Pose2d.ZERO;
    private double vx;
    private double vy;
    private double omega;
    private double wantX;
    private double wantY;
    private double wantOmega;
    private double wheel;
    private boolean spinning;
    private Pose2d intakeOn;
    private Pose2d shot;
    private Pose2d shotOver;
    private double shotBegan;
    private double shotSeconds;
    private double wheelAtShot;

    private static Mechanism mechanism(String name) {
        return new Mechanism() {
            @Override public String getName() { return name; }
        };
    }

    @AfterEach
    void tidy() {
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    private void loop() {
        now += DT;
        Scheduler.getDefault().run();
        // A drivetrain that answers late, and a wheel that takes most of a second to spin up.
        vx += 0.25 * (wantX - vx);
        vy += 0.25 * (wantY - vy);
        omega += 0.25 * (wantOmega - omega);
        wheel += 0.06 * ((spinning ? 1 : 0) - wheel);
        pose = new Pose2d(pose.getX() + vx * DT, pose.getY() + vy * DT,
                pose.getRotation().rotateBy(new Rotation2d(omega * DT)));
    }

    private static String recorded() throws Exception {
        try (InputStream in = CatalystSimGhostTest.class.getResourceAsStream("catalyst-sim.ghost")) {
            assertNotNull(in);
            return new String(in.readAllBytes(), java.nio.charset.StandardCharsets.UTF_8);
        }
    }

    private GhostResult run(Path dir, AllianceStationID station) throws Exception {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        Files.writeString(dir.resolve("from sim.ghost"), recorded());
        CatalystGhost ghost = CatalystGhost.on(drive, () -> pose, (a, b, c) -> {
                    wantX = a;
                    wantY = b;
                    wantOmega = c;
                }, 4.0, 10)
                .clock(() -> now)
                .directory(dir)
                .action("intake", Commands.startEnd(() -> intakeOn = pose, () -> {}, intake))
                .action("spinUp", Commands.startEnd(() -> spinning = true, () -> spinning = false, flywheel))
                .action("shoot", Commands.startEnd(() -> {
                    shot = pose;
                    shotBegan = now;
                    wheelAtShot = wheel;
                }, () -> {
                    shotOver = pose;
                    shotSeconds = now - shotBegan;
                }, feeder), rule -> rule
                        .whenReady("shooter at speed", () -> wheel > 0.95)
                        .aligned(0.05, 2))
                .build();
        assertEquals(List.of(), ghost.check("from sim"), "the robot has every action the simulator used");
        pose = ghost.startOf("from sim").orElseThrow();
        Command auto = ghost.auto("from sim");
        Scheduler.getDefault().schedule(auto);
        loop();
        for (int i = 0; i < 1000 && Scheduler.getDefault().isScheduledOrRunning(auto); i++) {
            loop();
        }
        return ghost.lastResult().orElseThrow();
    }

    /** The pose the simulator recorded at a time, on blue. */
    private static Pose2d driven(double seconds) throws Exception {
        return GhostRun.parse(recorded()).samples().stream().filter(s -> s.t() >= seconds).findFirst().orElseThrow().pose();
    }

    private static GhostRun.Action action(String name) throws Exception {
        return GhostRun.parse(recorded()).actions().stream().filter(a -> a.name().equals(name)).findFirst().orElseThrow();
    }

    private void assertDoneAsDriven(GhostResult result, boolean red) throws Exception {
        System.out.println("SIM-GHOST red=" + red + " " + result.summary());
        assertTrue(result.finished(), result.summary());
        assertEquals(List.of("intake", "spinUp", "shoot"), result.ran());
        assertTrue(result.seconds() < 20, "it fits in auto: " + result.summary());
        Pose2d intakeDriven = driven(action("intake").start());
        Pose2d shotDriven = driven(action("shoot").end());
        Pose2d blue = driven(action("shoot").end());
        // The simulator's robot began to feed 44 degrees short of the hub, on its way round to it.
        Rotation2d toHub = new Rotation2d(4.6256 - blue.getX(), 4.0345 - blue.getY())
                .rotateBy(Rotation2d.k180deg);
        if (red) {
            toHub = toHub.rotateBy(Rotation2d.k180deg);
        }
        if (red) {
            intakeDriven = AllianceFlipUtil.flip(intakeDriven);
            shotDriven = AllianceFlipUtil.flip(shotDriven);
        }
        assertEquals(0, intakeDriven.getTranslation().getDistance(intakeOn.getTranslation()), 0.25);
        assertEquals(0, shotDriven.getTranslation().getDistance(shot.getTranslation()), 0.08);
        for (Pose2d aimed : List.of(shot, shotOver)) {
            assertEquals(0, toHub.minus(aimed.getRotation()).getDegrees(), 4, "its back is to the hub");
        }
        assertEquals(0, shot.getTranslation().getDistance(shotOver.getTranslation()), 0.05, "it stayed for the shot");
        assertTrue(shotSeconds >= action("shoot").end() - action("shoot").start() - 0.05, "fed for " + shotSeconds);
        assertTrue(wheelAtShot > 0.95, "it fired at " + wheelAtShot + " of its speed");
    }

    @Test
    void aDriveFromCatalystSimRunsOnBlue(@TempDir Path dir) throws Exception {
        assertDoneAsDriven(run(dir, AllianceStationID.BLUE_1), false);
    }

    @Test
    void theSameFileRunsTurnedAroundOnRed(@TempDir Path dir) throws Exception {
        assertDoneAsDriven(run(dir, AllianceStationID.RED_1), true);
        assertTrue(intakeOn.getX() > AllianceFlipUtil.fieldLength() / 2, "it drove the red half");
    }
}
