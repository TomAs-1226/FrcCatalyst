package frc.lib.catalyst.ghost;

import frc.lib.catalyst.logging.CatalystLog;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringSubscriber;
import org.wpilib.networktables.StructSubscriber;
import org.wpilib.system.Timer;

import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * <b>Arc assist — added 2026-12-27 for the Catalyst Arc (CatalystLinux 1.7.0).</b> Lets a Catalyst Arc
 * sharpen the pose {@link CatalystGhost} drives by, and lets the ghost carry on without it.
 *
 * <p>The Arc runs {@code ghostd run}, which fuses the robot's gyro and vision pose with the Arc's own
 * flow sensor (which does not slip like a wheel) and publishes, every cycle, under
 * {@code /Catalyst/Ghost/Rebuilt/}:
 * <ul>
 *   <li>{@code Pose}: its fused pose ({@code Pose2d} struct, Blue Alliance origin);</li>
 *   <li>{@code Health}: {@code [beat, ok, position sigma m, heading sigma deg]}, where {@code beat}
 *       changes every cycle even when the robot stands still;</li>
 *   <li>{@code State}: {@code TRACKING}, or Ghost's state when the Arc follows a ghost itself.</li>
 * </ul>
 *
 * <p>This class is the pose {@link CatalystGhost} reads. It is always the robot's own pose plus a
 * correction. While the Arc is alive and sure of itself, the correction moves (at most
 * {@link #SLEW_METERS_PER_SECOND}, so the pose never jumps) to make the result the Arc's pose. When the Arc
 * goes quiet — unplugged, rebooting, or burnt out mid-match — or stops being sure, the correction is
 * held where it was and the ghost carries on with the robot's own odometry from the last good fix.
 * That is slower to correct a shove or wheel slip, and only as good as odometry, but it never
 * stops the autonomous. When the Arc comes back it is used again.
 *
 * <p>The Arc is used only when its last beat is under {@link #STALE_SECONDS} old, it reports
 * {@code ok}, its sigmas are within {@link #MAX_POSITION_SIGMA} and {@link #MAX_HEADING_SIGMA_DEGREES}, its state is not {@code STOPPED}, and its pose
 * is within {@link #MAX_JUMP} of the pose in use. The first fix is exempt from the jump check, so an
 * odometry that was never reset is corrected.
 *
 * <pre>{@code
 * CatalystGhost ghost = CatalystGhost.on(swerve)
 *         .arcAssist()             // use the Arc while it is alive; the robot's own pose otherwise
 *         .action("Intake", intake.run())
 *         .build();
 * }</pre>
 *
 * <p>Published under {@code /Catalyst/CatalystGhost/Arc/}: {@code Mode} ({@code WAITING},
 * {@code ARC} or {@code FALLBACK}), {@code Correction} ({@code [dx m, dy m, dtheta deg]}) and
 * {@code Rejected} (readings refused for jumping). Losing the Arc is also a Driver Station warning.
 *
 * @since 2.5.0
 */
public final class ArcAssist implements Supplier<Pose2d> {

    /** Where the pose comes from now. */
    public enum Mode {
        /** The Arc has never been usable: the robot's own pose. */
        WAITING,
        /** The Arc's pose. */
        ARC,
        /** The Arc was used and is not now: the robot's own pose with the last correction. */
        FALLBACK
    }

    /** One reading from the Arc, as published. Package-private for tests. */
    record Reading(Pose2d pose, double beat, boolean ok, double posSigma, double headingSigmaDegrees,
                   String state) {}

    /** Where readings come from: NetworkTables on a robot, a script in a test. */
    @FunctionalInterface
    interface Source {
        /** The latest reading, or {@code null} when nothing has arrived. */
        Reading latest();
    }

    /** Topic base {@code ghostd} publishes under by default. */
    public static final String DEFAULT_BASE = "/Catalyst/Ghost/Rebuilt";
    private static final String LOG = "CatalystGhost/Arc/";

    /** A beat older than this, seconds, means the Arc is gone. */
    public static final double STALE_SECONDS = 0.3;
    /** The largest Arc position sigma used, metres. */
    public static final double MAX_POSITION_SIGMA = 0.30;
    /** The largest Arc heading sigma used, degrees. */
    public static final double MAX_HEADING_SIGMA_DEGREES = 5.0;
    /** An Arc pose further than this from the pose in use, metres, is refused. */
    public static final double MAX_JUMP = 1.5;
    /** How fast the correction may move, metres per second. */
    public static final double SLEW_METERS_PER_SECOND = 1.0;
    /** How fast the correction may turn, degrees per second. */
    public static final double SLEW_DEGREES_PER_SECOND = 90.0;

    private final Supplier<Pose2d> robot;
    private final Source source;
    private final DoubleSupplier clock;

    private double dx;
    private double dy;
    private double dthetaDegrees;
    private double lastBeat = Double.NaN;
    private double lastBeatAt = Double.NEGATIVE_INFINITY;
    private double lastApplied;
    private boolean lastSure;
    private boolean everUsed;
    private long rejected;
    private Mode mode = Mode.WAITING;

    ArcAssist(Supplier<Pose2d> robot, Source source, DoubleSupplier clock) {
        this.robot = Objects.requireNonNull(robot);
        this.source = Objects.requireNonNull(source);
        this.clock = Objects.requireNonNull(clock);
    }

    /** Over the robot's own pose, reading the Arc at {@link #DEFAULT_BASE} on the default instance. */
    public static ArcAssist over(Supplier<Pose2d> robotPose) {
        return over(robotPose, NetworkTableInstance.getDefault(), DEFAULT_BASE);
    }

    /** Over the robot's own pose, reading the Arc's topics under {@code base} (e.g. {@code /Catalyst/Ghost/Rebuilt}). */
    public static ArcAssist over(Supplier<Pose2d> robotPose, NetworkTableInstance nt, String base) {
        return over(robotPose, nt, base, Timer::getTimestamp);
    }

    static ArcAssist over(Supplier<Pose2d> robotPose, NetworkTableInstance nt, String base, DoubleSupplier clock) {
        StructSubscriber<Pose2d> pose = nt.getStructTopic(base + "/Pose", Pose2d.struct).subscribe(null);
        DoubleArraySubscriber health = nt.getDoubleArrayTopic(base + "/Health").subscribe(new double[0]);
        StringSubscriber state = nt.getStringTopic(base + "/State").subscribe("");
        Source source = () -> {
            Pose2d p = pose.get();
            double[] h = health.get();
            if (p == null || h.length < 4) {
                return null;
            }
            return new Reading(p, h[0], h[1] > 0.5, h[2], h[3], state.get());
        };
        return new ArcAssist(robotPose, source, clock);
    }

    /** The pose to drive by: the robot's own, corrected by the Arc. */
    @Override
    public Pose2d get() {
        double now = clock.getAsDouble();
        Pose2d own = robot.get();

        // A reading is acted on once, when its beat is new: between beats the correction holds.
        Reading r = source.latest();
        if (r != null && Double.compare(r.beat(), lastBeat) != 0) {
            lastBeat = r.beat();
            lastBeatAt = now;
            lastSure = r.ok() && finite(r.pose())
                    && r.posSigma() <= MAX_POSITION_SIGMA && r.headingSigmaDegrees() <= MAX_HEADING_SIGMA_DEGREES
                    && !"STOPPED".equals(r.state());
            if (lastSure && everUsed
                    && r.pose().getTranslation().getDistance(corrected(own).getTranslation()) > MAX_JUMP) {
                rejected++;
                lastSure = false;
            }
            if (lastSure) {
                correctTowards(r.pose(), own, now);
            }
        }
        boolean alive = now - lastBeatAt <= STALE_SECONDS;
        setMode(alive && lastSure ? Mode.ARC : everUsed ? Mode.FALLBACK : Mode.WAITING, alive);

        CatalystLog.log(LOG + "Correction", new double[] {dx, dy, dthetaDegrees});
        CatalystLog.log(LOG + "Rejected", rejected);
        return corrected(own);
    }

    private void correctTowards(Pose2d arc, Pose2d own, double now) {
        double tx = arc.getX() - own.getX();
        double ty = arc.getY() - own.getY();
        double tth = arc.getRotation().minus(own.getRotation()).getDegrees();
        if (!everUsed) {
            // The first fix: take it at once, before the robot moves.
            dx = tx;
            dy = ty;
            dthetaDegrees = tth;
        } else {
            double dt = Math.clamp(now - lastApplied, 0.0, 0.1);
            double ex = tx - dx;
            double ey = ty - dy;
            double e = Math.hypot(ex, ey);
            double step = SLEW_METERS_PER_SECOND * dt;
            if (e > step) {
                ex *= step / e;
                ey *= step / e;
            }
            dx += ex;
            dy += ey;
            double eth = Math.IEEEremainder(tth - dthetaDegrees, 360.0);
            dthetaDegrees += Math.clamp(eth, -SLEW_DEGREES_PER_SECOND * dt, SLEW_DEGREES_PER_SECOND * dt);
        }
        everUsed = true;
        lastApplied = now;
    }

    /** Where the pose comes from now. */
    public Mode mode() {
        return mode;
    }

    /** Arc readings refused because they jumped more than {@link #MAX_JUMP}. */
    public long rejected() {
        return rejected;
    }

    private Pose2d corrected(Pose2d own) {
        return new Pose2d(own.getX() + dx, own.getY() + dy,
                own.getRotation().plus(Rotation2d.fromDegrees(dthetaDegrees)));
    }

    private void setMode(Mode next, boolean alive) {
        if (next != mode) {
            if (next == Mode.FALLBACK) {
                DriverStationErrors.reportWarning("[CatalystGhost] Arc " + (alive ? "unsure" : "lost")
                        + ": the ghost carries on with the robot's own pose", false);
            }
            mode = next;
        }
        CatalystLog.log(LOG + "Mode", mode.name());
    }

    private static boolean finite(Pose2d p) {
        return Double.isFinite(p.getX()) && Double.isFinite(p.getY())
                && Double.isFinite(p.getRotation().getRadians());
    }
}
