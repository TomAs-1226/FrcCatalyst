package frc.lib.catalyst.ghost;

import frc.lib.catalyst.util.AllianceFlipUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.UnaryOperator;

/**
 * One recorded drive, exactly as it was driven: where the robot was, and when each action ran.
 *
 * <p>Poses in a saved run are in the Blue Alliance frame whichever alliance it was recorded on.
 *
 * @param samples poses over time, oldest first
 * @param actions what the driver did, in order of start
 * @since 2.5.0
 */
public record GhostRun(List<Sample> samples, List<Action> actions) {

    private static final String HEADER = "# catalyst-ghost 1";

    /** A pose at a time, in seconds from the start of the recording. */
    public record Sample(double t, Pose2d pose) {}

    /**
     * One use of one action.
     *
     * @param name     the name it was registered under
     * @param start    when it started, seconds
     * @param end      when it ended, seconds
     * @param finished true when it ended by itself (a shot), false when the driver let go (an intake
     *                 held down)
     */
    public record Action(String name, double start, double end, boolean finished) {}

    public GhostRun {
        samples = List.copyOf(samples);
        actions = List.copyOf(actions);
    }

    /** The same run from the other alliance. Flipping twice gives the original. */
    public GhostRun flipped() {
        return mapped(AllianceFlipUtil::flip);
    }

    /**
     * The same run on the other side of the field, left for right, on the same alliance: one
     * recording through one trench gives the auto for the other.
     */
    public GhostRun mirrored(double fieldWidth) {
        return mapped(p -> new Pose2d(p.getX(), fieldWidth - p.getY(),
                new Rotation2d(-p.getRotation().getRadians())));
    }

    private GhostRun mapped(UnaryOperator<Pose2d> change) {
        List<Sample> out = new ArrayList<>(samples.size());
        for (Sample s : samples) {
            out.add(new Sample(s.t(), change.apply(s.pose())));
        }
        return new GhostRun(out, actions);
    }

    /** As text: one pose a line, then one action a line, so a recording diffs and edits by hand. */
    public String format() {
        StringBuilder out = new StringBuilder(samples.size() * 40);
        out.append(HEADER).append("\n# pose,seconds,x,y,degrees   Blue Alliance frame, metres\n");
        for (Sample s : samples) {
            // Locale.ROOT: parse() only accepts '.' as the decimal separator.
            out.append(String.format(Locale.ROOT, "pose,%.4f,%.4f,%.4f,%.3f\n", s.t(),
                    s.pose().getX(), s.pose().getY(), s.pose().getRotation().getDegrees()));
        }
        out.append("# action,start,end,released|finished,name\n");
        for (Action a : actions) {
            out.append(String.format(Locale.ROOT, "action,%.4f,%.4f,%s,%s\n", a.start(), a.end(),
                    a.finished() ? "finished" : "released", a.name()));
        }
        return out.toString();
    }

    /**
     * Read what {@link #format()} wrote.
     *
     * @throws IllegalArgumentException naming the line, when the text is not a ghost. A damaged file
     *     is refused whole: half a route is not an autonomous
     */
    public static GhostRun parse(String text) {
        String[] lines = text.split("\r?\n");
        if (!lines[0].trim().equals(HEADER)) {
            throw new IllegalArgumentException("not a ghost file: the first line should be \"" + HEADER + "\"");
        }
        List<Sample> samples = new ArrayList<>();
        List<Action> actions = new ArrayList<>();
        for (int i = 1; i < lines.length; i++) {
            String line = lines[i].trim();
            if (line.isEmpty() || line.startsWith("#")) {
                continue;
            }
            try {
                String[] p = line.split(",", 5);
                if (p[0].equals("pose")) {
                    samples.add(new Sample(number(p[1]),
                            new Pose2d(number(p[2]), number(p[3]), Rotation2d.fromDegrees(number(p[4])))));
                } else if (p[0].equals("action") && (p[3].equals("finished") || p[3].equals("released"))) {
                    actions.add(new Action(p[4], number(p[1]), number(p[2]), p[3].equals("finished")));
                } else {
                    throw new IllegalArgumentException("unknown entry");
                }
            } catch (RuntimeException bad) {
                throw new IllegalArgumentException("ghost line " + (i + 1) + " cannot be read: \"" + line + "\"", bad);
            }
        }
        return new GhostRun(samples, actions);
    }

    private static double number(String text) {
        double value = Double.parseDouble(text.trim());
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException("not a finite number");
        }
        return value;
    }
}
