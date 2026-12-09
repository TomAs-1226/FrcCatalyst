package frc.lib.catalyst.placement.possession;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.logging.RecordingSink;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * {@link PossessionCore#publishAs}: the keys the Catalyst Linux handheld reads under
 * {@code /Catalyst/Possession/<name>/}, and nothing at all from a core that was not asked to publish.
 */
class PossessionTelemetryTest {

    private static final double DT = 0.02;

    private RecordingSink sink;
    private double t;

    private final PieceSignal.Binary beam = PieceSignal.beamBreak("beam", 0.04, 0.10);

    @BeforeEach
    void install() {
        sink = RecordingSink.install();
    }

    @AfterEach
    void restore() {
        sink.restore();
    }

    private Possession loops(PossessionCore core, int n, boolean blocked) {
        Possession p = null;
        for (int i = 0; i < n; i++) {
            t += DT;
            beam.update(t, blocked);
            p = core.update(t);
        }
        return p;
    }

    @Test
    void aCoreNotAskedToPublishWritesNothing() {
        loops(new PossessionCore(beam), 20, true);
        assertTrue(sink.keys().isEmpty(), "pure logic unless asked: " + sink.keys());
    }

    @Test
    void aPickupAndADropArePublishedUnderTheMechanismsName() {
        PossessionCore core = new PossessionCore(beam).publishAs("Intake");
        loops(core, 10, false);
        assertEquals("EMPTY", sink.string("Possession/Intake/State"));
        assertEquals(Boolean.FALSE, sink.bool("Possession/Intake/Holding"));

        loops(core, 5, true);
        assertEquals("HELD", sink.string("Possession/Intake/State"));
        assertEquals(Boolean.TRUE, sink.bool("Possession/Intake/Holding"));
        assertEquals(1L, sink.value("Possession/Intake/Acquisitions"));
        assertEquals(1.0, sink.number("Possession/Intake/Confidence"), 1e-12);
        assertEquals(Boolean.FALSE, sink.bool("Possession/Intake/Degraded"));

        // Knocked out with no release commanded: the handheld must be able to show LOST and the count.
        loops(core, 12, false);
        assertEquals("LOST", sink.string("Possession/Intake/State"));
        assertEquals(Boolean.FALSE, sink.bool("Possession/Intake/Holding"));
        assertEquals(1L, sink.value("Possession/Intake/Drops"));
        assertTrue(sink.string("Possession/Intake/Reason").startsWith("dropped at t="),
                sink.string("Possession/Intake/Reason"));
        assertTrue(sink.number("Possession/Intake/SecondsInState") >= 0.0);
    }

    @Test
    void everyKeyIsWrittenEveryUpdate() {
        PossessionCore core = new PossessionCore(beam).publishAs("Claw");
        loops(core, 7, false);
        for (String leaf : new String[] {"State", "Holding", "Confidence", "Degraded", "Reason",
                "SecondsInState", "Acquisitions", "Drops"}) {
            assertEquals(7, sink.writeCount("Possession/Claw/" + leaf), leaf);
        }
        assertEquals(8, sink.keys().size(), "and nothing else: " + sink.keys());
    }

    @Test
    void aNameThatWouldMakeAPathIsRefused() {
        PossessionCore core = new PossessionCore(beam);
        assertThrows(IllegalArgumentException.class, () -> core.publishAs(null));
        assertThrows(IllegalArgumentException.class, () -> core.publishAs(" "));
        assertThrows(IllegalArgumentException.class, () -> core.publishAs("Intake/Left"));
        loops(core, 3, false);
        assertFalse(sink.has("Possession/Intake/State"), "a refused name publishes nothing");
    }
}
