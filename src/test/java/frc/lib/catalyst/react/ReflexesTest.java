package frc.lib.catalyst.react;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.core.CatalystFaults;
import frc.lib.catalyst.logging.RecordingSink;
import frc.lib.catalyst.placement.possession.Possession;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** {@link Reflexes} against a made-up clock: every timing, groups, failures and telemetry. */
class ReflexesTest {

    private static final double DT = 0.02;

    private double t;
    /** Everything every response did, in order, as "Name.engage" and so on. */
    private final List<String> calls = new ArrayList<>();

    @BeforeEach
    void setUp() {
        t = 0;
        calls.clear();
    }

    private Response recording(String name) {
        return new Response() {
            @Override public void engage() { calls.add(name + ".engage"); }
            @Override public void hold() { calls.add(name + ".hold"); }
            @Override public void release() { calls.add(name + ".release"); }
        };
    }

    private long count(String call) {
        return calls.stream().filter(call::equals).count();
    }

    /** Run for {@code seconds} with the conditions as they are. */
    private void run(Reflexes reflexes, double seconds) {
        int n = (int) Math.round(seconds / DT);
        for (int i = 0; i < n; i++) {
            t += DT;
            reflexes.update(t);
        }
    }

    @Test
    void itEngagesOnlyOnceTheConditionHasHeldLongEnough() {
        boolean[] hot = {true};
        Reflexes r = new Reflexes().add(Reflex.when("Hot", () -> hot[0]).after(0.5).then(recording("Hot")));

        run(r, 0.3);
        hot[0] = false;
        run(r, 0.1);
        hot[0] = true;
        run(r, 0.4);
        assertEquals(0, count("Hot.engage"), "a blip shorter than 0.5 s, twice, is not a reason");
        assertEquals(Reflexes.State.ARMING, r.status("Hot").orElseThrow().state());

        run(r, 0.12);
        assertEquals(1, count("Hot.engage"));
        assertTrue(r.engaged("Hot"));
        assertTrue(r.status("Hot").orElseThrow().reason().startsWith("condition held for 0.5"),
                r.status("Hot").orElseThrow().reason());
    }

    @Test
    void aConditionThatFlickersInsideClearsAfterStaysOneEngagement() {
        boolean[] on = {true};
        Reflexes r = new Reflexes().add(Reflex.when("Sag", () -> on[0]).clearsAfter(1.0).then(recording("Sag")));
        run(r, 0.1);
        for (int i = 0; i < 5; i++) {
            on[0] = false;
            run(r, 0.4);
            on[0] = true;
            run(r, 0.1);
        }
        assertEquals(1, count("Sag.engage"));
        assertEquals(0, count("Sag.release"));

        on[0] = false;
        run(r, 0.98);
        assertTrue(r.engaged("Sag"), "still inside clearsAfter");
        run(r, 0.04);
        assertEquals(1, count("Sag.release"));
        assertFalse(r.engaged("Sag"));
    }

    @Test
    void holdRunsEveryLoopAfterTheOneItEngagedIn() {
        Reflexes r = new Reflexes().add(Reflex.when("Warn", () -> true).then(recording("Warn")));
        run(r, 0.1);    // 5 loops
        assertEquals(List.of("Warn.engage", "Warn.hold", "Warn.hold", "Warn.hold", "Warn.hold"), calls);
    }

    @Test
    void cooldownKeepsItFromEngagingAgainAtOnce() {
        boolean[] on = {true};
        Reflexes r = new Reflexes().add(Reflex.when("Spike", () -> on[0]).cooldown(2.0).then(recording("Spike")));
        run(r, 0.1);
        on[0] = false;
        run(r, 0.1);
        assertEquals(Reflexes.State.COOLDOWN, r.status("Spike").orElseThrow().state());

        on[0] = true;
        run(r, 1.5);
        assertEquals(1, count("Spike.engage"), "inside its cooldown");
        run(r, 0.6);
        assertEquals(2, count("Spike.engage"), "after it");
    }

    @Test
    void atMostGivesUpAndSaysSo() {
        Reflexes r = new Reflexes().add(Reflex.when("Reintake", () -> true).atMost(1.5).cooldown(1.0)
                .then(recording("Reintake")));
        run(r, 1.6);
        assertEquals(1, count("Reintake.release"));
        assertEquals(Reflexes.State.COOLDOWN, r.status("Reintake").orElseThrow().state());
        Reflexes.Event gaveUp = r.events().get(r.events().size() - 1);
        assertEquals(Reflexes.Kind.GAVE_UP, gaveUp.kind());
        assertTrue(gaveUp.detail().contains("gave up"), gaveUp.detail());

        run(r, 1.1);
        assertEquals(2, count("Reintake.engage"), "and tries again after its cooldown");
    }

    @Test
    void aHigherPriorityTakesOverAndTheLowerOneComesBackAfter() {
        boolean[] hot = {true};
        boolean[] brownout = {false};
        Reflexes r = new Reflexes()
                .add(Reflex.when("HotDrive", () -> hot[0]).group("DriveSpeed", 1).then(recording("HotDrive")))
                .add(Reflex.when("Brownout", () -> brownout[0]).group("DriveSpeed", 2).then(recording("Brownout")));
        run(r, 0.1);
        assertTrue(r.engaged("HotDrive"));

        brownout[0] = true;
        calls.clear();
        run(r, DT);
        assertEquals(List.of("HotDrive.release", "Brownout.engage"), calls,
                "the one it outranks is released first, in the same loop");
        assertEquals(Reflexes.State.SUPPRESSED, r.status("HotDrive").orElseThrow().state());
        assertEquals(List.of("Brownout"), r.engagedNames());

        brownout[0] = false;
        calls.clear();
        run(r, DT);
        assertEquals(List.of("Brownout.release", "HotDrive.engage"), calls);
    }

    @Test
    void aLowerOrEqualPriorityWaitsItsTurn() {
        Reflexes r = new Reflexes()
                .add(Reflex.when("First", () -> true).group("Lights", 1).then(recording("First")))
                .add(Reflex.when("Second", () -> true).group("Lights", 1).then(recording("Second")))
                .add(Reflex.when("Third", () -> true).group("Lights", 0).then(recording("Third")));
        run(r, 0.5);
        assertEquals(List.of("First"), r.engagedNames(), "equal priority: the first added, then it keeps it");
        assertEquals(0, count("Second.engage"));
        assertEquals(0, count("Third.engage"));
        assertEquals(Reflexes.State.SUPPRESSED, r.status("Second").orElseThrow().state());
    }

    @Test
    void reflexesOutsideAGroupDoNotWaitForEachOther() {
        Reflexes r = new Reflexes()
                .add(Reflex.when("A", () -> true).then(recording("A")))
                .add(Reflex.when("B", () -> true).then(recording("B")));
        run(r, DT);
        assertEquals(List.of("A", "B"), r.engagedNames());
    }

    @Test
    void aThrowingConditionCountsAsFalseIsRecordedAndStopsNothingElse() {
        int before = CatalystFaults.of("React.Broken").count();
        Reflexes r = new Reflexes()
                .add(Reflex.when("Broken", () -> { throw new IllegalStateException("sensor gone"); })
                        .then(recording("Broken")))
                .add(Reflex.when("Fine", () -> true).then(recording("Fine")));
        run(r, 0.1);
        assertEquals(0, count("Broken.engage"));
        assertTrue(r.engaged("Fine"));
        assertTrue(CatalystFaults.of("React.Broken").count() > before);
    }

    @Test
    void aThrowingEngageStillGetsItsRelease() {
        boolean[] on = {true};
        int[] released = {0};
        Reflexes r = new Reflexes().add(Reflex.when("Clumsy", () -> on[0]).then(
                Response.of(() -> { throw new IllegalStateException("half done"); }, () -> released[0]++)));
        run(r, 0.1);
        assertTrue(r.engaged("Clumsy"));
        on[0] = false;
        run(r, DT);
        assertEquals(1, released[0], "whatever engage half did is undone");
    }

    @Test
    void releaseAllUndoesEverythingAndStartsOver() {
        Reflexes r = new Reflexes()
                .add(Reflex.when("A", () -> true).after(0.2).then(recording("A")))
                .add(Reflex.when("B", () -> true).after(0.2).then(recording("B")));
        run(r, 0.3);
        r.releaseAll(t);
        assertEquals(1, count("A.release"));
        assertEquals(1, count("B.release"));
        assertTrue(r.engagedNames().isEmpty());

        run(r, 0.1);
        assertEquals(1, count("A.engage"), "it re-arms from scratch, not straight back in");
        run(r, 0.14);
        assertEquals(2, count("A.engage"));
    }

    @Test
    void publishedOnlyWhenAsked() {
        RecordingSink sink = RecordingSink.install();
        try {
            Reflexes quiet = new Reflexes().add(Reflex.when("Quiet", () -> true).then(Response.none()));
            run(quiet, 0.1);
            assertFalse(sink.has("React/Quiet/State"));

            boolean[] on = {true};
            Reflexes loud = new Reflexes()
                    .add(Reflex.when("Loud", () -> on[0]).because(() -> "battery at 6.9 V").then(Response.none()))
                    .publish();
            run(loud, 0.1);
            assertEquals("ENGAGED", sink.string("React/Loud/State"));
            assertEquals(Boolean.TRUE, sink.bool("React/Loud/Engaged"));
            assertEquals("battery at 6.9 V", sink.string("React/Loud/Reason"));
            assertEquals(1L, sink.value("React/Loud/Engagements"));
            assertArrayEquals(new String[] {"Loud"}, (String[]) sink.value("React/Engaged"));

            on[0] = false;
            run(loud, DT);
            assertEquals("IDLE", sink.string("React/Loud/State"));
            assertArrayEquals(new String[0], (String[]) sink.value("React/Engaged"));
        } finally {
            sink.restore();
        }
    }

    @Test
    void mistakesAreCaughtWhenTheReflexIsBuilt() {
        assertThrows(IllegalArgumentException.class, () -> Reflex.when("a/b", () -> true));
        assertThrows(IllegalArgumentException.class, () -> Reflex.when("A", null));
        assertThrows(IllegalArgumentException.class, () -> Reflex.when("A", () -> true).after(-1));
        assertThrows(IllegalArgumentException.class, () -> Reflex.when("A", () -> true).atMost(0));
        assertThrows(IllegalArgumentException.class, () -> Reflex.when("A", () -> true).then(null));
        Reflexes r = new Reflexes().add(Reflex.when("A", () -> true).then(Response.none()));
        assertThrows(IllegalArgumentException.class,
                () -> r.add(Reflex.when("A", () -> false).then(Response.none())));
    }

    // ------------------------------------------------------------------ conditions

    @Test
    void conditionsOverReadingsCatalystHas() {
        double[] volts = {12.0};
        assertFalse(Conditions.below(() -> volts[0], 7.5).getAsBoolean());
        volts[0] = 7.0;
        assertTrue(Conditions.below(() -> volts[0], 7.5).getAsBoolean());
        volts[0] = Double.NaN;
        assertFalse(Conditions.below(() -> volts[0], 7.5).getAsBoolean(), "NaN is never a reason");
        assertFalse(Conditions.above(() -> volts[0], 7.5).getAsBoolean());

        double[] last = {Double.NaN};
        double[] now = {10.0};
        var stale = Conditions.stale(() -> last[0], () -> now[0], 0.5);
        assertTrue(stale.getAsBoolean(), "never seen is stale");
        last[0] = 9.8;
        assertFalse(stale.getAsBoolean());
        now[0] = 10.4;
        assertTrue(stale.getAsBoolean());

        Possession[] held = {new Possession(Possession.State.HELD, 1, false, 0, "", 1, 0)};
        var lost = Conditions.lost(() -> held[0]);
        assertFalse(lost.getAsBoolean());
        held[0] = new Possession(Possession.State.LOST, 0, false, 0, "beam cleared", 1, 1);
        assertTrue(lost.getAsBoolean());
        held[0] = null;
        assertFalse(lost.getAsBoolean());

        Conditions.Latch fault = Conditions.newFault();
        assertFalse(fault.getAsBoolean());
        CatalystFaults.record("ReflexesTest", new IllegalStateException("test"));
        assertTrue(fault.getAsBoolean());
        fault.reset();
        assertFalse(fault.getAsBoolean());

        assertTrue(Conditions.and(() -> true, Conditions.not(() -> false)).getAsBoolean());
        assertTrue(Conditions.or(() -> false, () -> true).getAsBoolean());
    }

    @Test
    void aLostPieceReflexTriesToTakeItBackThenGivesUp() {
        // The use the package was written for: a piece knocked out of the intake.
        Possession[] p = {new Possession(Possession.State.LOST, 0, false, 0, "beam cleared", 1, 1)};
        boolean[] intaking = {false};
        Reflexes r = new Reflexes().add(Reflex.when("PieceLost", Conditions.lost(() -> p[0]))
                .atMost(1.0).cooldown(3.0)
                .then(Response.flag(on -> intaking[0] = on)));
        run(r, 0.5);
        assertTrue(intaking[0]);
        run(r, 0.6);
        assertFalse(intaking[0], "a second of trying, then it stops rather than run the roller all match");
        assertEquals(Reflexes.Kind.GAVE_UP, r.events().get(r.events().size() - 1).kind());
    }
}
