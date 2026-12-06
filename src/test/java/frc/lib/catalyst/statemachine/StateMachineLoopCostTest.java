package frc.lib.catalyst.statemachine;

import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.statemachine.StateMachineFixtures.FakeBinding;
import frc.lib.catalyst.statemachine.StateMachineFixtures.FakeClock;
import frc.lib.catalyst.statemachine.StateMachineFixtures.St;
import java.lang.management.ManagementFactory;
import org.junit.jupiter.api.Test;

/**
 * What one tick of the engine costs in garbage while the robot is just sitting in a state.
 *
 * <p>That is where a match spends most of its loops, and it is the case with nothing to do: no
 * transition running, nothing changing. The number is printed so a change can be compared before
 * and after, and bounded so a regression that brings back per-tick route planning or string
 * building fails here rather than showing up as a loop overrun on a robot.
 */
class StateMachineLoopCostTest {

    private static long allocatedBytes() {
        var bean = (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
        return bean.getThreadAllocatedBytes(Thread.currentThread().threadId());
    }

    private static StateMachineCore<St> machine(FakeClock clock, FakeBinding elevator, FakeBinding arm) {
        StateMachineCore.Builder<St> b = StateMachineCore.builder(St.class, "Cost").clock(clock);
        Handle<Double> hElevator = b.bind("elevator", elevator);
        Handle<Double> hArm = b.bind("arm", arm);
        return b.defaultTimeout(2.0)
                .initialState(St.STOW)
                .state(St.STOW, s -> s.set(hElevator, 0.0).set(hArm, 0.0))
                .state(St.MID, s -> s.set(hElevator, 0.5).set(hArm, 0.3).entryGuard(() -> true, "ready"))
                .state(St.HIGH, s -> s.set(hElevator, 1.0).set(hArm, 0.6))
                .state(St.INTAKE, s -> s.set(hElevator, 0.1).set(hArm, -0.2))
                .state(St.CLIMB, s -> s.set(hElevator, 0.0).set(hArm, 0.9))
                .hub(St.STOW)
                .allowBoth(St.MID, St.HIGH)
                .interlock("armClear", () -> true, s -> s == St.HIGH)
                .build();
    }

    @Test
    void holdingAStateCostsLittleGarbagePerTick() {
        FakeClock clock = new FakeClock();
        StateMachineCore<St> sm = machine(clock, new FakeBinding("elevator"), new FakeBinding("arm"));
        sm.seed(St.STOW);

        // Warm up so the JIT and any one-time publishing are out of the measurement.
        for (int i = 0; i < 20_000; i++) {
            clock.advance(0.02);
            sm.step();
        }

        int ticks = 20_000;
        long before = allocatedBytes();
        for (int i = 0; i < ticks; i++) {
            clock.advance(0.02);
            sm.step();
        }
        long perTick = (allocatedBytes() - before) / ticks;

        System.out.println("StateMachineCore holding: " + perTick + " bytes allocated per tick");
        // 1,449 before legal targets stopped being re-planned every tick, 139 after.
        assertTrue(perTick < 500,
                "a tick with nothing to do allocated " + perTick + " bytes; it was 139 when this was written");
    }
}
