package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.lib.command.Command;
import frc.lib.command.Commands;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

class CoroutinePortTest {
  private Scheduler scheduler;
  private Mechanism mechanism;

  @BeforeEach
  void setup() {
    PortRuntime.enabled();
    scheduler = Scheduler.createIndependentScheduler();
    mechanism = new Mechanism() {
      @Override
      public Scheduler getRegisteredScheduler() { return scheduler; }
    };
  }

  @Test
  void deferredDriveOwnsMechanismAndStopsOnCancel() {
    AtomicInteger output = new AtomicInteger();
    Command deferred = Commands.defer(() ->
        Commands.runEnd(() -> output.set(1), () -> output.set(0), mechanism));
    scheduler.schedule(deferred);
    scheduler.run();
    assertEquals(1, output.get());
    scheduler.cancel(deferred);
    scheduler.run();
    assertEquals(0, output.get());
  }

  @Test
  void cancellationRunsCleanupAndDefaultResumes() {
    AtomicInteger output = new AtomicInteger();
    mechanism.setDefaultCommand(Commands.run(() -> output.set(1), mechanism));
    scheduler.run();
    assertEquals(1, output.get());
    Command held = Commands.run(() -> output.set(2), mechanism).finallyDo(() -> output.set(0));
    scheduler.schedule(held);
    scheduler.run();
    assertEquals(2, output.get());
    scheduler.cancel(held);
    assertEquals(0, output.get());
    scheduler.run();
    assertEquals(1, output.get());
  }

  @Test
  void sequenceUsesCoroutinesAndRetainsOrder() {
    List<Integer> order = new ArrayList<>();
    Command command = Commands.coroutine("Sequence Test", coroutine -> {
      coroutine.await(Commands.runOnce(() -> order.add(1), mechanism));
      coroutine.yield();
      coroutine.await(Commands.runOnce(() -> order.add(2), mechanism));
    });
    scheduler.schedule(command);
    scheduler.run();
    scheduler.run();
    assertEquals(List.of(1, 2), order);
  }

  @Test
  void disablingCancelsOutputCommands() {
    AtomicInteger output = new AtomicInteger();
    Command command = Commands.run(() -> output.set(1), mechanism).finallyDo(() -> output.set(0));
    scheduler.schedule(command);
    scheduler.run();
    assertEquals(1, output.get());
    DriverStationSim.setEnabled(false);
    PortRuntime.refresh();
    scheduler.run();
    assertEquals(0, output.get());
    assertFalse(scheduler.isScheduledOrRunning(command));
  }

  @Test
  void timeoutEndsAndCleansUp() {
    SimHooks.pauseTiming();
    try {
      AtomicInteger cleanup = new AtomicInteger();
      Command command = Commands.run(() -> {}, mechanism).finallyDo(cleanup::incrementAndGet).withTimeout(0.05);
      scheduler.schedule(command);
      scheduler.run();
      for (int i = 0; i < 5; i++) { SimHooks.stepTiming(0.02); scheduler.run(); }
      assertEquals(1, cleanup.get());
      assertFalse(scheduler.isScheduledOrRunning(command));
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void protectedCommandRejectsIncomingControl() {
    AtomicInteger output = new AtomicInteger();
    Command protectedCommand = Commands.run(() -> output.set(1), mechanism)
        .withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming);
    scheduler.schedule(protectedCommand);
    scheduler.run();
    scheduler.schedule(Commands.run(() -> output.set(2), mechanism));
    scheduler.run();
    assertEquals(1, output.get());
  }
}
