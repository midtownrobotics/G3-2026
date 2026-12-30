package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

class CommandLifecycleTest {
  private final CommandScheduler scheduler = CommandScheduler.getInstance();
  private Subsystem mechanism;

  @BeforeEach
  void setup() {
    PortRuntime.enabled();
    scheduler.cancelAll();
    mechanism = new Subsystem() {};
    scheduler.registerSubsystem(mechanism);
  }

  @AfterEach
  void cleanup() {
    scheduler.cancelAll();
    scheduler.unregisterSubsystem(mechanism);
  }

  @Test
  void cancellationRunsCleanupAndDefaultResumes() {
    AtomicInteger output = new AtomicInteger();
    mechanism.setDefaultCommand(Commands.run(() -> output.set(1), mechanism));
    scheduler.run();
    scheduler.run();
    assertEquals(1, output.get());
    Command held = Commands.run(() -> output.set(2), mechanism).finallyDo(() -> output.set(0));
    scheduler.schedule(held);
    scheduler.run();
    assertEquals(2, output.get());
    held.cancel();
    assertEquals(0, output.get());
    scheduler.run();
    scheduler.run();
    assertEquals(1, output.get());
  }

  @Test
  void sequenceRetainsOrder() {
    List<Integer> order = new ArrayList<>();
    Command sequence = Commands.sequence(
        Commands.runOnce(() -> order.add(1), mechanism),
        Commands.runOnce(() -> order.add(2), mechanism));
    scheduler.schedule(sequence);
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
    assertFalse(command.isScheduled());
  }

  @Test
  void timeoutEndsAndCleansUp() {
    SimHooks.pauseTiming();
    try {
      AtomicInteger cleanup = new AtomicInteger();
      Command command = Commands.run(() -> {}, mechanism).finallyDo(cleanup::incrementAndGet).withTimeout(0.05);
      scheduler.schedule(command);
      scheduler.run();
      for (int i=0; i<5; i++) { SimHooks.stepTiming(0.02); scheduler.run(); }
      assertEquals(1, cleanup.get());
      assertFalse(command.isScheduled());
    } finally { SimHooks.resumeTiming(); }
  }

  @Test
  void protectedCommandRejectsIncomingControl() {
    AtomicInteger output = new AtomicInteger();
    Command command = Commands.run(() -> output.set(1), mechanism)
        .withInterruptBehavior(Command.InterruptionBehavior.CANCEL_INCOMING);
    scheduler.schedule(command);
    scheduler.run();
    scheduler.schedule(Commands.run(() -> output.set(2), mechanism));
    scheduler.run();
    assertEquals(1, output.get());
  }

  @Test
  void deferredDriveOwnsMechanismAndStopsOnCancel() {
    AtomicInteger output = new AtomicInteger();
    Command command = Commands.defer(() ->
        Commands.runEnd(() -> output.set(1), () -> output.set(0), mechanism), java.util.Set.of(mechanism));
    scheduler.schedule(command);
    scheduler.run();
    assertEquals(1, output.get());
    command.cancel();
    assertEquals(0, output.get());
  }
}
