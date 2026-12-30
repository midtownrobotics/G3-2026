package frc.lib.command;

import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.stream.Collectors;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.units.measure.Time;
import static org.wpilib.units.Units.Seconds;

public final class Command implements org.wpilib.command3.Command {
  public enum InterruptionBehavior { kCancelSelf, kCancelIncoming }

  private final org.wpilib.command3.Command delegate;
  private final String name;
  private final Set<Mechanism> requirements;
  private final int priority;
  private final Consumer<Boolean> finish;
  private boolean completed;

  public Command(org.wpilib.command3.Command delegate) {
    this(delegate, delegate.name(), delegate.requirements(), delegate.priority(), value -> {});
  }

  private Command(org.wpilib.command3.Command delegate, String name, Set<Mechanism> requirements,
      int priority, Consumer<Boolean> finish) {
    this.delegate = delegate;
    this.name = name;
    this.requirements = Set.copyOf(requirements);
    this.priority = priority;
    this.finish = finish;
  }

  @Override
  public void run(Coroutine coroutine) {
    completed = false;
    delegate.run(coroutine);
    completed = true;
  }

  @Override
  public void onCancel() { delegate.onCancel(); }

  @Override
  public void onExit() {
    try { delegate.onExit(); } finally { finish.accept(!completed); }
  }

  @Override
  public String name() { return name; }

  @Override
  public Set<Mechanism> requirements() { return requirements; }

  @Override
  public int priority() { return priority; }

  public String getName() { return name(); }
  public Set<Mechanism> getRequirements() { return requirements(); }
  public void schedule() { Scheduler.getDefault().schedule(this); }
  public void cancel() { Scheduler.getDefault().cancel(this); }

  public Command withName(String name) {
    return new Command(this, name, requirements, priority, value -> {});
  }

  public Command finallyDo(Runnable finish) { return finallyDo(value -> finish.run()); }

  public Command finallyDo(Consumer<Boolean> finish) {
    return new Command(this, name, requirements, priority, finish);
  }

  @Override
  public Command withTimeout(Time duration) {
    return Commands.wrap(org.wpilib.command3.Command.super.withTimeout(duration));
  }

  public Command withTimeout(double seconds) { return withTimeout(Seconds.of(seconds)); }

  public Command untilDone(BooleanSupplier condition) {
    return Commands.wrap(org.wpilib.command3.Command.race(this,
        org.wpilib.command3.Command.waitUntil(condition).named("Condition")).named(name));
  }

  public Command onlyWhile(BooleanSupplier condition) { return untilDone(() -> !condition.getAsBoolean()); }

  public Command then(org.wpilib.command3.Command... commands) {
    org.wpilib.command3.Command[] all = new org.wpilib.command3.Command[commands.length + 1];
    all[0] = this;
    System.arraycopy(commands, 0, all, 1, commands.length);
    return Commands.sequence(all);
  }

  public Command then(Runnable action) { return then(Commands.runOnce(action)); }

  public Command with(org.wpilib.command3.Command... commands) {
    org.wpilib.command3.Command[] all = new org.wpilib.command3.Command[commands.length + 1];
    all[0] = this;
    System.arraycopy(commands, 0, all, 1, commands.length);
    return Commands.parallel(all);
  }

  public Command race(org.wpilib.command3.Command... commands) {
    org.wpilib.command3.Command[] all = new org.wpilib.command3.Command[commands.length + 1];
    all[0] = this;
    System.arraycopy(commands, 0, all, 1, commands.length);
    return Commands.wrap(org.wpilib.command3.Command.race(all).named(name));
  }

  public Command beforeStarting(Runnable action) {
    return Commands.sequence(Commands.runOnce(action), this);
  }

  public Command asProxy() { return Commands.defer(() -> this); }

  public Command onlyIf(BooleanSupplier condition) {
    return Commands.defer(() -> condition.getAsBoolean() ? this : Commands.none());
  }

  public Command unless(BooleanSupplier condition) { return onlyIf(() -> !condition.getAsBoolean()); }

  public Command ignoringDisable(boolean allowed) {
    Set<Mechanism> next = allowed
        ? requirements.stream().filter(m -> !(m instanceof Commands.EnableGate)).collect(Collectors.toSet())
        : requirements;
    return new Command(this, name, next, priority, value -> {});
  }

  public Command withInterruptBehavior(InterruptionBehavior behavior) {
    return new Command(this, name, requirements,
        behavior == InterruptionBehavior.kCancelIncoming ? HIGHEST_PRIORITY : DEFAULT_PRIORITY,
        value -> {});
  }
}
