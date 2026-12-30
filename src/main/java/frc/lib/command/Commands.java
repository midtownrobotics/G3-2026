package frc.lib.command;

import java.util.Arrays;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.Time;
import static org.wpilib.units.Units.Seconds;

public final class Commands {
  static final class EnableGate implements Mechanism {}

  private Commands() {}

  public static Command wrap(org.wpilib.command3.Command command) {
    return command instanceof Command local ? local : new Command(command);
  }

  public static Command coroutine(String name, Consumer<Coroutine> body, Mechanism... requirements) {
    Set<Mechanism> owned = requirements.length == 0 ? Set.of(new EnableGate()) : Set.copyOf(Arrays.asList(requirements));
    return wrap(org.wpilib.command3.Command.requiring(owned).executing(body).named(name));
  }

  public static Command run(Runnable action, Mechanism... requirements) {
    return coroutine("Run", coroutine -> {
      do { action.run(); } while (coroutine.yield());
    }, requirements);
  }

  public static Command runOnce(Runnable action, Mechanism... requirements) {
    return coroutine("Run Once", coroutine -> action.run(), requirements);
  }

  public static Command startEnd(Runnable start, Runnable end, Mechanism... requirements) {
    return coroutine("Start End", coroutine -> {
      start.run();
      coroutine.park();
    }, requirements).finallyDo(end);
  }

  public static Command runEnd(Runnable run, Runnable end, Mechanism... requirements) {
    return run(run, requirements).finallyDo(end);
  }

  public static Command none() { return runOnce(() -> {}); }

  public static Command waitSeconds(double seconds) {
    return coroutine("Wait", coroutine -> coroutine.wait(Seconds.of(seconds)));
  }

  public static Command waitTime(Time time) {
    return coroutine("Wait", coroutine -> coroutine.wait(time));
  }

  public static Command waitUntil(BooleanSupplier condition) {
    return coroutine("Wait Until", coroutine -> coroutine.waitUntil(condition));
  }

  public static Command sequence(org.wpilib.command3.Command... commands) {
    return wrap(org.wpilib.command3.Command.sequence(commands).named("Sequence"));
  }

  public static Command parallel(org.wpilib.command3.Command... commands) {
    return wrap(org.wpilib.command3.Command.parallel(commands).named("Parallel"));
  }

  public static Command repeatingSequence(org.wpilib.command3.Command... commands) {
    return coroutine("Repeating Sequence", coroutine -> {
      do {
        for (org.wpilib.command3.Command command : commands) { coroutine.await(command); }
      } while (coroutine.yield());
    });
  }

  public static Command defer(Supplier<? extends org.wpilib.command3.Command> supplier) {
    return coroutine("Deferred", coroutine -> coroutine.await(supplier.get()));
  }

  public static Command either(org.wpilib.command3.Command yes, org.wpilib.command3.Command no,
      BooleanSupplier condition) {
    return defer(() -> condition.getAsBoolean() ? yes : no);
  }
}
