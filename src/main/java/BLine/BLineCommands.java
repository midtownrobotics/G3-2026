package BLine;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import java.util.stream.Collectors;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.SequentialGroup;

public final class BLineCommands {
  private BLineCommands() {
    throw new UnsupportedOperationException("This is a utility class");
  }

  public static Command sequence(Command... commands) {
    List<Command> steps = copyOf(commands, "commands");
    return Command.noRequirements(coroutine -> {
      for (Command command : steps) {
        coroutine.await(command);
      }
    }).named(joinNames(steps, " -> "));
  }

  public static Command repeatingSequence(Command... commands) {
    List<Command> steps = copyOf(commands, "commands");
    return Command.noRequirements(coroutine -> {
      while (true) {
        for (Command command : steps) {
          coroutine.await(command);
        }

        coroutine.yield();
      }
    }).named("Repeating: " + joinNames(steps, " -> "));
  }

  public static Command parallel(Command... commands) {
    List<Command> group = copyOf(commands, "commands");
    return Command.noRequirements(coroutine -> coroutine.awaitAll(group))
        .named(joinNames(group, " & "));
  }

  public static Command race(Command... commands) {
    List<Command> group = copyOf(commands, "commands");
    return Command.noRequirements(coroutine -> coroutine.awaitAny(group))
        .named(joinNames(group, " | "));
  }

  public static Command deadline(Command deadline, Command... commands) {
    Objects.requireNonNull(deadline, "deadline");
    List<Command> others = copyOf(commands, "commands");
    return Command.noRequirements(coroutine -> {

      if (!others.isEmpty()) {
        coroutine.fork(others);
      }
      coroutine.await(deadline);
    }).named("Deadline: " + deadline.name());
  }

  public static Command either(Command onTrue, Command onFalse, BooleanSupplier selector) {
    Objects.requireNonNull(onTrue, "onTrue");
    Objects.requireNonNull(onFalse, "onFalse");
    Objects.requireNonNull(selector, "selector");
    return Command.noRequirements(
        coroutine -> coroutine.await(selector.getAsBoolean() ? onTrue : onFalse))
        .named("Either: " + onTrue.name() + " or " + onFalse.name());
  }

  public static <K> Command select(Map<K, Command> commands, Supplier<? extends K> selector) {
    Objects.requireNonNull(commands, "commands");
    Objects.requireNonNull(selector, "selector");
    Map<K, Command> options = new LinkedHashMap<>();
    for (Map.Entry<K, Command> entry : commands.entrySet()) {
      options.put(entry.getKey(), Objects.requireNonNull(entry.getValue(), "commands value"));
    }
    return Command.noRequirements(coroutine -> {
      Command selected = options.get(selector.get());
      if (selected != null) {
        coroutine.await(selected);
      }
    }).named("Select: " + joinNames(new ArrayList<>(options.values()), " / "));
  }

  public static Command defer(Supplier<Command> supplier, Set<Mechanism> requirements) {
    Objects.requireNonNull(supplier, "supplier");
    Objects.requireNonNull(requirements, "requirements");
    return Command.requiring(requirements).executing(coroutine -> {
      Command command = supplier.get();
      if (command != null) {
        coroutine.await(command);
      }
    }).named("Deferred");
  }

  public static Command deferredProxy(Supplier<Command> supplier) {
    Objects.requireNonNull(supplier, "supplier");
    return Command.noRequirements(coroutine -> {
      Command command = supplier.get();
      if (command != null) {
        coroutine.await(command);
      }
    }).named("Deferred Proxy");
  }

  private static List<Command> copyOf(Command[] commands, String argumentName) {
    Objects.requireNonNull(commands, argumentName);
    for (int i = 0; i < commands.length; i++) {
      Objects.requireNonNull(commands[i], argumentName + "[" + i + "]");
    }
    return List.copyOf(Arrays.asList(commands));
  }

  private static String joinNames(List<Command> commands, String joiner) {
    if (commands.isEmpty()) {
      return "<empty>";
    }
    return commands.stream().map(Command::name).collect(Collectors.joining(joiner));
  }
}
