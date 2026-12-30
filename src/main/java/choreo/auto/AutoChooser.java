package choreo.auto;

import static org.wpilib.util.Alert.Level.HIGH;

import java.util.HashMap;
import java.util.Optional;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.tunable.ComplexTunable;
import org.wpilib.tunable.TunableConfig;
import org.wpilib.tunable.TunableOption;
import org.wpilib.tunable.TunableTable;
import org.wpilib.util.Alert;

import choreo.util.ChoreoAlert;

public class AutoChooser implements ComplexTunable {
  private final String DO_NOTHING_NAME;
  private static final Alert selectedNonexistentAuto = ChoreoAlert.alert("Selected an auto that isn't an option", HIGH);

  private final HashMap<String, Supplier<Command>> autoRoutines = new HashMap<>();

  private String selected;
  private String[] options = new String[] {};

  private Optional<Alliance> allianceAtGeneration = Optional.empty();
  private String nameAtGeneration;
  private Command generatedCommand;

  public AutoChooser() {
    this("Nothing");
  }

  public AutoChooser(String doNothingName) {
    DO_NOTHING_NAME = doNothingName;
    nameAtGeneration = DO_NOTHING_NAME;
    generatedCommand = none(DO_NOTHING_NAME);
    addCmd(DO_NOTHING_NAME, () -> none(DO_NOTHING_NAME));
    select(DO_NOTHING_NAME);
  }

  private static Command none(String name) {
    return Command.noRequirements(coroutine -> {
    }).named(name);
  }

  private static Command renamed(Command inner, String name) {
    return Command.noRequirements(coroutine -> coroutine.await(inner)).named(name);
  }

  public String getDefaultName() {
    return DO_NOTHING_NAME;
  }

  public String select(String selectStr) {
    return select(selectStr, false);
  }

  private String select(String selectStr, boolean force) {
    selected = selectStr;
    if (selected.equals(nameAtGeneration)
        && allianceAtGeneration.equals(MatchState.getAlliance())) {

      return nameAtGeneration;
    }
    boolean dsValid = RobotState.isDisabled() && MatchState.getAlliance().isPresent();
    if (dsValid || force) {
      if (!autoRoutines.containsKey(selected) && !selected.equals(DO_NOTHING_NAME)) {
        selected = DO_NOTHING_NAME;
        selectedNonexistentAuto.set(true);
      } else {
        selectedNonexistentAuto.set(false);
      }
      allianceAtGeneration = MatchState.getAlliance();
      nameAtGeneration = selected;
      generatedCommand = renamed(autoRoutines.get(nameAtGeneration).get(), nameAtGeneration);
    } else {
      allianceAtGeneration = Optional.empty();
      nameAtGeneration = DO_NOTHING_NAME;
      generatedCommand = none(DO_NOTHING_NAME);
    }
    return nameAtGeneration;
  }

  public AutoChooser addRoutine(String name, Supplier<AutoRoutine> generator) {
    autoRoutines.put(name, () -> generator.get().cmd());
    options = autoRoutines.keySet().toArray(new String[0]);
    return this;
  }

  public AutoChooser addRoutine(AutoRoutine routine) {
    autoRoutines.put(routine.getName(), () -> routine.cmd());
    options = autoRoutines.keySet().toArray(new String[0]);
    return this;
  }

  public AutoChooser addCmd(String name, Supplier<Command> generator) {
    autoRoutines.put(name, generator);
    options = autoRoutines.keySet().toArray(new String[0]);
    return this;
  }

  public Command selectedCommandScheduler() {
    return Command.noRequirements(coroutine -> coroutine.await(selectedCommand()))
        .named("Selected Auto Routine");
  }

  public Command selectedCommand() {
    if (RobotBase.isSimulation() && nameAtGeneration == DO_NOTHING_NAME) {
      select(selected, true);
    }
    return generatedCommand;
  }

  @Override
  public void publishTunable(TunableTable table) {
    table.publishValue(
        "default",
        () -> DO_NOTHING_NAME,
        null,
        String.class,
        TunableConfig.of(TunableOption.IMMUTABLE));
    table.publishValue(
        "options", () -> options, null, String[].class, TunableConfig.of(TunableOption.IMMUTABLE));
    table.publishValue(
        "selected",
        () -> selected,
        this::select,
        String.class,
        TunableConfig.of(TunableOption.ROBUST));
    table.publishValue(
        "active",
        () -> select(selected),
        null,
        String.class,
        TunableConfig.of(TunableOption.IMMUTABLE));
  }

  @Override
  public String getTunableType() {
    return "Selectable";
  }
}
