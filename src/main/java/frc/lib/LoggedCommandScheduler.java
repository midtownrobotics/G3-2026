package frc.lib;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

public final class LoggedCommandScheduler {
  private static Scheduler scheduler = Scheduler.getDefault();
  private LoggedCommandScheduler() {}
  public static void init(Scheduler value) { scheduler = value; }
  public static void periodic() {
    Logger.recordOutput("Commands/Running/warnings",
        scheduler.getRunningCommands().stream().map(Command::name).toArray(String[]::new));
    Logger.recordOutput("Commands/Subsystems/infos",
        scheduler.getRunningCommands().stream().flatMap(command -> command.requirements().stream()
            .map(mechanism -> mechanism.getName() + " (" + command.name() + ")"))
            .distinct().toArray(String[]::new));
  }
}
