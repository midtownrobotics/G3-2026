package frc.lib.command;

import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;

public final class RobotModeTriggers {
  private RobotModeTriggers() {}
  public static Trigger disabled() { return new Trigger(RobotState::isDisabled); }
  public static Trigger autonomous() { return new Trigger(RobotState::isAutonomousEnabled); }
  public static Trigger teleop() { return new Trigger(RobotState::isTeleopEnabled); }
  public static Trigger test() { return new Trigger(RobotState::isUtilityEnabled); }
}
