package frc.lib;

import org.wpilib.command2.button.Trigger;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID;

public class IOProtectionXboxController extends CommandXboxController {
  public enum RumbleType { kBothRumble }
  public double currentRumbleValue = Double.NaN;
  public IOProtectionXboxController(int port) {
    super(port);
    getController().setLeftXDeadband(0.0);
    getController().setLeftYDeadband(0.0);
    getController().setRightXDeadband(0.0);
    getController().setRightYDeadband(0.0);
    getController().setLeftTriggerDeadband(0.0);
    getController().setRightTriggerDeadband(0.0);
  }
  public Trigger start() { return menu(); }
  public Trigger povUp() { return dpadUp(); }
  public Trigger povDown() { return dpadDown(); }
  public Trigger povLeft() { return dpadLeft(); }
  public Trigger povRight() { return dpadRight(); }
  public double getRawAxis(int axis) { return getHID().getHID().getRawAxis(axis); }
  public void setRumble(RumbleType type, double value) {
    if (currentRumbleValue != value) {
      getHID().getHID().setRumble(GenericHID.RumbleType.LEFT_RUMBLE, value);
      getHID().getHID().setRumble(GenericHID.RumbleType.RIGHT_RUMBLE, value);
      currentRumbleValue = value;
    }
  }
}
