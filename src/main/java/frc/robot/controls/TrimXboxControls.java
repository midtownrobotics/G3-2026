package frc.robot.controls;

import org.wpilib.driverstation.DriverStation;
import org.wpilib.command2.button.Trigger;
import frc.lib.IOProtectionXboxController;

public class TrimXboxControls implements TrimControls {
  private final IOProtectionXboxController m_controller;

  public TrimXboxControls(int port) {
    m_controller = new IOProtectionXboxController(port);
  }

  private boolean hasController() {
    return Integer.bitCount(DriverStation.getGenericHID(1).getAxesAvailable()) >= 6
        && Long.bitCount(DriverStation.getGenericHID(1).getButtonsAvailable()) > 0;
  }

  @Override
  public Trigger increaseFlywheelVelocity() {
    return new Trigger(() -> hasController() && m_controller.getController().getRightTrigger() > 0.5);
  }

  @Override
  public Trigger decreaseFlywheelVelocity() {
    return new Trigger(() -> hasController() && m_controller.getController().getLeftTrigger() > 0.5);
  }

  @Override
  public Trigger increaseHoodAngle() {
    return new Trigger(() -> hasController() && m_controller.getController().getDpadUpButton());
  }

  @Override
  public Trigger decreaseHoodAngle() {
    return new Trigger(() -> hasController() && m_controller.getController().getDpadDownButton());
  }

  @Override
  public Trigger increaseVelocityCompensation() {
    return new Trigger(() -> hasController() && m_controller.getController().getRightBumperButton());
  }

  @Override
  public Trigger decreaseVelocityCompensation() {
    return new Trigger(() -> hasController() && m_controller.getController().getLeftBumperButton());
  }

  @Override
  public Trigger increaseTurretAngle() {
    return new Trigger(() -> hasController() && m_controller.getController().getDpadRightButton());
  }

  @Override
  public Trigger decreaseTurretAngle() {
    return new Trigger(() -> hasController() && m_controller.getController().getDpadLeftButton());
  }
}
