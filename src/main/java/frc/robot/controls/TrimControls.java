package frc.robot.controls;

import org.wpilib.command2.button.Trigger;

public interface TrimControls {
  public Trigger increaseFlywheelVelocity();

  public Trigger decreaseFlywheelVelocity();

  public Trigger increaseHoodAngle();

  public Trigger decreaseHoodAngle();

  public Trigger increaseVelocityCompensation();

  public Trigger decreaseVelocityCompensation();

  public Trigger increaseTurretAngle();

  public Trigger decreaseTurretAngle();
}
