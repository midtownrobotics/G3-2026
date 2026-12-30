package frc.lib;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class MathKinematics {
  private MathKinematics() {}
  public static ChassisVelocities fromFieldRelative(ChassisVelocities velocity, Rotation2d heading) {
    return velocity.toRobotRelative(heading);
  }
  public static ChassisVelocities fromRobotRelative(ChassisVelocities velocity, Rotation2d heading) {
    return velocity.toFieldRelative(heading);
  }
  public static ChassisVelocities fromFieldRelative(double vx, double vy, double omega, Rotation2d heading) {
    return new ChassisVelocities(vx, vy, omega).toRobotRelative(heading);
  }
}
