package frc.lib;

public record MotionProfile(double cruiseVelocity, double acceleration, double jerk) {

  public MotionProfile(double cruiseVelocity, double acceleration) {
    this(cruiseVelocity, acceleration, 0);
  }
}
