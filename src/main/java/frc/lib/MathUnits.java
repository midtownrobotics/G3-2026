package frc.lib;

import org.wpilib.units.Units;

public final class MathUnits {
  private MathUnits() {}
  public static double inchesToMeters(double inches) { return Units.Inches.of(inches).in(Units.Meters); }
  public static double rotationsToRadians(double rotations) { return Units.Rotations.of(rotations).in(Units.Radians); }
  public static double radiansToRotations(double radians) { return Units.Radians.of(radians).in(Units.Rotations); }
}
