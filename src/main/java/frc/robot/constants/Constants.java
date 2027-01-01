package frc.robot.constants;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import frc.lib.GeometryUtil;
import frc.robot.generated.TunerConstants;

public class Constants {

  public static final boolean kTuningMode = true;

  public static final double kLinearSpeedMultiplier = 1;
  public static final double kAngluarSpeedMultiplier = 0.9;

  public static final LinearVelocity kMaxLinearSpeed = MetersPerSecond.of(4.5);

  public static final AngularVelocity kAngularMaxSpeed = RadiansPerSecond.of(
      kMaxLinearSpeed
          .div(
              Meters.of(
                  Math.hypot(
                      TunerConstants.kFrontLeftXPos.in(Meters),
                      TunerConstants.kFrontLeftYPos.in(Meters))))
          .in(MetersPerSecond.per(Meters)));

  public enum ControlMode {
    FourWay,
    Conventional
  }

  public static final boolean kUseWeirdSnakeDrive = false;

  public static final Angle kFixedTurretRotation = Degrees.of(90);

  public static final Translation3d kRobotToTurret3d = new Translation3d(Inches.of(-3.75), Inches.of(7.25),
      Inches.of(13.25));
  public static final Translation2d kRobotToTurret = kRobotToTurret3d.toTranslation2d();

  public static final Transform3d kTurretToCamera = new Transform3d(Inches.of(6.359), Inches.of(0), Inches.of(1.792),
      GeometryUtil.rotation3dFromPitch(Degrees.of(-24)));

  public static final Distance kRobotWidthWithBumpers = Inches.of(38.438);
  public static final Distance kRobotLengthWithBumpers = Inches.of(31.256);
}
