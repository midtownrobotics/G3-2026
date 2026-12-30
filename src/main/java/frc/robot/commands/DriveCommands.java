package frc.robot.commands;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.Alliance;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import frc.lib.LoggedTunableNumber;
import frc.lib.Watchdawg;
import frc.robot.RobotState;
import frc.robot.RobotState.ShooterState;
import frc.robot.ShootingParameters.ShootingParametersMode;
import frc.robot.constants.Constants;
import frc.robot.constants.FieldConstants;
import frc.robot.subsystems.drive.Drive;

public class DriveCommands {

  private static final Distance kMinOrbitRadius = Meters.of(
      FieldConstants.kHubFaceRadius.in(Meters) + Constants.kRobotLengthWithBumpers.in(Meters) / 2.0);
  private static final Distance kMaxOrbitRadius = Meters.of(8.0);
  private static final double kOrbitLoopPeriodSeconds = 0.02;

  private static final LoggedTunableNumber kOrbitRadiusKp = new LoggedTunableNumber("HubOrbitDrive/RadiusKp", 4.0);

  private final Drive m_drive;
  private final Supplier<Double> m_driveLeftSupplier;
  private final Supplier<Double> m_driveForwardSupplier;
  private final Supplier<Double> m_driveRotationSupplier;
  private final RobotState m_state;

  public DriveCommands(Drive drive,
      Supplier<Double> driveLeftSupplier,
      Supplier<Double> driveForwardSupplier,
      Supplier<Double> driveRotationSupplier,
      RobotState state) {
    m_drive = drive;
    m_state = state;

    SlewRateLimiter m_forwardLimiter = new SlewRateLimiter(1.0);
    SlewRateLimiter m_leftLimiter = new SlewRateLimiter(1.0);

    m_driveLeftSupplier = () -> rateLimitInput(driveLeftSupplier.get(), m_leftLimiter);
    m_driveForwardSupplier = () -> rateLimitInput(driveForwardSupplier.get(), m_forwardLimiter);
    m_driveRotationSupplier = driveRotationSupplier;

  }

  private Rotation2d getAllianceAdjustedRotation() {
    Rotation2d rotation = m_drive.getPose().getRotation();
    if (org.wpilib.driverstation.MatchState.getAlliance().isPresent()
        && org.wpilib.driverstation.MatchState.getAlliance().get() == Alliance.RED) {
      return rotation.plus(Rotation2d.PI);
    }
    return rotation;
  }

  private double rateLimitInput(double input, SlewRateLimiter limiter) {
    double magnitude = limiter.calculate(input);

    if (input == 0.0) {
      return 0.0;
    }

    if (isShooting()) {
      return magnitude;
    }

    return input;
  }

  protected Command rotateRobot(Supplier<Rotation2d> rotation) {
    final PIDController headingController = new PIDController(7, 0, 0);
    final Watchdawg watchdog = new Watchdawg(DriveCommands.class);
    return Commands.run(
        () -> {
          watchdog.start();
          headingController.enableContinuousInput(-Math.PI, Math.PI);

          final var fieldRelativeSpeeds = new ChassisVelocities(
              m_driveForwardSupplier.get()
                  * Constants.kMaxLinearSpeed.in(MetersPerSecond)
                  * Constants.kLinearSpeedMultiplier,
              m_driveLeftSupplier.get()
                  * Constants.kMaxLinearSpeed.in(MetersPerSecond)
                  * Constants.kLinearSpeedMultiplier,
              0);

          double fieldRelativeAngle = m_drive.getPose().getRotation().getRadians();

          fieldRelativeSpeeds.omega = headingController.calculate(
              fieldRelativeAngle, rotation.get().getMeasure().in(Radians));

          m_drive.runVelocity(
              frc.lib.MathKinematics.fromFieldRelative(fieldRelativeSpeeds, getAllianceAdjustedRotation()));
          watchdog.end("rotateRobot");
        }, m_drive);
  }

  protected Command rotateRobotForAutonomous(Supplier<Rotation2d> rotation) {
    return rotateRobot(rotation);
  }

  private boolean isShooting() {
    return m_state.getShooterState() == ShooterState.kShoot && !isFeeding();
  }

  private boolean isFeeding() {
    return m_state.getShootingParameters().getMode() == ShootingParametersMode.kPass;
  }

  private Command joyStickDrive() {
    final Watchdawg watchdog = new Watchdawg(DriveCommands.class);
    return Commands.run(
        () -> {
          watchdog.start();
          double shootingMultiplier = isShooting() ? 0.25 : 1.0;
          double maxSpeed = Constants.kMaxLinearSpeed.in(MetersPerSecond)
              * Constants.kLinearSpeedMultiplier * shootingMultiplier;
          ChassisVelocities fieldRelativeSpeeds = new ChassisVelocities(
              m_driveForwardSupplier.get() * maxSpeed,
              m_driveLeftSupplier.get() * maxSpeed,
              Math.copySign(
                  m_driveRotationSupplier.get()
                      * m_driveRotationSupplier.get()
                      * Constants.kAngularMaxSpeed.in(RadiansPerSecond)
                      * Constants.kAngluarSpeedMultiplier
                      * shootingMultiplier,
                  m_driveRotationSupplier.get()));

          Logger.recordOutput("DriveCommands/joystickDriveCommandedChassisVelocities", frc.lib.MathKinematics.fromFieldRelative(fieldRelativeSpeeds, getAllianceAdjustedRotation()));
          m_drive.runVelocity(
              frc.lib.MathKinematics.fromFieldRelative(fieldRelativeSpeeds, getAllianceAdjustedRotation()));
          watchdog.end("joystickDrive");
        },
        m_drive);
  }

  public Command straightDrive() {
    return Commands.run(() -> m_drive.runVelocity(new ChassisVelocities(0.25, 0, 0)), m_drive);
  }

  private Command snakeDrive() {
    final Watchdawg watchdog = new Watchdawg(DriveCommands.class);
    return Commands.run(
        () -> {
          watchdog.start();
          final PIDController headingController = new PIDController(100, 0, 0);
          final boolean snakeDriveActive = !(Math.abs(m_driveRotationSupplier.get()) > 0);

          ChassisVelocities fieldRelativeSpeeds;
          if (snakeDriveActive) {
            headingController.enableContinuousInput(-Math.PI, Math.PI);

            fieldRelativeSpeeds = new ChassisVelocities(
                m_driveForwardSupplier.get()
                    * Constants.kMaxLinearSpeed.in(MetersPerSecond)
                    * Constants.kLinearSpeedMultiplier,
                m_driveLeftSupplier.get()
                    * Constants.kMaxLinearSpeed.in(MetersPerSecond)
                    * Constants.kLinearSpeedMultiplier,
                0);

            Angle headingAngle = Radians.of(
                Math.atan2(fieldRelativeSpeeds.vy, fieldRelativeSpeeds.vx) + Math.PI);

            if (Math.abs(fieldRelativeSpeeds.vy) > 0.1
                || Math.abs(fieldRelativeSpeeds.vx) > 0.1) {
              fieldRelativeSpeeds.omega = headingController.calculate(
                  m_drive.getPose().getRotation().getRadians(), headingAngle.in(Radians));
            }
          } else {
            fieldRelativeSpeeds = new ChassisVelocities(
                m_driveForwardSupplier.get()
                    * Constants.kMaxLinearSpeed.in(MetersPerSecond)
                    * Constants.kLinearSpeedMultiplier,
                m_driveLeftSupplier.get()
                    * Constants.kMaxLinearSpeed.in(MetersPerSecond)
                    * Constants.kLinearSpeedMultiplier,
                Math.copySign(
                    m_driveRotationSupplier.get()
                        * m_driveRotationSupplier.get()
                        * Constants.kAngularMaxSpeed.in(RadiansPerSecond)
                        * Constants.kAngluarSpeedMultiplier,
                    m_driveRotationSupplier.get()));
          }

          m_drive.runVelocity(
              frc.lib.MathKinematics.fromFieldRelative(fieldRelativeSpeeds, getAllianceAdjustedRotation()));

          headingController.close();
          watchdog.end("snakeDrive");
        },
        m_drive);
  }

  protected Command hubOrbitDrive() {
    final PIDController radiusController = new PIDController(kOrbitRadiusKp.get(), 0, 0);
    final Watchdawg watchdog = new Watchdawg(DriveCommands.class);

    final double[] targetRadius = new double[1];

    return Commands.run(
        () -> {
          watchdog.start();

          if (Constants.kTuningMode) {
            radiusController.setP(kOrbitRadiusKp.get());
          }

          Translation2d hub = FieldConstants.getHubPosition2d();
          Translation2d hubToRobot = m_drive.getPose().getTranslation().minus(hub);
          double radius = hubToRobot.getNorm();

          if (radius < 1e-3) {
            m_drive.runVelocity(new ChassisVelocities());
            watchdog.end("hubOrbitDrive");
            return;
          }

          double shootingMultiplier = isShooting() ? 0.25 : 1.0;
          double maxSpeed = Constants.kMaxLinearSpeed.in(MetersPerSecond)
              * Constants.kLinearSpeedMultiplier * shootingMultiplier;

          Translation2d outward = hubToRobot.div(radius);
          Translation2d tangentLeft = outward.rotateBy(Rotation2d.CW_PI_2);

          double radialInput = m_driveForwardSupplier.get() * maxSpeed;
          targetRadius[0] = Math.clamp(
              targetRadius[0] + radialInput * kOrbitLoopPeriodSeconds,
              kMinOrbitRadius.in(Meters),
              kMaxOrbitRadius.in(Meters));

          double radialSpeed = radialInput + radiusController.calculate(radius, targetRadius[0]);
          double tangentialSpeed = m_driveLeftSupplier.get() * maxSpeed;

          Translation2d velocity = outward.times(radialSpeed).plus(tangentLeft.times(tangentialSpeed));

          ChassisVelocities fieldRelativeSpeeds = new ChassisVelocities(
              velocity.getX(),
              velocity.getY(),
              Math.copySign(
                  m_driveRotationSupplier.get()
                      * m_driveRotationSupplier.get()
                      * Constants.kAngularMaxSpeed.in(RadiansPerSecond)
                      * Constants.kAngluarSpeedMultiplier
                      * shootingMultiplier,
                  m_driveRotationSupplier.get()));

          Logger.recordOutput("DriveCommands/hubOrbit/radius", radius);
          Logger.recordOutput("DriveCommands/hubOrbit/targetRadius", targetRadius[0]);
          Logger.recordOutput("DriveCommands/hubOrbit/radiusError", targetRadius[0] - radius);
          Logger.recordOutput("DriveCommands/hubOrbit/commandedChassisVelocities", fieldRelativeSpeeds);

          m_drive.runVelocity(
              frc.lib.MathKinematics.fromFieldRelative(fieldRelativeSpeeds, m_drive.getPose().getRotation()));
          watchdog.end("hubOrbitDrive");
        },
        m_drive)
        .beforeStarting(() -> {

          targetRadius[0] = Math.clamp(
              m_drive.getPose().getTranslation().getDistance(FieldConstants.getHubPosition2d()),
              kMinOrbitRadius.in(Meters),
              kMaxOrbitRadius.in(Meters));
          radiusController.reset();
        })
        .withName("hubOrbitDrive");
  }

  protected Command driveCommand() {
    return Constants.kUseWeirdSnakeDrive
        ? snakeDrive()
        : joyStickDrive();
  }
}
