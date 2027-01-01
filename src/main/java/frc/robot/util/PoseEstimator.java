package frc.robot.util;

import static org.wpilib.units.Units.Meters;

import java.util.NoSuchElementException;
import java.util.Optional;

import org.littletonrobotics.junction.Logger;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.util.Nat;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import frc.robot.constants.Constants;
import frc.robot.constants.FieldConstants;
import lombok.Getter;

public class PoseEstimator {
  private static final double kPoseBufferSizeSec = 2.0;
  private static final Matrix<N3, N1> kOdometryStdDevs = new Matrix<>(VecBuilder.fill(1, 1, 0.2));

  @Getter
  private Pose2d odometryPose = Pose2d.ZERO;
  @Getter
  private Pose2d estimatedPose = Pose2d.ZERO;

  private final TimeInterpolatableBuffer<Pose2d> poseBuffer = TimeInterpolatableBuffer.createBuffer(kPoseBufferSizeSec);
  private final Matrix<N3, N1> qStdDevs = new Matrix<>(Nat.N3(), Nat.N1());

  private final TunableBoolean m_tiltCompensationEnabled = Tunables.addBoolean(
      "Toggles/OdometryTiltCompensation", false);

	private static TunableBoolean m_wallClampEnabled = Tunables.addBoolean(
      "Toggles/WallClamp", true);

  private final SwerveDriveKinematics kinematics;
  private SwerveModulePosition[] lastWheelPositions = new SwerveModulePosition[] {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
  };
  private Rotation2d gyroOffset = Rotation2d.ZERO;

  public PoseEstimator(SwerveDriveKinematics kinematics) {
    this.kinematics = kinematics;
    for (int i = 0; i < 3; ++i) {
      qStdDevs.set(i, 0, Math.pow(kOdometryStdDevs.get(i, 0), 2));
    }
  }

  public void resetPose(Rotation2d gyroRotation, SwerveModulePosition[] wheelPositions, Pose2d pose) {
    gyroOffset = pose.getRotation().minus(gyroRotation);
    estimatedPose = pose;
    odometryPose = pose;
    lastWheelPositions = wheelPositions;
    poseBuffer.clear();
  }

  public Rotation2d getRotation() {
    return estimatedPose.getRotation();
  }

  public void addOdometryObservation(OdometryObservation observation) {

    double tiltScale = 1.0;

    if (m_tiltCompensationEnabled.get() && observation.pitch().isPresent() && observation.roll().isPresent()) {
      double cosProduct = observation.pitch().get().getCos()
          * observation.roll().get().getCos();
      double tiltDegrees = Math.abs(Math.toDegrees(Math.acos(cosProduct)));
      tiltScale = Math.clamp(1.0 - (tiltDegrees / 25.0), 0.0, 1.0);
    }

    Twist2d twist = kinematics.toTwist2d(lastWheelPositions, observation.wheelPositions());
    twist = new Twist2d(twist.dx * tiltScale, twist.dy * tiltScale, twist.dtheta * tiltScale);
    lastWheelPositions = observation.wheelPositions();
    Pose2d lastOdometryPose = odometryPose;
    odometryPose = odometryPose.transformBy(twist.exp());

    observation.yaw().ifPresent(gyroAngle -> {
      Rotation2d angle = gyroAngle.plus(gyroOffset);
      odometryPose = new Pose2d(odometryPose.getTranslation(), angle);
    });

		Logger.recordOutput("PoseEstimator/odometryPose", odometryPose);

    poseBuffer.addSample(observation.timestamp(), odometryPose);

    Twist2d finalTwist = new org.wpilib.math.geometry.Transform2d(lastOdometryPose, odometryPose).log();
    estimatedPose = estimatedPose.transformBy(finalTwist.exp());

		if (m_wallClampEnabled.get()) {
			estimatedPose = clampPose2dToFieldBounds(estimatedPose);
		}
  }

  private static Pose2d clampPose2dToFieldBounds(Pose2d pose) {

    double cosTheta = Math.abs(pose.getRotation().getCos());
    double sinTheta = Math.abs(pose.getRotation().getSin());
    double robotLength = Constants.kRobotLengthWithBumpers.in(Meters);
    double robotWidth = Constants.kRobotWidthWithBumpers.in(Meters);

    double offsetX = (robotLength * cosTheta + robotWidth * sinTheta) / 2.0;
    double offsetY = (robotLength * sinTheta + robotWidth * cosTheta) / 2.0;

			return new Pose2d(
        new Translation2d(
            Math.clamp(pose.getX(), offsetX, FieldConstants.kFieldLength.in(Meters) - offsetX),
            Math.clamp(pose.getY(), offsetY, FieldConstants.kFieldWidth.in(Meters) - offsetY)),
        pose.getRotation());
  }

  public void addVisionObservation(VisionObservation observation) {

    try {
      if (poseBuffer.getInternalBuffer().lastKey() - kPoseBufferSizeSec > observation.timestamp()) {
        return;
      }
    } catch (NoSuchElementException ex) {
      return;
    }

    var sample = poseBuffer.getSample(observation.timestamp());
    if (sample.isEmpty()) {
      return;
    }

    var sampleToOdometryTransform = new Transform2d(sample.get(), odometryPose);
    var odometryToSampleTransform = new Transform2d(odometryPose, sample.get());

    Pose2d estimateAtTime = estimatedPose.plus(odometryToSampleTransform);

    var r = new double[3];
    for (int i = 0; i < 3; ++i) {
      r[i] = observation.stdDevs().get(i, 0) * observation.stdDevs().get(i, 0);
    }

    Matrix<N3, N3> visionK = new Matrix<>(Nat.N3(), Nat.N3());
    for (int row = 0; row < 3; ++row) {
      double stdDev = qStdDevs.get(row, 0);
      if (stdDev == 0.0) {
        visionK.set(row, row, 0.0);
      } else {
        visionK.set(row, row, stdDev / (stdDev + Math.sqrt(stdDev * r[row])));
      }
    }

    Transform2d transform = new Transform2d(estimateAtTime, observation.visionPose().toPose2d());

    var kTimesTransform = visionK.times(
        VecBuilder.fill(
            transform.getX(), transform.getY(), transform.getRotation().getRadians()));
    Transform2d scaledTransform = new Transform2d(
        kTimesTransform.get(0, 0),
        kTimesTransform.get(1, 0),
        Rotation2d.fromRadians(kTimesTransform.get(2, 0)));

		estimatedPose = estimateAtTime.plus(scaledTransform).plus(sampleToOdometryTransform);

    if (m_wallClampEnabled.get()) {
			estimatedPose = clampPose2dToFieldBounds(estimatedPose);
		}
  }

  public Optional<Pose2d> getEstimatedPoseAtTimestamp(double timestamp) {
    var oldOdometryPose = poseBuffer.getSample(timestamp);
    if (oldOdometryPose.isEmpty()) {
      return Optional.empty();
    }
    return Optional.of(
        getEstimatedPose()
            .transformBy(new Transform2d(getOdometryPose(), oldOdometryPose.get())));
  }

  public record OdometryObservation(
      double timestamp,
      SwerveModulePosition[] wheelPositions,
      Optional<Rotation2d> pitch,
      Optional<Rotation2d> roll,
      Optional<Rotation2d> yaw) {
  }

  public record VisionObservation(
      double timestamp,
      Pose3d visionPose,
      Matrix<N3, N1> stdDevs) {
  }
}
