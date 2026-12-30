package BLine;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public class FlippingUtil {

  public static FieldSymmetry symmetryType = FieldSymmetry.kRotational;

  public static double fieldSizeX = 16.54;

  public static double fieldSizeY = 8.07;

  public enum FieldSymmetry {

    kRotational,

    kMirrored
  }

  public static Translation2d flipFieldPosition(Translation2d pos) {
    return switch (symmetryType) {
      case kMirrored -> new Translation2d(fieldSizeX - pos.getX(), pos.getY());
      case kRotational -> new Translation2d(fieldSizeX - pos.getX(), fieldSizeY - pos.getY());
    };
  }

  public static Rotation2d flipFieldRotation(Rotation2d rotation) {
    return switch (symmetryType) {
      case kMirrored -> Rotation2d.PI.minus(rotation);
      case kRotational -> rotation.minus(Rotation2d.PI);
    };
  }

  public static Pose2d flipFieldPose(Pose2d pose) {
    return new Pose2d(
        flipFieldPosition(pose.getTranslation()), flipFieldRotation(pose.getRotation()));
  }

  public static Translation2d mirrorFieldPosition(Translation2d pos) {
    return new Translation2d(pos.getX(), fieldSizeY - pos.getY());
  }

  public static Rotation2d mirrorFieldRotation(Rotation2d rotation) {
    return Rotation2d.fromRadians(-rotation.getRadians());
  }

  public static Pose2d mirrorFieldPose(Pose2d pose) {
    return new Pose2d(
        mirrorFieldPosition(pose.getTranslation()), mirrorFieldRotation(pose.getRotation()));
  }

  public static ChassisVelocities flipFieldSpeeds(ChassisVelocities fieldSpeeds) {
    return switch (symmetryType) {
      case kMirrored -> new ChassisVelocities(
          -fieldSpeeds.vx,
          fieldSpeeds.vy,
          -fieldSpeeds.omega);
      case kRotational -> new ChassisVelocities(
          -fieldSpeeds.vx,
          -fieldSpeeds.vy,
          fieldSpeeds.omega);
    };
  }

  public static double[] flipFeedforwards(double[] feedforwards) {
    return switch (symmetryType) {
      case kMirrored -> {
        if (feedforwards.length == 4) {
          yield new double[] { feedforwards[1], feedforwards[0], feedforwards[3], feedforwards[2] };
        } else if (feedforwards.length == 2) {
          yield new double[] { feedforwards[1], feedforwards[0] };
        }
        yield feedforwards;
      }
      case kRotational -> feedforwards;
    };
  }

  public static double[] flipFeedforwardXs(double[] feedforwardXs) {
    return flipFeedforwards(feedforwardXs);
  }

  public static double[] flipFeedforwardYs(double[] feedforwardYs) {
    var flippedFeedforwardYs = flipFeedforwards(feedforwardYs);
    return switch (symmetryType) {
      case kMirrored -> {

        for (int i = 0; i < flippedFeedforwardYs.length; ++i) {
          flippedFeedforwardYs[i] *= -1;
        }
        yield flippedFeedforwardYs;
      }
      case kRotational -> flippedFeedforwardYs;
    };
  }
}
