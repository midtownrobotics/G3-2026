package choreo.util;

import static choreo.util.FieldDimensions.FIELD_LENGTH;
import static choreo.util.FieldDimensions.FIELD_WIDTH;

import choreo.trajectory.DifferentialSample;
import choreo.trajectory.SwerveSample;
import java.util.Optional;
import java.util.function.Supplier;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

public class ChoreoAllianceFlipUtil {

  public abstract static class Flipper {

    protected Flipper() {}

    static class MirroredX extends Flipper {
      public MirroredX(double fieldLength, double fieldWidth) {
        super(fieldLength, fieldWidth);
      }

      public double flipX(double x) {
        return getFieldLength() - x;
      }

      public double flipY(double y) {
        return y;
      }

      public double flipHeading(double heading) {
        return Math.PI - heading;
      }

      public Rotation2d flip(Rotation2d rotation) {
        return new Rotation2d(-rotation.getCos(), rotation.getSin());
      }

      public SwerveSample flip(SwerveSample sample) {
        return new SwerveSample(
            sample.t,
            flipX(sample.x),
            flipY(sample.y),
            flipHeading(sample.heading),
            -sample.vx,
            sample.vy,
            -sample.omega,
            -sample.ax,
            sample.ay,
            -sample.alpha,

            new double[] {
              -sample.moduleForcesX()[1],
              -sample.moduleForcesX()[0],
              -sample.moduleForcesX()[3],
              -sample.moduleForcesX()[2]
            },

            new double[] {
              sample.moduleForcesY()[1],
              sample.moduleForcesY()[0],
              sample.moduleForcesY()[3],
              sample.moduleForcesY()[2]
            });
      }

      public DifferentialSample flip(DifferentialSample sample) {
        return new DifferentialSample(
            sample.t,
            flipX(sample.x),
            flipY(sample.y),
            flipHeading(sample.heading),
            sample.vr,
            sample.vl,
            -sample.omega,
            sample.ar,
            sample.al,
            -sample.alpha,
            sample.fr,
            sample.fl);
      }
    }

    public static MirroredX mirroredX(double fieldLength, double fieldWidth) {
      return new MirroredX(fieldLength, fieldWidth);
    }

    static class MirroredY extends Flipper {
      public MirroredY(double fieldLength, double fieldWidth) {
        super(fieldLength, fieldWidth);
      }

      public double flipX(double x) {
        return x;
      }

      public double flipY(double y) {
        return getFieldWidth() - y;
      }

      public double flipHeading(double heading) {
        return -heading;
      }

      public Rotation2d flip(Rotation2d rotation) {
        return new Rotation2d(rotation.getCos(), -rotation.getSin());
      }

      @Override
      public SwerveSample flip(SwerveSample sample) {
        return new SwerveSample(
            sample.t,
            flipX(sample.x),
            flipY(sample.y),
            flipHeading(sample.heading),
            sample.vx,
            -sample.vy,
            -sample.omega,
            sample.ax,
            -sample.ay,
            -sample.alpha,

            new double[] {
              sample.moduleForcesX()[1],
              sample.moduleForcesX()[0],
              sample.moduleForcesX()[3],
              sample.moduleForcesX()[2]
            },

            new double[] {
              -sample.moduleForcesY()[1],
              -sample.moduleForcesY()[0],
              -sample.moduleForcesY()[3],
              -sample.moduleForcesY()[2]
            });
      }

      @Override
      public DifferentialSample flip(DifferentialSample sample) {
        return new DifferentialSample(
            sample.t,
            flipX(sample.x),
            flipY(sample.y),
            flipHeading(sample.heading),
            sample.vr,
            sample.vl,
            -sample.omega,
            sample.ar,
            sample.al,
            -sample.alpha,
            sample.fr,
            sample.fl);
      }
    }

    public static MirroredY mirroredY(double fieldLength, double fieldWidth) {
      return new MirroredY(fieldLength, fieldWidth);
    }

    static class RotatedAround extends Flipper {
      public RotatedAround(double fieldLength, double fieldWidth) {
        super(fieldLength, fieldWidth);
        this.mirrorX = mirroredX(fieldLength, fieldWidth);
        this.mirrorY = mirroredY(fieldLength, fieldWidth);
      }

      MirroredX mirrorX = mirroredX(getFieldLength(), getFieldWidth());
      MirroredY mirrorY = mirroredY(getFieldLength(), getFieldWidth());

      public double flipX(double x) {
        return mirrorX.flipX(mirrorY.flipX(x));
      }

      public double flipY(double y) {
        return mirrorX.flipY(mirrorY.flipY(y));
      }

      public double flipHeading(double heading) {
        return mirrorX.flipHeading(mirrorY.flipHeading(heading));
      }

      public Rotation2d flip(Rotation2d rotation) {
        return new Rotation2d(-rotation.getCos(), -rotation.getSin());
      }

      @Override
      public SwerveSample flip(SwerveSample sample) {
        return new SwerveSample(
            sample.t,
            flipX(sample.x),
            flipY(sample.y),
            flipHeading(sample.heading),
            -sample.vx,
            -sample.vy,
            sample.omega,
            -sample.ax,
            -sample.ay,
            sample.alpha,
            new double[] {
              -sample.moduleForcesX()[0],
              -sample.moduleForcesX()[1],
              -sample.moduleForcesX()[2],
              -sample.moduleForcesX()[3]
            },
            new double[] {
              -sample.moduleForcesY()[0],
              -sample.moduleForcesY()[1],
              -sample.moduleForcesY()[2],
              -sample.moduleForcesY()[3]
            });
      }

      @Override
      public DifferentialSample flip(DifferentialSample sample) {
        return new DifferentialSample(
            sample.t,
            flipX(sample.x),
            flipY(sample.y),
            flipHeading(sample.heading),
            sample.vl,
            sample.vr,
            sample.omega,
            sample.al,
            sample.ar,
            sample.alpha,
            sample.fl,
            sample.fr);
      }
    }
    ;

    public static RotatedAround rotatedAround(double fieldLength, double fieldWidth) {
      return new RotatedAround(fieldLength, fieldWidth);
    }

    double fieldLength;
    double fieldWidth;

    public Flipper(double fieldLength, double fieldWidth) {
      this.fieldLength = fieldLength;
      this.fieldWidth = fieldWidth;
    }

    public double getFieldLength() {
      return fieldLength;
    }

    public double getFieldWidth() {
      return fieldWidth;
    }

    public abstract double flipX(double x);

    public abstract double flipY(double y);

    public abstract double flipHeading(double heading);

    public abstract Rotation2d flip(Rotation2d rotation);

    public abstract SwerveSample flip(SwerveSample sample);

    public abstract DifferentialSample flip(DifferentialSample sample);

    public Translation2d flip(Translation2d translation) {
      return new Translation2d(flipX(translation.getX()), flipY(translation.getY()));
    }

    public Pose2d flip(Pose2d pose) {
      return new Pose2d(flip(pose.getTranslation()), flip(pose.getRotation()));
    }

    public Translation3d flip(Translation3d translation) {
      return new Translation3d(
          flipX(translation.getX()), flipY(translation.getY()), translation.getZ());
    }

    public Rotation3d flip(Rotation3d rotation) {
      return new Rotation3d(
          rotation.getX(), rotation.getY(), flip(rotation.toRotation2d()).getRadians());
    }

    public Pose3d flip(Pose3d pose) {
      return new Pose3d(flip(pose.getTranslation()), flip(pose.getRotation()));
    }

    public static Flipper FRC_CURRENT = rotatedAround(FIELD_LENGTH, FIELD_WIDTH);
  }

  private static Flipper activeAllianceFlip;
  private static Flipper activeMirrorX;
  private static Flipper activeMirrorY;
  private static Flipper activeRotateAround;

  static {
    setFlipper(Flipper.FRC_CURRENT);
  }

  private ChoreoAllianceFlipUtil() {}

  public static Flipper getFlipper() {
    return activeAllianceFlip;
  }

  public static Flipper getMirrorX() {
    return activeMirrorX;
  }

  public static Flipper getMirrorY() {
    return activeMirrorY;
  }

  public static Flipper getRotateAround() {
    return activeRotateAround;
  }

  public static boolean shouldFlip() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }

  public static void setFlipper(Flipper flipper) {
    activeAllianceFlip = flipper;
    activeMirrorX = Flipper.mirroredX(flipper.getFieldLength(), flipper.getFieldWidth());
    activeMirrorY = Flipper.mirroredY(flipper.getFieldLength(), flipper.getFieldWidth());
    activeRotateAround = Flipper.rotatedAround(flipper.getFieldLength(), flipper.getFieldWidth());
  }

  public static double flipX(double x) {
    return activeAllianceFlip.flipX(x);
  }

  public static double flipY(double y) {
    return activeAllianceFlip.flipY(y);
  }

  public static double flipHeading(double heading) {
    return activeAllianceFlip.flipHeading(heading);
  }

  public static Translation2d flip(Translation2d translation) {
    return activeAllianceFlip.flip(translation);
  }

  public static Rotation2d flip(Rotation2d rotation) {
    return activeAllianceFlip.flip(rotation);
  }

  public static Pose2d flip(Pose2d pose) {
    return activeAllianceFlip.flip(pose);
  }

  public static Translation3d flip(Translation3d translation) {
    return activeAllianceFlip.flip(translation);
  }

  public static Rotation3d flip(Rotation3d rotation) {
    return activeAllianceFlip.flip(rotation);
  }

  public static Pose3d flip(Pose3d pose) {
    return activeAllianceFlip.flip(pose);
  }

  public static SwerveSample flip(SwerveSample sample) {
    return activeAllianceFlip.flip(sample);
  }

  public static DifferentialSample flip(DifferentialSample sample) {
    return activeAllianceFlip.flip(sample);
  }

  public static Supplier<Optional<Pose2d>> optionalFlippedPose2d(
      Optional<Pose2d> poseOpt, Supplier<Optional<Alliance>> allianceOpt, boolean doFlip) {
    if (poseOpt.isEmpty()) {
      return () -> Optional.empty();
    }
    Optional<Pose2d> flippedPose = poseOpt.map(ChoreoAllianceFlipUtil::flip);

    return () ->
        doFlip
            ? allianceOpt.get().flatMap(ally -> ally == Alliance.RED ? flippedPose : poseOpt)
            : poseOpt;
  }

  public static Supplier<Optional<Translation2d>> optionalFlippedTranslation2d(
      Optional<Translation2d> translationOpt,
      Supplier<Optional<Alliance>> allianceOpt,
      boolean doFlip) {
    if (translationOpt.isEmpty()) {
      return () -> Optional.empty();
    }
    Optional<Translation2d> flippedTranslation = translationOpt.map(ChoreoAllianceFlipUtil::flip);

    return () ->
        doFlip
            ? allianceOpt
                .get()
                .flatMap(ally -> ally == Alliance.RED ? flippedTranslation : translationOpt)
            : translationOpt;
  }
}
