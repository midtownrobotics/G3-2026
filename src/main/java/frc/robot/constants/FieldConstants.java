package frc.robot.constants;

import static org.wpilib.units.Units.Meters;

import java.io.IOException;

import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.shape.Rectangle2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Distance;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.Alliance;
import org.wpilib.system.Filesystem;
import frc.lib.GeometryUtil;

public class FieldConstants {
  public static final Distance kFieldLength = Meters.of(16.54);
  public static final Distance kFieldWidth = Meters.of(8.07);
  public static final Pose2d kRedAllianceRightSide = new Pose2d(kFieldLength, kFieldWidth, Rotation2d.PI);
  public static final Pose3d kRedAllianceRightSide3d = new Pose3d(kRedAllianceRightSide);
  public static final Field kTagLayout = loadCompetitionField();

  private static Field loadCompetitionField() {
    Field field = Fields.FRC_2026_REBUILT_WELDED.loadField();
    field.setOrigin(Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
    return field;
  }

  private static final TunableBoolean kTagWallMode = Tunables.addBoolean("Toggles/TagWallMode", false);

  private static final Alert kTagWallLayoutAlert = new Alert(
      "Tag wall layout (deploy/apriltag/tagwall.json) failed to load; falling back to the field layout.",
      Level.HIGH);

  private static final Field kTagWallLayout = loadTagWallLayout();

  private static Field loadTagWallLayout() {
    try {
      return frc.lib.vision.FieldLayouts.loadLegacy(
          Filesystem.getDeployDirectory().toPath().resolve("apriltag/tagwall.json"));
    } catch (IOException e) {
      org.wpilib.driverstation.DriverStationErrors.reportError("Failed to load tagwall.json: " + e.getMessage(), false);
      return kTagLayout;
    }
  }

  public static Field getActiveTagLayout() {
    if (kTagWallMode.get()) {
      kTagWallLayoutAlert.set(kTagWallLayout == kTagLayout);
      return kTagWallLayout;
    }
    kTagWallLayoutAlert.set(false);
    return kTagLayout;
  }

  public static boolean isTagWallModeEnabled() {
    return kTagWallMode.get();
  }

  public static final Translation2d kAllianceZoneOffset = new Translation2d(4.03, 8.07);

  private static Translation3d kHubPosition = new Translation3d(4.6256194, 4.0346376, 1.8);

  public static final Rectangle2d kBlueAllianceZone = new Rectangle2d(new Translation2d(0.0, 0.0), kAllianceZoneOffset);
  public static final Rectangle2d kRedAllianceZone = new Rectangle2d(
      kRedAllianceRightSide.getTranslation(),
      kRedAllianceRightSide.getTranslation().minus(kAllianceZoneOffset));

  public static Rectangle2d getAllianceZone(Alliance alliance) {
    if (alliance == Alliance.BLUE) {
      return kBlueAllianceZone;
    } else {
      return kRedAllianceZone;
    }
  }

  public static Translation2d getHubPosition2d() {
    return GeometryUtil.flip(kHubPosition.toTranslation2d());
  }

  public static final Distance kHubFaceRadius = Meters.of(0.6035);

  private static final double kRobotCenterToBumperFace = Constants.kRobotLengthWithBumpers.in(Meters) / 2.0;

  public static Pose2d getHubZeroPose() {

    double x = kHubPosition.getX() - kHubFaceRadius.in(Meters) - kRobotCenterToBumperFace;

    return GeometryUtil.flip(new Pose2d(x, kHubPosition.getY(), Rotation2d.PI));
  }

  public static Pose2d getHubFarSideZeroPose() {
    double x = kHubPosition.getX() + kHubFaceRadius.in(Meters) + kRobotCenterToBumperFace;

    return GeometryUtil.flip(new Pose2d(x, kHubPosition.getY(), Rotation2d.ZERO));
  }
}
