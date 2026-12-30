package frc.robot.sensors;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Angle;
import frc.lib.tuning.Dashboard;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.lib.Watchdawg;

public class VisionCalibration extends SubsystemBase {

  private static final double kMaxPairTimeSkewSeconds = 0.04;

  private static final double kStationarySpeedMetersPerSec = 0.05;
  private static final double kStationaryOmegaRadPerSec = 0.05;

  private static final double kCaptureSeconds = 2.0;

  private final Vision m_vision;
  private final Supplier<ChassisVelocities> m_robotRelativeSpeeds;
  private final Supplier<Angle> m_turretAngle;
  private final Watchdawg m_watchdog = new Watchdawg(VisionCalibration.class);

  private final Map<String, PairStats> m_pairStats = new HashMap<>();

  private final Map<String, Double> m_lastCountedTimestamp = new HashMap<>();

  private int m_stationId = 0;

  private int m_captureId = 0;

  private boolean m_captureActive = false;

  private final String m_turretCameraName;
  private final Transform3d m_robotToTurretPivot;
  private final Transform3d m_turretToCamera;

  public VisionCalibration(
      Vision vision,
      Supplier<ChassisVelocities> robotRelativeSpeeds,
      Supplier<Angle> turretAngle,
      String turretCameraName,
      Transform3d robotToTurretPivot,
      Transform3d turretToCamera) {
    m_vision = vision;
    m_robotRelativeSpeeds = robotRelativeSpeeds;
    m_turretAngle = turretAngle;
    m_turretCameraName = turretCameraName;
    m_robotToTurretPivot = robotToTurretPivot;
    m_turretToCamera = turretToCamera;

    Dashboard.putData("TuningModes/VisionCal/Capture", captureCommand());
    Dashboard.putData("TuningModes/VisionCal/NextStation", nextStationCommand());
    Dashboard.putData("TuningModes/VisionCal/ResetStations", resetStationsCommand());
    Dashboard.putData("TuningModes/VisionCal/ResetStatistics", resetStatisticsCommand());
  }

  @Override
  public void periodic() {
    m_watchdog.start();

    boolean stationary = isStationary();
    Logger.recordOutput("VisionCal/stationary", stationary);
    Logger.recordOutput("VisionCal/stationId", m_stationId);
    Logger.recordOutput("VisionCal/captureId", m_captureId);
    Logger.recordOutput("VisionCal/captureActive", m_captureActive);
    Logger.recordOutput("VisionCal/turretAngleDeg", m_turretAngle.get().in(Degrees));

    if (m_turretCameraName != null) {
      Logger.recordOutput("VisionCal/TurretModel/cameraName", m_turretCameraName);
      Logger.recordOutput("VisionCal/TurretModel/robotToTurretPivot",
          new Pose3d(m_robotToTurretPivot.getTranslation(), m_robotToTurretPivot.getRotation()));
      Logger.recordOutput("VisionCal/TurretModel/turretToCamera",
          new Pose3d(m_turretToCamera.getTranslation(), m_turretToCamera.getRotation()));
    }

    List<CameraSample> samples = collectSamples();
    Logger.recordOutput("VisionCal/camerasWithMultiTag", samples.size());

    for (int i = 0; i < samples.size(); i++) {
      for (int j = i + 1; j < samples.size(); j++) {
        logPair(samples.get(i), samples.get(j), stationary);
      }
    }

    m_watchdog.end("periodic");
  }

  private List<CameraSample> collectSamples() {
    List<CameraSample> samples = new ArrayList<>();
    for (Camera camera : m_vision.getCameras()) {
      Optional<Transform3d> fieldToCamera = camera.getLatestFieldToCamera();
      if (fieldToCamera.isEmpty()) {
        continue;
      }

      Transform3d fieldToRobot = fieldToCamera.get().plus(camera.getRobotToCamera().inverse());
      samples.add(
          new CameraSample(
              camera.getName(),
              camera.getLatestResultTimestamp(),
              new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation())));
    }
    return samples;
  }

  private void logPair(CameraSample a, CameraSample b, boolean stationary) {
    String key = a.name() + "-" + b.name();
    String root = "VisionCal/Pairs/" + key + "/";

    double skew = Math.abs(a.timestamp() - b.timestamp());
    Logger.recordOutput(root + "timeSkewSeconds", skew);
    if (skew > kMaxPairTimeSkewSeconds) {
      Logger.recordOutput(root + "fresh", false);
      return;
    }
    Logger.recordOutput(root + "fresh", true);

    Transform3d d = new Transform3d(a.robotPose(), b.robotPose());

    double dx = d.getMeasureX().in(Inches);
    double dy = d.getMeasureY().in(Inches);
    double dz = d.getMeasureZ().in(Inches);
    double norm = Meters.of(d.getTranslation().getNorm()).in(Inches);
    double roll = Math.toDegrees(d.getRotation().getX());
    double pitch = Math.toDegrees(d.getRotation().getY());
    double yaw = Math.toDegrees(d.getRotation().getZ());

    Logger.recordOutput(root + "dxInches", dx);
    Logger.recordOutput(root + "dyInches", dy);
    Logger.recordOutput(root + "dzInches", dz);
    Logger.recordOutput(root + "dTranslationNormInches", norm);
    Logger.recordOutput(root + "dRollDeg", roll);
    Logger.recordOutput(root + "dPitchDeg", pitch);
    Logger.recordOutput(root + "dYawDeg", yaw);

    Logger.recordOutput(root + "chassisSpeedMetersPerSec", translationalSpeed());

    if (!stationary || !isNewFrame(a) || !isNewFrame(b)) {
      return;
    }

    PairStats stats = m_pairStats.computeIfAbsent(key, k -> new PairStats());
    stats.add(dx, dy, dz, roll, pitch, yaw);
    stats.log(root);
  }

  private boolean isNewFrame(CameraSample sample) {
    Double last = m_lastCountedTimestamp.get(sample.name());
    if (last != null && last == sample.timestamp()) {
      return false;
    }
    m_lastCountedTimestamp.put(sample.name(), sample.timestamp());
    return true;
  }

  private double translationalSpeed() {
    ChassisVelocities speeds = m_robotRelativeSpeeds.get();
    return Math.hypot(speeds.vx, speeds.vy);
  }

  private boolean isStationary() {
    ChassisVelocities speeds = m_robotRelativeSpeeds.get();
    return translationalSpeed() < kStationarySpeedMetersPerSec
        && Math.abs(speeds.omega) < kStationaryOmegaRadPerSec;
  }

  public Command captureCommand() {
    return Commands.startEnd(() -> m_captureActive = true, () -> {
      m_captureActive = false;
      m_captureId++;
    })
        .withTimeout(Seconds.of(kCaptureSeconds))
        .ignoringDisable(true)
        .withName("VisionCalCapture");
  }

  public Command nextStationCommand() {
    return Commands.runOnce(() -> m_stationId++)
        .ignoringDisable(true)
        .withName("VisionCalNextStation");
  }

  public Command resetStationsCommand() {
    return Commands.runOnce(() -> {
      m_stationId = 0;
      m_captureId = 0;
      m_captureActive = false;
    }).ignoringDisable(true).withName("VisionCalResetStations");
  }

  public Command resetStatisticsCommand() {
    return Commands.runOnce(() -> {
      m_pairStats.clear();
      m_lastCountedTimestamp.clear();
    }).ignoringDisable(true).withName("VisionCalResetStatistics");
  }

  public int getStationId() {
    return m_stationId;
  }

  private record CameraSample(String name, double timestamp, Pose3d robotPose) {}

  private static class PairStats {
    private static final String[] kAxisNames = {
      "dxInches", "dyInches", "dzInches", "dRollDeg", "dPitchDeg", "dYawDeg"
    };

    private final double[] m_mean = new double[kAxisNames.length];
    private final double[] m_m2 = new double[kAxisNames.length];
    private int m_count = 0;

    void add(double... values) {
      m_count++;
      for (int i = 0; i < values.length; i++) {
        double delta = values[i] - m_mean[i];
        m_mean[i] += delta / m_count;
        m_m2[i] += delta * (values[i] - m_mean[i]);
      }
    }

    void log(String root) {
      Logger.recordOutput(root + "sampleCount", m_count);
      for (int i = 0; i < kAxisNames.length; i++) {
        Logger.recordOutput(root + "mean/" + kAxisNames[i], m_mean[i]);
        Logger.recordOutput(root + "stdDev/" + kAxisNames[i], stdDev(i));
      }

      Logger.recordOutput(
          root + "mean/dTranslationNormInches",
          Math.sqrt(m_mean[0] * m_mean[0] + m_mean[1] * m_mean[1] + m_mean[2] * m_mean[2]));
    }

    private double stdDev(int i) {
      return m_count < 2 ? 0.0 : Math.sqrt(m_m2[i] / (m_count - 1));
    }
  }
}
