package frc.robot.sensors;

import java.util.List;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;
import org.photonvision.simulation.VisionSystemSim;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.system.Timer;
import frc.lib.tuning.Dashboard;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import frc.lib.Watchdawg;
import frc.robot.LoopToggles;
import frc.robot.LoopToggles.LoopToggle;
import frc.robot.Robot;
import frc.robot.constants.FieldConstants;
import frc.robot.sensors.Camera.PoseObservation;

public class Vision extends SubsystemBase {
  private static final double kMaxDistanceFromFusedPose = 4.0;
  private static final double kVisionTimeoutSeconds = 1.0;

  private final List<Camera> m_cameras;
  private final Consumer<PoseObservation> m_addVisionMeasurement;
  private final Supplier<Pose2d> m_poseSupplier;
  private final Consumer<Pose2d> m_resetPoseConsumer;
  private VisionSystemSim m_visionSim;
  private final Watchdawg m_watchdog;
  private final LoopToggle m_loopEnabled = LoopToggles.create("Vision");
  private final TimeInterpolatableBuffer<Pose2d> m_acceptedObservations;

  private final TunableBoolean m_enableVisionObservations = Tunables.addBoolean(
      "Toggles/UseVisionObservations", true);

  private boolean m_hasVisionUpdate;
  private boolean m_hasAcceptedVisionUpdate;
  private double m_lastAcceptedVisionTimestamp = 0.0;
  private final Trigger m_hasVisionUpdateTrigger;
  private final Trigger m_hasAcceptedVisionUpdateTrigger;
  private final Trigger m_hasRecentAcceptedVisionTrigger;

  public Vision(
      Consumer<PoseObservation> addVisionMeasurement,
      Supplier<Pose2d> poseSupplier,
      Consumer<Pose2d> resetPoseConsumer,
      Camera... cameras) {
    m_cameras = List.of(cameras);
    m_addVisionMeasurement = addVisionMeasurement;
    m_poseSupplier = poseSupplier;
    m_resetPoseConsumer = resetPoseConsumer;

    m_acceptedObservations = TimeInterpolatableBuffer.createBuffer(0.1);

    if (Robot.isSimulation()) {
      m_visionSim = new VisionSystemSim("main");
      m_visionSim.addAprilTags(FieldConstants.kTagLayout);

    }

    m_hasVisionUpdateTrigger = new Trigger(this::hasVisionUpdate);
    m_hasAcceptedVisionUpdateTrigger = new Trigger(this::hasAcceptedVisionUpdate);
    m_hasRecentAcceptedVisionTrigger = new Trigger(this::hasRecentAcceptedVision);

    m_watchdog = new Watchdawg(getClass());

    Dashboard.putData("Commands/Vision/ResetRobotPoseToLatestVisionPose",
        resetRobotPoseToLatestVisionPoseCommand());
    Dashboard.putData("Commands/Vision/OdometryOnlyMode", odometryOnlyModeCommand());
  }

  @Override
  public void periodic() {
    if (!m_loopEnabled.get()) {
      return;
    }

    m_watchdog.start();

    Pose2d robotPose = m_poseSupplier.get();
    Pose3d robotPose3d = new Pose3d(robotPose);

    for (var camera : m_cameras) {
      camera.periodic();
      Logger.recordOutput("Vision/" + camera.getName() + "/cameraPose",
          robotPose3d.transformBy(camera.getRobotToCamera()));
    }

    List<PoseObservation> observations = m_cameras.stream().filter(c -> c.isEnabled())
        .flatMap(c -> c.getLatestObservations().stream()).sorted((a, b) -> Double.compare(a.timestamp(), b.timestamp()))
        .toList();

    Logger.recordOutput("Vision/observationsSize", observations.size());

    if (observations.isEmpty()) {
      m_hasVisionUpdate = false;
      m_hasAcceptedVisionUpdate = false;
    } else {
      m_hasVisionUpdate = true;
      m_hasAcceptedVisionUpdate = false;
      boolean poseTrusted = hasRecentAcceptedVision();

      for (var observation : observations) {
        Logger.recordOutput("Vision/" + observation.cameraName() + "/observedRobotPose", observation.pose());
        double distFromFused = robotPose.getTranslation()
            .getDistance(observation.pose().toPose2d().getTranslation());
        Logger.recordOutput("Vision/" + observation.cameraName() + "/distFromFusedPose", distFromFused);

        m_acceptedObservations.addSample(observation.timestamp(), observation.pose().toPose2d());
        m_hasAcceptedVisionUpdate = true;
        m_lastAcceptedVisionTimestamp = Timer.getTimestamp();

        if (m_enableVisionObservations.get()) {
          m_addVisionMeasurement.accept(observation);
        }
      }
    }

    Logger.recordOutput("Vision/visionObservationsEnabled", areVisionObservationsEnabled());
    Logger.recordOutput("Vision/hasVisionUpdate", m_hasVisionUpdate);
    Logger.recordOutput("Vision/hasAcceptedVisionUpdate", m_hasAcceptedVisionUpdate);
    Logger.recordOutput("Vision/hasRecentAcceptedVision", hasRecentAcceptedVision());
		Logger.recordOutput("Vision/arePipelinesReady", areAllPipelinesReady());

    m_watchdog.end("periodic");
  }

  public List<Camera> getCameras() {
    return m_cameras;
  }

  public Optional<Pose2d> getPoseAtTime(double time) {
    return m_acceptedObservations.getSample(time);
  }

  @Override
  public void simulationPeriodic() {
    if (!m_loopEnabled.get()) {
      return;
    }

    m_visionSim.update(m_poseSupplier.get());
  }

  public boolean hasVisionUpdate() {
    return m_hasVisionUpdate;
  }

  public Trigger getHasVisionUpdateTrigger() {
    return m_hasVisionUpdateTrigger;
  }

  public boolean hasAcceptedVisionUpdate() {
    return m_hasAcceptedVisionUpdate;
  }

  public Trigger getHasAcceptedVisionUpdateTrigger() {
    return m_hasAcceptedVisionUpdateTrigger;
  }

  public boolean hasRecentAcceptedVision() {
    return Timer.getTimestamp() - m_lastAcceptedVisionTimestamp < kVisionTimeoutSeconds;
  }

  public Trigger getHasRecentAcceptedVisionTrigger() {
    return m_hasRecentAcceptedVisionTrigger;
  }

  private void resetRobotPoseToVision() {
    Pose2d latestAcceptedObservationPose = m_acceptedObservations.getInternalBuffer().lastEntry().getValue();
    m_resetPoseConsumer.accept(latestAcceptedObservationPose);
  }

  public Command resetRobotPoseToLatestVisionPoseCommand() {
    return Commands.runOnce(this::resetRobotPoseToVision);
  }

  public boolean areVisionObservationsEnabled() {
    return m_enableVisionObservations.get();
  }

  public void setVisionObservationsEnabled(boolean enabled) {
    m_enableVisionObservations.set(enabled);
  }

  public Command odometryOnlyModeCommand() {
    return Commands.startEnd(
        () -> setVisionObservationsEnabled(false),
        () -> setVisionObservationsEnabled(true))
        .ignoringDisable(true)
        .withName("OdometryOnlyMode");
  }

	public boolean areAllPipelinesReady() {
		return m_cameras.stream().allMatch(c -> c.getCamera().getPipelineIndex() == 0);
	}

	public void setPipelinesToIndex(int index) {
			m_cameras.forEach(c -> c.getCamera().setPipelineIndex(index));
	}
}
