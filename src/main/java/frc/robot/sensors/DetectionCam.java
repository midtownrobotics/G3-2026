package frc.robot.sensors;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;

import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import java.util.List;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.targeting.PhotonPipelineResult;

public class DetectionCam {
  private PhotonCamera m_camera;

  private static final Angle kFuelCamFovHorizontal = Degrees.of(70.0);
  private static final Angle kFuelCamFovVertical = Degrees.of(44);
  public static final Distance kFuelDiameter = Meters.of(0.150114);
  public static final double kFocalLengthPixels = 500.0;
  private final Alert m_fuelDetectedOutsideOfBounds =
      new Alert("Fuel Detected Outside Of Bounds", Level.MEDIUM);
  private final Alert m_connectionAlert =
      new Alert("Detection camera is not connected", Level.MEDIUM);

  public record DetectionResult(double[] targetX, double[] targetY) {}

  public DetectionCam(String name) {
    m_camera = new PhotonCamera(name);
  }

  public void periodic() {
    m_connectionAlert.set(!m_camera.isConnected());
  }

  public PhotonCamera getCamera() {
    return m_camera;
  }

  public PhotonCameraSim getSimCamera() {
    SimCameraProperties properties = new SimCameraProperties();
    return new PhotonCameraSim(this.getCamera(), properties);
  }

  public PhotonPipelineResult getLatestResult() {
    return m_camera.getLatestResult();
  }

  public List<DetectionResult> getLatestDetectionResults() {
    var results =
        m_camera.getAllUnreadResults().stream()
            .map((result) -> new DetectionResult(getFuelsX(result), getFuelsY(result)))
            .toList();

    return results;
  }

  private double[] getFuelsX(PhotonPipelineResult result) {
    return result.getTargets().stream()
        .mapToDouble(
            (target) -> {
              Angle yaw = Degrees.of(target.getYaw());
              double normalizedX = yaw.div(kFuelCamFovHorizontal.div(2.0)).in(Units.Value);
              m_fuelDetectedOutsideOfBounds.set(normalizedX > 1.0 || normalizedX < -1.0);
              return Math.max(-1.0, Math.min(1.0, normalizedX));
            })
        .toArray();
  }

  private double[] getFuelsY(PhotonPipelineResult result) {
    return result.getTargets().stream()
        .mapToDouble(
            (target) -> {
              Angle yaw = Degrees.of(target.getPitch());
              double normalizedY = yaw.div(kFuelCamFovVertical.div(2.0)).in(Units.Value);
              m_fuelDetectedOutsideOfBounds.set(normalizedY > 1.0 || normalizedY < -1.0);
              return Math.max(-1.0, Math.min(1.0, normalizedY));
            })
        .toArray();
  }

  public boolean hasTargets() {
    PhotonPipelineResult result = m_camera.getLatestResult();
    return result.hasTargets();
  }
}
