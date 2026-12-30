package org.photonvision;

import java.util.List;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.math.geometry.Pose3d;

public class EstimatedRobotPose {

    public final Pose3d estimatedPose;

    public final double timestampSeconds;

    public final List<PhotonTrackedTarget> targetsUsed;

    public final PoseStrategy strategy;

    public EstimatedRobotPose(
            Pose3d estimatedPose, double timestampSeconds, List<PhotonTrackedTarget> targetsUsed) {
        this.estimatedPose = estimatedPose;
        this.timestampSeconds = timestampSeconds;
        this.targetsUsed = targetsUsed;
        this.strategy = null;
    }

    public EstimatedRobotPose(
            Pose3d estimatedPose,
            double timestampSeconds,
            List<PhotonTrackedTarget> targetsUsed,
            PoseStrategy strategy) {
        this.estimatedPose = estimatedPose;
        this.timestampSeconds = timestampSeconds;
        this.targetsUsed = targetsUsed;
        this.strategy = strategy;
    }
}
