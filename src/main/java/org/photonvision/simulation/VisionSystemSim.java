package org.photonvision.simulation;

import java.util.ArrayList;
import java.util.Collection;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import org.photonvision.PhotonCamera;
import org.photonvision.estimation.TargetModel;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

public class VisionSystemSim {
    private final Map<String, PhotonCameraSim> camSimMap = new HashMap<>();
    private static final double kBufferLengthSeconds = 1.5;

    private final Map<PhotonCameraSim, TimeInterpolatableBuffer<Pose3d>> camTrfMap = new HashMap<>();

    private final TimeInterpolatableBuffer<Pose3d> robotPoseBuffer =
            TimeInterpolatableBuffer.createBuffer(kBufferLengthSeconds);

    private final Map<String, Set<VisionTargetSim>> targetSets = new HashMap<>();

    private final Field2d dbgField;

    private final String tableName;

    private final Transform3d kEmptyTrf = new Transform3d();

    public VisionSystemSim(String visionSystemName) {
        dbgField = new Field2d();
        tableName = "VisionSystemSim-" + visionSystemName;
    }

    public Optional<PhotonCameraSim> getCameraSim(String name) {
        return Optional.ofNullable(camSimMap.get(name));
    }

    public Collection<PhotonCameraSim> getCameraSims() {
        return camSimMap.values();
    }

    public void addCamera(PhotonCameraSim cameraSim, Transform3d robotToCamera) {
        var existing = camSimMap.putIfAbsent(cameraSim.getCamera().getName(), cameraSim);
        if (existing == null) {
            camTrfMap.put(cameraSim, TimeInterpolatableBuffer.createBuffer(kBufferLengthSeconds));
            camTrfMap
                    .get(cameraSim)
                    .addSample(Timer.getMonotonicTimestamp(), new Pose3d().plus(robotToCamera));
        }
    }

    public void clearCameras() {
        camSimMap.clear();
        camTrfMap.clear();
    }

    public boolean removeCamera(PhotonCameraSim cameraSim) {
        @SuppressWarnings("resource")
        boolean success = camSimMap.remove(cameraSim.getCamera().getName()) != null;
        camTrfMap.remove(cameraSim);
        return success;
    }

    public Optional<Transform3d> getRobotToCamera(PhotonCameraSim cameraSim) {
        return getRobotToCamera(cameraSim, Timer.getMonotonicTimestamp());
    }

    public Optional<Transform3d> getRobotToCamera(PhotonCameraSim cameraSim, double timeSeconds) {
        var trfBuffer = camTrfMap.get(cameraSim);
        if (trfBuffer == null) return Optional.empty();
        var sample = trfBuffer.getSample(timeSeconds);
        if (sample.isEmpty()) return Optional.empty();
        return Optional.of(new Transform3d(new Pose3d(), sample.orElse(new Pose3d())));
    }

    public Optional<Pose3d> getCameraPose(PhotonCameraSim cameraSim) {
        return getCameraPose(cameraSim, Timer.getMonotonicTimestamp());
    }

    public Optional<Pose3d> getCameraPose(PhotonCameraSim cameraSim, double timeSeconds) {
        var robotToCamera = getRobotToCamera(cameraSim, timeSeconds);
        return robotToCamera.map(transform3d -> getRobotPose(timeSeconds).plus(transform3d));
    }

    public boolean adjustCamera(PhotonCameraSim cameraSim, Transform3d robotToCamera) {
        var trfBuffer = camTrfMap.get(cameraSim);
        if (trfBuffer == null) return false;
        trfBuffer.addSample(Timer.getMonotonicTimestamp(), new Pose3d().plus(robotToCamera));
        return true;
    }

    public void resetCameraTransforms() {
        for (var cam : camTrfMap.keySet()) resetCameraTransforms(cam);
    }

    public boolean resetCameraTransforms(PhotonCameraSim cameraSim) {
        double now = Timer.getMonotonicTimestamp();
        var trfBuffer = camTrfMap.get(cameraSim);
        if (trfBuffer == null) return false;
        var lastTrf = new Transform3d(new Pose3d(), trfBuffer.getSample(now).orElse(new Pose3d()));
        trfBuffer.clear();
        adjustCamera(cameraSim, lastTrf);
        return true;
    }

    public Set<VisionTargetSim> getVisionTargets() {
        var all = new HashSet<VisionTargetSim>();
        for (var entry : targetSets.entrySet()) {
            all.addAll(entry.getValue());
        }
        return all;
    }

    public Set<VisionTargetSim> getVisionTargets(String type) {
        return targetSets.get(type);
    }

    public void addVisionTargets(VisionTargetSim... targets) {
        addVisionTargets("targets", targets);
    }

    public void addAprilTags(Field tagLayout) {
        for (FieldTag tag : tagLayout.getTags()) {
            addVisionTargets(
                    "apriltag",
                    new VisionTargetSim(
                            tagLayout.getTagPose(tag.getID()).get(),
                            TargetModel.kAprilTag36h11,
                            tag.getID()));
        }
    }

    public void addVisionTargets(String type, VisionTargetSim... targets) {
        targetSets.computeIfAbsent(type, k -> new HashSet<>());
        for (var tgt : targets) {
            targetSets.get(type).add(tgt);
        }
    }

    public void clearVisionTargets() {
        targetSets.clear();
    }

    public void clearAprilTags() {
        removeVisionTargets("apriltag");
    }

    public Set<VisionTargetSim> removeVisionTargets(String type) {
        return targetSets.remove(type);
    }

    public Set<VisionTargetSim> removeVisionTargets(VisionTargetSim... targets) {
        var removeList = List.of(targets);
        var removedSet = new HashSet<VisionTargetSim>();
        for (var entry : targetSets.entrySet()) {
            entry
                    .getValue()
                    .removeIf(
                            t -> {
                                if (removeList.contains(t)) {
                                    removedSet.add(t);
                                    return true;
                                } else return false;
                            });
        }
        return removedSet;
    }

    public Pose3d getRobotPose() {
        return getRobotPose(Timer.getMonotonicTimestamp());
    }

    public Pose3d getRobotPose(double timestamp) {
        return robotPoseBuffer.getSample(timestamp).orElse(new Pose3d());
    }

    public void resetRobotPose(Pose2d robotPose) {
        resetRobotPose(new Pose3d(robotPose));
    }

    public void resetRobotPose(Pose3d robotPose) {
        robotPoseBuffer.clear();
        robotPoseBuffer.addSample(Timer.getMonotonicTimestamp(), robotPose);
    }

    public Field2d getDebugField() {
        return dbgField;
    }

    public void update(Pose2d robotPoseMeters) {
        update(new Pose3d(robotPoseMeters));
    }

    public void update(Pose3d robotPoseMeters) {
        var targetTypes = targetSets.entrySet();

        targetTypes.forEach(
                entry ->
                        dbgField
                                .getObject(entry.getKey())
                                .setPoses(entry.getValue().stream().map(t -> t.getPose().toPose2d()).toList()));

        if (robotPoseMeters == null) {

            Telemetry.log(tableName + "/Sim Field", dbgField);
            return;
        }

        double now = Timer.getMonotonicTimestamp();
        robotPoseBuffer.addSample(now, robotPoseMeters);
        dbgField.setRobotPose(robotPoseMeters.toPose2d());

        var allTargets = new ArrayList<VisionTargetSim>();
        targetTypes.forEach((entry) -> allTargets.addAll(entry.getValue()));
        var visTgtPoses2d = new ArrayList<Pose2d>();
        var cameraPoses2d = new ArrayList<Pose2d>();
        boolean processed = false;

        for (var camSim : camSimMap.values()) {

            var optTimestamp = camSim.consumeNextEntryTime();
            if (optTimestamp.isEmpty()) continue;
            else processed = true;

            long timestampNT = optTimestamp.get();

            double latencyMillis = camSim.prop.estLatencyMs();

            double timestampCapture = timestampNT / 1e9 - latencyMillis / 1e3;

            Pose3d lateRobotPose = getRobotPose(timestampCapture);
            Pose3d lateCameraPose = lateRobotPose.plus(getRobotToCamera(camSim, timestampCapture).get());
            cameraPoses2d.add(lateCameraPose.toPose2d());

            var camResult = camSim.process(latencyMillis, lateCameraPose, allTargets);

            camSim.submitProcessedFrame(camResult, timestampNT);

            for (var target : camResult.getTargets()) {
                var trf = target.getBestCameraToTarget();
                if (trf.equals(kEmptyTrf)) continue;
                visTgtPoses2d.add(lateCameraPose.transformBy(trf).toPose2d());
            }
        }
        if (processed) dbgField.getObject("visibleTargetPoses").setPoses(visTgtPoses2d);
        if (!cameraPoses2d.isEmpty()) dbgField.getObject("cameras").setPoses(cameraPoses2d);

        Telemetry.log(tableName + "/Sim Field", dbgField);
    }
}
