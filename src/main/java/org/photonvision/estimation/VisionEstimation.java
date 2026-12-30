package org.photonvision.estimation;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.stream.Collectors;
import org.ejml.simple.SimpleMatrix;
import org.opencv.core.Point;
import org.photonvision.jni.ConstrainedSolvepnpJni;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.PnpResult;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.*;
import org.wpilib.math.util.Nat;
import org.wpilib.vision.camera.OpenCvLoader;

public class VisionEstimation {
    private VisionEstimation() {}

    public static List<FieldTag> getVisibleLayoutTags(
            List<PhotonTrackedTarget> visTags, Field tagLayout) {
        return visTags.stream()
                .map(
                        t -> {
                            int id = t.getFiducialId();
                            var maybePose = tagLayout.getTagPose(id);
                            return maybePose.map(pose3d -> new FieldTag(id, pose3d)).orElse(null);
                        })
                .filter(Objects::nonNull)
                .collect(Collectors.toList());
    }

    public static Optional<PnpResult> estimateCamPosePNP(
            Matrix<N3, N3> cameraMatrix,
            Matrix<N8, N1> distCoeffs,
            List<PhotonTrackedTarget> visTags,
            Field tagLayout,
            TargetModel tagModel) {
        if (tagLayout == null
                || visTags == null
                || tagLayout.getTags().isEmpty()
                || visTags.isEmpty()) {
            return Optional.empty();
        }

        var corners = new ArrayList<TargetCorner>();
        var knownTags = new ArrayList<FieldTag>();

        for (var tgt : visTags) {
            int id = tgt.getFiducialId();
            tagLayout
                    .getTagPose(id)
                    .ifPresent(
                            pose -> {
                                knownTags.add(new FieldTag(id, pose));
                                corners.addAll(tgt.getDetectedCorners());
                            });
        }
        if (knownTags.isEmpty() || corners.isEmpty() || corners.size() % 4 != 0) {
            return Optional.empty();
        }
        OpenCvLoader.forceStaticLoad();

        Point[] points = OpenCVHelp.cornersToPoints(corners);

        if (knownTags.size() == 1) {
            var camToTag =
                    OpenCVHelp.solvePNP_SQUARE(cameraMatrix, distCoeffs, tagModel.vertices, points);
            if (!camToTag.isPresent()) return Optional.empty();
            var bestPose = knownTags.get(0).getPose().transformBy(camToTag.get().best.inverse());
            var altPose = new Pose3d();
            if (camToTag.get().ambiguity != 0)
                altPose = knownTags.get(0).getPose().transformBy(camToTag.get().alt.inverse());

            var o = new Pose3d();
            return Optional.of(
                    new PnpResult(
                            new Transform3d(o, bestPose),
                            new Transform3d(o, altPose),
                            camToTag.get().ambiguity,
                            camToTag.get().bestReprojErr,
                            camToTag.get().altReprojErr));
        }

        else {
            var objectTrls = new ArrayList<Translation3d>();
            for (var tag : knownTags) objectTrls.addAll(tagModel.getFieldVertices(tag.getPose()));
            var camToOrigin = OpenCVHelp.solvePNP_SQPNP(cameraMatrix, distCoeffs, objectTrls, points);
            if (camToOrigin.isEmpty()) return Optional.empty();
            return Optional.of(
                    new PnpResult(
                            camToOrigin.get().best.inverse(),
                            camToOrigin.get().alt.inverse(),
                            camToOrigin.get().ambiguity,
                            camToOrigin.get().bestReprojErr,
                            camToOrigin.get().altReprojErr));
        }
    }

    public static Optional<PnpResult> estimateRobotPoseConstrainedSolvepnp(
            Matrix<N3, N3> cameraMatrix,
            Matrix<N8, N1> distCoeffs,
            List<PhotonTrackedTarget> visTags,
            Transform3d robot2camera,
            Pose3d robotPoseSeed,
            Field tagLayout,
            TargetModel tagModel,
            boolean headingFree,
            Rotation2d gyroθ,
            double gyroErrorScaleFac) {
        if (tagLayout == null
                || visTags == null
                || tagLayout.getTags().isEmpty()
                || visTags.isEmpty()) {
            return Optional.empty();
        }

        var corners = new ArrayList<TargetCorner>();
        var knownTags = new ArrayList<FieldTag>();

        for (var tgt : visTags) {
            int id = tgt.getFiducialId();
            tagLayout
                    .getTagPose(id)
                    .ifPresent(
                            pose -> {
                                knownTags.add(new FieldTag(id, pose));
                                corners.addAll(tgt.getDetectedCorners());
                            });
        }
        if (knownTags.isEmpty() || corners.isEmpty() || corners.size() % 4 != 0) {
            return Optional.empty();
        }
        OpenCvLoader.forceStaticLoad();

        Point[] points = OpenCVHelp.cornersToPoints(corners);

        points = OpenCVHelp.undistortPoints(cameraMatrix, distCoeffs, points);

        var robot2cameraBase =
                MatBuilder.fill(Nat.N4(), Nat.N4(), 0, 0, 1, 0, -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 0, 1);
        var robotToCamera = robot2camera.toMatrix().times(robot2cameraBase);

        var point_observations = new SimpleMatrix(2, points.length);
        for (int i = 0; i < points.length; i++) {
            point_observations.set(0, i, points[i].x);
            point_observations.set(1, i, points[i].y);
        }

        var objectTrls = new ArrayList<Translation3d>();
        for (var tag : knownTags) objectTrls.addAll(tagModel.getFieldVertices(tag.getPose()));
        var field2points = new SimpleMatrix(4, points.length);
        for (int i = 0; i < objectTrls.size(); i++) {
            field2points.set(0, i, objectTrls.get(i).getX());
            field2points.set(1, i, objectTrls.get(i).getY());
            field2points.set(2, i, objectTrls.get(i).getZ());
            field2points.set(3, i, 1);
        }

        double[] cameraCal = {
            cameraMatrix.get(0, 0),
            cameraMatrix.get(1, 1),
            cameraMatrix.get(0, 2),
            cameraMatrix.get(1, 2),
        };

        var guess2 = robotPoseSeed.toPose2d();

        var ret =
                ConstrainedSolvepnpJni.do_optimization(
                        headingFree,
                        knownTags.size(),
                        cameraCal,
                        robotToCamera.getData(),
                        new double[] {
                            guess2.getX(), guess2.getY(), guess2.getRotation().getRadians(),
                        },
                        field2points.getDDRM().getData(),
                        point_observations.getDDRM().getData(),
                        gyroθ.getRadians(),
                        gyroErrorScaleFac);

        if (ret == null) {
            return Optional.empty();
        } else {
            var pnpresult = new PnpResult();
            pnpresult.best = new Transform3d(new Transform2d(ret[0], ret[1], new Rotation2d(ret[2])));
            return Optional.of(pnpresult);
        }
    }
}
