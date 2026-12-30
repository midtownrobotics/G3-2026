package org.photonvision.simulation;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.stream.Collectors;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.RotatedRect;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonTargetSortMode;
import org.photonvision.common.networktables.NTTopicSet;
import org.photonvision.estimation.CameraTargetRelation;
import org.photonvision.estimation.OpenCVHelp;
import org.photonvision.estimation.RotTrlTransform3d;
import org.photonvision.estimation.TargetModel;
import org.photonvision.estimation.VisionEstimation;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.PnpResult;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.system.RobotController;
import org.wpilib.util.Pair;
import org.wpilib.util.PixelFormat;
import org.wpilib.util.WPIUtilJNI;
import org.wpilib.vision.camera.CvSource;
import org.wpilib.vision.camera.OpenCvLoader;
import org.wpilib.vision.camera.VideoSource.ConnectionStrategy;
import org.wpilib.vision.stream.CameraServer;

@SuppressWarnings("unused")
public class PhotonCameraSim implements AutoCloseable {
    private final PhotonCamera cam;

    @SuppressWarnings("doclint")
    protected NTTopicSet ts = new NTTopicSet();

    private long heartbeatCounter = 1;

    public final SimCameraProperties prop;

    private long nextNTEntryTime = WPIUtilJNI.now();

    private double maxSightRangeMeters = Double.MAX_VALUE;
    private static final double kDefaultMinAreaPx = 100;
    private double minTargetAreaPercent;
    private PhotonTargetSortMode sortMode = PhotonTargetSortMode.Largest;

    private final Field tagLayout;

    private final CvSource videoSimRaw;
    private final Mat videoSimFrameRaw = new Mat();
    private boolean videoSimRawEnabled = true;
    private boolean videoSimWireframeEnabled = false;
    private double videoSimWireframeResolution = 0.1;
    private final CvSource videoSimProcessed;
    private final Mat videoSimFrameProcessed = new Mat();
    private boolean videoSimProcEnabled = true;

    static {
        OpenCvLoader.forceStaticLoad();
    }

    @Override
    public void close() {
        videoSimRaw.close();
        videoSimFrameRaw.release();
        videoSimProcessed.close();
        videoSimFrameProcessed.release();
    }

    public PhotonCameraSim(PhotonCamera camera) {
        this(camera, SimCameraProperties.PERFECT_90DEG());
    }

    public PhotonCameraSim(PhotonCamera camera, SimCameraProperties prop) {
        this(camera, prop, Field.loadField(Fields.DEFAULT_FIELD));
    }

    public PhotonCameraSim(PhotonCamera camera, SimCameraProperties prop, Field tagLayout) {
        this.cam = camera;
        this.prop = prop;
        this.tagLayout = tagLayout;
        setMinTargetAreaPixels(kDefaultMinAreaPx);

        videoSimRaw =
                CameraServer.putVideo(camera.getName() + "-raw", prop.getResWidth(), prop.getResHeight());
        videoSimRaw.setPixelFormat(PixelFormat.GRAY);
        videoSimProcessed =
                CameraServer.putVideo(
                        camera.getName() + "-processed", prop.getResWidth(), prop.getResHeight());

        ts.removeEntries();
        ts.subTable = camera.getCameraTable();
        ts.updateEntries();
    }

    public PhotonCameraSim(
            PhotonCamera camera,
            SimCameraProperties prop,
            double minTargetAreaPercent,
            double maxSightRangeMeters) {
        this(camera, prop, Field.loadField(Fields.DEFAULT_FIELD));
        this.minTargetAreaPercent = minTargetAreaPercent;
        this.maxSightRangeMeters = maxSightRangeMeters;
    }

    public PhotonCameraSim(
            PhotonCamera camera,
            SimCameraProperties prop,
            double minTargetAreaPercent,
            double maxSightRangeMeters,
            Field tagLayout) {
        this(camera, prop, tagLayout);
        this.minTargetAreaPercent = minTargetAreaPercent;
        this.maxSightRangeMeters = maxSightRangeMeters;
    }

    public PhotonCamera getCamera() {
        return cam;
    }

    public double getMinTargetAreaPercent() {
        return minTargetAreaPercent;
    }

    public double getMinTargetAreaPixels() {
        return minTargetAreaPercent / 100.0 * prop.getResArea();
    }

    public double getMaxSightRangeMeters() {
        return maxSightRangeMeters;
    }

    public PhotonTargetSortMode getTargetSortMode() {
        return sortMode;
    }

    public CvSource getVideoSimRaw() {
        return videoSimRaw;
    }

    public Mat getVideoSimFrameRaw() {
        return videoSimFrameRaw;
    }

    public boolean canSeeTargetPose(Pose3d camPose, VisionTargetSim target) {
        var rel = new CameraTargetRelation(camPose, target.getPose());

        return (

        (Math.abs(rel.camToTargYaw.getDegrees()) < prop.getHorizFOV().getDegrees() / 2)
                && (Math.abs(rel.camToTargPitch.getDegrees()) < prop.getVertFOV().getDegrees() / 2)
                && (!target.getModel().isPlanar
                        || Math.abs(rel.targToCamAngle.getDegrees())
                                < 90)
                && (rel.camToTarg.getTranslation().getNorm() <= maxSightRangeMeters));
    }

    public boolean canSeeCorners(Point[] points) {
        for (var point : points) {
            if (Math.clamp(point.x, 0, prop.getResWidth()) != point.x
                    || Math.clamp(point.y, 0, prop.getResHeight()) != point.y) {
                return false;
            }
        }
        return true;
    }

    public Optional<Long> consumeNextEntryTime() {

        long now = WPIUtilJNI.now();
        long timestamp = -1;
        int iter = 0;

        while (now >= nextNTEntryTime) {
            timestamp = nextNTEntryTime;
            long frameTime = (long) (prop.estMsUntilNextFrame() * 1e6);
            nextNTEntryTime += frameTime;

            if (iter++ > 50) {
                timestamp = now;
                nextNTEntryTime = now + frameTime;
                break;
            }
        }

        if (timestamp >= 0) return Optional.of(timestamp);

        else return Optional.empty();
    }

    public void setMinTargetAreaPercent(double areaPercent) {
        this.minTargetAreaPercent = areaPercent;
    }

    public void setMinTargetAreaPixels(double areaPx) {
        this.minTargetAreaPercent = areaPx / prop.getResArea() * 100;
    }

    public void setMaxSightRange(double rangeMeters) {
        this.maxSightRangeMeters = rangeMeters;
    }

    public void setTargetSortMode(PhotonTargetSortMode sortMode) {
        if (sortMode != null) this.sortMode = sortMode;
    }

    public void enableRawStream(boolean enabled) {
        videoSimRawEnabled = enabled;
    }

    public void enableDrawWireframe(boolean enabled) {
        videoSimWireframeEnabled = enabled;
    }

    public void setWireframeResolution(double resolution) {
        videoSimWireframeResolution = resolution;
    }

    public void enableProcessedStream(boolean enabled) {
        videoSimProcEnabled = enabled;
    }

    public PhotonPipelineResult process(
            double latencyMillis, Pose3d cameraPose, List<VisionTargetSim> targets) {

        targets = new ArrayList<>(targets);
        targets.sort(
                (t1, t2) -> {
                    double dist1 = t1.getPose().getTranslation().getDistance(cameraPose.getTranslation());
                    double dist2 = t2.getPose().getTranslation().getDistance(cameraPose.getTranslation());
                    if (dist1 == dist2) return 0;
                    return dist1 < dist2 ? 1 : -1;
                });

        var visibleTgts = new ArrayList<Pair<VisionTargetSim, Point[]>>();

        var detectableTgts = new ArrayList<PhotonTrackedTarget>();

        var camRt = RotTrlTransform3d.makeRelativeTo(cameraPose);

        VideoSimUtil.updateVideoProp(videoSimRaw, prop);
        VideoSimUtil.updateVideoProp(videoSimProcessed, prop);
        Size videoFrameSize = new Size(prop.getResWidth(), prop.getResHeight());
        Mat.zeros(videoFrameSize, CvType.CV_8UC1).assignTo(videoSimFrameRaw);

        for (var tgt : targets) {
            if (detectableTgts.size() >= 50) {
                break;
            }

            if (!canSeeTargetPose(cameraPose, tgt)) continue;

            var fieldCorners = tgt.getFieldVertices();
            if (tgt.getModel().isSpherical) {
                var model = tgt.getModel();

                fieldCorners =
                        model.getFieldVertices(
                                TargetModel.getOrientedPose(
                                        tgt.getPose().getTranslation(), cameraPose.getTranslation()));
            }

            var imagePoints =
                    OpenCVHelp.projectPoints(prop.getIntrinsics(), prop.getDistCoeffs(), camRt, fieldCorners);

            if (tgt.getModel().isSpherical) {
                var center = OpenCVHelp.avgPoint(imagePoints);
                int l = 0, t, b, r = 0;

                for (int i = 1; i < 4; i++) {
                    if (imagePoints[i].x < imagePoints[l].x) l = i;
                }
                var lc = imagePoints[l];

                double[] angles = new double[4];
                t = (l + 1) % 4;
                b = (l + 1) % 4;
                for (int i = 0; i < 4; i++) {
                    if (i == l) continue;
                    var ic = imagePoints[i];
                    angles[i] = Math.atan2(lc.y - ic.y, ic.x - lc.x);
                    if (angles[i] >= angles[t]) t = i;
                    if (angles[i] <= angles[b]) b = i;
                }
                for (int i = 0; i < 4; i++) {
                    if (i != t && i != l && i != b) r = i;
                }

                var rect =
                        new RotatedRect(
                                new Point(center.x, center.y),
                                new Size(imagePoints[r].x - lc.x, imagePoints[b].y - imagePoints[t].y),
                                Math.toDegrees(-angles[r]));

                Point[] points = new Point[4];
                rect.points(points);
                imagePoints = points;
            }

            visibleTgts.add(new Pair<>(tgt, imagePoints));

            var noisyTargetCorners = prop.estPixelNoise(imagePoints);

            var minAreaRect = OpenCVHelp.getMinAreaRect(noisyTargetCorners);
            Point[] minAreaRectPts = new Point[4];
            minAreaRect.points(minAreaRectPts);

            var centerPt = minAreaRect.center;
            var centerRot = prop.getPixelRot(centerPt);

            double areaPercent = prop.getContourAreaPercent(noisyTargetCorners);

            if (!(canSeeCorners(noisyTargetCorners) && areaPercent >= minTargetAreaPercent)) continue;

            var pnpSim = new PnpResult();
            if (tgt.fiducialID >= 0 && tgt.getFieldVertices().size() == 4) {
                pnpSim =
                        OpenCVHelp.solvePNP_SQUARE(
                                        prop.getIntrinsics(),
                                        prop.getDistCoeffs(),
                                        tgt.getModel().vertices,
                                        noisyTargetCorners)
                                .get();
            }

            int classId = tgt.objDetClassId;
            float conf = tgt.objDetConf;
            if (classId >= 0 && conf < 0) {

                conf = (float) Math.clamp(Math.sqrt(areaPercent / 100.0) * 2.0, 0.0, 1.0);
            }

            detectableTgts.add(
                    new PhotonTrackedTarget(
                            -Math.toDegrees(centerRot.getZ()),
                            -Math.toDegrees(centerRot.getY()),
                            areaPercent,
                            Math.toDegrees(centerRot.getX()),
                            tgt.fiducialID,
                            classId,
                            conf,
                            pnpSim.best,
                            pnpSim.alt,
                            pnpSim.ambiguity,
                            OpenCVHelp.pointsToCorners(minAreaRectPts),
                            OpenCVHelp.pointsToCorners(noisyTargetCorners)));
        }

        if (videoSimRawEnabled) {

            if (videoSimWireframeEnabled) {
                VideoSimUtil.drawFieldWireframe(
                        camRt,
                        prop,
                        videoSimWireframeResolution,
                        1.5,
                        new Scalar(80),
                        6,
                        1,
                        new Scalar(30),
                        videoSimFrameRaw);
            }

            for (var pair : visibleTgts) {
                var tgt = pair.getFirst();
                var corn = pair.getSecond();

                if (tgt.fiducialID >= 0) {
                    VideoSimUtil.warp36h11TagImage(tgt.fiducialID, corn, true, videoSimFrameRaw);
                } else if (!tgt.getModel().isSpherical) {
                    var contour = corn;
                    if (!tgt.getModel()
                            .isPlanar) {
                        contour = OpenCVHelp.getConvexHull(contour);
                    }
                    VideoSimUtil.drawPoly(contour, -1, new Scalar(255), true, videoSimFrameRaw);
                } else {
                    VideoSimUtil.drawInscribedEllipse(corn, new Scalar(255), videoSimFrameRaw);
                }
            }
            videoSimRaw.putFrame(videoSimFrameRaw);
        } else videoSimRaw.setConnectionStrategy(ConnectionStrategy.FORCE_CLOSE);

        if (videoSimProcEnabled) {
            Imgproc.cvtColor(videoSimFrameRaw, videoSimFrameProcessed, Imgproc.COLOR_GRAY2BGR);
            Imgproc.drawMarker(
                    videoSimFrameProcessed,
                    new Point(prop.getResWidth() / 2.0, prop.getResHeight() / 2.0),
                    new Scalar(0, 255, 0),
                    Imgproc.MARKER_CROSS,
                    (int) VideoSimUtil.getScaledThickness(15, videoSimFrameProcessed),
                    (int) VideoSimUtil.getScaledThickness(1, videoSimFrameProcessed),
                    Imgproc.LINE_AA);
            for (var tgt : detectableTgts) {
                if (tgt.getFiducialId() >= 0) {
                    VideoSimUtil.drawTagDetection(
                            tgt.getFiducialId(),
                            OpenCVHelp.cornersToPoints(tgt.getDetectedCorners()),
                            videoSimFrameProcessed);
                } else {

                    Imgproc.rectangle(
                            videoSimFrameProcessed,
                            OpenCVHelp.getBoundingRect(OpenCVHelp.cornersToPoints(tgt.getDetectedCorners())),
                            new Scalar(0, 0, 255),
                            (int) VideoSimUtil.getScaledThickness(1, videoSimFrameProcessed),
                            Imgproc.LINE_AA);

                    VideoSimUtil.drawPoly(
                            OpenCVHelp.cornersToPoints(tgt.getMinAreaRectCorners()),
                            (int) VideoSimUtil.getScaledThickness(1, videoSimFrameProcessed),
                            new Scalar(255, 30, 30),
                            true,
                            videoSimFrameProcessed);
                }
            }
            videoSimProcessed.putFrame(videoSimFrameProcessed);
        } else videoSimProcessed.setConnectionStrategy(ConnectionStrategy.FORCE_CLOSE);

        Optional<MultiTargetPNPResult> multitagResult = Optional.empty();

        var visibleLayoutTags = VisionEstimation.getVisibleLayoutTags(detectableTgts, tagLayout);
        if (visibleLayoutTags.size() > 1) {
            List<Short> usedIDs =
                    visibleLayoutTags.stream()
                            .map(t -> (short) t.getID())
                            .sorted()
                            .collect(Collectors.toList());
            var pnpResult =
                    VisionEstimation.estimateCamPosePNP(
                            prop.getIntrinsics(),
                            prop.getDistCoeffs(),
                            detectableTgts,
                            tagLayout,
                            TargetModel.kAprilTag36h11);

            if (pnpResult.isPresent()) {
                multitagResult = Optional.of(new MultiTargetPNPResult(pnpResult.get(), usedIDs));
            }
        }

        if (sortMode != null) {
            detectableTgts.sort(sortMode.getComparator());
        }

        long nowNanos = RobotController.getMonotonicTime();
        var ret =
                new PhotonPipelineResult(
                        heartbeatCounter,
                        nowNanos - (long) (latencyMillis * 1e6),
                        nowNanos,

                        1_000_000L + (long) ((Math.random() - 0.5) * 50_000),
                        detectableTgts,
                        multitagResult);
        return ret;
    }

    public void submitProcessedFrame(PhotonPipelineResult result) {
        submitProcessedFrame(result, WPIUtilJNI.now());
    }

    public void submitProcessedFrame(PhotonPipelineResult result, long receiveTimestamp) {
        ts.latencyMillisEntry.set(result.metadata.getLatencyMillis(), receiveTimestamp);

        ts.resultPublisher.set(result, 1024);

        boolean hasTargets = result.hasTargets();
        ts.hasTargetEntry.set(hasTargets, receiveTimestamp);
        if (!hasTargets) {
            ts.targetPitchEntry.set(0.0, receiveTimestamp);
            ts.targetYawEntry.set(0.0, receiveTimestamp);
            ts.targetAreaEntry.set(0.0, receiveTimestamp);
            ts.targetPoseEntry.set(new Transform3d(), receiveTimestamp);
            ts.targetSkewEntry.set(0.0, receiveTimestamp);
        } else {
            var bestTarget = result.getBestTarget();

            ts.targetPitchEntry.set(bestTarget.getPitch(), receiveTimestamp);
            ts.targetYawEntry.set(bestTarget.getYaw(), receiveTimestamp);
            ts.targetAreaEntry.set(bestTarget.getArea(), receiveTimestamp);
            ts.targetSkewEntry.set(bestTarget.getSkew(), receiveTimestamp);

            var transform = bestTarget.getBestCameraToTarget();
            ts.targetPoseEntry.set(transform, receiveTimestamp);
        }

        ts.cameraIntrinsicsPublisher.set(prop.getIntrinsics().getData(), receiveTimestamp);
        ts.cameraDistortionPublisher.set(prop.getDistCoeffs().getData(), receiveTimestamp);

        ts.heartbeatPublisher.set(heartbeatCounter, receiveTimestamp);
        heartbeatCounter += 1;
    }
}
