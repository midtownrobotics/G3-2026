package org.photonvision.estimation;

import java.util.ArrayList;
import java.util.List;
import java.util.stream.Collectors;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;


public class TargetModel {

    public final List<Translation3d> vertices;

    public final boolean isPlanar;

    public final boolean isSpherical;

    public static final TargetModel kAprilTag16h5 =
            new TargetModel(org.wpilib.units.Units.Inches.of(6).in(org.wpilib.units.Units.Meters), org.wpilib.units.Units.Inches.of(6).in(org.wpilib.units.Units.Meters));

    public static final TargetModel kAprilTag36h11 =
            new TargetModel(org.wpilib.units.Units.Inches.of(6.5).in(org.wpilib.units.Units.Meters), org.wpilib.units.Units.Inches.of(6.5).in(org.wpilib.units.Units.Meters));

    public TargetModel(double widthMeters, double heightMeters) {
        this.vertices =
                List.of(

                        new Translation3d(0, -widthMeters / 2.0, -heightMeters / 2.0),
                        new Translation3d(0, widthMeters / 2.0, -heightMeters / 2.0),
                        new Translation3d(0, widthMeters / 2.0, heightMeters / 2.0),
                        new Translation3d(0, -widthMeters / 2.0, heightMeters / 2.0));
        this.isPlanar = true;
        this.isSpherical = false;
    }

    public TargetModel(double lengthMeters, double widthMeters, double heightMeters) {
        this(
                List.of(
                        new Translation3d(lengthMeters / 2.0, -widthMeters / 2.0, -heightMeters / 2.0),
                        new Translation3d(lengthMeters / 2.0, widthMeters / 2.0, -heightMeters / 2.0),
                        new Translation3d(lengthMeters / 2.0, widthMeters / 2.0, heightMeters / 2.0),
                        new Translation3d(lengthMeters / 2.0, -widthMeters / 2.0, heightMeters / 2.0),
                        new Translation3d(-lengthMeters / 2.0, -widthMeters / 2.0, heightMeters / 2.0),
                        new Translation3d(-lengthMeters / 2.0, widthMeters / 2.0, heightMeters / 2.0),
                        new Translation3d(-lengthMeters / 2.0, widthMeters / 2.0, -heightMeters / 2.0),
                        new Translation3d(-lengthMeters / 2.0, -widthMeters / 2.0, -heightMeters / 2.0)));
    }

    public TargetModel(double diameterMeters) {
        double radius = diameterMeters / 2.0;
        this.vertices =
                List.of(
                        new Translation3d(0, -radius, 0),
                        new Translation3d(0, 0, -radius),
                        new Translation3d(0, radius, 0),
                        new Translation3d(0, 0, radius));
        this.isPlanar = false;
        this.isSpherical = true;
    }

    public TargetModel(List<Translation3d> vertices) {
        this.isSpherical = false;
        if (vertices == null || vertices.size() <= 2) {
            vertices = new ArrayList<>();
            this.isPlanar = false;
        } else {
            boolean cornersPlanar = true;
            for (Translation3d corner : vertices) {
                if (corner.getX() != 0) cornersPlanar = false;
            }
            this.isPlanar = cornersPlanar;
        }
        this.vertices = vertices;
    }

    public List<Translation3d> getFieldVertices(Pose3d targetPose) {
        var basisChange = new RotTrlTransform3d(targetPose.getRotation(), targetPose.getTranslation());
        return vertices.stream().map(basisChange::apply).collect(Collectors.toList());
    }

    public static Pose3d getOrientedPose(Translation3d tgtTrl, Translation3d cameraTrl) {
        var relCam = cameraTrl.minus(tgtTrl);
        var orientToCam =
                new Rotation3d(
                        0,
                        new Rotation2d(Math.hypot(relCam.getX(), relCam.getY()), -relCam.getZ()).getRadians(),
                        new Rotation2d(relCam.getX(), relCam.getY()).getRadians());
        return new Pose3d(tgtTrl, orientToCam);
    }

    @Override
    public boolean equals(Object obj) {
        return this == obj
                && obj instanceof TargetModel o
                && vertices.equals(o.vertices)
                && isPlanar == o.isPlanar
                && isSpherical == o.isSpherical;
    }
}
