package org.photonvision.estimation;

import java.util.List;
import java.util.stream.Collectors;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

public class RotTrlTransform3d {
    private final Translation3d trl;
    private final Rotation3d rot;

    public RotTrlTransform3d(Rotation3d rot, Translation3d trl) {
        this.rot = rot;
        this.trl = trl;
    }

    public RotTrlTransform3d(Pose3d initial, Pose3d last) {
        this.rot = last.getRotation().relativeTo(initial.getRotation());
        this.trl = last.getTranslation().minus(initial.getTranslation().rotateBy(rot));
    }

    public RotTrlTransform3d(Transform3d trf) {
        this(trf.getRotation(), trf.getTranslation());
    }

    public RotTrlTransform3d() {
        this(new Rotation3d(), new Translation3d());
    }

    public static RotTrlTransform3d makeRelativeTo(Pose3d pose) {
        return new RotTrlTransform3d(pose.getRotation(), pose.getTranslation()).inverse();
    }

    public RotTrlTransform3d inverse() {
        var inverseRot = rot.inverse();
        var inverseTrl = trl.rotateBy(inverseRot).unaryMinus();
        return new RotTrlTransform3d(inverseRot, inverseTrl);
    }

    public Transform3d getTransform() {
        return new Transform3d(trl, rot);
    }

    public Translation3d getTranslation() {
        return trl;
    }

    public Rotation3d getRotation() {
        return rot;
    }

    public Translation3d apply(Translation3d trl) {
        return trl.rotateBy(rot).plus(this.trl);
    }

    public List<Translation3d> applyTrls(List<Translation3d> trls) {
        return trls.stream().map(this::apply).collect(Collectors.toList());
    }

    public Rotation3d apply(Rotation3d rot) {
        return rot.rotateBy(this.rot);
    }

    public List<Rotation3d> applyRots(List<Rotation3d> rots) {
        return rots.stream().map(this::apply).collect(Collectors.toList());
    }

    public Pose3d apply(Pose3d pose) {
        return new Pose3d(apply(pose.getTranslation()), apply(pose.getRotation()));
    }

    public List<Pose3d> applyPoses(List<Pose3d> poses) {
        return poses.stream().map(this::apply).collect(Collectors.toList());
    }
}
